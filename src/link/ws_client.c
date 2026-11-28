// See ws_client.h. One task owns the connection; all writes happen on it.
#include "ws_client.h"

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "esp_crt_bundle.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_random.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "lwip/netdb.h"
#include "lwip/sockets.h"
#include "mbedtls/base64.h"
#include "mbedtls/net_sockets.h"
#include "mbedtls/sha1.h"
#include "mbedtls/ssl.h"
#include "mbedtls/x509_crt.h"

#include "../config.h"
#include "../net/status.h"

#define HDR_CAP 320
#define WS_GUID "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
// Two different waits: the gap between frames is normal (the Haier gateway only pushes on
// change, so 90+ s of silence is healthy), while a half-received frame that stalls is not.
#define WS_HDR_TIMEOUT_MS 120000   // waiting for the next frame header
#define WS_FRAME_TIMEOUT_MS 20000  // one frame, once its header has arrived
#define WS_CLOSE_NOTIFY 0x8

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

typedef struct {
  bool tls;
  char host[64];
  uint16_t port;
  char path[128];
} url_t;

typedef struct {
  char *p;
  size_t n;
} tx_t;

typedef struct {
  int fd;
  url_t url;
  mbedtls_ssl_context ssl;
  mbedtls_ssl_config conf;
  mbedtls_x509_crt ca;
  bool ssl_ready;
  char key_b64[32];

  uint8_t *rx;   // PSRAM: header scratch / recv window
  size_t rx_cap;
  uint8_t *msg;  // PSRAM: one reassembled data message
  size_t msg_cap;
  size_t msg_len;
  int msg_op;
} conn_t;

static conn_t s_c;
static ws_cfg s_cfg;
static QueueHandle_t s_tx;
static volatile bool s_stop;
static volatile bool s_up;
static volatile int s_reason;
static TaskHandle_t s_task;

// ------------------------------------------------------------------ transport
static int bio_send(void *ctx, const unsigned char *buf, size_t len) {
  int fd = *(int *)ctx;
  int r = send(fd, buf, len, 0);
  if (r < 0) {
    if (errno == EAGAIN || errno == EWOULDBLOCK) return MBEDTLS_ERR_SSL_WANT_WRITE;
    return MBEDTLS_ERR_NET_SEND_FAILED;
  }
  return r;
}

static int bio_recv(void *ctx, unsigned char *buf, size_t len) {
  int fd = *(int *)ctx;
  int r = recv(fd, buf, len, 0);
  if (r < 0) {
    if (errno == EAGAIN || errno == EWOULDBLOCK) return MBEDTLS_ERR_SSL_WANT_READ;
    return MBEDTLS_ERR_NET_RECV_FAILED;
  }
  return r;
}

static int tr_send(conn_t *c, const void *p, size_t n) {
  if (c->ssl_ready) return mbedtls_ssl_write(&c->ssl, (const unsigned char *)p, n);
  return send(c->fd, p, n, 0);
}

static int tr_recv(conn_t *c, void *p, size_t n) {
  if (c->ssl_ready) return mbedtls_ssl_read(&c->ssl, (unsigned char *)p, n);
  return recv(c->fd, p, n, 0);
}

static bool tr_would_block(conn_t *c, int r) {
  if (c->ssl_ready) return r == MBEDTLS_ERR_SSL_WANT_READ || r == MBEDTLS_ERR_SSL_WANT_WRITE;
  return r < 0 && (errno == EAGAIN || errno == EWOULDBLOCK);
}

static bool send_all(conn_t *c, const void *p, size_t n) {
  const uint8_t *b = p;
  uint32_t t0 = now_ms();
  while (n) {
    int k = tr_send(c, b, n);
    if (k <= 0) {
      if (tr_would_block(c, k) && now_ms() - t0 < 8000) {
        vTaskDelay(1);
        continue;
      }
      return false;
    }
    b += k;
    n -= (size_t)k;
  }
  return true;
}

// ------------------------------------------------------------------ URL
static bool parse_url(const char *url, url_t *u) {
  memset(u, 0, sizeof *u);
  const char *p;
  if (!strncmp(url, "wss://", 6)) {
    u->tls = true;
    p = url + 6;
    u->port = 443;
  } else if (!strncmp(url, "ws://", 5)) {
    p = url + 5;
    u->port = 80;
  } else {
    return false;
  }
  const char *slash = strchr(p, '/');
  const char *colon = strchr(p, ':');
  if (colon && (!slash || colon < slash)) {
    size_t hl = (size_t)(colon - p);
    if (hl >= sizeof u->host) return false;
    memcpy(u->host, p, hl);
    u->port = (uint16_t)atoi(colon + 1);
  } else {
    size_t hl = slash ? (size_t)(slash - p) : strlen(p);
    if (hl >= sizeof u->host) return false;
    memcpy(u->host, p, hl);
  }
  snprintf(u->path, sizeof u->path, "%s", slash ? slash : "/");
  return u->host[0] != 0;
}

// ------------------------------------------------------------------ connect
static void set_timeouts(int fd, int ms) {
  struct timeval tv = {ms / 1000, (ms % 1000) * 1000};
  setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
  setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv);
}

static bool tcp_connect(conn_t *c) {
  struct addrinfo hints = {.ai_family = AF_UNSPEC, .ai_socktype = SOCK_STREAM};
  struct addrinfo *res = NULL;
  char port[8];
  snprintf(port, sizeof port, "%u", c->url.port);
  if (getaddrinfo(c->url.host, port, &hints, &res) != 0 || !res) {
    st_log("ws: dns %s failed", c->url.host);
    return false;
  }

  int fd = -1;
  for (struct addrinfo *ai = res; ai && fd < 0; ai = ai->ai_next) {
    int s = socket(ai->ai_family, ai->ai_socktype, ai->ai_protocol);
    if (s < 0) continue;
    int flags = fcntl(s, F_GETFL, 0);
    fcntl(s, F_SETFL, flags | O_NONBLOCK);
    int r = connect(s, ai->ai_addr, ai->ai_addrlen);
    if (r < 0 && errno == EINPROGRESS) {
      fd_set wf;
      FD_ZERO(&wf);
      FD_SET(s, &wf);
      struct timeval tv = {5, 0};
      if (select(s + 1, NULL, &wf, NULL, &tv) > 0) {
        int err = 0;
        socklen_t el = sizeof err;
        getsockopt(s, SOL_SOCKET, SO_ERROR, &err, &el);
        r = err ? -1 : 0;
      } else {
        r = -1;
      }
    }
    if (r == 0) {
      fcntl(s, F_SETFL, flags);
      fd = s;
    } else {
      close(s);
    }
  }
  freeaddrinfo(res);
  if (fd < 0) {
    st_log("ws: tcp %s:%u failed", c->url.host, c->url.port);
    return false;
  }
  int one = 1;
  setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
  c->fd = fd;
  return true;
}

static int ws_rng(void *ctx, unsigned char *buf, size_t len) {
  (void)ctx;
  esp_fill_random(buf, len);
  return 0;
}

static bool tls_start(conn_t *c) {
  mbedtls_ssl_init(&c->ssl);
  mbedtls_ssl_config_init(&c->conf);
  mbedtls_x509_crt_init(&c->ca);

  if (mbedtls_ssl_config_defaults(&c->conf, MBEDTLS_SSL_IS_CLIENT, MBEDTLS_SSL_TRANSPORT_STREAM,
                                  MBEDTLS_SSL_PRESET_DEFAULT) != 0)
    return false;
  // Same trap as haier_http.c: this core ships a config_defaults() with f_rng == NULL, and TLS
  // 1.3 needs a random source during session setup (MBEDTLS_ERR_SSL_NO_RNG).
  mbedtls_ssl_conf_rng(&c->conf, ws_rng, NULL);
  mbedtls_ssl_conf_min_tls_version(&c->conf, MBEDTLS_SSL_VERSION_TLS1_2);
  mbedtls_ssl_conf_max_tls_version(&c->conf, MBEDTLS_SSL_VERSION_TLS1_2);

  if (s_cfg.insecure) {
    mbedtls_ssl_conf_authmode(&c->conf, MBEDTLS_SSL_VERIFY_NONE);
  } else if (s_cfg.ca_pem && s_cfg.ca_pem[0]) {
    if (mbedtls_x509_crt_parse(&c->ca, (const unsigned char *)s_cfg.ca_pem, strlen(s_cfg.ca_pem) + 1) != 0) {
      st_log("ws: bad ca_pem");
      return false;
    }
    mbedtls_ssl_conf_ca_chain(&c->conf, &c->ca, NULL);
    mbedtls_ssl_conf_authmode(&c->conf, MBEDTLS_SSL_VERIFY_REQUIRED);
  } else {
    esp_crt_bundle_attach(&c->conf);
    mbedtls_ssl_conf_authmode(&c->conf, MBEDTLS_SSL_VERIFY_REQUIRED);
  }

  if (mbedtls_ssl_setup(&c->ssl, &c->conf) != 0) return false;
  mbedtls_ssl_set_hostname(&c->ssl, c->url.host);
  mbedtls_ssl_set_bio(&c->ssl, &c->fd, bio_send, bio_recv, NULL);

  set_timeouts(c->fd, 8000);
  uint32_t t0 = now_ms();
  int r;
  do {
    r = mbedtls_ssl_handshake(&c->ssl);
    if (r == MBEDTLS_ERR_SSL_WANT_READ || r == MBEDTLS_ERR_SSL_WANT_WRITE) vTaskDelay(1);
    else if (r != 0) {
      st_log("ws: tls handshake -0x%04x", -r);
      return false;
    }
  } while (r != 0 && !s_stop && now_ms() - t0 < 15000);
  if (r != 0) return false;
  c->ssl_ready = true;
  set_timeouts(c->fd, 1000);
  return true;
}

// ------------------------------------------------------------------ handshake
static void make_key(conn_t *c) {
  uint8_t raw[16];
  esp_fill_random(raw, sizeof raw);
  size_t olen = 0;
  mbedtls_base64_encode((unsigned char *)c->key_b64, sizeof c->key_b64 - 1, &olen, raw, sizeof raw);
  c->key_b64[olen] = 0;
}

static bool accept_ok(conn_t *c, const char *resp) {
  char expect[40] = {0};
  uint8_t digest[20];
  char in[64];
  snprintf(in, sizeof in, "%s%s", c->key_b64, WS_GUID);
  if (mbedtls_sha1((const unsigned char *)in, strlen(in), digest) != 0) return true;  // cannot check
  size_t olen = 0;
  mbedtls_base64_encode((unsigned char *)expect, sizeof expect - 1, &olen, digest, sizeof digest);
  expect[olen] = 0;
  const char *h = strcasestr(resp, "Sec-WebSocket-Accept:");
  if (!h) return false;
  h += strlen("Sec-WebSocket-Accept:");
  while (*h == ' ') h++;
  return strncmp(h, expect, strlen(expect)) == 0;
}

static bool ws_handshake(conn_t *c) {
  char req[HDR_CAP];
  make_key(c);
  int n = snprintf(req, sizeof req,
                   "GET %s HTTP/1.1\r\n"
                   "Host: %s:%u\r\n"
                   "Upgrade: websocket\r\n"
                   "Connection: Upgrade\r\n"
                   "Sec-WebSocket-Key: %s\r\n"
                   "Sec-WebSocket-Version: 13\r\n"
                   "\r\n",
                   c->url.path, c->url.host, c->url.port, c->key_b64);
  if (n <= 0 || n >= (int)sizeof req || !send_all(c, req, (size_t)n)) return false;

  char resp[HDR_CAP * 2];
  size_t len = 0;
  uint32_t t0 = now_ms();
  while (len < sizeof resp - 1 && now_ms() - t0 < 12000) {
    int k = tr_recv(c, resp + len, sizeof resp - 1 - len);
    if (k > 0) {
      len += (size_t)k;
      resp[len] = 0;
      if (strstr(resp, "\r\n\r\n")) break;
      continue;
    }
    if (k == 0) return false;
    if (tr_would_block(c, k)) {
      vTaskDelay(5);
      continue;
    }
    return false;
  }
  resp[len] = 0;
  if (strncmp(resp, "HTTP/1.1 101", 12) != 0) {
    char line[48];
    snprintf(line, sizeof line, "%.32s", resp);
    st_log("ws: upgrade refused: %s", line);
    return false;
  }
  if (!accept_ok(c, resp)) {
    st_log("ws: bad Sec-WebSocket-Accept");
    return false;
  }
  return true;
}

// ------------------------------------------------------------------ frames
static bool frame_send(conn_t *c, int opcode, const uint8_t *payload, size_t len) {
  uint8_t hdr[14];
  size_t hn;
  hdr[0] = (uint8_t)(0x80 | (opcode & 0x0f));
  if (len < 126) {
    hdr[1] = (uint8_t)(0x80 | len);
    hn = 2;
  } else if (len < 65536) {
    hdr[1] = 0x80 | 126;
    hdr[2] = (uint8_t)(len >> 8);
    hdr[3] = (uint8_t)len;
    hn = 4;
  } else {
    hdr[1] = 0x80 | 127;
    for (int i = 0; i < 8; i++) hdr[2 + i] = (uint8_t)((uint64_t)len >> (56 - 8 * i));
    hn = 10;
  }
  uint8_t mask[4];
  esp_fill_random(mask, sizeof mask);
  memcpy(hdr + hn, mask, 4);
  hn += 4;

  uint8_t *out = (uint8_t *)heap_caps_malloc(hn + len, MALLOC_CAP_SPIRAM);
  if (!out) out = (uint8_t *)malloc(hn + len);
  if (!out) return false;
  memcpy(out, hdr, hn);
  for (size_t i = 0; i < len; i++) out[hn + i] = payload[i] ^ mask[i & 3];
  bool ok = send_all(c, out, hn + len);
  free(out);
  return ok;
}

// Drains the outbox. Called between frames and while a frame is half-read, always on the ws task.
static void tx_drain(conn_t *c) {
  if (!s_tx) return;
  tx_t t;
  int budget = 4;
  while (budget-- > 0 && xQueueReceive(s_tx, &t, 0) == pdTRUE) {
    if (t.p) {
      frame_send(c, 0x1, (const uint8_t *)t.p, t.n);
      heap_caps_free(t.p);
    }
  }
}

static bool on_frame(conn_t *c, int opcode, bool fin, uint8_t *p, size_t n) {
  switch (opcode) {
    case 0x9:  // ping -> pong with the same payload
      return frame_send(c, 0xA, p, n);
    case 0xA:
      return true;
    case 0x8:  // close
      if (n >= 2) st_log("ws: peer close %u/%u", (unsigned)p[0], (unsigned)p[1]);
      else st_log("ws: peer close");
      frame_send(c, 0x8, p, n < 2 ? 0 : 2);
      s_reason = 4;
      return false;
    case 0x1:
    case 0x2:
      if (n > c->msg_cap) return false;
      memcpy(c->msg, p, n);
      c->msg_len = n;
      c->msg_op = opcode;
      break;
    case 0x0:
      if (c->msg_len + n > c->msg_cap) return false;
      memcpy(c->msg + c->msg_len, p, n);
      c->msg_len += n;
      break;
    default:
      return true;  // unknown opcode: ignore, per RFC
  }
  if (!fin) return true;
  if (c->msg_op == 0x1 && s_cfg.on_text) {
    c->msg[c->msg_len] = 0;  // msg_cap includes one spare byte for this
    s_cfg.on_text((const char *)c->msg, c->msg_len);
  }
  c->msg_len = 0;
  c->msg_op = 0;
  return true;
}

// Reads exactly n bytes, ticking the outbox/heartbeat whenever the socket has nothing yet.
static bool read_full(conn_t *c, uint8_t *p, size_t n, uint32_t timeout_ms) {
  size_t got = 0;
  uint32_t t0 = now_ms();
  while (got < n) {
    int k = tr_recv(c, p + got, n - got);
    if (k > 0) {
      got += (size_t)k;
      continue;
    }
    if (k == 0) return false;
    if (!tr_would_block(c, k)) return false;
    tx_drain(c);
    if (s_cfg.on_tick) s_cfg.on_tick();
    if (s_stop) return false;
    if (now_ms() - t0 > timeout_ms) return false;
    vTaskDelay(2);
  }
  return true;
}

// One complete frame. Returns false to close the connection.
static bool read_frame(conn_t *c) {
  uint8_t h2[2];
  if (!read_full(c, h2, 2, WS_HDR_TIMEOUT_MS)) {
    s_reason = s_stop ? 6 : 2;
    return false;
  }

  bool fin = (h2[0] & 0x80) != 0;
  int opcode = h2[0] & 0x0f;
  bool masked = (h2[1] & 0x80) != 0;
  uint64_t plen = h2[1] & 0x7f;

  if (plen == 126) {
    uint8_t e[2];
    if (!read_full(c, e, 2, WS_FRAME_TIMEOUT_MS)) return false;
    plen = ((uint64_t)e[0] << 8) | e[1];
  } else if (plen == 127) {
    uint8_t e[8];
    if (!read_full(c, e, 8, WS_FRAME_TIMEOUT_MS)) return false;
    plen = 0;
    for (int i = 0; i < 8; i++) plen = (plen << 8) | e[i];
  }

  uint8_t mask[4] = {0, 0, 0, 0};
  if (masked && !read_full(c, mask, 4, WS_FRAME_TIMEOUT_MS)) return false;

  // A frame bigger than the message buffer is not something this link sends; drain it so the
  // stream stays in sync, then report the anomaly rather than killing the session.
  if (plen > c->msg_cap) {
    st_log("ws: drop %uKB frame", (unsigned)(plen / 1024));
    uint8_t junk[256];
    uint64_t left = plen;
    uint32_t off = 0;
    while (left) {
      size_t n = left > sizeof junk ? sizeof junk : (size_t)left;
      if (!read_full(c, junk, n, WS_FRAME_TIMEOUT_MS)) return false;
      if (masked)
        for (size_t i = 0; i < n; i++) junk[i] ^= mask[(off + i) & 3];
      off += (uint32_t)n;
      left -= n;
    }
    return true;
  }

  // Read straight into the message buffer: 20 KB payloads never touch a separate window.
  size_t base = (opcode == 0x1 || opcode == 0x2) ? 0 : c->msg_len;
  if (base + plen > c->msg_cap) {
    s_reason = 5;
    return false;
  }
  if (!read_full(c, c->msg + base, (size_t)plen, WS_FRAME_TIMEOUT_MS)) return false;
  if (masked)
    for (size_t i = 0; i < (size_t)plen; i++) c->msg[base + i] ^= mask[i & 3];

  return on_frame(c, opcode, fin, c->msg + base, (size_t)plen);
}

// ------------------------------------------------------------------ task
static void ws_close(conn_t *c) {
  s_up = false;
  if (c->ssl_ready) {
    mbedtls_ssl_close_notify(&c->ssl);
    mbedtls_ssl_config_free(&c->conf);
    mbedtls_x509_crt_free(&c->ca);
    mbedtls_ssl_free(&c->ssl);
    c->ssl_ready = false;
  }
  if (c->fd >= 0) {
    close(c->fd);
    c->fd = -1;
  }
}

static bool ws_open(void) {
  conn_t *c = &s_c;
  if (!parse_url(s_cfg.url, &c->url)) {
    st_log("ws: bad url");
    return false;
  }
  if (!tcp_connect(c)) return false;
  if (c->url.tls && !tls_start(c)) return false;
  set_timeouts(c->fd, 200);
  if (!ws_handshake(c)) return false;
  return true;
}

static void ws_task(void *arg) {
  (void)arg;
  conn_t *c = &s_c;
  if (!ws_open()) {
    s_reason = 1;
    ws_close(c);
    if (s_cfg.on_close) s_cfg.on_close();
    s_task = NULL;
    vTaskDelete(NULL);
    return;
  }
  s_up = true;
  c->msg_len = 0;
  c->msg_op = 0;
  if (s_cfg.on_open) s_cfg.on_open();

  while (!s_stop) {
    if (!read_frame(c)) break;
    tx_drain(c);
  }
  if (s_stop) s_reason = 6;

  ws_close(c);
  if (s_cfg.on_close) s_cfg.on_close();
  s_task = NULL;
  vTaskDelete(NULL);
}

// ------------------------------------------------------------------ API
bool ws_start(const ws_cfg *cfg) {
  if (s_task) return true;
  if (cfg) s_cfg = *cfg;
  if (!s_cfg.task_stack) s_cfg.task_stack = 8192;

  memset(&s_c, 0, sizeof s_c);
  s_c.fd = -1;
  // PSRAM: 8 KB recv/header window + one message buffer (+1 byte for the NUL the JSON scanner
  // wants). Allocated once and reused across reconnects; freed only by ws_stop(true) if ever.
  if (!s_c.rx) s_c.rx = (uint8_t *)heap_caps_malloc(HAIER_WS_RX_CAP, MALLOC_CAP_SPIRAM);
  if (!s_c.msg) s_c.msg = (uint8_t *)heap_caps_malloc(HAIER_WS_MSG_CAP + 1, MALLOC_CAP_SPIRAM);
  if (!s_c.rx || !s_c.msg) {
    st_log("ws: no psram");
    return false;
  }
  s_c.rx_cap = HAIER_WS_RX_CAP;
  s_c.msg_cap = HAIER_WS_MSG_CAP;

  if (!s_tx) s_tx = xQueueCreate(HAIER_WS_TXQ, sizeof(tx_t));
  s_stop = false;
  s_up = false;
  s_reason = 0;
  return xTaskCreate(ws_task, "ws", s_cfg.task_stack, NULL, 4, &s_task) == pdPASS;
}

bool ws_is_up(void) { return s_up; }

int ws_last_reason(void) { return s_reason; }

bool ws_send_text(const char *text) {
  if (!s_up || !s_tx || !text) return false;
  size_t n = strlen(text);
  if (!n) return false;
  char *p = (char *)heap_caps_malloc(n + 1, MALLOC_CAP_SPIRAM);
  if (!p) return false;
  memcpy(p, text, n + 1);
  tx_t t = {p, n};
  if (xQueueSend(s_tx, &t, 0) != pdTRUE) {
    heap_caps_free(p);
    return false;
  }
  return true;
}

void ws_stop(void) { s_stop = true; }
