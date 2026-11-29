// See haier_http.h. One-shot HTTPS over lwip + mbedtls, response body into PSRAM.
#include "haier_http.h"

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "esp_crt_bundle.h"
#include "esp_heap_caps.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "lwip/netdb.h"
#include "lwip/sockets.h"
#include "mbedtls/net_sockets.h"
#include "mbedtls/ssl.h"
#include "mbedtls/x509_crt.h"

#include "../config.h"
#include "../net/status.h"
#include "haier_api.h"

#define HR_HOST_CAP 64
#define HR_PATH_CAP 96
#define HR_TIMEOUT_MS 15000

typedef struct {
  bool tls;
  char host[HR_HOST_CAP];
  uint16_t port;
  char path[HR_PATH_CAP];
} hr_url_t;

static mbedtls_ssl_context s_ssl;
static mbedtls_ssl_config s_conf;
static mbedtls_x509_crt s_ca;
static char *s_body;         // PSRAM, HAIER_HTTP_BUF
static size_t s_body_len;
static int s_fd = -1;
// Set only once the three mbedtls contexts below have been init'ed for the *current* request.
// Without it, a request that dies before the handshake (DNS / connect / socket) still ran
// close_all() and reset a zeroed ssl_context - a NULL deref that rebooted the board on every
// boot, because the boot login retried on the next boot.
static bool s_tls_up;    // the three contexts are init'ed for this request
static bool s_ssl_ready; // mbedtls_ssl_setup() succeeded => ssl->conf != NULL

// mbedtls_ssl_config_defaults() leaves f_rng NULL in this build, and TLS 1.3's session reset
// needs one immediately - without it setup fails with MBEDTLS_ERR_SSL_NO_RNG (-0x7400) before a
// single byte goes out. esp_fill_random() is the SoC's hardware RNG, already the entropy source
// for the Wi-Fi/BLE stacks, so it is the right callback here rather than a software DRBG.
static int hr_rng(void *ctx, unsigned char *buf, size_t len) {
  (void)ctx;
  esp_fill_random(buf, len);
  return 0;
}

// ------------------------------------------------------------------ parse/connect
static bool parse_url(const char *url, hr_url_t *u) {
  memset(u, 0, sizeof *u);
  const char *p = strstr(url, "://");
  if (!p) return false;
  u->tls = strncmp(url, "https", 5) == 0;
  u->port = u->tls ? 443 : 80;
  p += 3;
  const char *slash = strchr(p, '/');
  size_t hlen = slash ? (size_t)(slash - p) : strlen(p);
  if (!hlen || hlen >= sizeof u->host) return false;
  memcpy(u->host, p, hlen);
  u->host[hlen] = 0;
  char *colon = strchr(u->host, ':');
  if (colon) {
    u->port = (uint16_t)atoi(colon + 1);
    *colon = 0;
  }
  const char *path = slash ? slash : "/";
  if (strlen(path) >= sizeof u->path) return false;
  strcpy(u->path, path);
  return true;
}

static int bio_send(void *ctx, const unsigned char *buf, size_t len) {
  int fd = *(int *)ctx;
  int r = send(fd, buf, len, 0);
  if (r < 0) return (errno == EAGAIN || errno == EWOULDBLOCK) ? MBEDTLS_ERR_SSL_WANT_WRITE
                                                               : MBEDTLS_ERR_NET_SEND_FAILED;
  return r;
}

static int bio_recv(void *ctx, unsigned char *buf, size_t len) {
  int fd = *(int *)ctx;
  int r = recv(fd, buf, len, 0);
  if (r < 0) return (errno == EAGAIN || errno == EWOULDBLOCK) ? MBEDTLS_ERR_SSL_WANT_READ
                                                              : MBEDTLS_ERR_NET_RECV_FAILED;
  return r;
}

static void close_all(void) {
  if (s_tls_up) {
    // close_notify/session_reset walk ssl->conf, which mbedtls_ssl_setup() is what fills in.
    // A setup failure therefore must NOT reach them (that was a boot-reboot loop: NULL write).
    if (s_ssl_ready) {
      mbedtls_ssl_close_notify(&s_ssl);
      mbedtls_ssl_session_reset(&s_ssl);
    }
    mbedtls_x509_crt_free(&s_ca);
    mbedtls_ssl_config_free(&s_conf);
    mbedtls_ssl_free(&s_ssl);
    s_tls_up = false;
    s_ssl_ready = false;
  }
  if (s_fd >= 0) {
    close(s_fd);
    s_fd = -1;
  }
}

// Everything below shares one ssl context, one socket and one body buffer, so requests from the
// poll task, the token task, the console and the web UI are serialised here. Recursive because a
// request that needs to refresh the token first (token_maybe_refresh) comes back through this.
static SemaphoreHandle_t s_lock;
static char s_host_short[40];  // last request's host, for the failure log

static const char *err_stage(int e) {
  switch (e) {
    case -2: return "lock";
    case -1: return "url";
    case 10: return "dns";
    case 11: return "socket";
    case 12: return "connect";
    case 13: return "connect-wait";
    case 14: return "connect-err";
    case 20: case 21: case 22: case 23: case 24: case 25: case 26: return "tls";
    case 30: case 31: case 32: case 33: return "request";
    case 34: case 35: return "body";
    case 40: return "http-status";
    default: return "?";
  }
}

void hr_http_begin(void) {
  if (!s_lock) s_lock = xSemaphoreCreateRecursiveMutex();
}

static bool lock_take(void) {
  if (!s_lock) hr_http_begin();
  return s_lock && xSemaphoreTakeRecursive(s_lock, portMAX_DELAY) == pdTRUE;
}

static void lock_give(void) {
  if (s_lock) xSemaphoreGiveRecursive(s_lock);
}

// One full request cycle. `method` is "POST" or "GET"; body may be NULL.
static void request_raw(const char *method, const char *url, const char *headers, const char *body,
                    hr_http_result_t *out) {
  memset(out, 0, sizeof *out);
  if (s_body) s_body[0] = 0;
  s_body_len = 0;

  hr_url_t u;
  if (!parse_url(url, &u)) {
    out->err = -1;
    return;
  }
  snprintf(s_host_short, sizeof s_host_short, "%s", u.host);

  
  struct addrinfo hints = {.ai_family = AF_INET, .ai_socktype = SOCK_STREAM};
  struct addrinfo *res = NULL;
  int rc = getaddrinfo(u.host, NULL, &hints, &res);
  if (rc != 0 || !res) {
    out->err = 10;
    return;
  }
  ((struct sockaddr_in *)res->ai_addr)->sin_port = htons(u.port);
  {
    char ip[16];
    uint32_t a = ((struct sockaddr_in *)res->ai_addr)->sin_addr.s_addr;
    snprintf(ip, sizeof ip, "%u.%u.%u.%u", a & 0xff, (a >> 8) & 0xff, (a >> 16) & 0xff, a >> 24);
    st_log("http: %s -> %s:%u", u.host, ip, u.port);
  }
  s_fd = socket(res->ai_family, res->ai_socktype, 0);
  if (s_fd < 0) {
    out->err = 11;
    goto done;
  }
  int nb = 1;
  ioctl(s_fd, FIONBIO, &nb);
  if (connect(s_fd, res->ai_addr, res->ai_addrlen) != 0 && errno != EINPROGRESS) {
    out->err = 12;
    goto done;
  }
  // Non-blocking connect poll (~6 s budget)
  {
    fd_set wset;
    FD_ZERO(&wset);
    FD_SET(s_fd, &wset);
    struct timeval tv = {6, 0};
    if (select(s_fd + 1, NULL, &wset, NULL, &tv) <= 0 || !FD_ISSET(s_fd, &wset)) {
      out->err = 13;
      goto done;
    }
    int soerr = 0;
    socklen_t slen = sizeof soerr;
    getsockopt(s_fd, SOL_SOCKET, SO_ERROR, &soerr, &slen);
    if (soerr != 0) {
      out->err = 14;
      goto done;
    }
  }

  if (u.tls) {
    mbedtls_ssl_init(&s_ssl);
    mbedtls_ssl_config_init(&s_conf);
    mbedtls_x509_crt_init(&s_ca);
    s_tls_up = true;
    if ((rc = mbedtls_ssl_config_defaults(&s_conf, MBEDTLS_SSL_IS_CLIENT, MBEDTLS_SSL_TRANSPORT_STREAM,
                                          MBEDTLS_SSL_PRESET_DEFAULT)) != 0) {
      out->err = 20;
      st_log("hr: conf_defaults rc=%d", rc);
      goto done;
    }
    mbedtls_ssl_conf_authmode(&s_conf, MBEDTLS_SSL_VERIFY_REQUIRED);
    mbedtls_ssl_conf_rng(&s_conf, hr_rng, NULL);
    if (esp_crt_bundle_attach(&s_conf) != ESP_OK) {
      out->err = 21;
      st_log("hr: crt_bundle");
      goto done;
    }
    if ((rc = mbedtls_ssl_setup(&s_ssl, &s_conf)) != 0) {
      out->err = 22;
      st_log("hr: ssl_setup rc=%d", rc);
      goto done;
    }
    s_ssl_ready = true;
    if ((rc = mbedtls_ssl_set_hostname(&s_ssl, u.host)) != 0) {
      out->err = 23;
      st_log("hr: set_hostname rc=%d", rc);
      goto done;
    }
    mbedtls_ssl_set_bio(&s_ssl, &s_fd, bio_send, bio_recv, NULL);

    uint32_t t0 = (uint32_t)(esp_timer_get_time() / 1000);
    int tries = 0;
    while ((rc = mbedtls_ssl_handshake(&s_ssl)) != 0) {
      if (rc != MBEDTLS_ERR_SSL_WANT_READ && rc != MBEDTLS_ERR_SSL_WANT_WRITE) {
        out->err = 24;
        st_log("hr: handshake rc=%d", rc);
        goto done;
      }
      if (++tries <= 3) st_log("hr: hs rc=%d try %d", rc, tries);
      if ((uint32_t)(esp_timer_get_time() / 1000) - t0 > HR_TIMEOUT_MS) {
        out->err = 25;
        st_log("hr: hs timeout rc=%d tries=%d state=%d", rc, tries, (int)mbedtls_ssl_get_bytes_avail(&s_ssl));
        goto done;
      }
      vTaskDelay(2);  // a non-blocking socket returns WANT_READ at once; do not spin core 0 flat
    }
    if ((rc = mbedtls_ssl_get_verify_result(&s_ssl)) != 0) {
      out->err = 26;
      st_log("hr: verify rc=%d", rc);
      goto done;
    }
  }

  // --- request line + headers
  {
    char *req = (char *)heap_caps_malloc(HAIER_HTTP_BUF, MALLOC_CAP_SPIRAM);
    if (!req) {
      out->err = 30;
      goto done;
    }
    int n = snprintf(req, HAIER_HTTP_BUF, "%s %s HTTP/1.1\r\n"
                                          "Host: %s\r\n"
                                          "User-Agent: %s\r\n"
                                          "Content-Type: %s\r\n"
                                          "Connection: close\r\n",
                     method, u.path, u.host, HAIER_UA, HAIER_CONTENT_TYPE);
    // haier_common_headers() ends with the last value and NO trailing CRLF, so the terminator
    // has to be added here. Skipping it glued "language: zh-CN" and "Content-Length: N" into one
    // header line, which is why the gateway answered 411 Length Required with a perfectly valid
    // body: the length header existed, just not as a header.
    if (headers && n > 0 && (size_t)n < HAIER_HTTP_BUF) {
      size_t hl = strlen(headers);
      bool ends_crlf = hl >= 2 && headers[hl - 2] == '\r' && headers[hl - 1] == '\n';
      n += snprintf(req + n, HAIER_HTTP_BUF - n, ends_crlf ? "%s" : "%s\r\n", headers);
    }
    if (body && body[0] && n > 0 && (size_t)n < HAIER_HTTP_BUF) {
      n += snprintf(req + n, HAIER_HTTP_BUF - n, "Content-Length: %zu\r\n", strlen(body));
    }
    if (n > 0 && (size_t)n < HAIER_HTTP_BUF) n += snprintf(req + n, HAIER_HTTP_BUF - n, "\r\n%s", body ? body : "");
    if (n <= 0 || (size_t)n >= HAIER_HTTP_BUF) {
      heap_caps_free(req);
      out->err = 31;
      goto done;
    }

    bool ok = true;
    const uint8_t *b = (const uint8_t *)req;
    size_t left = (size_t)n;
    uint32_t t0 = (uint32_t)(esp_timer_get_time() / 1000);
    while (left && ok) {
      int k = u.tls ? mbedtls_ssl_write(&s_ssl, b, left) : (int)send(s_fd, b, left, 0);
      if (k > 0) {
        b += k;
        left -= (size_t)k;
      } else if (k < 0 && u.tls && (k == MBEDTLS_ERR_SSL_WANT_WRITE || k == MBEDTLS_ERR_SSL_WANT_READ)) {
        // Non-blocking socket: never spin. lwip's tcpip thread has to run for the write to drain,
        // and on this chip a tight spin here starves it for the whole timeout (handshake stalled
        // at 15 s with the peer's reply untouched in the receive queue).
        if ((uint32_t)(esp_timer_get_time() / 1000) - t0 > HR_TIMEOUT_MS) ok = false;
        vTaskDelay(2);
      } else {
        ok = false;
      }
    }
    heap_caps_free(req);
    if (!ok) {
      out->err = 32;
      goto done;
    }
  }

  // --- read the whole answer into the PSRAM body buffer
  if (!s_body) {
    s_body = (char *)heap_caps_malloc(HAIER_HTTP_BUF, MALLOC_CAP_SPIRAM);
    if (!s_body) {
      out->err = 33;
      goto done;
    }
  }
  {
    bool header_done = false;
    char *hdr_end = NULL;
    size_t total = 0;
    uint32_t t0 = (uint32_t)(esp_timer_get_time() / 1000);
    uint8_t chunk[2048];
    for (;;) {
      if ((uint32_t)(esp_timer_get_time() / 1000) - t0 > HR_TIMEOUT_MS) {
        out->err = 40;
        goto done;
      }
      int k = u.tls ? mbedtls_ssl_read(&s_ssl, chunk, sizeof chunk) : (int)recv(s_fd, chunk, sizeof chunk, 0);
      if (k == 0) break;  // orderly close
      if (k < 0) {
        if (u.tls && (k == MBEDTLS_ERR_SSL_WANT_READ || k == MBEDTLS_ERR_SSL_WANT_WRITE)) {
          vTaskDelay(2);  // same reason as above: let lwip deliver before asking again
          continue;
        }
        if (!u.tls && (errno == EAGAIN || errno == EWOULDBLOCK)) {
          vTaskDelay(2);
          continue;
        }
        break;
      }
      if (!header_done) {
        if (total + (size_t)k >= HAIER_HTTP_BUF) {
          out->err = 34;
          goto done;
        }
        memcpy(s_body + total, chunk, (size_t)k);
        total += (size_t)k;
        s_body[total] = 0;
        hdr_end = strstr(s_body, "\r\n\r\n");
        if (!hdr_end) continue;
        header_done = true;
        // Parse status line "HTTP/1.1 200 ..."
        out->status = atoi(strchr(s_body, ' ') + 1);
        // The headers' content is not needed further; compact the body down to the front.
        size_t skip = (size_t)(hdr_end + 4 - s_body);
        memmove(s_body, hdr_end + 4, total - skip);
        total -= skip;
        s_body[total] = 0;
      } else if (total + (size_t)k < HAIER_HTTP_BUF) {
        memcpy(s_body + total, chunk, (size_t)k);
        total += (size_t)k;
        s_body[total] = 0;
      } else {
        out->err = 35;  // answer bigger than the buffer: refuse rather than truncate mid-JSON
        goto done;
      }
      // Connection: close means the server hangs up when it is done - the read loop ends at k==0.
    }
    s_body_len = total;
    out->body_len = total;
  }

done:
  if (res) freeaddrinfo(res);
  close_all();
  // One line per failed request, with the stage code: DNS / socket / connect / TLS / HTTP all
  // collapse into status 0 otherwise, which is impossible to debug from the callers.
  if (out->err) st_log("http: %s %s err %d (stage %s)", method, s_host_short, out->err,
                       err_stage(out->err));
}

// The body buffer stays owned by whoever holds the lock; callers parse it before the next request,
// which is what the single-instance design has always required.
static void request(const char *method, const char *url, const char *headers, const char *body,
                    hr_http_result_t *out) {
  if (!lock_take()) {
    memset(out, 0, sizeof *out);
    out->err = -2;  // lock unavailable: treat as a transport failure, never a silent empty answer
    return;
  }
  request_raw(method, url, headers, body, out);
  lock_give();
}

void hr_http_post(const char *url, const char *headers, const char *body, hr_http_result_t *out) {
  request("POST", url, headers, body ? body : "", out);
}

void hr_http_get(const char *url, const char *headers, hr_http_result_t *out) {
  request("GET", url, headers, NULL, out);
}

const char *hr_http_body(void) { return s_body; }
size_t hr_http_body_cap(void) { return HAIER_HTTP_BUF; }
