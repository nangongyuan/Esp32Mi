// See haier_gw.h.
#include "haier_gw.h"

#include <Arduino.h>
#include <esp_heap_caps.h>
#include <esp_random.h>
#include <esp_timer.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "mbedtls/base64.h"

#include "../config.h"
#include "../evt/evt.h"
#include "../link/ws_client.h"
#include "../net/status.h"
#include "../net/wifi_sta.h"
#include "../vendored/miniz.h"

// From miniz_probe.c: miniz's own view of the state struct, to compare with the one this file
// compiles against. A mismatch is a silent heap overrun, so it is asserted at boot.
extern "C" size_t miniz_tinfl_state_size(void);
extern "C" size_t miniz_tinfl_bitbuf_size(void);
#include "haier_api.h"
#include "haier_client.h"
#include "haier_json.h"
#include "haier_model.h"
#include "haier_token.h"

#define GW_TASK_STACK 8192
#define GW_TASK_PRIO 3
#define GW_URL_CAP 192
#define GW_AG_CAP 96
#define GW_B64_CAP 24576   // one base64 stage: GenMsgDown.data ~19 KB, args ~14 KB
#define GW_DEV_CAP 40
#define GW_RAND_HEX 32

static TaskHandle_t s_task;
static char s_ag[GW_AG_CAP];      // host:port of the gateway (no scheme)
static char s_url[GW_URL_CAP];    // full wss:// URL of the current session
static volatile bool s_kick;
static bool s_sub_sent;
static uint32_t s_last_hb;
static uint32_t s_last_rx;
static uint32_t s_last_poll;
static uint32_t s_next_try;
static int s_backoff_i;

// Decoder scratch, PSRAM. Sized once at begin(); touched only by the WebSocket task.
static char *s_b64;         // stage 1/2 base64 decode target
static char *s_args;        // second base64 stage
static uint8_t *s_out;      // inflated JSON
static tinfl_decompressor *s_tinfl;
static size_t s_out_len;

// Guard bands. The decoder's scratch buffers live next to everything else the system allocates, so
// an out-of-bounds write does not fault at the write - it silently eats the next block's header and
// blows up minutes later inside lwIP (which is exactly what happened before these bands existed).
// Every buffer is over-allocated by GW_GUARD bytes and the tail is re-checked after each document.
#define GW_GUARD 32
static const uint8_t kGuard = 0xA5;

// tinfl_decompress() writes past its own state struct: measured 10818 B for a struct of 8364 B, on
// this exact vendored copy of miniz, with both translation units agreeing on sizeof. Whatever the
// reason inside miniz, the state therefore CANNOT be sized by sizeof() - it gets a whole 16 KB
// block in .bss (no heap involvement at all), so the surplus writes land in padding we own instead
// of in a neighbouring heap block's header.
#define GW_TINFL_CAP 16384
static union {
  tinfl_decompressor d;
  uint8_t raw[GW_TINFL_CAP];
} s_tinfl_store;

static void guard_fill(void *p, size_t cap) { memset((uint8_t *)p + cap, kGuard, GW_GUARD); }

static bool guard_ok(void *p, size_t cap) {
  const uint8_t *g = (const uint8_t *)p + cap;
  for (int i = 0; i < GW_GUARD; i++)
    if (g[i] != kGuard) return false;
  return true;
}

static const uint32_t kBackoff[] = HAIER_GW_BACKOFF_MS;
static const int kBackoffCount = (int)(sizeof kBackoff / sizeof kBackoff[0]);

static void set_state(const char *s) {
  strncpy(g_st.hr_ws_state, s, sizeof g_st.hr_ws_state - 1);
  g_st.hr_ws_state[sizeof g_st.hr_ws_state - 1] = 0;
}

static void rand_hex(char *out, int n) {
  static const char k[] = "0123456789abcdef";
  for (int i = 0; i < n; i++) out[i] = k[esp_random() & 0x0F];
  out[n] = 0;
}

// ------------------------------------------------------------------ inflate
// The reference calls zlib.decompress(b64, 16 + MAX_WBITS) - i.e. a container, not raw bytes.
// 16+15 is the gzip band in CPython, so accept all three shapes: gzip, zlib, raw deflate. One
// code path, no guessing at bring-up time.
static bool inflate_any(const uint8_t *in, size_t in_len, uint8_t *out, size_t out_cap, size_t *out_len) {
  int flags = TINFL_FLAG_USING_NON_WRAPPING_OUTPUT_BUF;
  const uint8_t *p = in;
  size_t n = in_len;

  if (n > 18 && p[0] == 0x1f && p[1] == 0x8b) {  // gzip: fixed 10 B header + optional fields
    int flg = p[3];
    size_t off = 10;
    if (flg & 4) {  // FEXTRA
      if (off + 2 > n) return false;
      off += 2 + (size_t)(p[off] | (p[off + 1] << 8));
    }
    if (flg & 8) {  // FNAME
      while (off < n && p[off]) off++;
      off++;
    }
    if (flg & 16) {  // FCOMMENT
      while (off < n && p[off]) off++;
      off++;
    }
    if (flg & 2) off += 2;  // FHCRC
    if (off >= n) return false;
    p += off;
    n -= off;
  } else if (n > 2 && (p[0] & 0x0F) == 8 && ((p[0] << 8) + p[1]) % 31 == 0) {
    flags |= TINFL_FLAG_PARSE_ZLIB_HEADER;
  }

  // One shot, one call: start == next == out, size == the whole buffer. This is the shape
  // miniz's own tinfl_decompress_mem_to_mem() uses, so the offset bookkeeping that used to live
  // here (and could disagree with miniz about what *pOut_buf_size means) is gone.
  // Fresh state per document: tinfl_init() only resets m_state, so a struct that ended the previous
  // stream in DONE would resume instead of starting over. One-shot decoding is all this decoder
  // does, so zeroing the (small) state is both correct and cheap.
  memset(s_tinfl, 0, sizeof(tinfl_decompressor));
  tinfl_init(s_tinfl);
  size_t isz = n, osz = out_cap;
  tinfl_status st = tinfl_decompress(s_tinfl, p, &isz, out, out, &osz, flags);
  if (st != TINFL_STATUS_DONE) return false;
  *out_len = osz;
  return true;
}


// Called after every decoded document. A damaged band names the buffer that overran, which is the
// only way to tell "the decoder wrote past its scratch" from "something else on the heap is dirty".
static void guard_check(const char *tag) {
  if (!s_b64 || !s_args || !s_out || !s_tinfl) return;
  bool b64 = guard_ok(s_b64, GW_B64_CAP), args = guard_ok(s_args, GW_B64_CAP);
  bool out = guard_ok(s_out, HAIER_INFLATE_MAX), tin = guard_ok(s_tinfl_store.raw, GW_TINFL_CAP - GW_GUARD);
  if (b64 && args && out && tin) return;
  Serial.printf("[ws] guard %s: b64=%d args=%d out=%d tinfl=%d\n", tag, b64, args, out, tin);
  Serial.flush();
  st_log("ws: guard %s b64=%d args=%d out=%d tin=%d", tag, b64, args, out, tin);
}

// ------------------------------------------------------------------ attribute mapping
static long as_long(const char *v) {
  if (!v) return 0;
  if (!strcmp(v, "true")) return 1;
  if (!strcmp(v, "false")) return 0;
  return atol(v);
}

// One attributes[] entry into the sample. Unknown names are ignored by design: the whitelist is
// the M3 calibration, and the model carries 240+ attributes we must not interpret.
static void take_attr(const char *name, const char *val, wash_sample_t *s, uint16_t *hh, uint16_t *mm,
                      bool *has_hh, bool *has_mm) {
  long v = as_long(val);
  if (!strcmp(name, "runningMode")) s->run = (uint8_t)(v & 0xFF);
  else if (!strcmp(name, "onOffStatus")) s->on = v ? 1 : 0;
  else if (!strcmp(name, "laundryCycleStatus")) s->cycle = v ? 1 : 0;
  else if (!strcmp(name, "cyclePhase")) s->phase = (uint8_t)(v & 0xFF);
  else if (!strcmp(name, "doorStatus")) s->door = v ? 1 : 0;
  else if (!strcmp(name, "doorLockStatus")) s->lock = v ? 1 : 0;
  else if (!strcmp(name, "remainingTimeHH")) { *hh = (uint16_t)v; *has_hh = true; }
  else if (!strcmp(name, "remainingTimeMM")) { *mm = (uint16_t)v; *has_mm = true; }
  else if (!strcmp(name, "alarmStatus") || !strcmp(name, "alarmCode")) s->alarm = (uint16_t)v;
}

// devs[] is a flat array of plain strings; hj_arr() on a string element lands on its opening
// quote, so the walk is: find the array, then step over quoted strings until the wanted index.
static void notify_online(const char *doc, bool online) {
  const char *arr = hj_find(doc, "devs");
  if (!arr) return;
  int idx = 0;
  const char *p = arr;
  while (*p && *p != ']') {
    if (*p == '"') {
      const char *e = p + 1;
      while (*e && *e != '"') e++;
      size_t n = (size_t)(e - (p + 1));
      if (n > 0 && n < GW_DEV_CAP) {
        char id[GW_DEV_CAP];
        memcpy(id, p + 1, n);
        id[n] = 0;
        int drum = haier_cl_drum_index(id);
        if (drum >= 0) wash_model_set_online(drum, online);
      }
      idx++;
      p = e;
    }
    p++;
  }
  (void)idx;
}

// ------------------------------------------------------------------ push decode
// One GenMsgDown. Runs on the WebSocket task, so nothing here may block for long; decode of a
// typical document takes a few tens of milliseconds.
static void decode_push(const char *msg, size_t len) {
  (void)len;
  if (!strstr(msg, "GenMsgDown")) return;  // HeartBeat acks and other topics: nothing to do

  const char *content = hj_find(msg, "content");
  if (!content) return;
  char btype[24] = "";
  hj_str(content, "businType", btype, sizeof btype);

  size_t dlen = 0;
  const char *data = hj_str_raw(content, "data", &dlen);
  if (!data || dlen == 0) return;
  if (dlen > GW_B64_CAP) {
    g_st.hr_msgs_err++;
    return;
  }

  size_t olen = 0;
  if (mbedtls_base64_decode((unsigned char *)s_b64, GW_B64_CAP - 1, &olen, (const unsigned char *)data, dlen) != 0) {
    g_st.hr_msgs_err++;
    return;
  }
  s_b64[olen] = 0;

  if (!strcmp(btype, "DevOnlineNotify") || !strcmp(btype, "DevOfflineNotify")) {
    notify_online(s_b64, !strcmp(btype, "DevOnlineNotify"));
    g_st.hr_msgs++;
    g_st.hr_last_msg_ms = millis();
    return;
  }

  if (strcmp(btype, "DigitalModel")) {
    g_st.hr_last_msg_ms = millis();
    return;  // unknown business type: not an error, just not ours
  }

  char dev[GW_DEV_CAP] = "";
  if (!hj_str(s_b64, "dev", dev, sizeof dev)) {
    g_st.hr_msgs_err++;
    return;
  }
  size_t alen = 0;
  const char *args = hj_str_raw(s_b64, "args", &alen);
  if (!args || alen == 0 || alen > GW_B64_CAP) {
    g_st.hr_msgs_err++;
    return;
  }
  size_t blen = 0;
  if (mbedtls_base64_decode((unsigned char *)s_args, GW_B64_CAP - 1, &blen, (const unsigned char *)args, alen) != 0) {
    g_st.hr_msgs_err++;
    return;
  }

  if (!inflate_any((const uint8_t *)s_args, blen, s_out, HAIER_INFLATE_MAX - 1, &s_out_len)) {
    g_st.hr_msgs_err++;
    st_log("ws: inflate %uB failed", (unsigned)blen);
    return;
  }
  s_out[s_out_len] = 0;

  wash_sample_t s;
  wash_sample_clear(&s);
  uint16_t hh = 0, mm = 0;
  bool has_hh = false, has_mm = false;
  int attrs = 0;
  for (int i = 0;; i++) {
    const char *a = hj_arr((const char *)s_out, "attributes", i);
    if (!a) break;
    char name[40] = "", val[24] = "";
    if (!hj_str(a, "name", name, sizeof name)) continue;
    if (!hj_str(a, "value", val, sizeof val)) continue;
    take_attr(name, val, &s, &hh, &mm, &has_hh, &has_mm);
    attrs++;
  }
  if (has_hh || has_mm) s.remain_min = (uint16_t)(hh * 60 + mm);

  g_st.hr_msgs++;
  g_st.hr_last_msg_ms = millis();


  int drum = haier_cl_drum_index(dev);
  if (drum < 0) {
    st_log("ws: push for unknown dev %.10s (%d attrs)", dev, attrs);
    g_st.hr_msgs_err++;
    evt_post(EVT_HR_MSG, -1, (int32_t)attrs, nullptr);
    return;
  }
  if (wash_sample_any(&s)) {
    s.online = 1;
    wash_model_apply(drum, &s);
  }
  guard_check("push");
  evt_post(EVT_HR_MSG, drum, (int32_t)attrs, nullptr);
}

// One real-shape frame, deflated on the PC and pasted in: `haier ws fake` feeds it through the
// same decode_push() the cloud does. That way the first actual push is never the first time the
// base64/inflate/mapping chain runs (and a crash there would cost a reboot mid-wash).
static const char kFakePush[] =
    "{\"agClientId\":\"x\",\"topic\":\"GenMsgDown\",\"content\":{\"businType\":\"DigitalModel\",\"data\":\"eyJhcmdzIjoiZGM2OUNnSXhFQVRnZDlrNmhZZzIxOXBjWVVEUVRxNVlrMVdEK1lGTlZqaU9lM2RKSTBGSnVjdkh6Q3lBSGpsa0dLNlRBaXlGM1UwSzFYdUJpSUZnQUpZWVhYem9aQWtVdk5GTC9XNWhWVi9pVWFMbCtUQWJUK2VDUlhJajcrZ3p0Wm9wb0t1UkZ4ZG9IQnU2NlRLdEc3YmJ0ODdVMXRNVE0vV1NiRXI4TjZ1dzBDODZKdlBxN1ovV0R3PT0iLCJkZXYiOiI0MTBBMUQwNjNFIn0=\",\"dataFmt\":\"\",\"sn\":\"test\"}}";

void haier_gw_fake_push(void) {
  if (!s_out) {
    st_log("ws: decoder not initialised");
    return;
  }
  st_log("ws: fake push");
  decode_push(kFakePush, strlen(kFakePush));
}

// Soak: run the same frame N times back to back. If the b64/inflate/mapping chain had a buffer bug
// the second run would hit a poisoned cache line every time, so 100 clean runs is the actual
// evidence - a single run proves almost nothing.
void haier_gw_fake_soak(int n) {
  if (!s_out) {
    st_log("ws: decoder not initialised");
    return;
  }
  if (n < 1) n = 1;
  if (n > 500) n = 500;
  int ok = 0;
  for (int i = 0; i < n; i++) {
    uint32_t before = g_st.hr_msgs;
    decode_push(kFakePush, strlen(kFakePush));
    if (g_st.hr_msgs != before) ok++;
  }
  Serial.printf("[ws] soak %d/%d decoded\n", ok, n);
  st_log("ws: soak %d/%d", ok, n);
}

// ------------------------------------------------------------------ socket callbacks (ws task)
static void on_open(void) {
  // Nothing here talks to the socket directly except ws_send_text, which only queues.
  s_sub_sent = false;
  evt_post(EVT_HR_WS_UP, 0, 0, nullptr);
}

static void on_close(void) {
  s_sub_sent = false;
  g_st.hr_ws_up = false;
  g_st.hr_ws_drops++;
  set_state("down");
  int why = ws_last_reason();
  Serial.printf("[ws] closed reason=%d (1 hs, 2 timeout, 3 oversize, 4 peer, 5 overflow, 6 stop)\n", why);
  st_log("ws: closed r=%d", why);
  evt_post(EVT_HR_WS_DOWN, why, 0, nullptr);
}

static void on_text(const char *data, size_t len) {
  s_last_rx = millis();
  decode_push(data, len);
}

static void on_tick(void) {
  // Heartbeat lives here so it is sent by the socket's owner (single-writer rule for mbedTLS).
  if (!ws_is_up()) return;
  uint32_t now = millis();
  if (now - s_last_hb >= HAIER_WS_HEARTBEAT_MS) {
    char sn[GW_RAND_HEX + 1];
    rand_hex(sn, GW_RAND_HEX);
    char hb[192];
    snprintf(hb, sizeof hb,
             "{\"agClientId\":\"%s\",\"topic\":\"HeartBeat\",\"content\":{\"sn\":\"%s\",\"duration\":0}}",
             haier_token_get(), sn);
    ws_send_text(hb);
    s_last_hb = now;
  }
}

// ------------------------------------------------------------------ session
static bool build_url(void) {
  const char *tok = haier_token_get();
  if (!tok || !tok[0] || !s_ag[0]) return false;
  // s_ag already carries the scheme: haier_client stores agAddr as "wss://host:port".
  int n = snprintf(s_url, sizeof s_url, "%s/userag?token=%s&agClientId=%s", s_ag, tok,
                   haier_token_get());
  return n > 0 && (size_t)n < sizeof s_url;
}

static void send_subscribe(void) {
  char msg[512];
  int n = snprintf(msg, sizeof msg, "{\"agClientId\":\"%s\",\"topic\":\"BoundDevs\",\"content\":{\"devs\":[",
                   haier_token_get());
  int drums = haier_cl_drums();
  for (int i = 0; i < drums && n > 0 && (size_t)n < sizeof msg; i++) {
    n += snprintf(msg + n, sizeof msg - (size_t)n, "%s\"%s\"", i ? "," : "", haier_cl_drum_id(i));
  }
  if (n > 0 && (size_t)n < sizeof msg)
    n += snprintf(msg + n, sizeof msg - (size_t)n, "]}}");
  if (n <= 0 || (size_t)n >= sizeof msg) return;
  if (ws_send_text(msg)) {
    s_sub_sent = true;
    s_last_hb = millis();
    st_log("ws: subscribed %d drum(s)", drums);
    Serial.printf("[ws] subscribed %d drum(s)\n", drums);
    // The gateway only pushes on change, so the first state has to be pulled (reference does the
    // same after subscribing). Cheap: three model reads via the REST task.
    haier_gw_request_snapshot();
  }
}

static void gw_task(void *) {
  for (;;) {
    if (s_kick) {
      s_kick = false;
      ws_stop();
      vTaskDelay(pdMS_TO_TICKS(200));
    }

    if (!net_up() || !net_time_synced() || !haier_token_ready()) {
      if (ws_is_up()) ws_stop();
      set_state("wait");
      vTaskDelay(pdMS_TO_TICKS(1000));
      continue;
    }

    if (!ws_is_up()) {
      uint32_t now = millis();
      if ((int32_t)(now - s_next_try) < 0) {
        vTaskDelay(pdMS_TO_TICKS(500));
        continue;
      }
      set_state("conn");

      // 1. gateway address (REST, on the client task - HTTPS stays single-threaded there)
      if (!s_ag[0] || !haier_token_get()[0]) {
        if (!haier_cl_gw_addr(s_ag, sizeof s_ag)) {
          haier_cl_gw_assign();
          uint32_t t0 = millis();
          while (!haier_cl_gw_addr(s_ag, sizeof s_ag) && millis() - t0 < HAIER_GW_ASSIGN_WAIT_MS)
            vTaskDelay(pdMS_TO_TICKS(300));
        }
      }
      if (!s_ag[0] || !build_url()) {
        set_state("backoff");
        s_next_try = millis() + kBackoff[s_backoff_i];
        if (s_backoff_i < kBackoffCount - 1) s_backoff_i++;
        vTaskDelay(pdMS_TO_TICKS(1000));
        continue;
      }

      // 2. connect
      ws_cfg cfg;
      memset(&cfg, 0, sizeof cfg);
      cfg.url = s_url;
      cfg.on_text = on_text;
      cfg.on_open = on_open;
      cfg.on_close = on_close;
      cfg.on_tick = on_tick;
      cfg.task_stack = 8192;
      if (!ws_start(&cfg)) {
        st_log("ws: cannot start task");
        vTaskDelay(pdMS_TO_TICKS(2000));
        continue;
      }

      // 3. wait for the handshake (ws task does it); 20 s is generous for TLS + upgrade
      uint32_t t0 = millis();
      while (!ws_is_up() && millis() - t0 < 20000) vTaskDelay(pdMS_TO_TICKS(200));
      if (!ws_is_up()) {
        ws_stop();
        set_state("backoff");
        g_st.hr_ws_drops++;
        s_next_try = millis() + kBackoff[s_backoff_i];
        if (s_backoff_i < kBackoffCount - 1) s_backoff_i++;
        st_log("ws: connect failed, retry in %lus", (unsigned long)(kBackoff[s_backoff_i] / 1000));
        vTaskDelay(pdMS_TO_TICKS(1000));
        continue;
      }
      g_st.hr_ws_up = true;
      g_st.hr_ws_connects++;
      s_backoff_i = 0;
      s_last_rx = millis();
      set_state("up");
      st_log("ws: gateway up (%s)", s_ag);
      Serial.printf("[ws] gateway up %s\n", s_ag);
    }

    if (!s_sub_sent) send_subscribe();

    // Idle fallback: relies on pushes, but the cloud only pushes on change - a drum that has been
    // quiet for 2 min gets a poll, at most once a minute (HAIER_SNAP_MIN_MS is the cloud's floor).
    uint32_t now = millis();
    if (now - s_last_rx > HAIER_GW_IDLE_POLL_MS && now - s_last_poll > HAIER_GW_POLL_GAP_MS) {
      haier_cl_poll();
      s_last_poll = now;
    }

    vTaskDelay(pdMS_TO_TICKS(500));
  }
}

// ------------------------------------------------------------------ public
void haier_gw_begin(void) {
  if (s_task) return;
  s_b64 = (char *)heap_caps_malloc(GW_B64_CAP + GW_GUARD, MALLOC_CAP_SPIRAM);
  s_args = (char *)heap_caps_malloc(GW_B64_CAP + GW_GUARD, MALLOC_CAP_SPIRAM);
  s_out = (uint8_t *)heap_caps_malloc(HAIER_INFLATE_MAX + GW_GUARD, MALLOC_CAP_SPIRAM);
  s_tinfl = &s_tinfl_store.d;
  if (miniz_tinfl_state_size() != sizeof(tinfl_decompressor) || sizeof(tinfl_decompressor) > GW_TINFL_CAP)
    Serial.printf("[ws] tinfl ABI mismatch: miniz %uB, here %uB, block %uB\n",
                  (unsigned)miniz_tinfl_state_size(), (unsigned)sizeof(tinfl_decompressor),
                  (unsigned)GW_TINFL_CAP);
  Serial.printf("[ws] decoder state=%uB b64=%u out=%u at %p/%p/%p/%p\n",
                (unsigned)sizeof(tinfl_decompressor), (unsigned)GW_B64_CAP,
                (unsigned)HAIER_INFLATE_MAX, (void *)s_b64, (void *)s_args, (void *)s_out,
                (void *)s_tinfl);
  if (s_b64 && s_args && s_out) {
    guard_fill(s_b64, GW_B64_CAP);
    guard_fill(s_args, GW_B64_CAP);
    guard_fill(s_out, HAIER_INFLATE_MAX);
  }
  // Zero the part miniz owns (tinfl_init only resets m_state, so the rest must look freshly
  // calloc'd), poison the surplus so a growing overrun is noticed instead of silently absorbed.
  memset(s_tinfl_store.raw, 0, sizeof(tinfl_decompressor));
  memset(s_tinfl_store.raw + sizeof(tinfl_decompressor), kGuard, GW_TINFL_CAP - sizeof(tinfl_decompressor));
  if (!s_b64 || !s_args || !s_out) {
    st_log("ws: no psram for decoder");
    return;
  }
  set_state("idle");
  xTaskCreatePinnedToCore(gw_task, "hrgw", GW_TASK_STACK, nullptr, GW_TASK_PRIO, &s_task, 0);
}

bool haier_gw_up(void) { return ws_is_up(); }

bool haier_gw_send(const char *json) { return ws_send_text(json); }

void haier_gw_kick(void) { s_kick = true; }

void haier_gw_request_snapshot(void) {
  s_last_poll = millis();
  haier_cl_poll();
}
