// web_ui - a small status/config page served by the board itself (M4).
//
// Design constraints, all from the board:
//  * No task of its own. WebServer::handleClient() runs from loop(), so a request can never
//    preempt the 5 ms cooperative loop; a slow client just gets its answer one tick later.
//  * The page is gzipped in flash (tools/embed_web.py). 4.2 KB on the wire, zero heap for the
//    document, and no compression work on the ESP32.
//  * Status is a 5 s poll of a ~1.5 KB JSON, built straight from g_st into a static buffer.
//    No websockets: a 240x240-home-automation page does not need a 30 KB library and a second
//    socket for a 5 s refresh.
//  * Write endpoints only touch what the CLI already can: account, drum names, start/pause/stop,
//    reboot. The page is LAN-only plain HTTP - it never leaves the house.
#include "web_ui.h"

#include <Arduino.h>
#include <WebServer.h>
#include <esp_system.h>
#include <stdio.h>
#include <string.h>

#include "../bemfa/bemfa_topics.h"
#include "../config.h"
#include "../haier/haier_client.h"
#include "../haier/haier_cmd.h"
#include "../haier/haier_model.h"
#include "../haier/haier_token.h"
#include "../net/status.h"
#include "page_index.h"

static WebServer s_srv(WEB_PORT);
static char s_json[3072];

// ------------------------------------------------------------------ tiny JSON reader
// These bodies come from our own page (fixed keys, small values). A full parser would cost more
// flash than the rest of this file, so: find the key, expect a string or an integer.
static const char *jval(const char *body, const char *key) {
  char pat[24];
  snprintf(pat, sizeof pat, "\"%s\"", key);
  const char *p = strstr(body, pat);
  if (!p) return nullptr;
  p = strchr(p + strlen(pat), ':');
  if (!p) return nullptr;
  p++;
  while (*p == ' ') p++;
  return p;
}

static bool jstr(const char *body, const char *key, char *out, size_t cap) {
  const char *p = jval(body, key);
  if (!p || *p != '"') return false;
  p++;
  size_t o = 0;
  while (*p && *p != '"' && o + 1 < cap) {
    if (*p == '\\' && p[1]) {
      p++;
      switch (*p) {
        case 'n': out[o++] = '\n'; break;
        case 't': out[o++] = '\t'; break;
        default: out[o++] = *p; break;
      }
      p++;
      continue;
    }
    out[o++] = *p++;
  }
  out[o] = 0;
  return true;
}

static int jint(const char *body, const char *key, int dflt) {
  const char *p = jval(body, key);
  return p ? atoi(p) : dflt;
}

// ------------------------------------------------------------------ status
static const char *wash_word(uint8_t s) {
  switch (s) {
    case WASH_OFF: return "关机";
    case WASH_RUN: return "洗涤中";
    case WASH_PAUSE: return "已暂停";
    case WASH_DONE: return "洗涤完成";
    case WASH_FAULT: return "故障";
    default: return "未连接";
  }
}

static const char *pr_word(uint8_t s) {
  switch (s) {
    case PR_ST_HOME: return "在家";
    case PR_ST_AWAY: return "离家";
    case PR_ST_MAYBE_AWAY: return "可能离家";
    default: return "未知";
  }
}

static const char *boot_word() { return g_st.reset_reason ? g_st.reset_reason : "?"; }

// Escapes into a JSON string that is *pure ASCII*: quotes and backslashes get a slash, everything
// above 0x7F becomes \uXXXX.
//
// Two reasons. JSON must be UTF-8, and drum names arrive from the console or an HTTP POST, i.e. in
// whatever encoding the client used (a GBK terminal writes GBK bytes, which are invalid UTF-8 and
// make `JSON.parse` throw). Decoding UTF-8 here and escaping the code points keeps the response
// valid no matter what was stored; a byte that is not valid UTF-8 becomes '?' instead of silently
// corrupting the rest of the document.
static void put_esc(char *o, size_t cap, const char *s) {
  size_t x = 0;
  const uint8_t *p = (const uint8_t *)s;
  while (p && *p && x + 7 < cap) {
    uint8_t c = *p;
    if (c == '"' || c == '\\') {
      o[x++] = '\\';
      o[x++] = (char)c;
      p++;
    } else if (c < 0x80) {
      o[x++] = (char)c;
      p++;
    } else {
      uint32_t cp = 0;
      int more = 0;
      if ((c & 0xE0) == 0xC0) { cp = c & 0x1F; more = 1; }
      else if ((c & 0xF0) == 0xE0) { cp = c & 0x0F; more = 2; }
      else if ((c & 0xF8) == 0xF0) { cp = c & 0x07; more = 3; }
      else { o[x++] = '?'; p++; continue; }
      const uint8_t *q = p + 1;
      bool ok = true;
      for (int i = 0; i < more; i++, q++) {
        if ((*q & 0xC0) != 0x80) { ok = false; break; }
        cp = (cp << 6) | (*q & 0x3F);
      }
      if (!ok) { o[x++] = '?'; p++; continue; }
      if (cp < 0x10000) {
        x += (size_t)snprintf(o + x, cap - x, "\\u%04x", (unsigned)cp);
      } else {
        cp -= 0x10000;  // astral: surrogate pair
        x += (size_t)snprintf(o + x, cap - x, "\\u%04x\\u%04x",
                              (unsigned)(0xD800 + (cp >> 10)), (unsigned)(0xDC00 + (cp & 0x3FF)));
      }
      p = q;
    }
  }
  o[x] = 0;
}

static size_t build_status(char *o, size_t cap) {
  size_t n = 0;
  int drums = haier_cl_drums();
  if (drums > HAIER_MAX_DRUMS) drums = HAIER_MAX_DRUMS;

  n += snprintf(o + n, cap - n,
                "{\"sys\":{\"ver\":\"M4\",\"up_s\":%lu,\"heap\":%lu,\"heap_min\":%lu,\"psram\":%lu,"
                "\"boot\":\"%s\"},",
                (unsigned long)g_st.uptime_s, (unsigned long)g_st.heap_free,
                (unsigned long)g_st.heap_min, (unsigned long)g_st.psram_free, boot_word());
  n += snprintf(o + n, cap - n,
                "\"wifi\":{\"up\":%d,\"ip\":\"%s\",\"rssi\":%d,\"ssid\":\"%s\",\"ntp\":%d},",
                g_st.wifi_up ? 1 : 0, g_st.ip, (int)g_st.rssi, g_st.ssid, g_st.time_synced ? 1 : 0);
  n += snprintf(o + n, cap - n,
                "\"hr\":{\"token\":\"%s\",\"ws\":%d,\"ws_state\":\"%s\",\"msg\":%lu,\"err\":%lu},"
                "\"bf\":{\"up\":%d,\"state\":\"%s\",\"pub\":%lu,\"rx\":%lu},",
                g_st.hr_token_state, g_st.hr_ws_up ? 1 : 0, g_st.hr_ws_state,
                (unsigned long)g_st.hr_msgs, (unsigned long)g_st.hr_msgs_err, g_st.bf_up ? 1 : 0,
                g_st.bf_state, (unsigned long)g_st.bf_pubs, (unsigned long)g_st.bf_recv);

  n += snprintf(o + n, cap - n, "\"wash\":[");
  for (int i = 0; i < drums; i++) {
    const wash_drum_t *d = &g_st.wash[i];
    char nm[64];
    char wd[48];
    put_esc(nm, sizeof nm, haier_cl_drum_name(i));
    put_esc(wd, sizeof wd, wash_word(d->state));
    n += snprintf(o + n, cap - n,
                  "%s{\"n\":%d,\"name\":\"%s\",\"state\":%u,\"word\":\"%s\",\"remain\":%u,"
                  "\"phase\":%u,\"door\":%d,\"lock\":%d,\"online\":%d}",
                  i ? "," : "", i + 1, nm, (unsigned)d->state, wd,
                  d->remain_min == WASH_U16_NA ? 0 : (unsigned)d->remain_min,
                  d->phase == WASH_U8_NA ? 0 : (unsigned)d->phase,
                  d->door == WASH_U8_NA ? -1 : (int)d->door, d->lock == WASH_U8_NA ? -1 : (int)d->lock,
                  d->online == 2 ? -1 : (int)d->online);
  }
  n += snprintf(o + n, cap - n, "],\"pr\":[");
  for (int i = 0; i < g_st.pr_slots && i < PRESENCE_MAX; i++) {
    char nm[32], st[24];
    put_esc(nm, sizeof nm, g_st.pr_name[i]);
    put_esc(st, sizeof st, pr_word(g_st.pr_state[i]));
    n += snprintf(o + n, cap - n, "%s{\"name\":\"%s\",\"state\":\"%s\",\"online\":%d}",
                  i ? "," : "", nm, st, (g_st.pr_online >> i) & 1);
  }
  n += snprintf(o + n, cap - n, "]}");
  if (n >= cap) n = cap - 1;
  o[n] = 0;
  return n;
}

// ------------------------------------------------------------------ handlers
static void h_root() {
  s_srv.sendHeader("Content-Encoding", "gzip");
  s_srv.sendHeader("Cache-Control", "no-cache");
  s_srv.send_P(200, "text/html; charset=utf-8", (PGM_P)k_web_index_gz, k_web_index_len);
}

static void h_status() {
  build_status(s_json, sizeof s_json);
  s_srv.sendHeader("Cache-Control", "no-store");
  s_srv.send(200, "application/json", s_json);
}

static void h_cmd() {
  if (!s_srv.hasArg("plain")) {
    s_srv.send(400, "text/plain", "no body");
    return;
  }
  String body = s_srv.arg("plain");
  int d = jint(body.c_str(), "d", 0);
  char a[12] = "";
  jstr(body.c_str(), "a", a, sizeof a);
  if (d < 1 || d > haier_cl_drums() || !a[0]) {
    s_srv.send(400, "text/plain", "bad request");
    return;
  }
  bool ok = false;
  if (!strcmp(a, "start")) ok = haier_cmd_start(d - 1);
  else if (!strcmp(a, "pause")) ok = haier_cmd_pause(d - 1);
  else if (!strcmp(a, "stop")) ok = haier_cmd_stop(d - 1);
  s_srv.send(ok ? 200 : 503, "text/plain", ok ? "queued" : "gateway down");
}

static void h_account() {
  if (!s_srv.hasArg("plain")) {
    s_srv.send(400, "text/plain", "no body");
    return;
  }
  String body = s_srv.arg("plain");
  char u[40] = "", p[64] = "";
  if (!jstr(body.c_str(), "u", u, sizeof u) || !u[0]) {
    s_srv.send(400, "text/plain", "no user");
    return;
  }
  // Empty password = keep the stored one; a new account always needs both, so that case is
  // rejected inside set_account rather than silently half-written.
  bool ok;
  if (p[0] == 0) {
    char cur[40] = "";
    bool has_pass = false;
    bool from_nvs = haier_account_get(cur, sizeof cur, &has_pass);
    ok = from_nvs && has_pass && !strcmp(cur, u);  // same account, password unchanged
    if (ok) haier_token_login();                  // re-login with the stored pair
  } else {
    jstr(body.c_str(), "p", p, sizeof p);
    ok = haier_token_set_account(u, p);
    if (ok) haier_token_login();
  }
  s_srv.send(ok ? 200 : 400, "text/plain", ok ? "saved" : "rejected");
}

static void h_names() {
  if (!s_srv.hasArg("plain")) {
    s_srv.send(400, "text/plain", "no body");
    return;
  }
  String body = s_srv.arg("plain");
  // {"n":["左桶","右桶","下桶"]} - three quoted strings, walked by hand
  const char *p = jval(body.c_str(), "n");
  int done = 0;
  if (p && *p == '[') {
    p++;
    for (int i = 0; i < HAIER_MAX_DRUMS && *p; i++) {
      while (*p && *p != '"' && *p != ']') p++;
      if (*p != '"') break;
      char nm[24] = "";
      size_t o = 0;
      p++;
      while (*p && *p != '"' && o + 1 < sizeof nm) {
        if (*p == '\\' && p[1]) p++;
        nm[o++] = *p++;
      }
      nm[o] = 0;
      if (*p == '"') p++;
      if (nm[0] && i < haier_cl_drums() && haier_cl_rename(i + 1, nm)) done++;
    }
  }
  s_srv.send(done ? 200 : 400, "text/plain", done ? "saved" : "nothing saved");
}

static void h_reboot() {
  s_srv.send(200, "text/plain", "rebooting");
  delay(120);  // let the response hit the wire before the radio goes away
  esp_restart();
}

static void h_notfound() { s_srv.send(404, "text/plain", "not found"); }

// ------------------------------------------------------------------ public
void web_begin(void) {
  s_srv.on("/", HTTP_GET, h_root);
  s_srv.on("/api/status", HTTP_GET, h_status);
  s_srv.on("/api/cmd", HTTP_POST, h_cmd);
  s_srv.on("/api/account", HTTP_POST, h_account);
  s_srv.on("/api/names", HTTP_POST, h_names);
  s_srv.on("/api/reboot", HTTP_POST, h_reboot);
  s_srv.onNotFound(h_notfound);
  s_srv.begin();
  st_log("web: http://%s/", g_st.ip[0] ? g_st.ip : "board-ip");
}

void web_tick(void) { s_srv.handleClient(); }
