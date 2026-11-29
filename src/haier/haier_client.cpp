// See haier_client.h. The REST half of the Haier cloud: runs on the haier task's queue right
// behind the token machine, so HTTPS stays serialised (one TLS handshake in flight, ever).
//
// Discovery walks:
//   GET  /uds/v1/protected/deviceinfos        -> deviceinfos[] (deviceId/deviceName/deviceType/
//                                                productCodeT/productNameT/wifiType/online)
//   POST /shadow/v1/devdigitalmodels          -> detailInfo[deviceId] = JSON-string with
//                                                attributes[] (name/desc/writable/readable/value...)
// The attributes dump goes to the console verbatim (chunked by line) because it is the input for
// the M4 whitelist mapping - no point hiding it in a log ring of 24 lines.
//
// 三桶机型: one washer = one deviceId per drum, so the account lists three of them. Discovery
// therefore collects a *set*, and everything downstream (status, M4 topics) is per drum. If a
// future model instead hides drums inside one device, the `raw` dump plus drum_group_hint()
// show it: attribute names that differ only by a trailing digit are reported as drum groups.
#include "haier_client.h"

#include <initializer_list>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <Arduino.h>

#include "haier_json.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "nvs.h"

#include "../config.h"
#include "../net/status.h"
#include "haier_api.h"
#include "haier_http.h"
#include "haier_model.h"
#include "haier_sign.h"
#include "haier_token.h"

#define HRD_DUMP_LINE 128   // console line width for attribute rows
#define HRD_NAME_CAP 40
#define HRD_RAW_CHUNK 200   // verbatim JSON printed this many bytes per line
#define HRD_GROUP_MAX 12    // drum-group candidates reported per model

// Washer deviceType codes seen in the wild (banto6 issue tracker + HA threads): the field is a
// numeric string; washers cluster under "05012"/"1" variants, but rather than trusting a code
// table we match on deviceName/productNameT keywords first and fall back to a type constant.
static bool looks_like_washer(const char *name, const char *pname, const char *dtype) {
  for (const char *kw : {"洗衣机", "洗烘", "washer", "Washer", "XQB", "XQG", "MSXB"}) {
    if (name && strstr(name, kw)) return true;
    if (pname && strstr(pname, kw)) return true;
  }
  return dtype && strcmp(dtype, "1") == 0;  // '1' is the washer class in some product lines
}

typedef struct {
  uint8_t cmd;  // 1 = discover, 2 = state print, 3 = silent poll, 4 = gateway assign
  uint8_t raw;  // 1 = also print verbatim JSON
} cl_qmsg_t;

static QueueHandle_t s_clq;
static volatile bool s_running;
static char s_drum_id[HAIER_MAX_DRUMS][40];
static char s_drum_name[HAIER_MAX_DRUMS][32];
static int s_drums;
static int s_devices_seen;
static char s_gw_ag[96];  // "wss://host:port" from gmsWS/wsag/assign
static uint8_t s_poll_fail[HAIER_MAX_DRUMS];

// ------------------------------------------------------------------ drum set in NVS
// Keys live in the same "haier" namespace as the token (different names, one owner each):
//   drn = number of drums, dr0..dr2 = their deviceIds. haier_token_clear() erases them too,
//   because a re-bound account may well hand out different deviceIds.
static void drums_load(void) {
  nvs_handle_t h;
  s_drums = 0;
  if (nvs_open("haier", NVS_READONLY, &h) != ESP_OK) return;
  uint8_t n = 0;
  if (nvs_get_u8(h, "drn", &n) == ESP_OK && n > 0 && n <= HAIER_MAX_DRUMS) {
    for (int i = 0; i < n; i++) {
      char key[8];
      snprintf(key, sizeof key, "dr%d", i);
      size_t cap = sizeof s_drum_id[i];
      if (nvs_get_str(h, key, s_drum_id[i], &cap) != ESP_OK) {
        s_drum_id[i][0] = 0;
        break;
      }
      snprintf(key, sizeof key, "dn%d", i);
      cap = sizeof s_drum_name[i];
      if (nvs_get_str(h, key, s_drum_name[i], &cap) != ESP_OK) s_drum_name[i][0] = 0;
      s_drums++;
    }
  }
  nvs_close(h);
  g_st.wash_drums = (uint8_t)s_drums;
}

static void drums_save(void) {
  nvs_handle_t h;
  if (nvs_open("haier", NVS_READWRITE, &h) != ESP_OK) return;
  nvs_set_u8(h, "drn", (uint8_t)s_drums);
  for (int i = 0; i < HAIER_MAX_DRUMS; i++) {
    char key[8];
    snprintf(key, sizeof key, "dr%d", i);
    if (i < s_drums && s_drum_id[i][0]) {
      nvs_set_str(h, key, s_drum_id[i]);
      snprintf(key, sizeof key, "dn%d", i);
      nvs_set_str(h, key, s_drum_name[i]);
    } else {
      nvs_erase_key(h, key);
      snprintf(key, sizeof key, "dn%d", i);
      nvs_erase_key(h, key);
    }
  }
  nvs_commit(h);
  nvs_close(h);
  g_st.wash_drums = (uint8_t)s_drums;
}

// ------------------------------------------------------------------ double-encoded model
// detailInfo[<deviceId>] is a JSON *string* whose content is itself a JSON document, so every
// quote inside it arrives as \" and the scanner (hj_arr/hj_str) would never see a plain
// "attributes" token. Copy it out unescaped into PSRAM first: 65 KB per drum, freed right after.
static size_t utf8_put(unsigned cp, char *o) {
  if (cp < 0x80) {
    o[0] = (char)cp;
    return 1;
  }
  if (cp < 0x800) {
    o[0] = (char)(0xC0 | (cp >> 6));
    o[1] = (char)(0x80 | (cp & 0x3F));
    return 2;
  }
  o[0] = (char)(0xE0 | (cp >> 12));
  o[1] = (char)(0x80 | ((cp >> 6) & 0x3F));
  o[2] = (char)(0x80 | (cp & 0x3F));
  return 3;
}

static char *unescape_psram(const char *src, size_t n, size_t *out_len) {
  char *out = (char *)heap_caps_malloc(n + 8, MALLOC_CAP_SPIRAM);
  if (!out) return nullptr;
  size_t o = 0;
  for (size_t i = 0; i < n; i++) {
    if (src[i] != '\\' || i + 1 >= n) {
      out[o++] = src[i];
      continue;
    }
    char c = src[++i];
    switch (c) {
      case 'n': out[o++] = '\n'; break;
      case 'r': out[o++] = '\r'; break;
      case 't': out[o++] = '\t'; break;
      case 'b': out[o++] = '\b'; break;
      case 'f': out[o++] = '\f'; break;
      case '"': out[o++] = '"'; break;
      case '\\': out[o++] = '\\'; break;
      case '/': out[o++] = '/'; break;
      case 'u': {
        if (i + 4 >= n) { out[o++] = '?'; break; }
        unsigned cp = 0;
        bool ok = true;
        for (int k = 1; k <= 4; k++) {
          char h = src[i + (size_t)k];
          cp <<= 4;
          if (h >= '0' && h <= '9') cp |= (unsigned)(h - '0');
          else if (h >= 'a' && h <= 'f') cp |= (unsigned)(h - 'a' + 10);
          else if (h >= 'A' && h <= 'F') cp |= (unsigned)(h - 'A' + 10);
          else { ok = false; break; }
        }
        if (ok) {
          i += 4;
          o += utf8_put(cp, out + o);
        } else {
          out[o++] = '?';
        }
        break;
      }
      default: out[o++] = c; break;
    }
  }
  out[o] = 0;
  if (out_len) *out_len = o;
  return out;
}

// Signed headers for a token-bearing call.
static size_t build_headers(char *out, size_t cap, const char *body, const char *url) {
  const char *id = strcmp(haier_token_src(), HAIER_APP_SOURCE_APP) == 0 ? HAIER_APPID_APP
                                                                        : HAIER_APPID_WXAPP;
  const char *key = strcmp(haier_token_src(), HAIER_APP_SOURCE_APP) == 0 ? HAIER_APPKEY_APP
                                                                         : HAIER_APPKEY_WXAPP;
  return haier_common_headers(out, cap, haier_token_get(), haier_token_cid(), id, key, body, url);
}

// Print a JSON document verbatim in fixed-width lines - the diagnostic view when the structured
// dump does not explain what the cloud actually sent.
static void print_raw(const char *tag, const char *doc) {
  if (!doc) return;
  size_t len = strlen(doc);
  Serial.printf("[hr] ==RAW %s (%u bytes)\n", tag, (unsigned)len);
  for (size_t off = 0; off < len; off += HRD_RAW_CHUNK) {
    size_t n = len - off < HRD_RAW_CHUNK ? len - off : HRD_RAW_CHUNK;
    Serial.printf("[hr]| %.*s\n", (int)n, doc + off);
    Serial.flush();  // 65 KB of model at 115200 outruns the USB CDC FIFO otherwise
  }
  Serial.printf("[hr] ==END RAW %s\n", tag);
}

// One device per drum is the expected shape; if a model instead packs all drums into one device,
// the only visible trace is attribute names that differ by a trailing digit (washTime1/2/3).
// Report those bases so the M4 mapping knows how many drums the model really has.
static void drum_group_hint(const char *inner) {
  char bases[HRD_GROUP_MAX][HRD_NAME_CAP];
  int nb = 0;
  int candidates = 0;
  for (int i = 0; nb < HRD_GROUP_MAX; i++) {
    const char *a = hj_arr(inner, "attributes", i);
    if (!a) break;
    char name[HRD_NAME_CAP] = "";
    if (!hj_str(a, "name", name, sizeof name)) continue;
    size_t L = strlen(name);
    if (L < 2 || name[L - 1] != '1') continue;  // only the first drum's names are candidates
    name[L - 1] = 0;
    bool dup = false;
    for (int b = 0; b < nb; b++) {
      if (!strcmp(bases[b], name)) {
        dup = true;
        break;
      }
    }
    if (dup) continue;

    int variants = 1;
    char probe[HRD_NAME_CAP + 2];
    for (const char d : {'2', '3'}) {
      snprintf(probe, sizeof probe, "%s%c", name, d);
      for (int j = 0;; j++) {
        const char *a2 = hj_arr(inner, "attributes", j);
        if (!a2) break;
        char n2[HRD_NAME_CAP] = "";
        hj_str(a2, "name", n2, sizeof n2);
        if (!strcmp(n2, probe)) {
          variants++;
          break;
        }
      }
    }
    if (variants >= 2) {
      candidates++;
      strncpy(bases[nb++], name, HRD_NAME_CAP - 1);
      bases[nb - 1][HRD_NAME_CAP - 1] = 0;
      Serial.printf("[hr]   drum-group: %s1..%s3 (%d of 3 present)\n", name, name, variants);
    }
  }
  if (candidates)
    Serial.printf("[hr]   %d attribute base(s) carry a per-drum digit - drums may share one device\n",
                  candidates);
}

// Fetch one device's digital model and return it unescaped in PSRAM (caller frees), or NULL.
// The response is ~78 KB per drum and its `value` fields are already the live snapshot - the
// shadow service fills them on read, which is why banto6's get_device_snapshot_data() is just
// "read the values out of this same document". No second endpoint exists.
static char *fetch_model(const char *dev_id, size_t *out_len) {
  char body[128];
  snprintf(body, sizeof body, "{\"deviceInfoList\":[{\"deviceId\":\"%s\"}]}", dev_id);
  char hdrs[512];
  if (!build_headers(hdrs, sizeof hdrs, body, HAIER_MODEL_URL)) return nullptr;

  hr_http_result_t r;
  hr_http_post(HAIER_MODEL_URL, hdrs, body, &r);
  g_st.hr_last_code = (int16_t)r.status;
  if (r.status != 200) {
    st_log("hr: model http %d", r.status);
    return nullptr;
  }
  const char *resp = hr_http_body();
  char rc[16] = "";
  hj_str(resp, "retCode", rc, sizeof rc);
  if (strcmp(rc, "00000") != 0) {
    st_log("hr: model retCode %.10s", rc);
    return nullptr;
  }
  // detailInfo[<deviceId>] is a JSON *string*, so its quotes arrive escaped (\"attributes\").
  // Unescape before scanning, or hj_arr() sees nothing and every model looks empty.
  size_t elen = 0;
  const char *esc = hj_str_raw(resp, dev_id, &elen);
  if (!esc) {
    st_log("hr: no detail for %.12s", dev_id);
    return nullptr;
  }
  return unescape_psram(esc, elen, out_len);
}

static void dump_model(const char *dev_id, const char *dev_name, int idx, bool raw) {
  size_t mlen = 0;
  char *inner = fetch_model(dev_id, &mlen);
  if (!inner) {
    Serial.printf("[hr] drum %d: model fetch failed (%s)\n", idx + 1, dev_id);
    return;
  }
  if (raw) {
    print_raw("model", hr_http_body());  // still the response from the call just made
    print_raw(dev_id, inner);
  }

  Serial.printf("[hr] ---- drum %d digital model: %s (%s) doc=%u ----\n", idx + 1, dev_name,
                dev_id, (unsigned)mlen);
  int lines = 0;
  for (int i = 0;; i++) {
    const char *a = hj_arr(inner, "attributes", i);
    if (!a) break;
    char name[40] = "?", val[24] = "", desc[64] = "";
    hj_str(a, "name", name, sizeof name);
    hj_str(a, "value", val, sizeof val);
    bool wr = hj_bool(a, "writable", false);
    hj_str(a, "desc", desc, sizeof desc);
    char line[HRD_DUMP_LINE];
    snprintf(line, sizeof line, "%-24s %-14s %s%s", name, val, wr ? "W " : "", desc);
    Serial.printf("[hr]   %s\n", line);
    // HWCDC's write/flush are non-blocking here, so a tight 240-line loop outruns the host and
    // bytes get dropped mid-line (the earlier dumps lost characters). A breath every 8 lines is
    // enough to keep the CDC FIFO drained without making a dump feel slow.
    if ((lines & 7) == 7) delay(3);
    if (++lines >= 300) {  // a three-drum model runs ~240 attrs; 300 is a runaway guard
      Serial.printf("[hr]   ... truncated at 300\n");
      break;
    }
  }
  Serial.printf("[hr] ---- drum %d: %d attributes ----\n", idx + 1, lines);
  drum_group_hint(inner);
  heap_caps_free(inner);
  st_log("hr: drum%d %d attrs", idx + 1, lines);
}

// Attribute lookup inside one model document. hj_int/hj_bool search the whole 78 KB text and
// return the first token that happens to carry the name - which lands in the wrong section (and
// every value here is a JSON *string*, so they mostly miss). Walk the attributes array instead
// and match `name`, exactly like dump_model does. O(n) per key, n ~ 240, a few ms total.
static long attr_num(const char *inner, const char *key, long dflt) {
  for (int i = 0;; i++) {
    const char *a = hj_arr(inner, "attributes", i);
    if (!a) break;
    char n[40] = "";
    if (!hj_str(a, "name", n, sizeof n) || strcmp(n, key)) continue;
    const char *p = hj_find(a, "value");
    if (!p) return dflt;
    if (*p == '"') p++;
    if (!strncmp(p, "true", 4)) return 1;
    if (!strncmp(p, "false", 5)) return 0;
    return atol(p);
  }
  return dflt;
}

// Field-set stability: the shadow service does NOT return the same attribute subset on every
// call (we have measured 36 / 80 / 236 / 264 attributes for the same device, minutes apart), so
// a single fetch can leave any key missing. HR_MISS is "not in this document" and merging across
// up to 3 fetches is what makes `haier state` trustworthy - the plain -1 we used before was
// indistinguishable from "runningMode happens to be -1".
#define HR_MISS (-9999L)

typedef struct {
  long run, on, hh, mm, mw, door, lock, cycle, start, child, alarm, phase, wcycle, tcycle;
} drum_state_t;

static void st_pick(long *slot, long v) {
  if (*slot == HR_MISS && v != HR_MISS) *slot = v;
}

static void read_state_doc(const char *inner, drum_state_t *s) {
  st_pick(&s->run, attr_num(inner, "runningMode", HR_MISS));
  st_pick(&s->on, attr_num(inner, "onOffStatus", HR_MISS));
  st_pick(&s->hh, attr_num(inner, "remainingTimeHH", HR_MISS));
  st_pick(&s->mm, attr_num(inner, "remainingTimeMM", HR_MISS));
  st_pick(&s->mw, attr_num(inner, "remainingMainWashTime", HR_MISS));
  st_pick(&s->door, attr_num(inner, "doorStatus", HR_MISS));
  st_pick(&s->lock, attr_num(inner, "doorLockStatus", HR_MISS));
  st_pick(&s->cycle, attr_num(inner, "laundryCycleStatus", HR_MISS));
  st_pick(&s->start, attr_num(inner, "startProgram", HR_MISS));
  st_pick(&s->child, attr_num(inner, "childLockStatus", HR_MISS));
  st_pick(&s->alarm, attr_num(inner, "alarmStatus", HR_MISS));
  st_pick(&s->phase, attr_num(inner, "cyclePhase", HR_MISS));
  st_pick(&s->wcycle, attr_num(inner, "currentWashCycle", HR_MISS));
  st_pick(&s->tcycle, attr_num(inner, "totalWashCycle", HR_MISS));
}

static void st_print(const char *tag, const char *name, const drum_state_t *s, size_t len) {
  char remain[16] = "-";
  if (s->hh != HR_MISS || s->mm != HR_MISS)
    snprintf(remain, sizeof remain, "%ldh%02ldm", s->hh == HR_MISS ? 0 : s->hh,
             s->mm == HR_MISS ? 0 : s->mm);
  Serial.printf("[hr] %-14s %-12s run=%ld on=%ld remain=%s mainwash=%ld door=%ld lock=%ld "
                "cycle=%ld phase=%ld start=%ld child=%ld alarm=%ld wc=%ld/%ld doc=%u\n",
                tag, name, s->run, s->on, remain, s->mw, s->door, s->lock, s->cycle, s->phase,
                s->start, s->child, s->alarm, s->wcycle, s->tcycle, (unsigned)len);
}

static bool st_complete(const drum_state_t *s) {
  // The five keys M4 cannot work without. If any is still missing after a fetch, that document
  // simply did not carry it - fetch again rather than print a hole.
  return s->run != HR_MISS && s->cycle != HR_MISS && s->on != HR_MISS && s->hh != HR_MISS &&
         s->lock != HR_MISS;
}

static void print_state(int idx, const char *dev_id, const char *dev_name) {
  char tag[16];
  snprintf(tag, sizeof tag, "drum%d", idx + 1);
  drum_state_t s = {HR_MISS, HR_MISS, HR_MISS, HR_MISS, HR_MISS, HR_MISS, HR_MISS,
                    HR_MISS, HR_MISS, HR_MISS, HR_MISS, HR_MISS, HR_MISS, HR_MISS};
  size_t last = 0;
  int tries = 0;
  for (; tries < 3; tries++) {
    size_t ilen = 0;
    char *inner = fetch_model(dev_id, &ilen);
    if (!inner) break;
    read_state_doc(inner, &s);
    heap_caps_free(inner);
    last = ilen;
    if (st_complete(&s)) {
      tries++;
      break;
    }
  }
  if (last == 0) {
    Serial.printf("[hr] %-14s %-12s state: fetch failed\n", tag, dev_name);
    return;
  }
  st_print(tag, dev_name, &s, last);
  if (!st_complete(&s)) st_log("hr: %s incomplete after %d fetch(es)", tag, tries);
}

static void discover_run(bool raw) {
  s_running = true;
  do {
    char hdrs[512];
    if (!build_headers(hdrs, sizeof hdrs, "", HAIER_DEVICES_URL)) break;

    hr_http_result_t r;
    hr_http_get(HAIER_DEVICES_URL, hdrs, &r);
    g_st.hr_last_code = (int16_t)r.status;
    if (r.status != 200) {
      st_log("hr: dev http %d", r.status);
      break;
    }

    const char *body = hr_http_body();
    char rc[16] = "";
    hj_str(body, "retCode", rc, sizeof rc);
    if (strcmp(rc, "00000") != 0) {
      char info[96] = "";
      hj_str(body, "retInfo", info, sizeof info);
      st_log("hr: dev retCode %.10s %.30s", rc, info);
      break;
    }
    if (raw) print_raw("deviceinfos", body);

    int total = 0;
    while (hj_arr(body, "deviceinfos", total)) total++;
    s_devices_seen = total;
    Serial.printf("[hr] ---- deviceinfos: %d devices ----\n", s_devices_seen);

    int found = 0;
    int extra = 0;
    char fid[HAIER_MAX_DRUMS][40], fname[HAIER_MAX_DRUMS][32];
    memset(fid, 0, sizeof fid);
    memset(fname, 0, sizeof fname);
    for (int i = 0; i < total && i < 64; i++) {
      const char *d = hj_arr(body, "deviceinfos", i);
      if (!d) break;
      char id[40] = "", name[64] = "", pname[64] = "", dtype[16] = "";
      hj_str(d, "deviceId", id, sizeof id);
      hj_str(d, "deviceName", name, sizeof name);
      hj_str(d, "productNameT", pname, sizeof pname);
      hj_str(d, "deviceType", dtype, sizeof dtype);
      bool online = hj_bool(d, "online", false);
      bool washer = looks_like_washer(name, pname, dtype);
      if (washer && found < HAIER_MAX_DRUMS) {
        strncpy(fid[found], id, sizeof fid[found] - 1);
        strncpy(fname[found], name[0] ? name : pname, sizeof fname[found] - 1);
        found++;
      } else if (washer) {
        extra++;  // more washers than HAIER_MAX_DRUMS: say so, never silently truncate
      }
      Serial.printf("[hr]   %s %-38s %-12s %-8s %s\n", washer ? "D" : "-", name, id, dtype,
                    online ? "online" : "offline");
    }

    // Keep a calibrated order. deviceinfos returns the drums in an order of its own choosing
    // (it is NOT left-to-right: on this machine the left drum is listed last), so a manual
    // `haier swap` would be undone by the next dump if we always overwrote. Only rebuild the
    // list when the set of deviceIds actually changed.
    bool same_set = (found == s_drums && found > 0);
    for (int i = 0; same_set && i < found; i++) {
      bool hit = false;
      for (int j = 0; j < s_drums; j++)
        if (!strcmp(fid[i], s_drum_id[j])) hit = true;
      if (!hit) same_set = false;
    }
    if (found == 0 && s_drums > 0) {
      // A transient empty answer must not wipe a working configuration.
      st_log("hr: no washer in this answer, keeping %d stored", s_drums);
      found = s_drums;
      same_set = true;
    }
    if (same_set) {
      st_log("hr: drum order kept (%d)", s_drums);
    } else {
      for (int i = 0; i < found; i++) {
        snprintf(s_drum_id[i], sizeof s_drum_id[i], "%s", fid[i]);
        snprintf(s_drum_name[i], sizeof s_drum_name[i], "%s", fname[i]);
      }
      s_drums = found;
      drums_save();
    }
    // drum 0 also lands in the single-device key that M4's first cut reads.
    if (s_drums > 0) {
      haier_dev_id_set(s_drum_id[0]);
      st_log("hr: drums %d", s_drums);
      Serial.printf("[hr] ---- washer drums: %d%s ----\n", s_drums,
                    extra ? " (+extra washers ignored, raise HAIER_MAX_DRUMS)" : "");
      if (extra) st_log("hr: %d extra washer(s) ignored", extra);
      for (int i = 0; i < s_drums; i++) {
        Serial.printf("[hr]   drum %d = %s\n", i + 1, s_drum_name[i]);
        dump_model(s_drum_id[i], s_drum_name[i], i, raw);
      }
      Serial.printf("[hr] mapping check: confirm drum1..drum%d left-to-right matches the "
                    "physical drums; if not, swap with `haier swap <a> <b>`\n",
                    s_drums);
    } else {
      st_log("hr: no washer found (%d devs)", s_devices_seen);
      Serial.printf("[hr] no washer-like device; re-run after binding one in the Haier app\n");
    }
  } while (0);
  s_running = false;
}

static void state_run(void) {
  s_running = true;
  if (s_drums == 0) {
    Serial.printf("[hr] no drums known: run 'haier dump' first\n");
  } else {
    for (int i = 0; i < s_drums; i++) print_state(i, s_drum_id[i], s_drum_name[i]);
  }
  s_running = false;
}

// ------------------------------------------------------------------ silent poll (M4)
// Same documents as `haier state`, but the result goes into haier_model instead of the console.
// One read per drum per poll; a drum whose document omits run/cycle gets one retry (the shadow
// service really does return 36 attributes sometimes), and only two consecutive failures mark it
// offline - a single failed HTTPS call must not make 米家 say "未连接".
static void poll_one(int i) {
  size_t mlen = 0;
  char *inner = fetch_model(s_drum_id[i], &mlen);
  if (!inner) {
    if (s_poll_fail[i] < 3) s_poll_fail[i]++;
    if (s_poll_fail[i] >= 2) wash_model_set_online(i, false);
    return;
  }
  s_poll_fail[i] = 0;

  wash_sample_t s;
  wash_sample_clear(&s);
  long run = attr_num(inner, "runningMode", HR_MISS);
  long cyc = attr_num(inner, "laundryCycleStatus", HR_MISS);
  // The model endpoint is not stable: the same device sometimes answers with a *subset* of its
  // attributes (M3 measured 36 vs 240 on the same drum minutes apart). runningMode and
  // laundryCycleStatus are what the state is derived from, so a document missing either is worth
  // refetching rather than applying - applying it would leave the drum at "unknown" for minutes.
  for (int attempt = 0; attempt < 2 && (run == HR_MISS || cyc == HR_MISS); attempt++) {
    heap_caps_free(inner);
    inner = fetch_model(s_drum_id[i], &mlen);
    if (!inner) return;
    run = attr_num(inner, "runningMode", HR_MISS);
    cyc = attr_num(inner, "laundryCycleStatus", HR_MISS);
  }
  long hh = attr_num(inner, "remainingTimeHH", HR_MISS);
  long mm = attr_num(inner, "remainingTimeMM", HR_MISS);
  long phase = attr_num(inner, "cyclePhase", HR_MISS);
  long door = attr_num(inner, "doorStatus", HR_MISS);
  long lock = attr_num(inner, "doorLockStatus", HR_MISS);
  long alarm = attr_num(inner, "alarmStatus", HR_MISS);
  if (alarm == HR_MISS) alarm = attr_num(inner, "alarmCode", HR_MISS);
  heap_caps_free(inner);

  if (run != HR_MISS) s.run = (uint8_t)run;
  if (cyc != HR_MISS) s.cycle = (uint8_t)(cyc ? 1 : 0);
  if (phase != HR_MISS) s.phase = (uint8_t)phase;
  if (door != HR_MISS) s.door = (uint8_t)(door ? 1 : 0);
  if (lock != HR_MISS) s.lock = (uint8_t)(lock ? 1 : 0);
  if (hh != HR_MISS || mm != HR_MISS)
    s.remain_min = (uint16_t)((hh == HR_MISS ? 0 : hh) * 60 + (mm == HR_MISS ? 0 : mm));
  if (alarm != HR_MISS) s.alarm = (uint16_t)alarm;
  if (!wash_sample_any(&s) || run == HR_MISS || cyc == HR_MISS) {
    if (s_poll_fail[i] < 3) s_poll_fail[i]++;
    if (s_poll_fail[i] >= 3) wash_model_set_online(i, false);
    return;
  }
  s.online = 1;
  wash_model_apply(i, &s);
}

static void poll_run(void) {
  s_running = true;
  for (int i = 0; i < s_drums; i++) poll_one(i);
  s_running = false;
}

// ------------------------------------------------------------------ gateway assign (M4)
// POST /gmsWS/wsag/assign {"clientId","token"} -> {"agAddr":"http://host:port"}
// The reference rewrites http:// to wss:// and appends /userag?token=..&agClientId=.. .
static bool gw_assign_now(void) {
  char body[192];
  int n = snprintf(body, sizeof body, "{\"clientId\":\"%s\",\"token\":\"%s\"}", haier_token_cid(),
                   haier_token_get());
  if (n <= 0 || (size_t)n >= sizeof body) return false;

  char hdrs[512];
  if (!build_headers(hdrs, sizeof hdrs, body, HAIER_GW_URL)) return false;

  hr_http_result_t r;
  hr_http_post(HAIER_GW_URL, hdrs, body, &r);
  g_st.hr_last_code = (int16_t)r.status;
  if (r.status != 200) {
    st_log("hr: gw assign http %d", r.status);
    return false;
  }
  const char *resp = hr_http_body();
  char rc[16] = "";
  hj_str(resp, "retCode", rc, sizeof rc);
  if (strcmp(rc, "00000") != 0) {
    st_log("hr: gw assign retCode %.10s", rc);
    return false;
  }
  char ag[96] = "";
  if (!hj_str(resp, "agAddr", ag, sizeof ag) || !ag[0]) {
    st_log("hr: gw assign without agAddr");
    return false;
  }
  const char *p = strstr(ag, "://");
  p = p ? p + 3 : ag;
  snprintf(s_gw_ag, sizeof s_gw_ag, "wss://%s", p);
  st_log("hr: gw %s", s_gw_ag);
  return true;
}

static void cl_task(void *) {
  for (;;) {
    cl_qmsg_t m;
    if (xQueueReceive(s_clq, &m, portMAX_DELAY) == pdTRUE) {
      if (!haier_token_ready()) {
        st_log("hr: token not ready");
      } else if (m.cmd == 1) {
        discover_run(m.raw != 0);
      } else if (m.cmd == 2) {
        state_run();
      } else if (m.cmd == 3) {
        poll_run();
      } else if (m.cmd == 4) {
        gw_assign_now();
      }
    }
  }
}

void haier_cl_begin(void) {
  if (s_clq) return;
  s_clq = xQueueCreate(4, sizeof(cl_qmsg_t));
  drums_load();
  xTaskCreatePinnedToCore(cl_task, "hrcl", 10240, nullptr, 2, nullptr, 0);
}

bool haier_cl_discover_raw(bool raw) {
  if (!s_clq) return false;
  cl_qmsg_t m = {1, (uint8_t)(raw ? 1 : 0)};
  return xQueueSend(s_clq, &m, 0) == pdTRUE;
}

bool haier_cl_discover(void) { return haier_cl_discover_raw(false); }

bool haier_cl_state(void) {
  if (!s_clq) return false;
  cl_qmsg_t m = {2, 0};
  return xQueueSend(s_clq, &m, 0) == pdTRUE;
}

bool haier_cl_poll(void) {
  if (!s_clq || s_drums == 0) return false;
  cl_qmsg_t m = {3, 0};
  return xQueueSend(s_clq, &m, 0) == pdTRUE;
}

bool haier_cl_gw_assign(void) {
  if (!s_clq) return false;
  cl_qmsg_t m = {4, 0};
  return xQueueSend(s_clq, &m, 0) == pdTRUE;
}

bool haier_cl_gw_addr(char *out, size_t cap) {
  if (!s_gw_ag[0] || !out || !cap) return false;
  snprintf(out, cap, "%s", s_gw_ag);
  return true;
}

int haier_cl_drum_index(const char *device_id) {
  if (!device_id || !device_id[0]) return -1;
  for (int i = 0; i < s_drums; i++)
    if (!strcmp(s_drum_id[i], device_id)) return i;
  return -1;
}

bool haier_cl_running(void) { return s_running; }
int haier_cl_devices_seen(void) { return s_devices_seen; }
int haier_cl_drums(void) { return s_drums; }

const char *haier_cl_drum_id(int i) {
  return (i >= 0 && i < s_drums) ? s_drum_id[i] : "";
}

const char *haier_cl_drum_name(int i) {
  return (i >= 0 && i < s_drums) ? s_drum_name[i] : "";
}

const char *haier_cl_wash_id(void) { return s_drums > 0 ? s_drum_id[0] : ""; }
const char *haier_cl_wash_name(void) { return s_drums > 0 ? s_drum_name[0] : ""; }

// Drum names go into the web page (JSON, which must be UTF-8) and into 米家, so they have to be
// valid UTF-8. The console sends whatever the terminal uses - a GBK terminal otherwise stores bytes
// that no JSON parser accepts - hence the validation here rather than at every caller.
static bool utf8_ok(const char *s) {
  const uint8_t *p = (const uint8_t *)s;
  while (*p) {
    uint8_t c = *p;
    if (c < 0x80) {
      p++;
      continue;
    }
    int more = (c & 0xE0) == 0xC0 ? 1 : (c & 0xF0) == 0xE0 ? 2 : (c & 0xF8) == 0xF0 ? 3 : -1;
    if (more < 0) return false;  // continuation byte or 5/6-byte form: not UTF-8
    p++;
    for (int i = 0; i < more; i++, p++)
      if ((*p & 0xC0) != 0x80) return false;
  }
  return true;
}

// Copy at most cap-1 bytes without splitting a multi-byte sequence, so a truncated name is still
// valid UTF-8 (a half character in NVS would poison every later JSON response).
static void utf8_copy(char *dst, size_t cap, const char *src) {
  size_t n = 0;
  const uint8_t *p = (const uint8_t *)src;
  while (*p) {
    uint8_t c = *p;
    size_t len = (c & 0xE0) == 0xC0 ? 2 : (c & 0xF0) == 0xE0 ? 3 : (c & 0xF8) == 0xF0 ? 4 : 1;
    if (n + len > cap - 1) break;
    memcpy(dst + n, p, len);
    n += len;
    p += len;
  }
  dst[n] = 0;
}

bool haier_cl_rename(int idx, const char *name) {
  if (idx < 1 || idx > s_drums || !name || !name[0]) return false;
  if (!utf8_ok(name)) {
    st_log("hr: drum name rejected (not utf-8)");
    return false;
  }
  utf8_copy(s_drum_name[idx - 1], sizeof s_drum_name[idx - 1], name);
  drums_save();
  return true;
}

bool haier_cl_swap(int a, int b) {
  if (a < 1 || b < 1 || a > s_drums || b > s_drums || a == b) return false;
  int i = a - 1, j = b - 1;
  char id[40], name[32];
  memcpy(id, s_drum_id[i], sizeof id);
  memcpy(name, s_drum_name[i], sizeof name);
  memcpy(s_drum_id[i], s_drum_id[j], sizeof id);
  memcpy(s_drum_name[i], s_drum_name[j], sizeof name);
  memcpy(s_drum_id[j], id, sizeof id);
  memcpy(s_drum_name[j], name, sizeof name);
  drums_save();
  if (s_drums > 0) haier_dev_id_set(s_drum_id[0]);
  return true;
}
