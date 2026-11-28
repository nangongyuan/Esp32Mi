// See haier_sign.h. Pure functions only: same inputs -> same bytes on PC and on the board.
//
// sha256 comes from mbedtls (already linked by the TLS stack, zero extra flash cost). The
// whitespace strip is a byte filter, not isspace(), so multi-byte UTF-8 passes through intact:
// a Chinese password must hash byte-identically to what the phone app sends.
#include "haier_sign.h"

#include <stdio.h>
#include <string.h>
#include <sys/time.h>
#include <time.h>

#include "esp_random.h"
#include "mbedtls/sha256.h"

#include "haier_api.h"

// ------------------------------------------------------------------ url path
// "https://zj.haier.net/api-gw/x?y=1" -> "/api-gw/x" (query dropped, like urlparse().path).
static const char *url_path(const char *url) {
  if (!url) return "";
  const char *p = strstr(url, "://");
  p = p ? strchr(p + 3, '/') : strchr(url, '/');
  if (!p) return "";
  return p;
}

static size_t path_len(const char *path) {
  const char *q = strchr(path, '?');
  return q ? (size_t)(q - path) : strlen(path);
}

// ------------------------------------------------------------------ sign
bool haier_sign(const char *app_id, const char *app_key, const char *timestamp,
                const char *body, const char *url, char *out, size_t out_cap) {
  if (!app_id || !app_key || !timestamp || !url || !out || out_cap < 65) return false;

  // Worst case: path + appId + appKey + ts + body + NUL, all at once.
  size_t need = 128 + strlen(app_id) + strlen(app_key) + strlen(timestamp) + 2;
  if (body) need += strlen(body);
  char *buf = (char *)malloc(need);
  if (!buf) return false;

  const char *path = url_path(url);
  size_t plen = path_len(path);
  char *w = buf;
  memcpy(w, path, plen);
  w += plen;

  if (body) {
    for (const char *p = body; *p; p++) {
      if (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r') continue;  // NOT isspace()
      *w++ = *p;
    }
  }

  size_t n = (size_t)snprintf(w, need - (size_t)(w - buf), "%s%s%s", app_id, app_key, timestamp);
  w += n;

  uint8_t digest[32];
  mbedtls_sha256((const unsigned char *)buf, (size_t)(w - buf), digest, 0);
  free(buf);

  static const char hex[] = "0123456789abcdef";
  for (int i = 0; i < 32; i++) {
    out[2 * i] = hex[digest[i] >> 4];
    out[2 * i + 1] = hex[digest[i] & 0x0F];
  }
  out[64] = 0;
  return true;
}

// ------------------------------------------------------------------ sequenceId
bool haier_sequence_id(char *out, size_t out_cap) {
  if (!out || out_cap < 21) return false;
  time_t now = time(NULL);
  struct tm tm;
  localtime_r(&now, &tm);  // TZ=+8 is set at boot (see Esp32Mi.ino); TZ env in Arduino is UTC

  uint32_t r = esp_random() % 900000 + 100000;
  int n = snprintf(out, out_cap, "%04d%02d%02d%02d%02d%02d%06lu",
                   tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday, tm.tm_hour, tm.tm_min, tm.tm_sec,
                   (unsigned long)r);
  return n == 20;
}

// ------------------------------------------------------------------ headers
size_t haier_common_headers(char *out, size_t cap, const char *token, const char *client_id,
                            const char *app_id, const char *app_key, const char *body,
                            const char *url) {
  if (!out || !cap || !token || !client_id || !app_id || !app_key || !url) return 0;

  // Millisecond timestamp as a string, kept in this stack buffer only.
  struct timeval tv;
  gettimeofday(&tv, NULL);
  char ts[24];
  snprintf(ts, sizeof ts, "%lld", (long long)(tv.tv_sec * 1000LL + tv.tv_usec / 1000));

  char sign[65];
  if (!haier_sign(app_id, app_key, ts, body, url, sign, sizeof sign)) return 0;
  char seq[21];
  if (!haier_sequence_id(seq, sizeof seq)) return 0;

  int n = snprintf(out, cap,
                   "accessToken: %s\r\n"
                   "appId: %s\r\n"
                   "appKey: %s\r\n"
                   "clientId: %s\r\n"
                   "sequenceId: %s\r\n"
                   "sign: %s\r\n"
                   "timestamp: %s\r\n"
                   "timezone: %s\r\n"
                   "language: %s",
                   token, app_id, app_key, client_id, seq, sign, ts, HAIER_TZ, HAIER_LANG);
  return n > 0 && (size_t)n < cap ? (size_t)n : 0;
}

// ------------------------------------------------------------------ self-test
// Vectors computed by tools/haier_sign_ref.py (sha256 over the exact concatenation):
//   vec0: empty body, wxapp key pair
//   vec1: body with spaces/tabs/newlines + a Chinese string, app key pair
// Run from the CLI: `haier selftest`.
#include <stdlib.h>

bool haier_sign_selftest(void) {
  static const struct {
    const char *app_id, *app_key, *ts, *body, *url, *want;
  } kVec[] = {
      {"MB-SHEZJAPPWXXCX-0000", "79ce99cc7f9804663939676031b8a427", "1732710000000", "",
       HAIER_LOGIN_URL, "9675b581e1ecdd477a7190582b61de94e21c4fa8fc87f73c0397712c388e8d24"},
      {"MB-UZHSH-0001", "5dfca8714eb26e3a776e58a8273c8752", "1732710000001",
       "{ \"username\": \"13800000000\",\n\t\"password\": \" \xe9\xa1\xb6\xe6\xa5\xbc\xe4\xb8\xbb go \" }",
       HAIER_LOGIN_URL, "e7a92482c99ab43ef8608f8ba0b015ab5785be1bb74aa51f80edb5e1c7a63626"},
  };
  for (size_t i = 0; i < sizeof kVec / sizeof kVec[0]; i++) {
    char got[65];
    if (!haier_sign(kVec[i].app_id, kVec[i].app_key, kVec[i].ts, kVec[i].body, kVec[i].url, got,
                    sizeof got))
      return false;
    if (strcmp(got, kVec[i].want) != 0) return false;
  }
  return true;
}
