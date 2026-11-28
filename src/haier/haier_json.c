// See haier_json.h. Pointer-walking scanner: no allocation, no full parse.
#include "haier_json.h"

#include <stdio.h>
#include <string.h>

const char *hj_find(const char *json, const char *key) {
  if (!json || !key) return NULL;
  char pat[48];
  int n = snprintf(pat, sizeof pat, "\"%s\"", key);
  if (n <= 0 || (size_t)n >= sizeof pat) return NULL;
  const char *p = strstr(json, pat);
  if (!p) return NULL;
  p += strlen(pat);
  while (*p == ' ' || *p == ':') p++;
  return p;
}

static void unescape_copy(const char *src, size_t n, char *out, size_t cap) {
  size_t i = 0;
  for (size_t j = 0; j < n && i + 1 < cap; j++) {
    if (src[j] == '\\' && j + 1 < n) {
      j++;
      switch (src[j]) {
        case 'n': out[i++] = '\n'; break;
        case 't': out[i++] = '\t'; break;
        case 'r': out[i++] = '\r'; break;
        case '"': out[i++] = '"'; break;
        case '\\': out[i++] = '\\'; break;
        case '/': out[i++] = '/'; break;
        case 'u':  // \uXXXX -> UTF-8 (only BMP; enough for these payloads)
          if (j + 4 < n) {
            unsigned cp = 0;
            for (int k = 1; k <= 4; k++) {
              char c = src[j + k];
              cp <<= 4;
              if (c >= '0' && c <= '9') cp |= (unsigned)(c - '0');
              else if (c >= 'a' && c <= 'f') cp |= (unsigned)(c - 'a' + 10);
              else if (c >= 'A' && c <= 'F') cp |= (unsigned)(c - 'A' + 10);
              else cp = 0xFFFF;
            }
            j += 4;
            if (cp < 0x80) {
              out[i++] = (char)cp;
            } else if (cp < 0x800) {
              out[i++] = (char)(0xC0 | (cp >> 6));
              out[i++] = (char)(0x80 | (cp & 0x3F));
            } else {
              out[i++] = (char)(0xE0 | (cp >> 12));
              out[i++] = (char)(0x80 | ((cp >> 6) & 0x3F));
              out[i++] = (char)(0x80 | (cp & 0x3F));
            }
          }
          break;
        default: out[i++] = src[j]; break;
      }
    } else {
      out[i++] = src[j];
    }
  }
  out[i] = 0;
}

bool hj_str(const char *json, const char *key, char *out, size_t cap) {
  if (!out || !cap) return false;
  out[0] = 0;
  const char *p = hj_find(json, key);
  if (!p || *p != '"') return false;
  p++;
  const char *q = p;
  while (*q && *q != '"') {
    if (*q == '\\' && q[1]) q++;  // skip escaped quote
    q++;
  }
  if (*q != '"') return false;
  unescape_copy(p, (size_t)(q - p), out, cap);
  return true;
}

// Raw string value without copy: *len excludes the quotes. No unescaping (caller copies raw).
const char *hj_str_raw(const char *json, const char *key, size_t *len) {
  const char *p = hj_find(json, key);
  if (!p || *p != '"') return NULL;
  p++;
  const char *q = p;
  while (*q && *q != '"') {
    if (*q == '\\' && q[1]) q++;
    q++;
  }
  if (*q != '"') return NULL;
  if (len) *len = (size_t)(q - p);
  return p;
}

// Dynamic-key variant: the "key" is itself a value (a deviceId in detailInfo).
const char *hj_str_raw2(const char *json, const char *key) {
  if (!json || !key) return NULL;
  char pat[64];
  int n = snprintf(pat, sizeof pat, "\"%s\"", key);
  if (n <= 0 || (size_t)n >= sizeof pat) return NULL;
  const char *p = strstr(json, pat);
  if (!p) return NULL;
  p += strlen(pat);
  while (*p == ' ' || *p == ':') p++;
  if (*p != '"') return NULL;
  p++;
  const char *q = p;
  while (*q && *q != '"') {
    if (*q == '\\' && q[1]) q++;
    q++;
  }
  if (*q != '"') return NULL;
  return p;
}

long hj_int(const char *json, const char *key, long dflt) {
  const char *p = hj_find(json, key);
  if (!p) return dflt;
  return strtol(p, NULL, 10);
}

bool hj_bool(const char *json, const char *key, bool dflt) {
  const char *p = hj_find(json, key);
  if (!p) return dflt;
  if (!strncmp(p, "true", 4)) return true;
  if (!strncmp(p, "false", 5)) return false;
  return strtol(p, NULL, 10) != 0;
}

// Walk a container ({..} or [..]) from its opening bracket; return the char just past the
// matching close. Quotes and their escapes are honoured so brackets inside strings do not count.
static const char *skip_container(const char *p) {
  char open = *p;
  char close = (open == '{') ? '}' : ']';
  int depth = 1;
  p++;
  while (*p && depth > 0) {
    if (*p == '"') {
      p++;
      while (*p && *p != '"') {
        if (*p == '\\' && p[1]) p++;
        p++;
      }
      if (!*p) return NULL;
    } else if (*p == open) {
      depth++;
    } else if (*p == close) {
      depth--;
    }
    p++;
  }
  return depth == 0 ? p : NULL;
}

const char *hj_arr(const char *json, const char *key, int idx) {
  const char *p = key ? hj_find(json, key) : json;
  if (!p) return NULL;
  if (*p != '[') return NULL;
  p++;
  for (int i = 0; i <= idx; i++) {
    while (*p == ' ' || *p == ',') p++;
    if (*p == ']' || !*p) return NULL;
    if (i < idx) {  // skip this element
      if (*p == '{' || *p == '[') {
        p = skip_container(p);
        if (!p) return NULL;
      } else if (*p == '"') {
        p++;
        while (*p && *p != '"') {
          if (*p == '\\' && p[1]) p++;
          p++;
        }
        if (*p == '"') p++;
      } else {  // primitive
        while (*p && *p != ',' && *p != ']') p++;
      }
    }
  }
  return p;
}
