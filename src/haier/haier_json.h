// haier_json.h - a ~90-line JSON scanner for the Haier envelopes, borrowed from the iPhoneAgent
// ws_link pattern: these responses are flat, key order varies but never nests deeply, and a
// real JSON library costs 20+ KB of flash and a PSRAM pool for what is six string extractions.
// ArduinoJson is NOT installed on this machine - rather than vendoring 200 KB for two endpoints,
// the scanner below handles exactly the shapes the Haier cloud actually emits:
//   {"retCode":"00000", "retInfo":"...", "data":{"tokenInfo":{...}}, "deviceinfos":[...],
//    "detailInfo":{"<id>":"<json-as-string>"}}
#pragma once
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

// Find `"key"` in a JSON doc; return pointer just past the ':' (skipping spaces), or NULL.
const char *hj_find(const char *json, const char *key);

// Typed getters. Strings are copied with basic \" \n \t \\ \/ unescaping (UTF-8 passes raw).
bool hj_str(const char *json, const char *key, char *out, size_t cap);
long hj_int(const char *json, const char *key, long dflt);
bool hj_bool(const char *json, const char *key, bool dflt);

// Array/object iteration: returns the start of the [n]th element of the array at `key`
// (or top-level array when key==NULL), or NULL when exhausted. Elements are strings (".."),
// objects ({..}) or primitives; the bounds are found by bracket matching, honouring quotes.
const char *hj_arr(const char *json, const char *key, int idx);

// Value of `key` when it is a nested JSON *string* (double-encoded, as in detailInfo).
// Returns pointer/length of the inner document (no copy), or NULL.
const char *hj_str_raw(const char *json, const char *key, size_t *len);

// Same, but the key is dynamic (a deviceId): finds "key":"<string>" anywhere in the doc.
const char *hj_str_raw2(const char *json, const char *key);

#ifdef __cplusplus
}
#endif
