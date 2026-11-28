// haier_sign.h - pure sign/header helpers, no network, no state.
//
// The counterpart reference is tools/haier_sign_ref.py (PC python, aligned line-by-line with
// banto6/haier client.py). Fixed test vectors live in the .c file's self-test so a board build
// can prove its sha256/sprintf plumbing without a live account.
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Fixed-vector check against tools/haier_sign_ref.py (CLI: haier selftest).
bool haier_sign_selftest(void);

// sign = sha256hex( path + strip(body) + appId + appKey + timestamp ).
// `url` is a full https URL; only its path participates (query is dropped, as in client.py).
// `out` must hold 65 bytes (64 hex + NUL). Returns false only on bad arguments.
bool haier_sign(const char *app_id, const char *app_key, const char *timestamp,
                const char *body, const char *url, char *out, size_t out_cap);

// sequenceId = yyyyMMddHHmmss(+8 local) + 6 random digits. `out` must hold 21 bytes.
// Uses the real wall clock: only call after SNTP has landed (the token machine gates on that).
bool haier_sequence_id(char *out, size_t out_cap);

// Assemble the common header block as ready-to-send C lines (no trailing CRLF on the last):
//   accessToken/appId/appKey/clientId/sequenceId/sign/timestamp/timezone/language
// Returns the number of bytes written (excluding NUL), or 0 on overflow/bad args.
size_t haier_common_headers(char *out, size_t cap, const char *token, const char *client_id,
                            const char *app_id, const char *app_key, const char *body,
                            const char *url);

#ifdef __cplusplus
}
#endif
