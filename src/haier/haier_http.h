// haier_http.h - one-shot HTTPS POST/GET for the Haier cloud, called only from the haier task.
//
// Design points:
//  * mbedtls sockets directly (no NetworkClientSecure): the response lands in one PSRAM buffer
//    and there is no Arduino Stream buffering on top, which is what keeps a 60 KB JSON answer
//    from becoming three copies in internal RAM.
//  * esp_crt_bundle for verification: 200 root CAs are compiled into the core
//    (MBEDTLS_CERTIFICATE_BUNDLE_DEFAULT_FULL), haier.net certs chain to public roots.
//  * Only ONE instance is legal at a time: the token state machine serialises HTTPS and the
//    WSS handshake (M4) so the two TLS sessions never overlap - the memory budget depends on it.
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  int status;      // HTTP status code, 0 = transport error (see err below)
  int err;         // errno / mbedtls-ish failure code, 0 = ok
  size_t body_len; // response body bytes in the shared buffer
} hr_http_result_t;

// Synchronous one-shot POST. `body` may be NULL (treated as ""). The response body (JSON) is
// written into the module's PSRAM buffer and stays valid until the next call - callers parse
// before calling again. Returns via `out`.
void hr_http_post(const char *url, const char *headers, const char *body, hr_http_result_t *out);

// Same for GET (no body, headers only).
void hr_http_get(const char *url, const char *headers, hr_http_result_t *out);

// Access the last response body (NULL when nothing was fetched). Buffer is PSRAM.
const char *hr_http_body(void);
size_t hr_http_body_cap(void);

#ifdef __cplusplus
}
#endif
