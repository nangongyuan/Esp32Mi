// haier_http.h - one-shot HTTPS POST/GET for the Haier cloud, called only from the haier task.
//
// Design points:
//  * mbedtls sockets directly (no NetworkClientSecure): the response lands in one PSRAM buffer
//    and there is no Arduino Stream buffering on top, which is what keeps a 60 KB JSON answer
//    from becoming three copies in internal RAM.
//  * esp_crt_bundle for verification: 200 root CAs are compiled into the core
//    (MBEDTLS_CERTIFICATE_BUNDLE_DEFAULT_FULL), haier.net certs chain to public roots.
//  * Only ONE instance exists (shared ssl context, socket and body buffer), so every call is
//    serialised on a recursive mutex: the poll task, the token task, the console and the web UI
//    all reach this module. Without it, one request's teardown closed the socket another task was
//    still reading - lwip assert on a deleted netconn mbox, i.e. a reboot mid-wash.
//  * The mutual exclusion with the WSS session is separate: the gateway tears its link down
//    before any HTTPS poll (see haier_gw.c). 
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

// Create the serialisation lock. Called once from setup() before any task can issue a request.
void hr_http_begin(void);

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
