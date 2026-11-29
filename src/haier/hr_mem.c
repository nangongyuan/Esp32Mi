// See hr_mem.h.
#include "hr_mem.h"

#include <stddef.h>

#include "esp_heap_caps.h"
#include "mbedtls/platform.h"

// 8 KB: the two TLS record buffers (16 KB each) and the handshake transcript go to PSRAM; the
// per-object allocations (a few hundred bytes) stay internal, where they are fast and where the
// Wi-Fi supplicant expects them.
// mbedTLS record/handshake buffers are large and long-lived; keeping them in PSRAM is what leaves
// enough internal heap for lwIP + BLE + the WSS session at the same time.
#define HR_MEM_PSRAM_MIN (8 * 1024)

static void *ps_calloc(size_t n, size_t size) {
  size_t total = n * size;
  void *p = NULL;
  if (total >= HR_MEM_PSRAM_MIN) p = heap_caps_calloc(n, size, MALLOC_CAP_SPIRAM);
  if (!p) p = heap_caps_calloc(n, size, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  return p;
}

static void ps_free(void *p) {
  if (p) heap_caps_free(p);
}

void hr_mem_begin(void) { mbedtls_platform_set_calloc_free(ps_calloc, ps_free); }
