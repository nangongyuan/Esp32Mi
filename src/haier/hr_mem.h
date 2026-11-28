// hr_mem - nudge mbedTLS's big allocations into PSRAM.
//
// The problem this solves (M4, measured): a persistent WSS session costs ~68 KB of *internal*
// heap - two 16 KB TLS record buffers plus the session structures. Add BLE (~105 KB) and Wi-Fi
// (~50 KB) and a boot leaves ~52 KB, at which point the REST side's own ssl_setup() fails with
// MBEDTLS_ERR_SSL_ALLOC_FAILED (-0x7F00) and every poll returns HTTP 0.
//
// Fixed internal buffers are not tunable at runtime (they are compile-time sized in the
// prebuilt core), so the fix is the allocator: anything mbedTLS asks for that is >= the record
// buffer threshold comes from PSRAM (8 MB, otherwise idle), smaller bookkeeping stays in
// internal RAM. A threshold rather than "everything" keeps Wi-Fi's supplicant allocations - small
// and latency-sensitive - exactly where they were.
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

// Call once, very early in setup(), before Wi-Fi/BLE/mbedTLS have allocated anything.
void hr_mem_begin(void);

#ifdef __cplusplus
}
#endif
