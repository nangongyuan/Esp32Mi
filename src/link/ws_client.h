// A small WebSocket client (RFC 6455) over BSD sockets + mbedTLS, adapted from the iPhoneAgent
// build for one job: the Haier gateway (wss://.../userag, GenMsgDown pushes of ~20 KB).
//
// Differences from the original, all driven by that one job:
//  * Buffers live in PSRAM. A 32 KB message plus an 8 KB recv window is 40 KB that the internal
//    heap (Wi-Fi + BLE + mbedTLS) cannot spare.
//  * Frames are streamed: the header is parsed first, the payload is read straight into the
//    message buffer, so a frame larger than the recv window is normal rather than a failure.
//  * Sending goes through a queue. mbedTLS contexts are not safe for a concurrent read and
//    write from two tasks, so every byte leaves from the WebSocket task itself; ws_send_text()
//    only copies the text into PSRAM and returns.
//  * A tick callback runs while waiting for bytes, which is where the gateway heartbeat and the
//    queued commands get their turn without a second socket owner.
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*ws_text_cb)(const char *data, size_t len);
typedef void (*ws_void_cb)(void);

typedef struct {
  const char *url;      // ws://host[:port]/path or wss://...
  bool insecure;         // wss only: skip certificate verification (bring-up only)
  const char *ca_pem;    // wss only: CA chain, NULL/"" = the ESP-IDF bundle
  ws_text_cb on_text;    // one complete text message, called on the WebSocket task
  ws_void_cb on_open;    // handshake done (subscribe here; ws_send_text is safe)
  ws_void_cb on_tick;    // ~20 Hz while the socket is idle waiting for data
  ws_void_cb on_close;   // connection lost/closed; the task then exits
  uint16_t task_stack;
} ws_cfg;

bool ws_start(const ws_cfg *cfg);  // spawns the task; false only if the task cannot start
bool ws_is_up(void);

// Queue one text frame. Returns false when the socket is down or the queue is full.
bool ws_send_text(const char *text);

void ws_stop(void);  // closes the socket; the task exits and calls on_close

// Why the last session ended (diagnostics; the gateway logs it on every close):
//   0 none, 1 connect/handshake, 2 read timeout, 3 oversized frame, 4 peer close,
//   5 message/reassembly overflow, 6 local stop
int ws_last_reason(void);

#ifdef __cplusplus
}
#endif
