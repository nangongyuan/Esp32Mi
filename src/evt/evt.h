// The event bus: one FreeRTOS queue between "something happened" (GAP callback, WSS on_text,
// Bemfa line parser, CLI) and "do something about it" (loopTask).
//
// Rule that keeps this firmware stable: a callback only enqueues. Nothing that allocates,
// blocks, or touches the NimBLE/WSS stack is ever called from inside a callback - that is what
// used to re-enter the stack and crash. The queue is fixed-size and drops the oldest entry when
// full, so a burst degrades instead of stalling.
#pragma once
#include <stdbool.h>
#include <stdint.h>

#include "../config.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  EVT_NONE = 0,
  EVT_NET_UP,      // a=ip (packed), text=ssid
  EVT_NET_DOWN,
  EVT_TIME_SYNCED,  // SNTP landed: the Haier state machine may produce signatures now
  EVT_BF_UP,        // Bemfa TCP session established
  EVT_BF_DOWN,      // a=reason
  EVT_BF_MSG,       // a=len, text="topic=msg" (downlink from 米家)
  EVT_HR_TOKEN,     // a=state (0 none/1 loading/2 ready/3 refreshing/4 failed)
  EVT_HR_WS_UP,
  EVT_HR_WS_DOWN,   // a=reason
  EVT_HR_MSG,       // a=attributes decoded, b=bytes inflated
  EVT_WASH_CHANGE,  // a=old state, b=new state
  EVT_PR_CONN,      // a=slot, b=rssi
  EVT_PR_DISC,      // a=slot, b=reason
  EVT_PR_CHANGE,    // a=slot, b=old->new
  EVT_CMD,          // a=verb, text=arg; a command that must run on loopTask
  EVT_TICK,         // the 1 s housekeeping tick
  EVT_TYPE_MAX
} evt_type_t;

typedef struct {
  uint8_t type;
  uint8_t arg0;   // free-form small field (slot, flags)
  int16_t a;
  int32_t b;
  char text[EVT_TEXT_CAP];
} evt_t;

typedef void (*evt_handler_t)(const evt_t *e);

void evt_init(void);
void evt_set_handler(evt_handler_t fn);

// Post from any task context. Returns false only when the queue is unusable.
bool evt_post(uint8_t type, int32_t a, int32_t b, const char *text);
// Post from an ISR (no text): the xSemaphoreGiveFromISR style safe variant.
bool evt_post_isr(uint8_t type, int32_t a, int32_t b);

// loopTask side: drain the queue and hand every event to the registered handler.
// Returns the number of events dispatched.
int evt_dispatch(void);
uint32_t evt_pending(void);
const char *evt_name(uint8_t type);

#ifdef __cplusplus
}
#endif
