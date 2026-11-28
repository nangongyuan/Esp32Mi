// The event bus, see evt.h.
#include "evt.h"

#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

#include "../net/status.h"

static QueueHandle_t s_q;
static evt_handler_t s_handler;

// A static queue keeps the 32 * ~104 B in .bss instead of fragmenting the internal heap at
// boot, which is the moment the BLE stack would like one big block.
static StaticQueue_t s_qbuf;
static uint8_t s_qmem[EVT_QUEUE_DEPTH * sizeof(evt_t)];

void evt_init(void) {
  if (s_q) return;
  s_q = xQueueCreateStatic(EVT_QUEUE_DEPTH, sizeof(evt_t), s_qmem, &s_qbuf);
}

void evt_set_handler(evt_handler_t fn) { s_handler = fn; }

static bool post(const evt_t *e, TickType_t wait) {
  if (!s_q) return false;
  if (xQueueSend(s_q, e, wait) == pdTRUE) return true;

  // Full: drop the oldest and retry once. A stale "wash state changed" is worth less than the
  // one that arrives now, and a callback must never block long enough to matter.
  evt_t junk;
  if (xQueueReceive(s_q, &junk, 0) == pdTRUE) {
    g_st.evt_drops++;
    if (xQueueSend(s_q, e, 0) == pdTRUE) return true;
  }
  g_st.evt_drops++;
  return false;
}

bool evt_post(uint8_t type, int32_t a, int32_t b, const char *text) {
  evt_t e;
  memset(&e, 0, sizeof e);
  e.type = type;
  e.a = (int16_t)(a > 32767 ? 32767 : (a < -32768 ? -32768 : a));
  e.b = b;
  if (text) {
    strncpy(e.text, text, sizeof e.text - 1);
    e.text[sizeof e.text - 1] = 0;
  }
  return post(&e, 0);
}

bool evt_post_isr(uint8_t type, int32_t a, int32_t b) {
  if (!s_q) return false;
  evt_t e;
  memset(&e, 0, sizeof e);
  e.type = type;
  e.a = (int16_t)(a > 32767 ? 32767 : (a < -32768 ? -32768 : a));
  e.b = b;
  BaseType_t higher = pdFALSE;
  if (xQueueSendFromISR(s_q, &e, &higher) != pdTRUE) {
    evt_t junk;
    xQueueReceiveFromISR(s_q, &junk, &higher);
    g_st.evt_drops++;
    if (xQueueSendFromISR(s_q, &e, &higher) != pdTRUE) {
      g_st.evt_drops++;
      return false;
    }
  }
  return true;
}

int evt_dispatch(void) {
  if (!s_q) return 0;
  int n = 0;
  evt_t e;
  while (xQueueReceive(s_q, &e, 0) == pdTRUE) {
    if (s_handler) s_handler(&e);
    n++;
  }
  return n;
}

uint32_t evt_pending(void) { return s_q ? (uint32_t)uxQueueMessagesWaiting(s_q) : 0; }

const char *evt_name(uint8_t type) {
  static const char *kNames[] = {
      "none",  "net_up", "net_down", "time",   "bf_up",     "bf_down", "bf_msg",
      "token", "ws_up",  "ws_down",  "hr_msg", "wash",      "pr_conn", "pr_disc",
      "pr_chg", "cmd",    "tick",
  };
  return type < sizeof kNames / sizeof kNames[0] ? kNames[type] : "?";
}
