// See haier_model.h.
#include "haier_model.h"

#include <Arduino.h>
#include <string.h>

#include "freertos/FreeRTOS.h"

#include "../evt/evt.h"
#include "../net/status.h"

// Two writers exist (the WSS task decoding a push, the client task polling REST), so the merge
// runs inside a portMUX critical section. It is a dozen byte writes - nanos - and it removes the
// only place where a torn value could survive.
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

void wash_sample_clear(wash_sample_t *s) {
  memset(s, 0, sizeof *s);
  s->run = s->on = s->door = s->lock = s->cycle = s->phase = s->online = WASH_U8_NA;
  s->remain_min = s->alarm = WASH_U16_NA;
}

bool wash_sample_any(const wash_sample_t *s) {
  return s->run != WASH_U8_NA || s->on != WASH_U8_NA || s->door != WASH_U8_NA ||
         s->lock != WASH_U8_NA || s->cycle != WASH_U8_NA || s->phase != WASH_U8_NA ||
         s->online != WASH_U8_NA || s->remain_min != WASH_U16_NA || s->alarm != WASH_U16_NA;
}

void wash_model_begin(void) {
  for (int i = 0; i < HAIER_MAX_DRUMS; i++) {
    memset(&g_st.wash[i], 0, sizeof g_st.wash[i]);
    g_st.wash[i].state = WASH_UNKNOWN;
    g_st.wash[i].online = 2;  // unknown until the first answer
    g_st.wash[i].run = WASH_U8_NA;
    g_st.wash[i].cycle = WASH_U8_NA;
    g_st.wash[i].phase = WASH_U8_NA;
    g_st.wash[i].door = WASH_U8_NA;
    g_st.wash[i].lock = WASH_U8_NA;
    g_st.wash[i].remain_min = WASH_U16_NA;
    g_st.wash[i].fault = 0;
  }
  g_st.wash_state = WASH_UNKNOWN;
  g_st.wash_remain_min = 0;
  g_st.wash_fault = 0;
}

// ------------------------------------------------------------------ derivation
static uint8_t derive(const wash_drum_t *d, uint8_t prev) {
  if (d->online == 0) return WASH_UNKNOWN;  // offline: 米家 should read "未连接"
  if (d->fault != 0 && d->fault != WASH_U16_NA) return WASH_FAULT;

  bool run_known = d->run != WASH_U8_NA;
  bool cyc_known = d->cycle != WASH_U8_NA;
  if (!run_known || !cyc_known) return prev;  // nothing new to judge on: hold the last state

  if (d->run == 1 && d->cycle == 1) {
    // The finished program sits at remain 0h01m / phase 14 with run still 1. Without this
    // overlay the state would read "washing" forever (M3 finding, the single most important one).
    if (d->phase == 14 && d->remain_min != WASH_U16_NA && d->remain_min <= 1) return WASH_DONE;
    // Once DONE, a remain/push jitter must not flip back to RUN before the user acts.
    if (prev == WASH_DONE && d->remain_min != WASH_U16_NA && d->remain_min <= 1) return WASH_DONE;
    return WASH_RUN;
  }
  if (d->run == 2 && d->cycle == 1) return WASH_PAUSE;
  if (d->cycle == 0) return WASH_OFF;
  if (d->run == 0) return WASH_OFF;  // rare, but seen: treat as not washing
  return prev;
}

// The LCD shows one drum. "Most interesting" wins: something running beats something done,
// which beats paused/idle, and a fault outranks everything (it is the one thing worth walking
// over to the machine for).
static void refresh_aggregate(void) {
  static const uint8_t prio[] = {WASH_FAULT, WASH_RUN, WASH_DONE, WASH_PAUSE, WASH_OFF};
  uint8_t best = WASH_UNKNOWN;
  int best_i = -1;
  for (size_t p = 0; p < sizeof prio; p++) {
    for (int i = 0; i < HAIER_MAX_DRUMS; i++) {
      if (i >= g_st.wash_drums) break;
      if (g_st.wash[i].state == prio[p]) {
        best = prio[p];
        best_i = i;
        break;
      }
    }
    if (best_i >= 0) break;
  }
  g_st.wash_state = best;
  if (best_i >= 0) {
    g_st.wash_remain_min = g_st.wash[best_i].remain_min == WASH_U16_NA ? 0 : g_st.wash[best_i].remain_min;
    g_st.wash_fault = g_st.wash[best_i].fault;
  }
}

// ------------------------------------------------------------------ apply
bool wash_model_apply(int drum, const wash_sample_t *s) {
  if (drum < 0 || drum >= HAIER_MAX_DRUMS || !s) return false;

  uint8_t old, now;
  portENTER_CRITICAL(&s_mux);
  wash_drum_t *d = &g_st.wash[drum];
  old = d->state;
  if (s->run != WASH_U8_NA) d->run = s->run;
  // onOffStatus is deliberately not part of the state: the calibration showed it is often false
  // while a program runs (the machine reports "off" between phases). Kept in the sample for the
  // web page only.
  if (s->door != WASH_U8_NA) d->door = s->door;
  if (s->lock != WASH_U8_NA) d->lock = s->lock;
  if (s->cycle != WASH_U8_NA) d->cycle = s->cycle;
  if (s->phase != WASH_U8_NA) d->phase = s->phase;
  if (s->remain_min != WASH_U16_NA) d->remain_min = s->remain_min;
  if (s->alarm != WASH_U16_NA) d->fault = s->alarm;
  if (s->online != WASH_U8_NA) d->online = s->online;
  d->up_ms = millis();
  now = derive(d, old);
  d->state = now;
  if (now != old) d->edges++;
  portEXIT_CRITICAL(&s_mux);

  if (now != old) {
    g_st.wash_updates++;
    g_st.wash_last_ms = millis();
    evt_post(EVT_WASH_CHANGE, drum, (int32_t)(((uint32_t)old << 8) | now), nullptr);
  }
  refresh_aggregate();
  return now != old;
}

void wash_model_tick(void) {
  for (int i = 0; i < HAIER_MAX_DRUMS; i++) {
    wash_drum_t *d = &g_st.wash[i];
    uint8_t old = d->state;
    uint8_t now = derive(d, old);
    if (now != old) {
      d->state = now;
      d->edges++;
      g_st.wash_updates++;
      g_st.wash_last_ms = millis();
      evt_post(EVT_WASH_CHANGE, i, (int32_t)(((uint32_t)old << 8) | now), nullptr);
    }
  }
  refresh_aggregate();
}

uint8_t wash_model_state(int drum) {
  return (drum >= 0 && drum < HAIER_MAX_DRUMS) ? g_st.wash[drum].state : WASH_UNKNOWN;
}

void wash_model_set_online(int drum, bool online) {
  if (drum < 0 || drum >= HAIER_MAX_DRUMS) return;
  wash_sample_t s;
  wash_sample_clear(&s);
  s.online = online ? 1 : 0;
  wash_model_apply(drum, &s);
}
