// haier_model - turn "some attributes from the cloud" into one state per drum.
//
// The rules are not guesswork: they were calibrated on this machine (属性映射表.md §7, 18 samples
// of a full wash plus a pause test). In particular:
//   run=1 cycle=1  -> washing          (runningMode alone is NOT enough)
//   run=2 cycle=1  -> paused
//   run=2 cycle=0  -> idle/off
//   run=1 cycle=1 remain<=1min phase=14 -> finished (the machine keeps run=1 and cyc=1 here)
// and any alarm attribute != 0 -> fault.
//
// The cloud never sends a complete attribute set (36..264 attributes for the same device minutes
// apart), so every field is optional: a sample only carries what the document had, and missing
// fields keep their previous value. That is also why apply() merges instead of assigning.
#pragma once
#include <stdbool.h>
#include <stdint.h>

#include "../config.h"

#ifdef __cplusplus
extern "C" {
#endif

#define WASH_U8_NA 0xFF
#define WASH_U16_NA 0xFFFF

// One cloud document's worth of fields for one drum. WASH_U8_NA / WASH_U16_NA = not present.
typedef struct {
  uint8_t run;    // runningMode
  uint8_t on;     // onOffStatus
  uint8_t door;   // doorStatus (1 = closed)
  uint8_t lock;   // doorLockStatus
  uint8_t cycle;  // laundryCycleStatus
  uint8_t phase;  // cyclePhase
  uint8_t online;
  uint16_t remain_min;  // remainingTimeHH*60 + remainingTimeMM
  uint16_t alarm;       // alarm code / alarmStatus
} wash_sample_t;

void wash_sample_clear(wash_sample_t *s);
bool wash_sample_any(const wash_sample_t *s);  // false = nothing known in this document

void wash_model_begin(void);

// Merge a sample into drum `drum` (0-based) and re-derive the state. Returns true when the
// derived state changed (the caller publishes on edges; g_st already holds the new values).
bool wash_model_apply(int drum, const wash_sample_t *s);

// 1 Hz: re-derive (remain ticking down can complete a wash without another attribute arriving)
// and refresh the aggregate the LCD shows.
void wash_model_tick(void);

uint8_t wash_model_state(int drum);
void wash_model_set_online(int drum, bool online);

#ifdef __cplusplus
}
#endif
