// See presence_sm.h. Everything here is C and touches only g_st + the event bus, so it can be
// driven equally well by the GAP callbacks (M2) and by the CLI (`present`) today.
#include "presence_sm.h"

#include <string.h>

#include "esp_timer.h"

#include "../config.h"
#include "../evt/evt.h"
#include "../net/status.h"
#include "../secrets.h"

static const char *const kNames[] = PRESENCE_MEMBERS;
static uint8_t s_count;
static uint32_t s_away_due[PRESENCE_MAX];  // 0 = no pending transition

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

static void set_state(uint8_t slot, uint8_t st) {
  if (slot >= PRESENCE_MAX) return;
  uint8_t old = g_st.pr_state[slot];
  if (old == st) return;

  g_st.pr_state[slot] = st;
  if (st == PR_ST_HOME) g_st.pr_online |= (uint8_t)(1u << slot);
  else g_st.pr_online &= (uint8_t)~(1u << slot);

  g_st.pr_events++;
  g_st.pr_last_slot = slot;
  evt_post(EVT_PR_CHANGE, slot, (int32_t)(((uint32_t)old << 8) | st), g_st.pr_name[slot]);
}

void presence_sm_init(void) {
  s_count = (uint8_t)(sizeof kNames / sizeof kNames[0]);
  if (s_count > PRESENCE_MAX) s_count = PRESENCE_MAX;
  memset(s_away_due, 0, sizeof s_away_due);
  g_st.pr_slots = s_count;
  for (uint8_t i = 0; i < PRESENCE_MAX; i++) {
    g_st.pr_state[i] = PR_ST_UNKNOWN;
    g_st.pr_name[i][0] = 0;
    if (i < s_count && kNames[i]) {
      strncpy(g_st.pr_name[i], kNames[i], sizeof g_st.pr_name[i] - 1);
      g_st.pr_name[i][sizeof g_st.pr_name[i] - 1] = 0;
    }
  }
  g_st.pr_online = 0;
  st_log("pr: %u slots", (unsigned)s_count);
}

void presence_sm_conn(uint8_t slot) {
  if (slot >= PRESENCE_MAX) return;
  s_away_due[slot] = 0;
  set_state(slot, PR_ST_HOME);
}

void presence_sm_disc(uint8_t slot) {
  if (slot >= PRESENCE_MAX) return;
  // Already away/unknown: nothing to debounce. This is what makes a repeated drop-off harmless.
  if (g_st.pr_state[slot] != PR_ST_HOME && g_st.pr_state[slot] != PR_ST_MAYBE_AWAY) return;
  set_state(slot, PR_ST_MAYBE_AWAY);
  s_away_due[slot] = now_ms() + PRESENCE_AWAY_MS;
}

void presence_sm_force(uint8_t slot, bool home) {
  if (slot >= PRESENCE_MAX) return;
  s_away_due[slot] = 0;
  set_state(slot, home ? PR_ST_HOME : PR_ST_AWAY);
}

void presence_sm_tick(void) {
  uint32_t now = now_ms();
  for (uint8_t i = 0; i < PRESENCE_MAX; i++) {
    if (!s_away_due[i]) continue;
    if ((int32_t)(now - s_away_due[i]) < 0) continue;
    s_away_due[i] = 0;
    if (g_st.pr_state[i] == PR_ST_MAYBE_AWAY) set_state(i, PR_ST_AWAY);
  }
}

uint8_t presence_sm_slots(void) { return s_count; }

const char *presence_sm_name(uint8_t slot) {
  return (slot < PRESENCE_MAX) ? g_st.pr_name[slot] : "";
}
