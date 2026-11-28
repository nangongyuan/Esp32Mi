// One place where every module publishes what it is doing: the LCD pages and the serial CLI
// both read this snapshot, and st_log() lines land in a small ring the LOG page shows.
// Plain C (no Arduino headers) so C modules can write to it directly. Single writer per field,
// many readers: no lock, and no field is ever "torn" because everything is <= 32 bit or a
// char array written whole.
#pragma once
#include <stdbool.h>
#include <stdint.h>

#include "../config.h"

#ifdef __cplusplus
extern "C" {
#endif

// One drum's last known attributes. 0xFF / 0xFFFF = "this document did not carry the field"
// (the shadow service returns a different attribute subset on every call, see 属性映射表.md §9).
// Single writer per field, many readers - same rule as the rest of st_t.
typedef struct {
  uint8_t state;     // WASH_* (derived, see haier_model.c)
  uint8_t online;    // 0 offline / 1 online / 2 unknown yet
  uint8_t run;       // runningMode: 1 running, 2 not turning, 0 rare
  uint8_t cycle;     // laundryCycleStatus: program loaded/running
  uint8_t phase;     // cyclePhase: 0/3/5/6/7/11/14
  uint8_t door;      // doorStatus: 1 = closed
  uint8_t lock;      // doorLockStatus
  uint16_t remain_min;  // remainingTimeHH*60 + remainingTimeMM
  uint16_t fault;       // alarm code, 0 = none
  uint32_t up_ms;       // millis() of the last attribute update (0 = never)
  uint32_t edges;       // state changes for this drum
} wash_drum_t;

typedef struct {
  // --- Wi-Fi (net/wifi_sta.cpp)
  bool wifi_up;
  char ip[16];
  int8_t rssi;
  uint8_t channel;
  char ssid[33];
  uint32_t wifi_connects;  // successful joins since boot
  uint32_t wifi_drops;     // disconnects since boot
  bool time_synced;        // SNTP done: the Haier sign is worthless before this

  // --- 巴法云 (bemfa/bemfa_tcp.c)
  bool bf_up;
  char bf_state[12];       // idle / conn / up / backoff
  uint32_t bf_connects;    // successful TCP sessions since boot
  uint32_t bf_drops;       // sessions lost since boot
  uint32_t bf_pubs;        // cmd=2 publishes sent
  uint32_t bf_recv;        // cmd=2 frames received from the cloud
  uint32_t bf_ping_ms;     // last ping round trip, 0 = not measured yet
  uint32_t bf_last_tx_ms;  // millis of the last successful publish
  uint32_t bf_drop_merge;  // publishes skipped by the 500 ms merge window
  char bf_last[48];        // last downlink "topic=msg", "" = none yet

  // --- 海尔 token (haier/haier_token.c)
  uint8_t hr_token;         // 0 none / 1 loading / 2 ready / 3 refreshing / 4 failed
  char hr_token_state[12];  // boot / login / ready / refresh / backoff
  uint32_t hr_logins;       // successful logins since boot
  uint32_t hr_fails;        // failed login/refresh attempts
  int16_t hr_last_code;     // last HTTP status (0 = none)
  uint32_t hr_expire_s;     // seconds until the access token expires, 0 = unknown
  char hr_user[24];         // account used for login (from NVS; "" = secrets.h / none)
  uint8_t wash_drums;       // drums found by the last discovery (0..HAIER_MAX_DRUMS)

  // --- 海尔 WSS (haier/haier_gw.c)
  bool hr_ws_up;
  char hr_ws_state[12];  // idle / conn / up / backoff
  uint32_t hr_ws_connects;
  uint32_t hr_ws_drops;
  uint32_t hr_msgs;      // GenMsgDown frames decoded
  uint32_t hr_msgs_err;  // frames that failed to decode
  uint32_t hr_last_msg_ms;

  // --- wash state (haier/haier_model.c) -------------------------------------
  // M4 is per drum: each drum owns its own topic and its own state machine. The three scalars
  // below stay as the *aggregate* the LCD shows ("the most interesting drum"), so the panel code
  // did not have to learn about drums.
  uint8_t wash_state;      // WASH_UNKNOWN/OFF/RUN/PAUSE/DONE/FAULT (aggregate, for the LCD)
  uint16_t wash_remain_min;
  uint16_t wash_fault;     // 0 = none
  uint32_t wash_updates;   // state edges published to Bemfa (all drums)
  uint32_t wash_last_ms;

  wash_drum_t wash[HAIER_MAX_DRUMS];  // declared above (order: physical drum 1..3)

  // --- presence (presence/ble_presence.cpp, presence_sm.c)
  uint8_t pr_slots;                 // configured member count (<= PRESENCE_MAX)
  uint8_t pr_online;                // bitmask of members currently connected
  uint8_t pr_state[PRESENCE_MAX];   // PR_ST_UNKNOWN/HOME/MAYBE_AWAY/AWAY
  int8_t pr_rssi[PRESENCE_MAX];     // last RSSI per member, 0 = unknown
  char pr_name[PRESENCE_MAX][12];   // member name, ASCII (topic suffix + LCD label)
  uint8_t pr_bonds;                 // bonds in NVS: 0 = never paired
  uint32_t pr_conns;                // GAP connects since boot
  uint32_t pr_discs;                // GAP disconnects since boot
  uint32_t pr_events;               // presence edges published to Bemfa
  uint32_t pr_adv;                  // advertising re-arms (diagnostic)
  char pr_adv_state[12];            // adv / conn / pair / off
  bool pr_pair_window;
  uint16_t pr_pair_left_s;
  uint8_t pr_last_slot;             // slot of the last GAP event, 0xFF = none
  uint32_t pr_sm_ticks;             // state machine evaluations (diagnostic)

  // --- power (power.cpp)
  uint16_t vbat_mv;
  uint8_t batt_pct;
  bool charging;

  // --- system
  uint32_t uptime_s;
  uint32_t heap_free;  // internal heap
  uint32_t heap_min;   // lowest internal heap since boot
  uint32_t psram_free;
  const char *reset_reason;
  const char *crash_log;  // last line written before the previous reboot (RTC), "" if none
  uint32_t evt_drops;     // events dropped because the queue was full
} st_t;

// wash_state values. Order is used by the LCD palette, keep it.
#define WASH_UNKNOWN 0
#define WASH_OFF 1
#define WASH_RUN 2
#define WASH_PAUSE 3
#define WASH_DONE 4
#define WASH_FAULT 5

// pr_state values.
#define PR_ST_UNKNOWN 0
#define PR_ST_HOME 1
#define PR_ST_MAYBE_AWAY 2
#define PR_ST_AWAY 3

extern st_t g_st;

void st_init(void);
void st_tick(void);                 // uptime, heap; call from loop()
void st_log(const char *fmt, ...);  // appends to the LCD ring (does not print to serial)

int st_log_count(void);
const char *st_log_line(int i);

#ifdef __cplusplus
}
#endif
