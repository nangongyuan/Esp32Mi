// 巴法云 topic names and the text that goes into them.
//
// Everything here is a compile-time constant: a topic name that drifts between firmware and the
// console is the classic M1 bug (publish succeeds, 米家 shows nothing), so there is exactly one
// place to look. The 后三位 rule decides what 米家 renders the topic as: 004 = 传感器,
// 006 = 开关. Renaming the topic itself breaks that; renaming the *nickname* in the console
// does not, which is what 米家 displays.
#pragma once
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#include "../config.h"
#include "../net/status.h"

// --- 洗衣机 ---------------------------------------------------------------
#ifndef BEMFA_TOPIC_WASH_STATE
#define BEMFA_TOPIC_WASH_STATE "miwash004"  // sensor: "洗涤中，剩余32分钟"
#endif
#ifndef BEMFA_TOPIC_WASH_CMD
#define BEMFA_TOPIC_WASH_CMD "miwash006"  // switch: 米家 -> us, on = start / off = pause
#endif
#ifndef BEMFA_TOPIC_WASH_DONE
#define BEMFA_TOPIC_WASH_DONE "miwashdone006"  // switch: pulse on when a wash finishes
#endif

// --- presence -------------------------------------------------------------
// One sensor topic per member, in the same order as PRESENCE_MEMBERS. Keep the two lists in
// step: the slot index is the only thing joining a phone, its topic and its LCD row.
#ifndef BEMFA_MEMBER_TOPICS
#define BEMFA_MEMBER_TOPICS {"mihomeme004", "mihomewife004", "mihomekid004"}
#endif

static const char *const k_bf_member_topic[PRESENCE_MAX] = BEMFA_MEMBER_TOPICS;

// Sensor payloads are capped at 60 bytes by 米家's UI, and it truncates rather than wraps, so
// every string below is deliberately short and front-loaded: the part that matters comes first.
static inline void bf_text_wash(char *o, size_t n, uint8_t state, uint16_t remain_min, uint16_t fault) {
  switch (state) {
    case WASH_RUN:
      if (remain_min) snprintf(o, n, "洗涤中，剩余%u分钟", (unsigned)remain_min);
      else snprintf(o, n, "洗涤中");
      break;
    case WASH_PAUSE:
      if (remain_min) snprintf(o, n, "已暂停，剩余%u分钟", (unsigned)remain_min);
      else snprintf(o, n, "已暂停");
      break;
    case WASH_DONE: snprintf(o, n, "洗涤完成"); break;
    case WASH_FAULT: snprintf(o, n, "故障(%u)", (unsigned)fault); break;
    case WASH_OFF: snprintf(o, n, "关机"); break;
    default: snprintf(o, n, "未连接"); break;
  }
}

static inline const char *bf_text_presence(uint8_t st) {
  switch (st) {
    case PR_ST_HOME: return "在家";
    case PR_ST_AWAY: return "离家";
    case PR_ST_MAYBE_AWAY: return "可能离家";
    default: return "未知";
  }
}

// 米家 switch topics speak exactly on/off, nothing else.
static inline bool bf_msg_is_on(const char *m) { return m && (m[0] == 'o' && m[1] == 'n' && !m[2]); }
static inline bool bf_msg_is_off(const char *m) { return m && (m[0] == 'o' && m[1] == 'f' && m[2] == 'f' && !m[3]); }
