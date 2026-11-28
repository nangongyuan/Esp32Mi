// 巴法云 topic names and the text that goes into them.
//
// Everything here is a compile-time constant: a topic name that drifts between firmware and the
// console is the classic M1 bug (publish succeeds, 米家 shows nothing), so there is exactly one
// place to look. The 后三位 rule decides what 米家 renders the topic as: 004 = 传感器,
// 006 = 开关. Renaming the topic itself breaks that; renaming the *nickname* in the console
// does not, which is what 米家 displays.
//
// 三桶机型: one sensor + one switch topic per drum, because each drum is its own device in the
// Haier account and must be its own device in 米家. Drum order here == the calibrated NVS order
// (左桶/右桶/下桶, see 属性映射表.md §2) == the order the CLI shows.
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#include "../config.h"
#include "../net/status.h"

// --- 洗衣机: one pair per drum --------------------------------------------
// Sensor payload is capped at 60 bytes by 米家's UI and it truncates rather than wraps, so the
// drum number is deliberately first: "桶1 洗涤中，剩余32分钟" is 32 bytes.
#ifndef BEMFA_DRUM_STATE_TOPICS
#define BEMFA_DRUM_STATE_TOPICS {"miwash1s004", "miwash2s004", "miwash3s004"}
#endif
#ifndef BEMFA_DRUM_CMD_TOPICS
#define BEMFA_DRUM_CMD_TOPICS {"miwash1c006", "miwash2c006", "miwash3c006"}
#endif
#ifndef BEMFA_TOPIC_WASH_DONE
#define BEMFA_TOPIC_WASH_DONE "miwashdone006"  // switch: on when a wash finishes, off on next start
#endif

static const char *const k_bf_drum_state[HAIER_MAX_DRUMS] = BEMFA_DRUM_STATE_TOPICS;
static const char *const k_bf_drum_cmd[HAIER_MAX_DRUMS] = BEMFA_DRUM_CMD_TOPICS;

// --- presence -------------------------------------------------------------
// One sensor topic per member, in the same order as PRESENCE_MEMBERS. Keep the two lists in
// step: the slot index is the only thing joining a phone, its topic and its LCD row.
#ifndef BEMFA_MEMBER_TOPICS
#define BEMFA_MEMBER_TOPICS {"mihomeme004", "mihomewife004", "mihomekid004"}
#endif

static const char *const k_bf_member_topic[PRESENCE_MAX] = BEMFA_MEMBER_TOPICS;

static inline void bf_text_wash(char *o, size_t n, int drum, uint8_t state, uint16_t remain_min,
                                uint16_t fault) {
  switch (state) {
    case WASH_RUN:
      if (remain_min) snprintf(o, n, "桶%d 洗涤中，剩余%u分钟", drum + 1, (unsigned)remain_min);
      else snprintf(o, n, "桶%d 洗涤中", drum + 1);
      break;
    case WASH_PAUSE:
      if (remain_min) snprintf(o, n, "桶%d 已暂停，剩余%u分钟", drum + 1, (unsigned)remain_min);
      else snprintf(o, n, "桶%d 已暂停", drum + 1);
      break;
    case WASH_DONE: snprintf(o, n, "桶%d 洗涤完成", drum + 1); break;
    case WASH_FAULT: snprintf(o, n, "桶%d 故障(%u)", drum + 1, (unsigned)fault); break;
    case WASH_OFF: snprintf(o, n, "桶%d 关机", drum + 1); break;
    default: snprintf(o, n, "未连接"); break;  // unknown/offline: the link, not one drum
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
