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

// --- 小爱语音的测试灯 ------------------------------------------------------
// 后三位 002 = 灯, so 米家/小爱 render it as a lamp and speak plain on/off. This is the only
// downlink path that actually works end to end (the fake BLE sensor is uplink-only), so the
// topic stays around as the regression test for "小爱 -> 巴法云 -> 板子".
// 注意：巴法云把「这个主题有没有订阅者」当作在线状态；不订阅就永远回"设备不在线"，
// 指令连下发都到不了。kSubs 里必须有它（2026-12-11 实测确认）。
#ifndef BEMFA_TOPIC_TESTLAMP
#define BEMFA_TOPIC_TESTLAMP "mitestlamp002"
#endif

// --- presence -------------------------------------------------------------
// One sensor topic per member, in the same order as PRESENCE_MEMBERS. Keep the two lists in
// step: the slot index is the only thing joining a phone, its topic and its LCD row.
#ifndef BEMFA_MEMBER_TOPICS
#define BEMFA_MEMBER_TOPICS {"mihomeme004", "mihomewife004", "mihomekid004"}
#endif

static const char *const k_bf_member_topic[PRESENCE_MAX] = BEMFA_MEMBER_TOPICS;

// --- 米家 004 传感器的消息格式 -------------------------------------------
// 米家只解析 "#温度#湿度#开关#" 这三个数值位（见 cloud.bemfa.com/docs/src/speaker_mi.html），
// 自由文本（"桶1 洗涤中，剩余32分钟"）会被丢弃 —— 2026-11-29 实测：这么发时米家把整个设备
// 过滤掉，绑定页能看到设备、点同步提示成功，但设备不入库，小爱也只回"好呀"不下发。
// 现在把剩余分钟放进温度位（0-99），开关位表示"是否在洗"；文本状态在局域网网页里看。
static inline void bf_text_wash(char *o, size_t n, int drum, uint8_t state, uint16_t remain_min,
                                uint16_t fault) {
  (void)drum;
  (void)fault;
  bool running = (state == WASH_RUN || state == WASH_PAUSE);
  unsigned mins = running ? (remain_min > 99 ? 99 : remain_min) : 0;
  snprintf(o, n, "#%u##%s", mins, running ? "on" : "off");
}

static inline const char *bf_text_presence(uint8_t st) {
  return st == PR_ST_HOME ? "##on" : "##off";
}

// 米家 switch topics speak exactly on/off, nothing else.
static inline bool bf_msg_is_on(const char *m) { return m && (m[0] == 'o' && m[1] == 'n' && !m[2]); }
static inline bool bf_msg_is_off(const char *m) { return m && (m[0] == 'o' && m[1] == 'f' && m[2] == 'f' && !m[3]); }
