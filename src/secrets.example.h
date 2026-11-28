// Copy to secrets.h and fill in. secrets.h is git-ignored: it holds the Wi-Fi password, the
// Bemfa private key and the Haier account. Everything is compile-time on purpose - one binary
// per deployment is easier to reason about than a config portal.
#pragma once

// ---------------------------------------------------------------- Wi-Fi profiles
// A = phone hotspot (bench testing away from home), B = home router. An empty SSID disables a
// slot. The ESP32-S3 radio is 2.4 GHz only, so a 5 GHz-only SSID is simply invisible.
#define WIFI_SSID_A ""
#define WIFI_PASS_A ""
#define WIFI_SSID_B "your-2.4g-ssid"
#define WIFI_PASS_B "your-password"
#define WIFI_START_PROFILE 1  // 1 = B first, 0 = A first

// ---------------------------------------------------------------- identity
#define DEVICE_NAME "Esp32Mi"

// ---------------------------------------------------------------- 巴法云 (Bemfa, MQTT)
// Private key of the account: log in at cloud.bemfa.com, the console home page shows
// 「用户私钥」(32 hex chars) - that is the UID, and it is also the MQTT client id.
//
// The topics must exist before the board first publishes, and they must be created as MQTT
// (type=1) topics. The last three characters decide what 米家 renders them as: 004 = 传感器,
// 006 = 开关 (001 is a 插座, not a switch - a common mix-up). The names themselves live in
// src/bemfa/bemfa_topics.h; override them there if the console already has other names.
#define BEMFA_UID "00000000000000000000000000000000"

// ---------------------------------------------------------------- 海尔智家
// The account the washing machine is bound to. Login is plain JSON + SHA256 sign, no captcha
// while the account is not flagged; a flagged account has to be cleared in the Haier app first.
#define HAIER_USER "13800000000"
#define HAIER_PASS "your-password"

// ---------------------------------------------------------------- presence members
// One Bemfa topic per member: mihome<name>004. ASCII only: the name is both the topic suffix and
// what the LCD shows, and the panel font has no CJK glyphs. Order is the slot order.
#define PRESENCE_MEMBERS {"me", "wife", "kid"}
