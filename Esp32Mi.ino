// Esp32Mi - one ESP32-S3 doing two jobs for the same house:
//   1. 海尔洗衣机 -> 巴法云 -> 米家/小爱   (Haier cloud protocol ported from banto6/haier)
//   2. 家庭成员 BLE presence -> 巴法云 -> 米家  (the board is a HOGP peripheral phones re-join)
//
// Everything is local: no gateway process, no VPS. The board talks to haier.net (WSS) and
// bemfa.com:9501 (MQTT) and nothing else.
//
// Where the build stands:
//   M0 skeleton   - shared status snapshot, event bus, serial CLI, four-page panel, Wi-Fi+SNTP
//   M1 巴法云      - MQTT session, topics, 米家 downlink, state uplink
//   M1.5 presence - the home/away state machine, drivable from the CLI
//   M2 BLE        - HOGP peripheral + bond persistence: a phone that reconnects IS "home"
//   M3/M4 haier   - login/sign/WSS + wash state and control (not started)
// The two feature paths announce themselves on the LOG page as they come up.
#include <Arduino.h>
#include <esp_heap_caps.h>
#include <esp_mac.h>
#include <esp_system.h>
#include <esp_task_wdt.h>
#include <soc/rtc_cntl_reg.h>  // RTC_CNTL_FORCE_DOWNLOAD_BOOT: reboot into the ROM without a key
#include <string.h>

#include "src/bemfa/bemfa_mqtt.h"
#include "src/bemfa/bemfa_topics.h"
#include "src/cli/cli.h"
#include "src/config.h"
#include "src/evt/evt.h"
#include "src/haier/haier_client.h"
#include "src/haier/haier_token.h"
#include "src/net/status.h"
#include "src/net/wifi_sta.h"
#include "src/power.h"
#include "src/presence/ble_presence.h"
#include "src/presence/presence_sm.h"
#include "src/secrets.h"
#include "src/ui/lcd.h"
#include "src/ui/led.h"

// ------------------------------------------------------------------ plumbing
static void app_log(const char *fmt, ...) {
  char buf[96];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof buf, fmt, ap);
  va_end(ap);
  st_log("%s", buf);
  Serial.printf("[mi] %s\n", buf);
}

static const char *reset_reason(void) {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "power-on";
    case ESP_RST_BROWNOUT: return "brownout";
    case ESP_RST_TASK_WDT:
    case ESP_RST_INT_WDT:
    case ESP_RST_WDT: return "watchdog";
    case ESP_RST_PANIC: return "crash";
    case ESP_RST_SW: return "software";
    case ESP_RST_USB: return "usb";
    default: return "other";
  }
}

// ------------------------------------------------------------------ 巴法云 uplink
// The wash sensor is a state topic, so it is published on an edge only: 米家 shows the text and
// a reconnect re-asserts it. Both are cheap (a queue push), so this runs from loop()/handler.
static uint8_t s_pub_wash = 0xFF;
static uint16_t s_pub_remain = 0xFFFF;

static void pub_wash(bool force) {
  if (!force && g_st.wash_state == s_pub_wash && g_st.wash_remain_min == s_pub_remain) return;
  s_pub_wash = g_st.wash_state;
  s_pub_remain = g_st.wash_remain_min;
  char buf[64];
  bf_text_wash(buf, sizeof buf, g_st.wash_state, g_st.wash_remain_min, g_st.wash_fault);
  if (force) bemfa_publish(BEMFA_TOPIC_WASH_STATE, buf);
  else bemfa_publish_soon(BEMFA_TOPIC_WASH_STATE, buf);
}

static uint8_t s_pub_pr[PRESENCE_MAX] = {0xFF, 0xFF, 0xFF};

static void pub_presence(uint8_t slot, bool force) {
  if (slot >= PRESENCE_MAX) return;
  uint8_t st = g_st.pr_state[slot];
  if (!force && st == s_pub_pr[slot]) return;
  s_pub_pr[slot] = st;
  if (st == PR_ST_UNKNOWN) return;  // nothing is known yet: better silent than wrong in 米家
  const char *topic = k_bf_member_topic[slot];
  if (!topic) return;
  if (force) bemfa_publish(topic, bf_text_presence(st));
  else bemfa_publish_soon(topic, bf_text_presence(st));
}

// One full snapshot, queued on every (re)connect: 米家 keeps showing the last value, so after a
// board reboot the state has to be pushed again rather than waited for.
static void pub_snapshot(void) {
  s_pub_wash = 0xFF;
  pub_wash(true);
  for (uint8_t i = 0; i < g_st.pr_slots && i < PRESENCE_MAX; i++) {
    s_pub_pr[i] = 0xFF;
    pub_presence(i, true);
  }
}

static const char *pr_word(uint8_t st) {
  switch (st) {
    case PR_ST_HOME: return "home";
    case PR_ST_MAYBE_AWAY: return "maybe";
    case PR_ST_AWAY: return "away";
    default: return "unknown";
  }
}

static const char *token_name(uint8_t s) {
  switch (s) {
    case 1: return "loading";
    case 2: return "ready";
    case 3: return "refreshing";
    case 4: return "failed";
    default: return "none";
  }
}

// 米家 -> board. `text` is "topic=msg", e->a bit0 is the MQTT retain flag: a retained command is
// the *old* switch position replayed at subscribe time, and acting on it would start a wash at
// every boot, so it is logged and ignored.
static void on_bf_msg(const evt_t *e) {
  const char *eq = strchr(e->text, '=');
  if (!eq) return;
  char topic[24];
  size_t n = (size_t)(eq - e->text);
  if (n >= sizeof topic) n = sizeof topic - 1;
  memcpy(topic, e->text, n);
  topic[n] = 0;
  const char *msg = eq + 1;

  if (!strcmp(topic, BEMFA_TOPIC_WASH_CMD)) {
    if (e->a & 1) {
      app_log("bf: retained cmd %s ignored", msg);
      return;
    }
    if (bf_msg_is_on(msg)) app_log("bf: wash on requested (M4 wires the cloud command)");
    else if (bf_msg_is_off(msg)) app_log("bf: wash off requested (M4 wires the cloud command)");
    else app_log("bf: wash cmd ?%.20s", msg);
    // M1 has no cloud control yet; answer on the sensor topic so 米家 does not look dead.
    bemfa_publish_soon(BEMFA_TOPIC_WASH_STATE, "指令已收到，海尔接入中");
  } else {
    app_log("bf: rx %.24s=%.16s", topic, msg);
  }
}

// All event handling happens here, on loopTask, never inside a stack callback. Modules are
// added to this switch as their milestone lands; anything not handled is already accounted for
// in the shared g_st snapshot, which is why this can stay small.
static void on_event(const evt_t *e) {
  switch (e->type) {
    case EVT_NET_UP:
      app_log("evt: net up %s", e->text);
      break;
    case EVT_NET_DOWN:
      app_log("evt: net down");
      break;
    case EVT_TIME_SYNCED:
      app_log("evt: clock synced");
      break;
    case EVT_BF_UP:
      app_log("evt: bemfa up, %d sub", bemfa_sub_count());
      pub_snapshot();
      break;
    case EVT_BF_DOWN:
      app_log("evt: bemfa down (%ld)", (long)e->a);
      break;
    case EVT_BF_MSG:
      on_bf_msg(e);
      break;
    case EVT_PR_CHANGE: {
      uint8_t slot = (uint8_t)e->a;
      uint8_t old = (uint8_t)((uint32_t)e->b >> 8), cur = (uint8_t)((uint32_t)e->b & 0xFF);
      app_log("pr: %s %s->%s", g_st.pr_name[slot], pr_word(old), pr_word(cur));
      pub_presence(slot, false);
      break;
    }
    case EVT_HR_TOKEN:
      app_log("evt: haier token %s", e->text[0] ? e->text : token_name(e->a));
      break;
    // BLE is only the sensor: the decision (debounce, edge) stays in presence_sm, which is
    // also what the CLI drives, so both paths are provably the same code.
    case EVT_PR_CONN:
      presence_sm_conn((uint8_t)e->a);
      break;
    case EVT_PR_DISC:
      presence_sm_disc((uint8_t)e->a);
      break;
    case EVT_CMD:
      if (e->a == 1) ble_presence_pair_window((uint32_t)e->b);
      break;
    case EVT_TICK:
      pub_wash(false);        // 1 s edge check; nothing happens unless the state moved
      presence_sm_tick();     // expires the 75 s away debounce
      break;
    default:
      break;
  }
}

// BOOT: tap = next page, hold 2-3 s = open the BLE pairing window (M2), hold >= 3 s = reboot
// into the ROM so the board can be flashed without reaching for the power key.
//
// The action fires on *release*, so a press can always be abandoned - which is why the hold has
// to be drawn while it happens (lcd_hold paints a bar with a mark at each threshold).
static void boot_button_tick(void) {
  static bool was_high = true;
  static uint32_t down_ms;
  bool high = digitalRead(PIN_BOOT);
  uint32_t now = millis();

  if (!high && was_high) {
    down_ms = now;
    lcd_activity();
  }
  if (!high) {
    uint32_t held = now - down_ms;
    lcd_hold(held > 60000 ? 60000 : (uint16_t)held);
    was_high = high;
    return;
  }
  if (!was_high) {
    uint32_t held = now - down_ms;
    lcd_hold(0);
    lcd_activity();
    if (held < 1000) {
      lcd_next_page();
    } else if (held < 3000) {
      evt_post(EVT_CMD, 1 /*cmd_pair_window*/, (int32_t)PRESENCE_PAIR_WINDOW_MS, nullptr);
      app_log("boot: pairing window requested");
    } else {
      lcd_splash("download mode", "release the key");
      delay(150);  // let the panel push finish and the log line land before the chip resets
      REG_SET_BIT(RTC_CNTL_OPTION1_REG, RTC_CNTL_FORCE_DOWNLOAD_BOOT);
      esp_restart();
    }
  }
  was_high = high;
}

// ------------------------------------------------------------------ setup / loop
void setup(void) {
  Serial.begin(115200);
  st_init();
  g_st.reset_reason = reset_reason();

  lcd_begin();
  lcd_splash(DEVICE_NAME, "haier + presence");

  evt_init();
  evt_set_handler(on_event);
  presence_sm_init();  // names + slot table; the BLE side (M2) only feeds conn/disc into it

  st_log("boot: %s", g_st.reset_reason);
  // The CDC banner is the only output the firmware produces on its own: without it a monitor
  // attached to the port looks dead even though everything is fine.
  Serial.printf("\n[boot] Esp32Mi %s  reset=%s  flash=%uK psram=%uK\n", DEVICE_NAME, g_st.reset_reason,
                (unsigned)(ESP.getFlashChipSize() / 1024), (unsigned)(ESP.getPsramSize() / 1024));

  net_begin();
  power_begin();
  led_begin();
  cli_begin();
  bemfa_begin();  // waits for Wi-Fi internally; starts its own task on core 0

  // Haier token machine + REST client: tasks on core 0, both gated on Wi-Fi + SNTP internally
  // (a signature with a stale clock only earns a 403 and looks hostile to the server).
  haier_token_begin();
  haier_cl_begin();

  // BLE last: it is the biggest single consumer of internal heap, and the Wi-Fi join above is
  // what the memory budget was measured with. The call blocks for at most 2 s waiting for the
  // host to sync, so the LOG page and the console are up before it finishes.
  ble_presence_begin(PRESENCE_NAME);

  esp_task_wdt_config_t wdt = {.timeout_ms = 8000, .idle_core_mask = 0, .trigger_panic = true};
  esp_task_wdt_reconfigure(&wdt);
  esp_task_wdt_add(NULL);

  pinMode(PIN_BOOT, INPUT_PULLUP);

  app_log("heap %luk internal, psram %luk", (unsigned long)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024),
          (unsigned long)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024));
}

void loop(void) {
  esp_task_wdt_reset();

  net_tick();
  st_tick();
  power_tick();
  bemfa_tick();
  haier_token_tick();
  ble_presence_tick();
  boot_button_tick();
  cli_tick();
  evt_dispatch();
  lcd_tick();
  led_tick();

  // One housekeeping tick per second, on the bus like everything else: modules that need a
  // periodic nudge (token refresh deadlines, presence debounce, Bemfa ping) hang off this.
  static uint32_t last_tick;
  uint32_t now = millis();
  if (now - last_tick >= 1000) {
    last_tick = now;
    evt_post(EVT_TICK, (int32_t)g_st.uptime_s, 0, nullptr);
  }

  delay(5);
}
