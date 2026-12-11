// Serial command channel (115200, USB CDC). This is the board-side acceptance tool for every
// milestone: each milestone's checklist is a handful of commands here, printed as plain
// key=value lines so a capture can be diffed against the previous run.
//
// Nothing here is re-entrant with loop(): commands run from loopTask on the next tick, so a
// command that talks to the network only enqueues an EVT_CMD and the owning module acts on it.
#include <Arduino.h>
#include <esp_heap_caps.h>
#include <esp_system.h>
#include "freertos/task.h"
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../bemfa/bemfa_mqtt.h"
#include "../bemfa/bemfa_topics.h"
#include "../config.h"
#include "../evt/evt.h"
#include "../haier/haier_client.h"
#include "../haier/haier_cmd.h"
#include "../haier/haier_gw.h"
#include "../haier/haier_model.h"
#include "../haier/haier_sign.h"
#include "../haier/haier_token.h"
#include "../net/status.h"
#include "../mijia/mijia.h"
#include "../presence/ble_presence.h"
#include "../presence/nvs_bond_store.h"
#include "../presence/presence_sm.h"
#include "../secrets.h"
#include "../ui/led.h"
#include "../ui/lcd.h"
#include "cli.h"

#define LINE_CAP 128
#define CLI_ARG_MAX 6

static char s_line[LINE_CAP];
static int s_len;
static bool s_echo = true;

static void out(const char *fmt, ...) {
  char buf[160];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof buf, fmt, ap);
  va_end(ap);
  Serial.println(buf);
}

// ---------------------------------------------------------------- helpers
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

static const char *wash_name(uint8_t s) {
  switch (s) {
    case WASH_OFF: return "off";
    case WASH_RUN: return "run";
    case WASH_PAUSE: return "pause";
    case WASH_DONE: return "done";
    case WASH_FAULT: return "fault";
    default: return "unknown";
  }
}

static const char *pr_name_of(uint8_t s) {
  switch (s) {
    case PR_ST_HOME: return "home";
    case PR_ST_MAYBE_AWAY: return "maybe-away";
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

// ---------------------------------------------------------------- commands
static void cmd_status(void) {
  out("== system");
  out("loop_stack_free=%lu", (unsigned long)uxTaskGetStackHighWaterMark(NULL));
  out("uptime_s=%lu heap=%lu heap_min=%lu psram=%lu evt_drop=%lu", (unsigned long)g_st.uptime_s,
      (unsigned long)g_st.heap_free, (unsigned long)g_st.heap_min, (unsigned long)g_st.psram_free,
      (unsigned long)g_st.evt_drops);
  out("boot=%s crash=%s", reset_reason(), g_st.crash_log[0] ? g_st.crash_log : "-");
  out("== net");
  out("wifi=%d ssid=%s ip=%s rssi=%d ch=%u ntp=%d conn=%lu drop=%lu", g_st.wifi_up ? 1 : 0,
      g_st.ssid, g_st.ip, (int)g_st.rssi, (unsigned)g_st.channel, g_st.time_synced ? 1 : 0,
      (unsigned long)g_st.wifi_connects, (unsigned long)g_st.wifi_drops);
  out("bemfa=%d state=%s conn=%lu drop=%lu pub=%lu recv=%lu ping=%lums", g_st.bf_up ? 1 : 0,
      g_st.bf_state, (unsigned long)g_st.bf_connects, (unsigned long)g_st.bf_drops,
      (unsigned long)g_st.bf_pubs, (unsigned long)g_st.bf_recv, (unsigned long)g_st.bf_ping_ms);
  out("bf_last=%s merge_drop=%lu", g_st.bf_last[0] ? g_st.bf_last : "-",
      (unsigned long)g_st.bf_drop_merge);
  out("== haier");
  char acct[24] = "";
  bool acct_pass = false;
  bool acct_nvs = haier_account_get(acct, sizeof acct, &acct_pass);
  if (!acct_nvs) snprintf(acct, sizeof acct, "%s", HAIER_USER[0] ? HAIER_USER : "-");
  out("token=%s logins=%lu fails=%lu http=%d exp=%lus", token_name(g_st.hr_token),
      (unsigned long)g_st.hr_logins, (unsigned long)g_st.hr_fails, (int)g_st.hr_last_code,
      (unsigned long)g_st.hr_expire_s);
  out("acct=%s pass=%s", acct, acct_nvs ? (acct_pass ? "nvs" : "missing")
                                        : (HAIER_PASS[0] ? "secrets.h" : "missing"));
  out("wash_dev=%s drums=%d", haier_cl_wash_id()[0] ? haier_cl_wash_id() : "-",
      haier_cl_drums());
  for (int i = 0; i < haier_cl_drums(); i++)
    out("  drum%d %-14s %s", i + 1, haier_cl_drum_name(i), haier_cl_drum_id(i));
  out("ws=%d state=%s conn=%lu drop=%lu msg=%lu err=%lu", g_st.hr_ws_up ? 1 : 0, g_st.hr_ws_state,
      (unsigned long)g_st.hr_ws_connects, (unsigned long)g_st.hr_ws_drops,
      (unsigned long)g_st.hr_msgs, (unsigned long)g_st.hr_msgs_err);
  out("wash=%s remain=%umin fault=%u updates=%lu", wash_name(g_st.wash_state),
      (unsigned)g_st.wash_remain_min, (unsigned)g_st.wash_fault,
      (unsigned long)g_st.wash_updates);
  out("== presence");
  out("slots=%u online=0x%02x bonds=%u conn=%lu disc=%lu evt=%lu adv=%lu sm=%lu", (unsigned)g_st.pr_slots,
      (unsigned)g_st.pr_online, (unsigned)g_st.pr_bonds, (unsigned long)g_st.pr_conns,
      (unsigned long)g_st.pr_discs, (unsigned long)g_st.pr_events, (unsigned long)g_st.pr_adv,
      (unsigned long)g_st.pr_sm_ticks);
  for (int i = 0; i < g_st.pr_slots && i < PRESENCE_MAX; i++)
    out("  slot%d %-10s %-10s rssi=%d online=%d", i, g_st.pr_name[i], pr_name_of(g_st.pr_state[i]),
        (int)g_st.pr_rssi[i], (g_st.pr_online >> i) & 1);
  out("pair_window=%d left=%us adv=%s", g_st.pr_pair_window ? 1 : 0, (unsigned)g_st.pr_pair_left_s,
      g_st.pr_adv_state);
}

static void cmd_heap(void) {
  size_t int_free = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
  size_t int_min = heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL);
  size_t int_blk = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL);
  size_t dma_blk = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
  size_t ps_free = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
  size_t ps_blk = heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM);
  size_t total = heap_caps_get_total_size(MALLOC_CAP_INTERNAL);
  out("internal total=%lu free=%lu min=%lu largest=%lu dma_largest=%lu (%.0f%% used)",
      (unsigned long)total, (unsigned long)int_free, (unsigned long)int_min, (unsigned long)int_blk,
      (unsigned long)dma_blk, total ? 100.0 * (double)(total - int_free) / (double)total : 0.0);
  out("psram free=%lu largest=%lu", (unsigned long)ps_free, (unsigned long)ps_blk);
  out("stacks: loop=%u words", (unsigned)uxTaskGetStackHighWaterMark(NULL));
}

static void cmd_log(int n) {
  int have = st_log_count();
  if (n <= 0 || n > have) n = have;
  for (int i = have - n; i < have; i++) out("  %s", st_log_line(i));
}

static void cmd_slots(void) {
  out("slots=%u bonds=%u online=0x%02x", (unsigned)g_st.pr_slots, (unsigned)g_st.pr_bonds,
      (unsigned)g_st.pr_online);
  for (int i = 0; i < PRESENCE_MAX; i++)
    out("  %d: name=%-10s state=%-10s online=%d rssi=%d", i,
        i < g_st.pr_slots ? g_st.pr_name[i] : "-",
        i < g_st.pr_slots ? pr_name_of(g_st.pr_state[i]) : "-", (g_st.pr_online >> i) & 1,
        (int)g_st.pr_rssi[i]);
}

// Everything you need to answer "why did my phone not reconnect": how many bonds the NVS copy
// holds, which physical address sits in which member slot, and whether the link is up right now.
static void cmd_bonds(void) {
  char addrs[PRESENCE_MAX][21];
  int n = nvs_bond_store_list(addrs, PRESENCE_MAX);
  out("bonds=%u peers=%d window=%d left=%us adv=%s", (unsigned)g_st.pr_bonds, n,
      g_st.pr_pair_window ? 1 : 0, (unsigned)g_st.pr_pair_left_s, g_st.pr_adv_state);
  for (int i = 0; i < n; i++) out("  peer %d: %s", i, addrs[i]);
  for (int i = 0; i < PRESENCE_MAX; i++) {
    char a[24] = "";
    ble_presence_slot_desc((uint8_t)i, a, sizeof a);
    out("  slot%d %-10s addr=%-12s online=%d state=%s", i,
        i < g_st.pr_slots ? g_st.pr_name[i] : "-", a[0] ? a : "-",
        ble_presence_connected((uint8_t)i) ? 1 : 0, pr_name_of(g_st.pr_state[i]));
  }
}

static void cmd_help(void) {
  out("status            snapshot of every module");
  out("heap              internal/psram sizes and watermarks");
  out("log [n]           last n log-ring lines");
  out("evt               event queue depth and drops");
  out("rot [0-3]         panel orientation, saved in nvs");
  out("page [0-3]        jump to a panel page (+ screen on/dim/off)");
  out("led [off|on|pwm n|auto|chg n]  force the status led / charger led (identify)");
  out("lamp [on|off|auto] the 小爱 test lamp (WS2812 takeover)");
  out("bonds             bonds, member slots, live links");
  out("slots             presence member slots");
  out("pair [secs]       open the pairing window (default 120 s)");
  out("unpair <n>        clear member slot n's bond");
  out("bind <n>          bind the last connected phone to slot n");
  out("forget            drop every bond and slot");
  out("drop              cut the live BLE links (bond kept)");
  out("radio [on|off]    diagnostic: hold advertising down so a phone cannot return");
  out("present <n> <0|1> force a member away/home (drives the same state machine)");
  out("haier acct <u> <p>  save account to nvs (no rebuild) (M3)");
  out("haier acct        show which account the login would use");
  out("haier acctclear   forget the nvs account         (M3)");
  out("haier login       force a login                (M3)");
  out("haier refresh     force a token refresh        (M3)");
  out("haier dump        device list + model per drum  (M3)");
  out("haier raw         same, plus verbatim json      (M3)");
  out("haier state       one-line state per drum       (M3)");
  out("haier drums       discovered drums + their ids  (M3)");
  out("haier name <n> <text> relabel a drum             (M3)");
  out("haier swap <a> <b> reorder drums (1-based)      (M3)");
  out("haier forget      drop stored token/device     (M3)");
  out("haier selftest    sign vectors vs PC reference (M3)");
  out("haier snap        fetch a snapshot now (all drums)  (M4)");
  out("haier ws          gateway state                     (M4)");
  out("haier ws kick     drop the wss session (test)        (M4)");
  out("wash on [n]       start drum n (default 1)           (M4)");
  out("wash off [n]      pause drum n (startProgram=0)      (M4)");
  out("wash stop [n]     hard stop (onOffStatus=false)      (M4)");
  out("web               status page address                (M4)");
  out("bemfa             link state, topics, last rx ");
  out("bemfa pub <t> <m> publish a raw topic message  (M1)");
  out("bemfa test        push a sensor text + presence(M1)");
  out("bemfa topics      list the configured topics   (M1)");
  out("bemfa kick        drop the MQTT session (test)  (M1)");
  out("reboot            software reset");
}

// 巴法云: no args prints the link, `pub` pushes one raw message, `test` pushes the two payloads
// that prove the 米家 side is wired (sensor text + a member's presence).
static void cmd_bemfa(int argc, char **argv) {
  if (argc < 2) {
    out("up=%d state=%s conn=%lu drop=%lu pub=%lu rx=%lu merge_drop=%lu", g_st.bf_up ? 1 : 0,
        g_st.bf_state, (unsigned long)g_st.bf_connects, (unsigned long)g_st.bf_drops,
        (unsigned long)g_st.bf_pubs, (unsigned long)g_st.bf_recv, (unsigned long)g_st.bf_drop_merge);
    out("last=%s", g_st.bf_last[0] ? g_st.bf_last : "-");
    for (int i = 0; i < HAIER_MAX_DRUMS; i++)
      out("drum%d: state=%s cmd=%s", i + 1, k_bf_drum_state[i], k_bf_drum_cmd[i]);
    out("done:  %s", BEMFA_TOPIC_WASH_DONE);
    for (int i = 0; i < bemfa_sub_count(); i++) out("sub:   %s", bemfa_sub(i));
    for (int i = 0; i < PRESENCE_MAX; i++)
      if (k_bf_member_topic[i]) out("member %d: %s", i, k_bf_member_topic[i]);
    return;
  }

  const char *sub = argv[1];
  if (!strcmp(sub, "pub")) {
    if (argc < 4) {
      out("usage: bemfa pub <topic> <msg>");
      return;
    }
    char msg[BEMFA_PUB_CAP];
    msg[0] = 0;
    for (int i = 3; i < argc; i++) {
      if (i > 3) strncat(msg, " ", sizeof msg - strlen(msg) - 1);
      strncat(msg, argv[i], sizeof msg - strlen(msg) - 1);
    }
    out("pub %s \"%s\" -> %d", argv[2], msg, bemfa_publish(argv[2], msg) ? 1 : 0);
  } else if (!strcmp(sub, "test")) {
    int ok = bemfa_publish(k_bf_drum_state[0], "#45##on") ? 1 : 0;
    if (k_bf_member_topic[0]) ok += bemfa_publish(k_bf_member_topic[0], "##on") ? 1 : 0;
    out("test queued=%d", ok);
  } else if (!strcmp(sub, "topics")) {
    for (int i = 0; i < HAIER_MAX_DRUMS; i++)
      out("drum%d: state=%s cmd=%s", i + 1, k_bf_drum_state[i], k_bf_drum_cmd[i]);
    out("done:  %s", BEMFA_TOPIC_WASH_DONE);
    for (int i = 0; i < PRESENCE_MAX; i++)
      if (k_bf_member_topic[i]) out("member %d: %s", i, k_bf_member_topic[i]);
  } else if (!strcmp(sub, "kick")) {
    bemfa_kick();
    out("kick: dropping the session");
  } else {
    out("usage: bemfa [pub <topic> <msg> | test | topics | kick]");
  }
}

static void handle(char *line) {
  char *argv[CLI_ARG_MAX] = {0};
  int argc = 0;
  for (char *p = strtok(line, " \t"); p && argc < CLI_ARG_MAX; p = strtok(NULL, " \t")) argv[argc++] = p;
  if (!argc) return;

  const char *c = argv[0];
  if (!strcmp(c, "help") || !strcmp(c, "?")) {
    cmd_help();
  } else if (!strcmp(c, "status")) {
    cmd_status();
  } else if (!strcmp(c, "heap")) {
    cmd_heap();
  } else if (!strcmp(c, "log")) {
    cmd_log(argc > 1 ? atoi(argv[1]) : 0);
  } else if (!strcmp(c, "evt")) {
    out("pending=%lu drops=%lu", (unsigned long)evt_pending(), (unsigned long)g_st.evt_drops);
  } else if (!strcmp(c, "rot")) {
    if (argc > 1) lcd_set_rotation(atoi(argv[1]));
    out("rot=%d", lcd_rotation());
  } else if (!strcmp(c, "page")) {
    if (argc > 1) {
      int want = atoi(argv[1]) & 3;
      for (int i = 0; i < 4 && lcd_page() != want; i++) lcd_next_page();
    }
    out("page=%d screen=%s", lcd_page(), lcd_asleep() ? "off" : lcd_dimmed() ? "dim" : "on");
  } else if (!strcmp(c, "led")) {
    // Identification aid: the white light that survives a dark screen is either the GPIO48 status
    // LED (wrong polarity in config.h would leave it full on) or the charger IC's own indicator on
    // GPIO3, which no pin of ours can switch off. `led off` separates the two cases in one look.
    const char *a = argc > 1 ? argv[1] : "";
    if (!strcmp(a, "off")) led_force(0);
    else if (!strcmp(a, "on")) led_force(255);
    else if (!strcmp(a, "auto")) led_force(-1);
    else if (!strcmp(a, "pwm") && argc > 2) led_force(atoi(argv[2]) & 0xFF);
    else if (!strcmp(a, "chg")) led_chg(argc > 2 ? (atoi(argv[2]) ? 1 : 0) : -1);
    out("led mode=%s pin=%d(WS2812/RMT) force=%d", a[0] ? a : "pattern", PIN_LED, led_forced());
  } else if (!strcmp(c, "lamp")) {
    // Same pixel the 小爱 topic drives, so the downlink can be tested without talking to a speaker.
    const char *a = argc > 1 ? argv[1] : "";
    if (!strcmp(a, "on")) led_lamp(1);
    else if (!strcmp(a, "off")) led_lamp(0);
    else if (!strcmp(a, "auto")) led_lamp(-1);
    int st = led_lamp_state();
    out("lamp=%s topic=%s", st < 0 ? "pattern" : st ? "on" : "off", BEMFA_TOPIC_TESTLAMP);
  } else if (!strcmp(c, "slots")) {
    cmd_slots();
  } else if (!strcmp(c, "bonds")) {
    cmd_bonds();
  } else if (!strcmp(c, "pair")) {
    // `pair` 和 BOOT 长按 2 s 走同一条路：开窗口，窗口内陌生的手机可以配对并占一个槽。
    uint32_t secs = argc > 1 ? (uint32_t)atoi(argv[1]) : PRESENCE_PAIR_WINDOW_MS / 1000;
    if (secs < 10) secs = 10;
    if (secs > 600) secs = 600;
    ble_presence_pair_window(secs * 1000);
    out("pair window %lus -- put the phone in Settings > Bluetooth now", (unsigned long)secs);
  } else if (!strcmp(c, "unpair")) {
    if (argc < 2) {
      out("usage: unpair <slot>   (drops that member's bond; phone must pair again)");
      return;
    }
    int slot = atoi(argv[1]);
    if (slot < 0 || slot >= PRESENCE_MAX) {
      out("slot %d out of range (0..%d)", slot, PRESENCE_MAX - 1);
      return;
    }
    out("slot%d %s: %s", slot, g_st.pr_name[slot],
        ble_presence_unpair((uint8_t)slot) ? "bond dropped" : "was not bound");
  } else if (!strcmp(c, "bind")) {
    if (argc < 2) {
      out("usage: bind <slot>   (binds the most recently connected phone to that slot)");
      return;
    }
    int slot = atoi(argv[1]);
    if (slot < 0 || slot >= PRESENCE_MAX) {
      out("slot %d out of range (0..%d)", slot, PRESENCE_MAX - 1);
      return;
    }
    out("bind %d: %s", slot, ble_presence_bind_slot((uint8_t)slot) ? "ok" : "no peer seen yet");
  } else if (!strcmp(c, "forget")) {
    ble_presence_forget_all();
    out("all bonds and slots cleared");
  } else if (!strcmp(c, "drop")) {
    ble_presence_drop();
    out("links dropped (see `bonds` in a few seconds)");
  } else if (!strcmp(c, "radio")) {
    if (argc < 2) {
      out("radio=%s   (usage: radio on|off)", ble_presence_radio_on() ? "on" : "off");
      return;
    }
    bool on = strcmp(argv[1], "off") != 0;
    ble_presence_radio(on);
    out("radio %s - bonds kept; `off` drops links so a phone cannot return", on ? "on" : "off");
  } else if (!strcmp(c, "present")) {
    if (argc < 3) {
      out("usage: present <slot> <0|1>   (1 = home; 0 = away, walks the 75 s debounce path)");
      return;
    }
    int slot = atoi(argv[1]);
    if (slot < 0 || slot >= PRESENCE_MAX) {
      out("slot %d out of range (0..%d)", slot, PRESENCE_MAX - 1);
      return;
    }
    bool home = atoi(argv[2]) != 0;
    // home goes straight through; away deliberately takes the debounce path so the CLI exercises
    // the same code a real disconnect does.
    if (home) presence_sm_conn((uint8_t)slot);
    else presence_sm_disc((uint8_t)slot);
    out("slot%d %s -> %s", slot, g_st.pr_name[slot],
        g_st.pr_state[slot] == PR_ST_HOME ? "home"
        : g_st.pr_state[slot] == PR_ST_AWAY ? "away"
        : g_st.pr_state[slot] == PR_ST_MAYBE_AWAY ? "maybe-away (75s)" : "unknown");
  } else if (!strcmp(c, "haier")) {
    const char *sub = argc > 1 ? argv[1] : "";
    if (!strcmp(sub, "login")) {
      out("haier login queued: watch 'status' / log for the result");
      haier_token_login();
    } else if (!strcmp(sub, "refresh")) {
      out("haier refresh queued");
      haier_token_refresh();
    } else if (!strcmp(sub, "dump")) {
      out("discovery queued: device list + one model dump per drum follows on this console");
      haier_cl_discover();
    } else if (!strcmp(sub, "raw")) {
      out("raw discovery queued: deviceinfos + every model printed verbatim (big)");
      haier_cl_discover_raw(true);
    } else if (!strcmp(sub, "state")) {
      out("state poll queued: one line per drum");
      haier_cl_state();
    } else if (!strcmp(sub, "acct")) {
      if (argc >= 4) {
        if (haier_token_set_account(argv[2], argv[3])) {
          out("account saved to nvs: %s (password not echoed)", argv[2]);
          haier_token_login();
          out("login queued");
        } else {
          out("account rejected: need user <40 chars and a non-empty password");
        }
      } else {
        char u[24] = "";
        bool hp = false;
        bool nvs = haier_account_get(u, sizeof u, &hp);
        out("acct=%s source=%s pass=%s", nvs || HAIER_USER[0] ? (nvs ? u : HAIER_USER) : "-",
            nvs ? "nvs" : (HAIER_USER[0] ? "secrets.h" : "none"),
            hp || (!nvs && HAIER_PASS[0]) ? "set" : "missing");
        out("usage: haier acct <手机号> <密码>   (stored in nvs, survives reflash)");
      }
    } else if (!strcmp(sub, "acctclear")) {
      haier_account_clear();
      out("nvs account cleared (token kept until 'haier forget')");
    } else if (!strcmp(sub, "forget")) {
      haier_token_clear();
      out("stored token and devices cleared (account kept)");
    } else if (!strcmp(sub, "drums")) {
      out("drums=%d", haier_cl_drums());
      for (int i = 0; i < haier_cl_drums(); i++)
        out("  drum%d %-14s %s", i + 1, haier_cl_drum_name(i), haier_cl_drum_id(i));
      if (!haier_cl_drums()) out("  none yet: run 'haier dump'");
    } else if (!strcmp(sub, "name") && argc >= 4) {
      int n = atoi(argv[2]);
      out("rename drum%d -> %s: %s", n, argv[3], haier_cl_rename(n, argv[3]) ? "ok" : "failed");
    } else if (!strcmp(sub, "swap")) {
      int a = argc > 2 ? atoi(argv[2]) : 0, b = argc > 3 ? atoi(argv[3]) : 0;
      out("swap %d<->%d: %s", a, b, haier_cl_swap(a, b) ? "ok" : "failed (bad index)");
    } else if (!strcmp(sub, "selftest")) {
      out("sign selftest: %s", haier_sign_selftest() ? "PASS" : "FAIL");
    } else if (!strcmp(sub, "snap")) {
      out("snapshot queued: %s", haier_cl_poll() ? "ok" : "no drums yet (run 'haier dump')");
    } else if (!strcmp(sub, "ws")) {
      if (argc > 2 && !strcmp(argv[2], "kick")) {
        haier_gw_kick();
        out("gateway session dropped; backoff then resubscribe");
      } else if (argc > 2 && !strcmp(argv[2], "fake")) {
        haier_gw_fake_push();
        out("fake push decoded: watch msg/err in 'status'");
      } else if (argc > 2 && !strcmp(argv[2], "soak")) {
        int n = (argc > 3) ? atoi(argv[3]) : 100;
        haier_gw_fake_soak(n);
        out("soak %d frames", n);
      } else {
        out("ws=%d state=%s conn=%lu drop=%lu msg=%lu err=%lu", g_st.hr_ws_up ? 1 : 0,
            g_st.hr_ws_state, (unsigned long)g_st.hr_ws_connects,
            (unsigned long)g_st.hr_ws_drops, (unsigned long)g_st.hr_msgs,
            (unsigned long)g_st.hr_msgs_err);
        for (int i = 0; i < haier_cl_drums(); i++) {
          const wash_drum_t *d = &g_st.wash[i];
          // 巴法云上的消息已经是 "#分钟##on/off" 的米家格式，人看不了，这里单独给个可读版
          const char *w = d->state == WASH_RUN     ? "洗涤中"
                          : d->state == WASH_PAUSE ? "暂停"
                          : d->state == WASH_DONE  ? "已洗完"
                          : d->state == WASH_FAULT ? "故障"
                          : d->state == WASH_OFF   ? "关机"
                                                   : "未知";
          unsigned rm = d->remain_min == WASH_U16_NA ? 0 : d->remain_min;
          out("  drum%d %-10s %s 剩余%u分钟", i + 1, haier_cl_drum_name(i), w, rm);
        }
      }
    } else {
      out("usage: haier login|refresh|dump|raw|state|snap|ws|acct|acctclear|forget|drums|name|swap|selftest");
    }
  } else if (!strcmp(c, "wash")) {
    int drum = 1;
    bool hard = false;
    for (int i = 2; i < argc; i++) {
      if (!strcmp(argv[i], "stop")) hard = true;
      else if (atoi(argv[i]) > 0) drum = atoi(argv[i]);
    }
    const char *a = argc > 1 ? argv[1] : "";
    int n = drum - 1;
    if (!strcmp(a, "on")) {
      out("wash start drum%d: %s", drum, haier_cmd_start(n) ? "sent" : "failed (no gateway/drum)");
    } else if (!strcmp(a, "off")) {
      out("wash pause drum%d: %s", drum, haier_cmd_pause(n) ? "sent" : "failed (no gateway/drum)");
    } else if (!strcmp(a, "stop")) {
      out("wash stop  drum%d: %s", drum, haier_cmd_stop(n) ? "sent" : "failed (no gateway/drum)");
    } else if (!strcmp(a, "hard")) {
      out("wash stop  drum%d: %s", drum, haier_cmd_stop(n) ? "sent" : "failed (no gateway/drum)");
    } else {
      out("usage: wash on|off|stop [drum 1..%d]", haier_cl_drums() ? haier_cl_drums() : 1);
    }
  } else if (!strcmp(c, "web")) {
    out("http://%s/", g_st.ip[0] ? g_st.ip : "waiting for ip");
  } else if (!strcmp(c, "bemfa")) {
    cmd_bemfa(argc, argv);
  } else if (!strcmp(c, "mijia")) {
    // 米家假传感器：绑定/状态/解绑/手动置值（验证自动化用）
    const char *sub = argc > 1 ? argv[1] : "status";
    if (!strcmp(sub, "bind")) {
      uint32_t sec = argc > 2 ? (uint32_t)atol(argv[2]) : 180;
      if (sec < 30) sec = 30;
      if (sec > 1800) sec = 1800;
      out("mijia: bind window %lus open -- 米家App: 添加设备 -> 附近设备", (unsigned long)sec);
      out("mijia: 窗口期内必须完成搜索，过期即停播");
      mijia_cli_bind(sec);
    } else if (!strcmp(sub, "frame")) {
      out("%s", mijia_frame_text());
    } else if (!strcmp(sub, "log")) {
      // 认证过程日志（独立缓冲，0 = 最新）。绑定失败时先看这里。
      uint8_t n = mijia_log_count();
      if (!n) out("mijia: log empty");
      for (uint8_t i = 0; i < n; i++) out("  %s", mijia_log_line(i));
    } else if (!strcmp(sub, "raw")) {
      // 原始报文 dump 开关：默认开。关掉只留状态机日志。
      bool on = argc > 2 ? (atoi(argv[2]) != 0) : true;
      mijia_set_raw_dump(on);
      out("mijia: raw dump %s", on ? "on" : "off");
    } else if (!strcmp(sub, "unbind")) {
      out("mijia: identity erased; re-pair via 米家App");
      mijia_cli_unbind();
    } else if (!strcmp(sub, "test") && argc > 2) {
      int v = atoi(argv[2]) ? 1 : 0;
      out("mijia: all members -> %s (watch 米家 温度/湿度)", v ? "home" : "away");
      mijia_test_set(v);
    } else if (!strcmp(sub, "slots")) {
      // 槽位自检：对比米家设备页的四个数值。值对不上先看这里。
      out("%s", mijia_slots_text());
      out("%s", mijia_slots_text2());
      out("mijia: AQI 10待机/100洗/200暂停/300完成/450故障; CO2=桶号x1000+剩余分(400=无)");
    } else if (!strcmp(sub, "wash") && argc > 2) {
      // 注入桶状态码（不洗衣服也能验证自动化），5 min 后自动回落真值
      int code = atoi(argv[2]);
      if (code != 10 && code != 100 && code != 200 && code != 300 && code != 450) {
        out("mijia: code 10待机 / 100洗 / 200暂停 / 300完成 / 450故障");
      } else {
        uint16_t co2 = 0;   // 0 = 焦点槽沿用 g_st 真值
        if (code == 100 && argc > 4) {          // wash 100 1 45 -> 桶1 剩45分
          int d = atoi(argv[3]), m = atoi(argv[4]);
          if (d >= 1 && d <= 3 && m >= 0 && m <= 999) co2 = (uint16_t)(d * 1000 + m);
        }
        mijia_wash_inject((uint16_t)code, co2, 5UL * 60 * 1000UL);
        out("mijia: wash inject aqi=%d co2=%u (TTL 300s, watch 米家 AQI/CO2)",
            code, (unsigned)co2);
      }
    } else if (!strcmp(sub, "focus") && argc > 3) {
      // 注入焦点桶：focus 2 45 -> 光照 20045（桶2 剩 45 分）；focus 0 0 清除
      int d = atoi(argv[2]), m = atoi(argv[3]);
      if ((d < 0 || d > 3) || (d && (m < 0 || m > 999))) {
        out("mijia: focus <drum 1..3> <min 0..999> (0 0 = 清除注入)");
      } else if (d == 0) {
        mijia_wash_inject(0, 0, 1);      // TTL 1 ms：直接让注入整体失效
        out("mijia: focus inject cleared");
      } else {
        uint16_t co2 = (uint16_t)(d * 1000 + m);
        mijia_wash_inject(0, co2, 5UL * 60 * 1000UL);
        out("mijia: focus inject co2=%u (TTL 300s, watch 米家 CO2)", (unsigned)co2);
      }
    } else if (!strcmp(sub, "hb") && argc > 2) {
      // 心跳周期：米家侧靠它维持"在线"与数值刷新；越小越实时，但空口借得越频繁
      long sec = atol(argv[2]);
      if (sec < 30) sec = 30;
      mijia_set_heartbeat((uint32_t)sec * 1000UL);
      out("mijia: heartbeat %lds", sec);
    } else {
      out("%s", mijia_status_text());
      out("usage: mijia bind [sec]|frame|log|raw [0|1]|unbind|test <0|1>|slots|wash <code> [drum min]|focus <d> <min>|hb <sec>|status");
    }
  } else if (!strcmp(c, "echo")) {
    s_echo = !s_echo;
    out("echo=%d", s_echo ? 1 : 0);
  } else if (!strcmp(c, "reboot")) {
    out("rebooting");
    Serial.flush();
    delay(50);
    esp_restart();
  } else {
    out("? %s  (help)", c);
  }
}

// ---------------------------------------------------------------- public
void cli_begin(void) {
  s_len = 0;
  out("");
  out("Esp32Mi %s  --  'help' for commands", DEVICE_NAME);
}

void cli_tick(void) {
  while (Serial.available()) {
    int ch = Serial.read();
    if (ch < 0) break;
    if (ch == '\r' || ch == '\n') {
      s_line[s_len] = 0;
      if (s_len) {
        if (s_echo) Serial.println(s_line);  // the terminal usually echoes; keep captures honest
        handle(s_line);
      }
      s_len = 0;
      if (s_echo) Serial.print("mi> ");
      continue;
    }
    if (ch == 0x7F || ch == '\b') {
      if (s_len) s_len--;
      continue;
    }
    // Accept any byte above 0x20 so UTF-8 can be typed: 米家 payloads are Chinese and testing
    // the text path from the console beats reflashing a string into the firmware.
    if (ch >= 0x20 && ch != 0x7F && s_len < LINE_CAP - 1) s_line[s_len++] = (char)ch;
  }
}
