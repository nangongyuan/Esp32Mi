// Wi-Fi STA state machine, see wifi_sta.h.
//
// Two profiles come from secrets.h (A = phone hotspot, B = home router); an empty SSID disables
// a slot. The first join goes straight at the preferred profile - a scan on every boot costs two
// seconds and, on this core, sometimes reports a false "not visible" for an AP we then join
// successfully. The scan now runs only where it earns its keep: after every profile has failed,
// which is the moment the operator needs to know whether the 2.4 GHz SSID exists at all.
#include "wifi_sta.h"

#include <string.h>
#include <time.h>

#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>

#include "../secrets.h"
#include "status.h"

typedef struct {
  const char *ssid;
  const char *pass;
} prof_t;

static const prof_t kProfiles[] = {
    {WIFI_SSID_A, WIFI_PASS_A},
    {WIFI_SSID_B, WIFI_PASS_B},
};
static const int kProfileCount = (int)(sizeof kProfiles / sizeof kProfiles[0]);

enum { NET_IDLE, NET_SCANNING, NET_JOINING, NET_BACKOFF };
static int s_state = NET_IDLE;
static int s_profile = 0;
static uint32_t s_deadline;    // when the current join gives up
static uint32_t s_retry_at;    // when the backoff expires
static uint8_t s_backoff = 0;  // index into the backoff table
static uint32_t s_last_rssi_ms;
static bool s_sntp_started;

static void join_profile(int p);

bool net_up(void) { return g_st.wifi_up; }
const char *net_ip(void) { return g_st.ip[0] ? g_st.ip : "0.0.0.0"; }
bool net_time_synced(void) { return g_st.time_synced; }

static const uint32_t kBackoffMs[] = {2000, 4000, 8000, 15000, 30000};

// WIFI_START_PROFILE picks which profile is tried first (secrets.h): B for the home LAN where
// both clouds live, A for the hotspot. An empty slot falls back to the other.
static int first_profile(void) {
  int p = WIFI_START_PROFILE < kProfileCount ? WIFI_START_PROFILE : 0;
  if (kProfiles[p].ssid[0]) return p;
  for (int i = 0; i < kProfileCount; i++)
    if (kProfiles[i].ssid[0]) return i;
  return 0;
}

static void adopt_ip(void) {
  IPAddress ip = WiFi.localIP();
  snprintf(g_st.ip, sizeof g_st.ip, "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
  strncpy(g_st.ssid, WiFi.SSID().c_str(), sizeof g_st.ssid - 1);
  g_st.rssi = (int8_t)WiFi.RSSI();
  g_st.channel = (uint8_t)WiFi.channel();
}

static void on_joined(void) {
  g_st.wifi_up = true;
  g_st.wifi_connects++;
  s_backoff = 0;
  adopt_ip();
  st_log("wifi: %s ip %s ch%u", g_st.ssid, g_st.ip, g_st.channel);
  if (!s_sntp_started) {
    // Certificate dates need a clock and the Haier sign is worthless without one, so this is
    // the gate the token state machine waits on. Two domestic servers plus the pool: whatever
    // answers first wins.
    configTime(0, 0, "ntp.aliyun.com", "ntp.tencent.com", "pool.ntp.org");
    s_sntp_started = true;
  }
}

// Only called when every profile has failed: at that point "is the SSID even visible" is the
// question worth answering, and the 2 s the scan costs is no longer on the boot path.
static void scan_and_log(void) {
  int n = WiFi.scanNetworks(false, false);
  bool found = false;
  st_log("scan: %d ap", n < 0 ? 0 : n);
  for (int i = 0; i < n; i++) {
    const char *ssid = WiFi.SSID(i).c_str();
    if (ssid && *ssid) st_log("  %.12s ch%u %d", ssid, (unsigned)WiFi.channel(i), (int)WiFi.RSSI(i));
    for (int p = 0; p < kProfileCount; p++)
      if (kProfiles[p].ssid[0] && strcmp(ssid, kProfiles[p].ssid) == 0) found = true;
  }
  st_log(found ? "scan: profile visible" : "scan: no profile (5g-only?)");
  WiFi.scanDelete();
}

void net_begin(void) {
  WiFi.persistent(false);
  WiFi.setAutoReconnect(false);  // we drive reconnects so backoff is ours and is visible
  WiFi.mode(WIFI_STA);
  WiFi.setHostname("esp32mi");
  esp_wifi_set_ps(WIFI_PS_NONE);  // modem sleep delays the WSS heartbeat ack
  s_profile = first_profile();
  join_profile(s_profile);
}

static void join_profile(int p) {
  if (!kProfiles[p].ssid[0]) return;
  st_log("wifi: join %s", kProfiles[p].ssid);
  WiFi.begin(kProfiles[p].ssid, kProfiles[p].pass);
  s_deadline = millis() + 15000;
  s_state = NET_JOINING;
}

void net_tick(void) {
  uint32_t ms = millis();
  switch (s_state) {
    case NET_SCANNING:
      scan_and_log();
      join_profile(first_profile());
      break;

    case NET_JOINING:
      if (WiFi.status() == WL_CONNECTED) {
        on_joined();
        s_state = NET_IDLE;
      } else if ((int32_t)(ms - s_deadline) >= 0) {
        WiFi.disconnect(true, false);
        g_st.wifi_drops++;
        st_log("wifi: join %s timeout", kProfiles[s_profile].ssid);
        // Try the other slot once before backing off, so a board that moved house recovers
        // without a reflash.
        int next = (s_profile + 1) % kProfileCount;
        if (next != s_profile && kProfiles[next].ssid[0]) {
          join_profile(next);
        } else {
          s_retry_at = ms + kBackoffMs[s_backoff < 4 ? s_backoff : 4];
          if (s_backoff < 4) s_backoff++;
          s_state = NET_BACKOFF;
        }
      }
      break;

    case NET_BACKOFF:
      if ((int32_t)(ms - s_retry_at) >= 0) {
        // One scan per backoff round, then retry: that is what tells a wrong password (AP
        // visible) from a 5 GHz-only SSID (invisible).
        s_state = NET_SCANNING;
      }
      break;

    case NET_IDLE:
    default:
      if (WiFi.status() != WL_CONNECTED) {
        g_st.wifi_up = false;
        g_st.wifi_drops++;
        g_st.rssi = 0;
        st_log("wifi: lost link, retrying");
        s_retry_at = ms + kBackoffMs[s_backoff < 4 ? s_backoff : 4];
        if (s_backoff < 4) s_backoff++;
        s_state = NET_BACKOFF;
      } else if ((int32_t)(ms - s_last_rssi_ms) >= 1000) {
        s_last_rssi_ms = ms;
        adopt_ip();
      }
      break;
  }

  // SNTP is only meaningful once an IP exists; "clock ok" is the green light for the Haier path.
  if (!g_st.time_synced && s_sntp_started && g_st.wifi_up) {
    time_t now = time(nullptr);
    if (now > 1700000000) {  // 2023-11: anything later means SNTP landed
      g_st.time_synced = true;
      st_log("sntp: clock ok");
    }
  }
}
