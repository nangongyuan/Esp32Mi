// Board constants and compile-time knobs for Esp32Mi.
//
// Same hardware as the iPhoneAgent project (Spotpear ESP32-S3 1.54" "小木马", N16R8), so every
// display/power pin below is copied verbatim from that verified board support - nothing here is
// runtime configurable. Runtime settings (Wi-Fi, Bemfa UID, Haier account) live in secrets.h.
//
// 双功能：海尔洗衣机接入米家 + BLE 家庭成员 presence，全部经巴法云中转，无外部服务器。
#pragma once

// ---------------------------------------------------------------- display (ST7789, SPI3_HOST)
#define LCD_HOST SPI3_HOST
#define LCD_PIN_SCLK 4
#define LCD_PIN_MOSI 2
#define LCD_PIN_CS 5
#define LCD_PIN_DC 47
#define LCD_PIN_RST 38
#define LCD_PIN_BL 42
#define LCD_W 240
#define LCD_H 240
#define LCD_SPI_HZ (40 * 1000 * 1000)
#define LCD_BL_INVERT 1  // the backlight is wired inverted: duty 0 = brightest
#define LCD_BL_LEVEL 80  // percent of full brightness at boot (0..100)

// --- panel window + colour path. This ST7789 has 240x320 of GRAM and the 240x240 window sits at
// rows 80..319 (measured in iPhoneAgent). The glass itself is mounted rotated in this shell, so
// the picture needs a 90 deg transpose: that is LCD_ROT_DEFAULT, and the four presets live in
// ui/lcd.cpp (madctl + where the 240x240 window starts). It is runtime switchable - CLI `rot 0..3`
// or three quick BOOT taps - and the choice is persisted in NVS, because a panel whose mounting
// nobody documented must not require a reflash to turn upright.
#define LCD_ROT_DEFAULT 1  // 0..3, see k_rot[] in ui/lcd.cpp
#define LCD_INV_ON 0

// ---------------------------------------------------------------- touch (CST816D) - unused
// The panel stays output-only: BOOT is the single local input. Pins kept so a future build can
// enable the touch controller without re-deriving them.
#define TP_I2C_PORT 1
#define TP_PIN_SDA 11
#define TP_PIN_SCL 7
#define TP_PIN_RST 6
#define TP_PIN_INT 12
#define TP_ADDR 0x15

// ---------------------------------------------------------------- buttons / power
#define PIN_BOOT 0     // tap: next LCD page; hold >=3 s: USB download mode
#define PIN_LED 48     // status pixel: WS2812 on GPIO48, driven by RMT (ui/led.cpp), not by LEDC
#define PIN_VBAT 1     // battery divider (ADC1_CH0)
#define PIN_CHG_DET 41 // charging detect
#define PIN_CHG_LED 3  // charge indicator
#define CHG_ACTIVE_HIGH 1
#define VBAT_DIV 2

// ---------------------------------------------------------------- UI
// Pages: HOME / WASH / WHO / LOG, cycled by a BOOT tap. A manual page falls back to HOME so the
// board never sits on a debug page while something more important happens.
#define UI_REFRESH_MS 300         // HOME cadence; other pages use multiples of it
#define UI_PAGE_TIMEOUT_MS 45000  // manual page -> HOME

// --- backlight ladder: bright -> dim -> off. The panel is the biggest static load on a battery
// whose capacity the vendor does not publish, and this box sits next to the machine, so it goes
// dark 10 s after the last press instead of glowing at the wall all night. BOOT (a tap or a
// hold), a link alert and plugging in the charger all light it again.
#define UI_DIM_MS 6000            // idle -> dim: the warning that it is about to go dark
#define UI_DIM_BL 8               // percent, the dim step (still readable from 50 cm)
#define UI_SCREEN_OFF_MS 10000    // idle -> backlight fully off
#define UI_ALERT_MS 6000
#define UI_ALERT_GRACE_MS 20000
#define UI_LOG_LINES 24
#define UI_LOG_ROWS 16

// ---------------------------------------------------------------- event bus
// GAP callbacks, the WSS on_text handler and the Bemfa line parser all only enqueue; the work
// happens in loop(). Depth 32 with "drop oldest" keeps a burst (token refresh + push) from
// stalling a callback that must not block.
#define EVT_QUEUE_DEPTH 32
#define EVT_TEXT_CAP 96

// ---------------------------------------------------------------- presence (BLE HOGP peripheral)
// The phone is the HID *host* and reconnects on its own once bonded, which is what makes this a
// presence signal at all. Three members max: CONFIG_BT_NIMBLE_MAX_CONNECTIONS=3 in the prebuilt
// core is the hard ceiling, and it is also what the RAM budget was computed with.
#define PRESENCE_ENABLE 1
#define PRESENCE_NAME "MiPresence"
#define PRESENCE_APPEARANCE 0x03C1  // keyboard: iOS keeps it in Settings > Bluetooth and reconnects
#define PRESENCE_MAX 3              // member slots == BLE connection ceiling
#define PRESENCE_AWAY_MS 75000      // disconnect -> AWAY debounce (lifts, pockets)
#define PRESENCE_ADV_RETRY_MS 1000  // re-arm advertising at most this often
#define PRESENCE_PAIR_WINDOW_MS 120000  // BOOT hold 2 s / CLI `pair`

// ---------------------------------------------------------------- Haier cloud (M3/M4)
// Endpoints and the appId/appKey pair live in haier/haier_api.h; only the timing knobs are here.
#define HAIER_WS_HEARTBEAT_MS 60000  // the cloud drops an idle session at ~90 s
#define HAIER_SNAP_MIN_MS 60000      // never ask for a snapshot more often than this (rate limit)
#define HAIER_TOKEN_REFRESH_MS (24UL * 3600 * 1000)  // refresh this long before expiry
#define HAIER_RETRY_MIN_MS (10UL * 60 * 1000)        // login backoff floor
#define HAIER_RETRY_MAX_MS (60UL * 60 * 1000)        // login backoff ceiling
#define HAIER_MAX_DRUMS 3            // 三桶洗衣机: one device entry per drum, discovered as a set
#define HAIER_HTTP_BUF 98304         // PSRAM response buffer: a three-drum model is ~65 KB each
#define HAIER_JSON_DOC 40960         // ArduinoJson document pool, PSRAM
#define HAIER_INFLATE_MAX 131072     // hard cap on one inflated push (128 K), see haier_gw.c

// --- WSS gateway (M4) ------------------------------------------------------
// Reconnect backoff is separate from the token backoff: a gateway that refuses a connection is
// a much smaller event than a rejected login, and the cloud expects clients back within a minute.
#define HAIER_GW_BACKOFF_MS {5000, 15000, 30000, 60000}
#define HAIER_GW_ASSIGN_WAIT_MS 15000  // give the REST task this long to hand back an agAddr
#define HAIER_GW_IDLE_POLL_MS 120000   // no push for 2 min -> fetch a snapshot (rate limit floor)
#define HAIER_GW_POLL_GAP_MS 60000     // never poll more often than this
#define HAIER_WS_MSG_CAP 32768         // one GenMsgDown text frame (b64 of a ~14 KB deflate)
#define HAIER_WS_RX_CAP 8192           // recv window / partial frame
#define HAIER_WS_TXQ 8                 // outbound text frames waiting for the socket

// ---------------------------------------------------------------- local web UI (M4)
// The page is gzipped and served from flash: ~4 KB on the wire instead of ~13 KB of HTML, and no
// heap copy. Polling (5 s) instead of websockets keeps every request short enough that
// loopTask can serve it between its 5 ms slices. Plain HTTP on the LAN - it never leaves home.
#define WEB_PORT 80
#define WEB_POLL_MS 5000  // the page's own refresh cadence, also the status endpoint's cache hint

// ---------------------------------------------------------------- Bemfa (米家 bridge)
// One MQTT session to bemfa.com:9501 carries every topic: wash state/control and one presence
// topic per member. MQTT, not the raw-TCP protocol on 8344: this account is a type=1 (MQTT)
// account - the TCP subscribe is answered with res=0 and the topic never goes online, while the
// same topics as type=1 work over MQTT. Client id = 用户私钥, no user/pass, QoS 0.
// PINGREQ every 30 s (keepalive 60); a session that has been silent for 90 s is treated as dead.
#define BEMFA_HOST "bemfa.com"
#define BEMFA_PORT 9501
#define BEMFA_KEEPALIVE_S 60
#define BEMFA_PING_MS 30000
#define BEMFA_BACKOFF_MS {1000, 2000, 4000, 8000, 15000, 30000}
#define BEMFA_MSG_CAP 384   // largest MQTT packet body kept; bigger ones are drained and dropped
#define BEMFA_PUB_CAP 160   // one queued publish (topic + UTF-8 payload)
#define BEMFA_MERGE_MS 500  // coalesce rapid state changes into one publish

// ---------------------------------------------------------------- memory guard
// Both TLS handshakes (Haier HTTPS and WSS) are serialised by the token state machine, so the
// peaks below assume at most one of them is live. Below this the Haier path pauses instead of
// failing an allocation inside mbedTLS.
#define HEAP_LOW_WARN 60000
#define HEAP_PAUSE_HAIER 45000
