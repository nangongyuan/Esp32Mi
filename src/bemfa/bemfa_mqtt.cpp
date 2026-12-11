// See bemfa_mqtt.h for the design. This file is the socket, the packet pump and the queue.
#include "bemfa_mqtt.h"

#include <Arduino.h>
#include <WiFi.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "../config.h"
#include "../evt/evt.h"
#include "../net/status.h"
#include "../net/wifi_sta.h"
#include "../secrets.h"
#include "bemfa_topics.h"
#include "mqtt_pkt.h"

#define BF_TASK_STACK 6144
#define BF_TASK_PRIO 3
#define BF_OUTBOX 8    // publishes waiting for the socket
#define BF_PEND 8      // topics in the 500 ms merge window
#define BF_TOPIC_CAP 24

typedef struct {
  char topic[BF_TOPIC_CAP];
  char msg[BEMFA_PUB_CAP];
  bool retain;
} bf_msg_t;

typedef struct {
  char topic[BF_TOPIC_CAP];
  char msg[BEMFA_PUB_CAP];
  bool used;
  bool retain;
  uint32_t due;
} bf_pend_t;

// Only the command side needs subscribing: 米家 -> board. State topics are uplink only, and
// subscribing to them would replay our own retained values at boot. One command topic per drum,
// plus the 测试灯: 巴法云 counts "has a subscriber" as online, so a lamp topic nobody subscribes
// to makes 小爱 answer "不在线" without ever sending the command.
static const char *const kSubs[] = {"miwash1c006", "miwash2c006", "miwash3c006", BEMFA_TOPIC_TESTLAMP};
static const int kSubCount = (int)(sizeof kSubs / sizeof kSubs[0]);

static const uint32_t kBackoffMs[] = BEMFA_BACKOFF_MS;
static const int kBackoffCount = (int)(sizeof kBackoffMs / sizeof kBackoffMs[0]);

static WiFiClient s_cli;
static QueueHandle_t s_q;
static bf_pend_t s_pend[BF_PEND];
static portMUX_TYPE s_pend_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool s_up;
static volatile bool s_kick;  // CLI `bemfa kick`: drop the session as if the broker had closed it
static uint32_t s_ping_t0;

static void set_state(const char *s) {
  strncpy(g_st.bf_state, s, sizeof g_st.bf_state - 1);
  g_st.bf_state[sizeof g_st.bf_state - 1] = 0;
}

// ---------------------------------------------------------------- socket helpers
// 1 ms granularity: this task owns its socket, and a 20 ms read window is short enough to keep
// the outbox responsive but long enough to not spin the CPU.
static int read_byte(uint32_t timeout_ms) {
  uint32_t t0 = millis();
  for (;;) {
    if (s_cli.available() > 0) {
      int c = s_cli.read();
      if (c >= 0) return c;
    }
    if ((uint32_t)(millis() - t0) >= timeout_ms) return -1;
    vTaskDelay(1);
  }
}

// Reads one whole packet. Returns false on timeout/oversize/error; a false return with a still
// connected socket simply means "nothing to read yet".
static bool read_packet(uint32_t timeout_ms, uint8_t *buf, size_t cap, size_t *len, uint8_t *hdr) {
  int h = read_byte(timeout_ms);
  if (h < 0) return false;

  size_t rl = 0;
  size_t mult = 1;
  bool done = false;
  for (int i = 0; i < 4; i++) {
    int b = read_byte(200);
    if (b < 0) return false;
    rl += (size_t)(b & 0x7F) * mult;
    if (!(b & 0x80)) {
      done = true;
      break;
    }
    mult *= 128;
  }
  if (!done) return false;

  if (rl > cap) {  // drain and ignore: never let a big frame desync the stream
    for (size_t i = 0; i < rl; i++)
      if (read_byte(1000) < 0) return false;
    st_log("bf: drop %uB frame", (unsigned)rl);
    return false;
  }
  for (size_t i = 0; i < rl; i++) {
    int b = read_byte(1000);
    if (b < 0) return false;
    buf[i] = (uint8_t)b;
  }
  *len = rl;
  *hdr = (uint8_t)h;
  return true;
}

static bool send_packet(const uint8_t *pkt, int n) {
  if (n <= 0) return false;
  return s_cli.write(pkt, (size_t)n) == (size_t)n;
}

// ---------------------------------------------------------------- publish path
static bool send_pub(const bf_msg_t *m) {
  uint8_t pkt[BEMFA_MSG_CAP];
  int n = mqtt_publish(pkt, sizeof pkt, m->topic, m->msg, m->retain);
  if (n <= 0) return true;  // too long to ever fit: dropping it is not a socket failure
  if (!send_packet(pkt, n)) return false;
  g_st.bf_pubs++;
  g_st.bf_last_tx_ms = millis();
  return true;
}

static void flush_pending(void) {
  for (int i = 0; i < BF_PEND; i++) {
    bf_msg_t m;
    bool have = false;
    portENTER_CRITICAL(&s_pend_mux);
    if (s_pend[i].used && (int32_t)(millis() - s_pend[i].due) >= 0) {
      memset(&m, 0, sizeof m);
      strncpy(m.topic, s_pend[i].topic, sizeof m.topic - 1);
      strncpy(m.msg, s_pend[i].msg, sizeof m.msg - 1);
      m.retain = s_pend[i].retain;
      s_pend[i].used = false;
      have = true;
    }
    portEXIT_CRITICAL(&s_pend_mux);
    if (have) send_pub(&m);
  }
}

// ---------------------------------------------------------------- inbound
static void on_publish(const uint8_t *buf, size_t len, uint8_t hdr) {
  if (len < 2) return;
  size_t tlen = ((size_t)buf[0] << 8) | buf[1];
  if (2 + tlen > len) return;

  char topic[BF_TOPIC_CAP];
  size_t tc = tlen < sizeof topic - 1 ? tlen : sizeof topic - 1;
  memcpy(topic, buf + 2, tc);
  topic[tc] = 0;

  size_t off = 2 + tlen;
  uint8_t qos = (uint8_t)((hdr >> 1) & 3);
  uint16_t pid = 0;
  if (qos > 0) {
    if (off + 2 > len) return;
    pid = (uint16_t)((buf[off] << 8) | buf[off + 1]);
    off += 2;
  }

  char msg[EVT_TEXT_CAP];
  size_t ml = len - off;
  if (ml > sizeof msg - 1) ml = sizeof msg - 1;
  memcpy(msg, buf + off, ml);
  msg[ml] = 0;

  if (qos == 1) {  // ack so the broker does not redeliver a command we already applied
    uint8_t ack[4];
    int n = mqtt_puback(ack, sizeof ack, pid);
    send_packet(ack, n);
  }

  g_st.bf_recv++;
  snprintf(g_st.bf_last, sizeof g_st.bf_last, "%s=%s", topic, msg);
  st_log("bf rx %s", g_st.bf_last);

  char text[EVT_TEXT_CAP];
  snprintf(text, sizeof text, "%s=%s", topic, msg);
  evt_post(EVT_BF_MSG, (hdr & 1) ? 1 : 0, (int32_t)ml, text);  // a: retained flag
}

static void dispatch(uint8_t hdr, const uint8_t *body, size_t len) {
  switch (hdr & 0xF0) {
    case 0x30: on_publish(body, len, hdr); break;
    case 0xD0:
      g_st.bf_ping_ms = millis() - s_ping_t0;  // real round trip; 0 before the first answer
      break;
    case 0x40: break;  // PUBACK: we publish QoS 0, so nothing to retire
    case 0x90: st_log("bf: suback"); break;
    case 0x20:
      if (len >= 2 && body[1] != 0) st_log("bf: connack rc=%u", (unsigned)body[1]);
      break;
    case 0xE0: st_log("bf: server disconnect"); break;
    default: break;
  }
}

// ---------------------------------------------------------------- session
// 0 = ok, otherwise the reason logged as "bf: down N".
static int session_open(void) {
  if (!s_cli.connect(BEMFA_HOST, BEMFA_PORT, 5000)) return 1;
  s_cli.setNoDelay(true);

  uint8_t pkt[BEMFA_MSG_CAP];
  int n = mqtt_connect(pkt, sizeof pkt, BEMFA_UID, BEMFA_KEEPALIVE_S);
  if (!send_packet(pkt, n)) return 2;

  // CONNACK is the only proof the session is real; everything else is guesswork until then.
  bool connack = false;
  uint32_t t0 = millis();
  while (!connack && (uint32_t)(millis() - t0) < 5000) {
    uint8_t body[64];
    size_t len = 0;
    uint8_t hdr = 0;
    if (!read_packet(200, body, sizeof body, &len, &hdr)) continue;
    if ((hdr & 0xF0) != 0x20) continue;  // nothing else is legal before CONNACK
    if (len < 2 || body[1] != 0) return 3;
    connack = true;
  }
  if (!connack) return 3;

  uint16_t pid = 1;
  for (int i = 0; i < kSubCount; i++) {
    n = mqtt_subscribe(pkt, sizeof pkt, pid++, kSubs[i]);
    if (!send_packet(pkt, n)) return 4;
  }
  // SUBACK: wait briefly. A missing ack is not fatal (publishing still works), but it means
  // 米家 commands will not arrive, so it is worth a log line rather than a silent session.
  t0 = millis();
  bool suback = false;
  while (!suback && (uint32_t)(millis() - t0) < 3000) {
    uint8_t body[64];
    size_t len = 0;
    uint8_t hdr = 0;
    if (!read_packet(150, body, sizeof body, &len, &hdr)) continue;
    if ((hdr & 0xF0) == 0x90) suback = true;
    else dispatch(hdr, body, len);  // retained command can arrive before the SUBACK
  }
  if (!suback) st_log("bf: no suback");
  return 0;
}

static int session_run(void) {
  uint32_t last_ping = millis();
  uint32_t last_rx = millis();
  uint8_t pkt[BEMFA_MSG_CAP];

  for (;;) {
    if (!net_up()) return 10;
    if (s_kick) {  // deliberate: proves backoff + resubscribe + snapshot without touching Wi-Fi
      s_kick = false;
      return 99;
    }

    uint8_t body[BEMFA_MSG_CAP];
    size_t len = 0;
    uint8_t hdr = 0;
    if (read_packet(20, body, sizeof body, &len, &hdr)) {
      last_rx = millis();
      dispatch(hdr, body, len);
    }

    for (int i = 0; i < 4; i++) {
      bf_msg_t m;
      if (xQueueReceive(s_q, &m, 0) != pdTRUE) break;
      if (!send_pub(&m)) return 11;
    }
    flush_pending();

    if ((uint32_t)(millis() - last_ping) >= BEMFA_PING_MS) {
      int n = mqtt_ping(pkt, sizeof pkt);
      if (!send_packet(pkt, n)) return 12;
      s_ping_t0 = millis();
      last_ping = millis();
    }
    if ((uint32_t)(millis() - last_rx) > 3 * BEMFA_PING_MS) return 13;  // silent dead session
    if (!s_cli.connected() && s_cli.available() <= 0) return 14;

    vTaskDelay(1);
  }
}

static void link_task(void *) {
  uint8_t bi = 0;
  for (;;) {
    if (!net_up()) {
      set_state("idle");
      vTaskDelay(pdMS_TO_TICKS(500));
      continue;
    }

    set_state("conn");
    int rc = session_open();
    if (rc == 0) {
      s_up = true;
      g_st.bf_up = true;
      g_st.bf_connects++;
      bi = 0;
      set_state("up");
      st_log("bf: mqtt up");
      evt_post(EVT_BF_UP, 0, 0, nullptr);
      rc = session_run();
      s_up = false;
      g_st.bf_up = false;
      g_st.bf_drops++;  // every session_run() return is a lost session, deliberate kicks included
      st_log("bf: down %d", rc);
      evt_post(EVT_BF_DOWN, rc, 0, nullptr);
    }

    s_cli.stop();
    set_state("backoff");
    uint32_t wait = kBackoffMs[bi < kBackoffCount ? bi : kBackoffCount - 1];
    if (bi < kBackoffCount - 1) bi++;
    vTaskDelay(pdMS_TO_TICKS(wait));
  }
}

// ---------------------------------------------------------------- public
void bemfa_begin(void) {
  if (s_q) return;
  s_q = xQueueCreate(BF_OUTBOX, sizeof(bf_msg_t));
  set_state("idle");
  xTaskCreatePinnedToCore(link_task, "bemfa", BF_TASK_STACK, nullptr, BF_TASK_PRIO, nullptr, 0);
}

void bemfa_tick(void) {}

bool bemfa_up(void) { return s_up; }

void bemfa_kick(void) { s_kick = true; }

bool bemfa_publish(const char *topic, const char *msg) {
  if (!s_q || !topic || !msg) return false;
  bf_msg_t m;
  memset(&m, 0, sizeof m);
  strncpy(m.topic, topic, sizeof m.topic - 1);
  strncpy(m.msg, msg, sizeof m.msg - 1);
  m.retain = true;
  if (xQueueSend(s_q, &m, 0) != pdTRUE) {
    g_st.bf_drop_merge++;  // outbox full: the newer value wins by being dropped less often
    return false;
  }
  return true;
}

bool bemfa_publish_soon(const char *topic, const char *msg) {
  if (!topic || !msg) return false;
  int slot = -1;
  portENTER_CRITICAL(&s_pend_mux);
  for (int i = 0; i < BF_PEND; i++) {
    if (s_pend[i].used && strncmp(s_pend[i].topic, topic, BF_TOPIC_CAP - 1) == 0) {
      slot = i;
      break;
    }
  }
  if (slot < 0) {
    for (int i = 0; i < BF_PEND; i++) {
      if (!s_pend[i].used) {
        slot = i;
        break;
      }
    }
  }
  if (slot < 0) {
    portEXIT_CRITICAL(&s_pend_mux);
    g_st.bf_drop_merge++;
    return false;
  }
  strncpy(s_pend[slot].topic, topic, BF_TOPIC_CAP - 1);
  s_pend[slot].topic[BF_TOPIC_CAP - 1] = 0;
  strncpy(s_pend[slot].msg, msg, BEMFA_PUB_CAP - 1);
  s_pend[slot].msg[BEMFA_PUB_CAP - 1] = 0;
  s_pend[slot].retain = true;
  s_pend[slot].due = millis() + BEMFA_MERGE_MS;
  s_pend[slot].used = true;
  portEXIT_CRITICAL(&s_pend_mux);
  return true;
}

int bemfa_sub_count(void) { return kSubCount; }

const char *bemfa_sub(int i) { return (i >= 0 && i < kSubCount) ? kSubs[i] : ""; }
