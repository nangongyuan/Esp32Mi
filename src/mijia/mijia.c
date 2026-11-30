// mijia.c — 米家 BLE 接入实现（冒充 LYWSD03MMC，单 NimBLE host 共存方案）
//
// 移植来源：.tmp/miot-ble-sdk/esp32/t3pro_adv（实测绑定通过的工程）。
// 差异（按本项目约束重写）：
//   1. 不 nimble_port_init（ble_presence.cpp 已做过，这里只 add_svcs）
//   2. 广播不自起实例：借用 ble_presence 的唯一 legacy 实例（ble_presence_adv_custom）
//   3. 日志走 st_log，NVS 走自己的命名空间 "mijia"
//
// ============ 广播共存的调度设计（2026-11-30 重做）============
// 关键认识：已配对的手机是**按地址回连**的，广播内容里有 0x1812 只是为了"第一次被发现"。
// 所以只要地址不变、广播仍可连接，短暂换掉内容不会让 HOGP 手机连不回来——但"stop 的
// 那几十毫秒里恰好发起 CONNECT"会失败一次并重试。因此 MiBeacon 的空口占比被压到
// 极低，而不是原设计的 75%：
//   常态        广播 = HOGP（presence 自己的 adv_start 维持，一行不碰）
//   状态沿      突发 3 帧 ×2 轮（约 250 ms），随后立刻回 HOGP
//   心跳        每 MJ_HB_MS 一轮 3 帧（默认 5 min，米家侧在线判定/数值刷新）
//   绑定窗口    米家 hello 帧连续快广播（App 才扫得到），窗口结束/绑定成功即回 HOGP
// 未绑定且不在窗口内 → 一帧 MiBeacon 都不发（避免邻居误加设备，也去掉一类风险）。
//
// 帧形态必须用 v5_nomac：带 MAC 的 v5 光帧头就 18 B，加上 AD 结构后超过 31 B，
// ble_gap_adv_set_fields 会返回 EMSGSIZE——**广播一条都发不出去**（SDK 注释实测）。
// 网关按广播源地址归属设备，帧内 MAC 本来就是冗余。
// ---------------------------------------------------------------------------

#include <string.h>
#include <stdio.h>
#include <stdarg.h>
#include <math.h>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "miot_ble/miot_auth.h"
#include "miot_ble/miot_beacon.h"
#include "miot_ble/miot_device.h"
#include "miot_ble/miot_profiles.h"
#include "mijia.h"

#include "esp_mac.h"
#include "esp_random.h"
#include "nvs.h"

#include "nimble/nimble_port.h"
#include "host/ble_hs.h"
#include "host/ble_gatt.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

#include "../net/status.h"
#include "../haier/haier_model.h"
#include "../presence/ble_presence.h"

// ---- 档案常量（shuse.airm.ss006 树色空气检测仪）----
#define MJ_PID      0x6651
#define MJ_NAME     "SS006"
#define MJ_NVS_NS   "mijia"

// 广播节奏
#define MJ_SLOT_CNT        4        // 一轮 4 帧（温度/湿度/AQI/CO2 各一帧）
#define MJ_FRAME_GAP_MS    45       // 帧间隔：够一次广播事件（itvl 20~30ms）出空口
#define MJ_HB_DEFAULT_MS   (5UL * 60 * 1000)   // 心跳一轮（米家在线判定）
#define MJ_BIND_WINDOW_MS  120000
#define MJ_ADV_ITVL_MIN    32       // 20 ms（0.625ms 单位）
#define MJ_ADV_ITVL_MAX    48       // 30 ms
#define MJ_RUN_REFRESH_MS  60000UL  // 洗涤中：剩余分钟刷新一轮

// ---- 值编码（0x6651，见 mijia.h 注释）----
// 两个成员各占一槽；第 3 个成员槽留给 BLE 连接（PRESENCE_MAX=3 是连接上限），不上米家。
#if PRESENCE_MAX < 2
#error "mijia: 双成员编码（温度/湿度）要求 PRESENCE_MAX >= 2"
#endif

// 成员1 → 温度 3.1001（float ℃，云端 step 1）：26.0 在家 / 15.0 离家
#define MJ_TEMP_HOME  26.0f
#define MJ_TEMP_AWAY  15.0f
// 成员2 → 湿度 3.1008（float %）：45 在家 / 20 离家
#define MJ_HUM_HOME   45.0f
#define MJ_HUM_AWAY   20.0f

// 桶状态 → AQI 3.1028（u16，官方 range [0,600]）。米家只给阈值（高于/低于）条件，
// 所以码值必须在数轴上单调分段，每段能被一对阈值单独圈出来：
//    10 待机(<50) / 100 在洗(50~150) / 200 暂停(150~250) /
//   300 完成(250~400) / 450 故障(>400)
// ★不能沿用旧档 400/500/600/700/800：AQI 上限 600，700/800 会被云端判非法。
#define MJ_ST_IDLE   10
#define MJ_ST_RUN    100
#define MJ_ST_PAUSE  200
#define MJ_ST_DONE   300
#define MJ_ST_FAULT  450

// 焦点桶 → CO₂ 3.1029（u16，官方 range [0,8000]）= 桶号 × 1000 + 剩余分钟，
// 400 = 无桶在洗（400 ppm 是正常室内本底，比 0 更像真设备）。
// ★旧档用 ×10000，30000+ 直接超 8000 上限 → 云端 -704220043，必须降到 1000。
#define MJ_FOCUS_DRUM_UNIT 1000
#define MJ_FOCUS_NONE      400

// ---- 状态 ----
static miot_auth_t    s_auth;
static miot_device_t  s_dev;
static bool           s_started;
static bool           s_gatt_ok;       // 0xFE95 服务注册成功
static uint8_t        s_mac_air[6];    // 空中序（LSB first）：身份地址，只在 begin 取一次
static uint8_t        s_frame[32];
static uint8_t        s_flen;
static uint32_t       s_fcnt;
static uint32_t       s_bind_until_ms; // 绑定窗口截止（0=没有窗口）
static int8_t         s_member[PRESENCE_MAX];   // -1=unknown, 0=away, 1=home
static bool           s_app_connected; // 米家 App GATT 会话在线
static miot_prop_t   *s_tbl;           // plant 档案的属性表（spec 直连通道）
static size_t         s_tbl_cnt;
static uint32_t       s_hb_ms = MJ_HB_DEFAULT_MS;
static uint32_t       s_last_hb_ms;

// 发送状态机（非阻塞：loopTask 里每次只发一帧，绝不 vTaskDelay 卡住主循环）
static uint8_t        s_tx_left;       // 还剩几帧要发
static uint8_t        s_tx_slot;       // 下一帧用哪个槽
static uint32_t       s_tx_due_ms;     // 下一帧的时间点
static bool           s_adv_on_mj;     // 当前空口上是 MiBeacon 而不是 HOGP

static char           s_stat[128];

// 桶码注入（CLI `mijia wash` / `mijia focus`）：TTL 内压过 g_st 真值
static struct {
  uint16_t state;      // 桶状态码（AQI 槽）
  uint16_t focus;      // 焦点桶码（CO₂ 槽）
  uint32_t until_ms;   // 0 = 无注入
} s_inj;

// 独立环形日志：不复用 st_log 的缓冲——那份会被海尔 TLS 重试（hr: hs rc=-26880）
// 在几秒内冲干净，而认证只发生一次，错过就没了。这里自持一份，CLI "mijia log" 取。
// ★行数 24 → 48：完整一次绑定（A4/建链/A2/info/0x15/公钥/rand/confirm/did/证书）
//   就有 30+ 帧，24 行会把开头那几帧（恰恰是最关键的）挤掉。
#define MJ_LOG_LINES 48
#define MJ_LOG_CHARS 104
static char           s_mjlog[MJ_LOG_LINES][MJ_LOG_CHARS];
static uint8_t        s_mjlog_head;
static uint8_t        s_mjlog_cnt;

static void mj_logf(const char *fmt, ...) {
  char *dst = s_mjlog[s_mjlog_head];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(dst, MJ_LOG_CHARS, fmt, ap);
  va_end(ap);
  s_mjlog_head = (uint8_t)((s_mjlog_head + 1) % MJ_LOG_LINES);
  if (s_mjlog_cnt < MJ_LOG_LINES) s_mjlog_cnt++;
}

uint8_t mijia_log_count(void) { return s_mjlog_cnt; }
const char *mijia_log_line(uint8_t i) {
  if (i >= s_mjlog_cnt) return "";
  int idx = (int)s_mjlog_head - 1 - (int)i;
  while (idx < 0) idx += MJ_LOG_LINES;
  return s_mjlog[idx];
}

// ---- 原始报文 dump（绑定排查唯一有效线索）----
// 认证失败时「App 第 102 号错误」是它自己的枚举，跟设备侧没有任何一一对应。
// 唯一能定位的办法是把 App 实际写进来的字节逐帧看着走，所以默认就开着。
static bool s_raw_dump = true;

static void mj_dump_rx(uint16_t chr, const uint8_t *d, uint16_t n) {
  if (!s_raw_dump) return;
  char line[MJ_LOG_CHARS];
  int p = snprintf(line, sizeof line, "rx%04X %uB:", (unsigned)chr, (unsigned)n);
  uint16_t m = n > 18 ? 18 : n;
  for (uint16_t i = 0; i < m && p > 0 && p < MJ_LOG_CHARS - 4; i++)
    p += snprintf(line + p, MJ_LOG_CHARS - p, " %02X", d[i]);
  mj_logf("%s", line);
}

void mijia_set_raw_dump(bool on) { s_raw_dump = on; st_log("mj: raw=%d", (int)on); }

// miot_auth 状态机的日志出口（它默认走 printf，HWCDC 上读不回来）
static void mj_auth_log_cb(const char *line) { mj_logf("A| %s", line); }

// 启动诊断：st_log() 只进 LCD 环形缓冲，串口看不到。GATT 注册是整条链路唯一可能
// 在 setup 里静默失败的步骤，所以把它的返回码留在可被 CLI 读到的地方。
//   d[0] = 1 表示 mijia_begin() 确实被执行过（否则是调用点的问题，不是注册的问题）
//   d[1]/d[2] = ble_gatts_count_cfg / ble_gatts_add_svcs 的返回码（INT_MIN = 未走到）
#define MJ_DIAG_UNSET (-987654321)
static long           s_diag[3] = { 0, MJ_DIAG_UNSET, MJ_DIAG_UNSET };

// 前置声明（定义在文件末尾）
int  mj_port_random(void *user, uint8_t *out, size_t len);
void mj_port_log(void *user, int level, const char *tag, const char *fmt, ...);
bool mijia_gap_event(struct ble_gap_event *event);
static void mj_queue_tx(uint8_t rounds);

// SDK 的 GATT 承载（本文件下方实现，注册给 miot_auth_port / miot_port）
static int  mj_notify_0010(void *user, const uint8_t *d, size_t len);
static int  mj_notify_0019(void *user, const uint8_t *d, size_t len);
static int  mj_notify_spec(void *user, const uint8_t *d, size_t len);

static uint32_t mj_now(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

// 绑定窗口是否开着（窗口期空口是 MiBeacon，此时连进来的只能是米家 App）
static bool mj_window_open(void) {
  return s_bind_until_ms && (int32_t)(mj_now() - s_bind_until_ms) < 0;
}

// ---------------------------------------------------------------------------
// NVS：身份（bind 后云端下发的 did/bind_key 等）+ 帧计数（防重放不回跳）
// ---------------------------------------------------------------------------
static void mj_id_save(void *user, const miot_auth_identity_t *id) {
  (void)user;
  nvs_handle_t h;
  if (nvs_open(MJ_NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
  esp_err_t err = nvs_set_blob(h, "ident", id, sizeof(*id));
  if (err == ESP_OK) err = nvs_commit(h);
  nvs_close(h);
  st_log("mj: ident saved %s", err == ESP_OK ? "ok" : "FAIL");
}

static bool mj_id_load(void *user, miot_auth_identity_t *id) {
  (void)user;
  nvs_handle_t h;
  if (nvs_open(MJ_NVS_NS, NVS_READONLY, &h) != ESP_OK) return false;
  size_t len = sizeof(*id);
  esp_err_t err = nvs_get_blob(h, "ident", id, &len);
  nvs_close(h);
  return err == ESP_OK && len == sizeof(*id);
}

static void mj_fcnt_load(void) {
  nvs_handle_t h;
  if (nvs_open(MJ_NVS_NS, NVS_READONLY, &h) != ESP_OK) { s_fcnt = 1; return; }
  uint32_t v = 0;
  if (nvs_get_u32(h, "fcnt", &v) != ESP_OK || v == 0) v = 1;
  nvs_close(h);
  s_fcnt = v;
}

static void mj_fcnt_save(void) {
  nvs_handle_t h;
  if (nvs_open(MJ_NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
  nvs_set_u32(h, "fcnt", s_fcnt);
  nvs_commit(h);
  nvs_close(h);
}

// ---------------------------------------------------------------------------
// 值编码层：唯一编码点。槽表 + mj_values() + 两个桶码函数。
// 广播（mj_build_objs）与 spec 直连（mj_sync_spec → airm_set）共用这一份，
// 杜绝「列表页 26、详情页 25」的自相矛盾。
// ---------------------------------------------------------------------------
typedef struct {
  float    temp;   // ℃  （spec 3.1001 / 广播 0x4C01 f32）
  float    hum;    // %  （spec 3.1008 / 广播 0x4C08 f32）
  uint16_t aqi;    // 桶状态码（spec 3.1028 / 广播 0x4C1C u16）
  uint16_t co2;    // 焦点桶码（spec 3.1029 / 广播 0x4C1D u16）
} mj_vals_t;

// 桶状态码：聚合优先级 故障 > 完成 > 暂停 > 洗涤中 > 待机。
// 与 LCD 的聚合口径（故障>洗涤>完成）刻意不同：米家这边「洗完」必须赢，
// 否则三桶并发时完成提醒会被另一桶的「洗涤中」吞掉。
// WASH_DONE 是锁存态（取衣/开新程序前一直是 DONE），不依赖边沿。
static uint16_t mj_wash_state(void) {
  bool run = false, pause = false, done = false, fault = false;
  for (int i = 0; i < HAIER_MAX_DRUMS; i++) {
    uint8_t s = g_st.wash[i].state;
    if (s == WASH_FAULT) fault = true;
    else if (s == WASH_DONE) done = true;
    else if (s == WASH_RUN) run = true;
    else if (s == WASH_PAUSE) pause = true;
  }
  if (fault) return MJ_ST_FAULT;
  if (done)  return MJ_ST_DONE;
  if (pause) return MJ_ST_PAUSE;
  if (run)   return MJ_ST_RUN;
  return MJ_ST_IDLE;
}

// 焦点桶：正在洗（含暂停）的桶里取剩余最少的一只。
// 桶号从 1 起编号（CO₂ 1xxx=桶1）。WASH_U16_NA（0xFFFF）当 0 处理。
static uint16_t mj_wash_focus(void) {
  int best = -1;
  uint32_t best_r = 0xFFFFFFFFu;
  for (int i = 0; i < HAIER_MAX_DRUMS; i++) {
    const wash_drum_t *d = &g_st.wash[i];
    if (d->state != WASH_RUN && d->state != WASH_PAUSE) continue;
    uint32_t r = (d->remain_min == WASH_U16_NA) ? 0 : d->remain_min;
    if (r < best_r) { best_r = r; best = i; }
  }
  if (best < 0) return MJ_FOCUS_NONE;
  return (uint16_t)((best + 1) * MJ_FOCUS_DRUM_UNIT + (int)best_r);
}

// 注入生效点：CLI `mijia wash/focus` 写 s_inj，TTL 内压过 g_st 真值。
// 生效判定放这里而不是 tick 里，mj_values 的所有读者（slots/帧/spec）自动一致。
// ★两项各自独立：0 = 该项没注入（合法码里没有 0），继续用 g_st 真值。
//   否则 `mijia wash 300` 会顺手把焦点槽清成 0，看起来像"没桶在洗"。
static uint16_t mj_state_eff(void) {
  return (s_inj.until_ms && s_inj.state) ? s_inj.state : mj_wash_state();
}
static uint16_t mj_focus_eff(void) {
  return (s_inj.until_ms && s_inj.focus) ? s_inj.focus : mj_wash_focus();
}

static void mj_values(mj_vals_t *v) {
  v->temp = (s_member[0] > 0) ? MJ_TEMP_HOME : MJ_TEMP_AWAY;
  v->hum  = (s_member[1] > 0) ? MJ_HUM_HOME  : MJ_HUM_AWAY;
  v->aqi  = mj_state_eff();
  v->co2  = mj_focus_eff();
}

// ---- 槽表：一帧一个对象，4 帧一轮。加减槽只动这张表。 ----
// 编码类型由 field 决定（temp/hum 走 f32，aqi/co2 走 u16），不再单独记 kind。
enum { F_TEMP = 0, F_HUM, F_AQI, F_CO2 };

static const struct {
  uint16_t obj;
  uint8_t  field;
} k_slots[MJ_SLOT_CNT] = {
  { 0x4C01, F_TEMP },   // 3.1001 温度 = 成员1
  { 0x4C08, F_HUM  },   // 3.1008 湿度 = 成员2
  { 0x4C1C, F_AQI  },   // 3.1028 AQI  = 桶状态
  { 0x4C1D, F_CO2  },   // 3.1029 CO₂  = 焦点桶
};

static size_t mj_build_objs(uint8_t idx, uint8_t *objs) {
  mj_vals_t v;
  mj_values(&v);
  if (idx >= MJ_SLOT_CNT) idx = 0;
  uint16_t obj = k_slots[idx].obj;
  switch (k_slots[idx].field) {
  case F_TEMP: return miot_beacon_obj_f32(objs, obj, v.temp);
  case F_HUM:  return miot_beacon_obj_f32(objs, obj, v.hum);
  case F_AQI:  return miot_beacon_obj_u16(objs, obj, v.aqi);
  default:     return miot_beacon_obj_u16(objs, obj, v.co2);
  }
}

// spec 直连通道（App 详情页 READ 3.1001/3.1008/3.1028/3.1029）与广播值同一编码点。
static void mj_sync_spec(void) {
  mj_vals_t v;
  mj_values(&v);
  airm_set(v.temp, v.hum, v.aqi, v.co2);
}

static void mj_frame_load(uint8_t idx) {
  miot_beacon_cfg_t cfg = {};
  cfg.pid = MJ_PID;
  memcpy(cfg.mac_air, s_mac_air, 6);

  if (!s_auth.bound) {
    // 未绑定：hello 帧（12B，带 Capability + 0x1011 待绑定对象）。
    // solicited 位（bit9）恒置 1：App 靠它才会发起连接，不置就是"能扫到、连不上"。
    int fl = miot_beacon_frame_hello(&cfg, s_fcnt, 2, s_frame, sizeof(s_frame));
    if (fl < 0) { s_flen = 0; return; }
    s_frame[1] = 0x2A;   // v2 | registered=0 | authMode=2 | solicited=1
    s_flen = (uint8_t)fl;
    return;
  }

  memcpy(cfg.beacon_key, s_auth.id.bind_key, 16);
  uint8_t objs[16];
  size_t n = mj_build_objs(idx, objs);
  // v5_nomac：广播里放不下带 MAC 的形态（EMSGSIZE），接收方按源地址归属
  int fl = miot_beacon_frame_v5_nomac(&cfg, s_fcnt, objs, n, s_frame, sizeof(s_frame));
  if (fl < 0) { st_log("mj: frame rc=%d", fl); s_flen = 0; return; }
  s_flen = (uint8_t)fl;
}

// ---------------------------------------------------------------------------
// GATT：0xFE95 服务（对齐 SDK gatt_miot.c，ESP_LOG 换 st_log）
// ---------------------------------------------------------------------------
static const ble_uuid16_t mj_svc_uuid = BLE_UUID16_INIT(0xFE95);
static const ble_uuid16_t mj_c10 = BLE_UUID16_INIT(0x0010);
static const ble_uuid16_t mj_c19 = BLE_UUID16_INIT(0x0019);
static const ble_uuid16_t mj_c1a = BLE_UUID16_INIT(0x001A);
static const ble_uuid16_t mj_c1b = BLE_UUID16_INIT(0x001B);
static uint16_t s_h10, s_h19, s_h1a, s_h1b;
static uint16_t s_conn = BLE_HS_CONN_HANDLE_NONE;

// 0x0010 是复用通道：认证命令（A4/A2/24/15/13…）与 spec 数据帧（首字节 0x00）都从这进
// ★白名单必须覆盖 App 会用到的**每一条**认证短命令。漏一条（0x15）的后果是那一帧
//   被当成 spec 数据静默吃掉，认证停在那里、App 侧只报「标准认证失败」，设备侧零线索。
static int mj_is_auth_cmd(const uint8_t *d, uint16_t len) {
  if (len == 1 && d[0] == 0xA4) return 1;
  if (len != 4) return 0;
  /* 0x15 = GET_PUBKEY。★它的字节布局是 [15][ver_lo][ver_hi][00]，中间两个是
   * 版本号（实测 02 00），**不是 0 填充**。原白名单统一要求 d[1..3]==0，于是
   * 这一帧被当成 spec 数据吃掉 → App 永远等不到设备公钥 → 「标准认证失败」。
   * 这是 102 的直接原因，必须先于下面的零填充判断放行。 */
  if (d[0] == 0x15) return 1;
  if (d[1] || d[2] || d[3]) return 0;
  switch (d[0]) {
    case 0x0A: case 0x0B: case 0x0C: case 0x0D:   // appConfirm/appRandom/devConfirm/devRandom
    case 0x11: case 0x13:                         // REG_OK / BIND_KEY
    case 0x21: case 0x22: case 0x24: case 0xA2:   // LOGIN_OK / REG_FAIL / LOGIN / REGISTER
    case 0xA4: case 0xE2:                         // MTU / LOGIN_FAIL
      return 1;
    default:
      return 0;
  }
}

static int mj_gatt_access(uint16_t conn_handle, uint16_t attr_handle,
                          struct ble_gatt_access_ctxt *ctxt, void *arg) {
  (void)attr_handle; (void)arg;
  uint16_t ureq = ble_uuid_u16(ctxt->chr->uuid);
  /* 读：米家 App 在服务发现阶段可能读一下特征值探协议版本。原来这些特征值
   * 完全没有 READ 属性，读会直接回「read not permitted」，App 有可能就此放弃
   * （表现同样是「标准认证失败」，设备侧零日志）。现在给 READ 并回空值，
   * 至少把「谁在读、读哪个」记下来。 */
  if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
    mj_logf("gatt rd u=%04X", (unsigned)ureq);
    return 0;
  }
  if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) return 0;
  uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
  if (len > 512) return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
  /* ★这个回调跑在 NimBLE host 任务里，栈只有 CONFIG_BT_NIMBLE_HOST_TASK_STACK_SIZE
   *   = 5120 B。原来这里在栈上开 buf[512]，后面紧接着 ECDH 派生（mbedtls ECP
   *   要 2~3 KB）→ 栈溢出，表现为 "Guru Meditation (Double exception)"、
   *   PC 落在 mbedtls_cipher_update/_xt_context_save，App 表现为「连上就断」。
   *   写成 file-scope static：GATT 写回调在 host 任务里天然串行，不存在重入。 */
  static uint8_t s_wbuf[512];
  uint8_t *buf = s_wbuf;
  uint16_t got = 0;
  if (ble_hs_mbuf_to_flat(ctxt->om, buf, sizeof(s_wbuf), &got) != 0)
    return BLE_ATT_ERR_UNLIKELY;

  uint16_t u = ureq;
  // 栈水位：只在米家认证/会话特征值上打，串口能直接看出还剩多少余量（单位 B）
  if (u == 0x0010 || u == 0x0019) {
    static uint32_t s_hw_min = 0xFFFFFFFFu;
    uint32_t hw = (uint32_t)uxTaskGetStackHighWaterMark(NULL) * sizeof(StackType_t);
    if (hw < s_hw_min) {
      s_hw_min = hw;
      /* ★进 mijia 环形日志：st_log 只到 LCD，溢出排查时串口上是空的，
       *   上次「Stack canary triggered」就是靠这句才能知道余量还剩多少。 */
      mj_logf("wr %04X len=%u stack_left=%luB", (unsigned)u, (unsigned)got,
              (unsigned long)hw);
    }
  }
  mj_dump_rx(u, buf, got);

  // 认领会话：只有真的往 0xFE95 特征值写的这一方才是米家 App。
  // 认领前它只是 presence 眼里的"陌生设备"（10 s 自踢），认领后转为长期会话。
  if (!s_app_connected) {
    s_conn = conn_handle;
    s_app_connected = true;
    if (ble_presence_link_hold(conn_handle))
      st_log("mj: session claimed h=%u", (unsigned)conn_handle);
    else
      st_log("mj: session (no hold) h=%u", (unsigned)conn_handle);
  }

  switch (u) {
  case 0x0010:
    if (mj_is_auth_cmd(buf, got)) miot_auth_on_0010(&s_auth, buf, got);
    else miot_device_on_rx(&s_dev, buf, got);
    break;
  case 0x0019: miot_auth_on_0019(&s_auth, buf, got); break;
  case 0x001A:
  case 0x001B: miot_device_on_rx(&s_dev, buf, got); break;
  default: return BLE_ATT_ERR_UNLIKELY;
  }
  return 0;
}

// ★属性位对齐真机：App 侧订阅时写的 CCCD 值既可能是 0x0001(notify) 也可能是
//   0x0002(indicate)。原来只声明 NOTIFY，App 若按 indicate 订阅就会订阅失败、
//   收不到任何数据，然后报「标准认证失败」——设备侧看起来就是「订阅了、没反应」。
//   两种都声明，接收侧两个 bit 都认（见 mijia_gap_event / mj_notify）。
//   READ 一并加上：服务发现阶段被读时回空值，而不是 3 号「read not permitted」。
#define MJ_CHR_FLAGS  (BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE | \
                       BLE_GATT_CHR_F_WRITE_NO_RSP | BLE_GATT_CHR_F_NOTIFY | \
                       BLE_GATT_CHR_F_INDICATE)
static const struct ble_gatt_chr_def mj_chrs[] = {
  { .uuid = &mj_c10.u, .access_cb = mj_gatt_access,
    .flags = MJ_CHR_FLAGS,
    .val_handle = &s_h10 },
  { .uuid = &mj_c19.u, .access_cb = mj_gatt_access,
    .flags = MJ_CHR_FLAGS,
    .val_handle = &s_h19 },
  { .uuid = &mj_c1a.u, .access_cb = mj_gatt_access,
    .flags = MJ_CHR_FLAGS,
    .val_handle = &s_h1a },
  { .uuid = &mj_c1b.u, .access_cb = mj_gatt_access,
    .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
    .val_handle = &s_h1b },
  { 0 }  // no more characteristics
};

// ★必须是数组并以 .type=0 收尾：ble_gatts_count_cfg()/add_svcs() 都是沿着
//   数组往下走到 type==0 才停。传单个 struct 的地址会让它越界读相邻内存当服务定义，
//   直接返回 BLE_HS_EINVAL(3)，表现就是 mijia: disabled。
static const struct ble_gatt_svc_def mj_svc[] = {
  {
    .type = BLE_GATT_SVC_TYPE_PRIMARY,
    .uuid = &mj_svc_uuid.u,
    .characteristics = mj_chrs,
  },
  { 0 },   // 结束标记
};

// 给 ble_presence.cpp 用：它要在 nimble_port_freertos_init() 之前把这段服务
// 并进自己的 kSvcs。原因见 mijia.h 里的说明（GATT server 启动后无法再追加）。
const struct ble_gatt_svc_def *mijia_svc_def(void) { return mj_svc; }

static bool s_svc_prereg;   // presence 已代为注册（此时 mijia_begin 不得再 add_svcs）
void mijia_gatt_pre_registered(int ok) { s_svc_prereg = (ok != 0); }

// notify 出口：结果码 0x11/0x21 必须走 0x0010（App 只认这里）
static uint8_t s_tx_err;   // 发送失败只记前几次，避免把 48 行环形缓冲冲干净
static int mj_notify(uint16_t handle, const uint8_t *d, size_t len) {
  if (s_conn == BLE_HS_CONN_HANDLE_NONE || !handle) return -1;
  struct os_mbuf *om = ble_hs_mbuf_from_flat(d, len);
  if (!om) return -1;
  int rc = ble_gatts_notify_custom(s_conn, handle, om);
  /* ★CCCD 若按 indicate 订阅，notify 会被拒（rc != 0）。补一次 indicate，
   *   否则 App 侧表现就是「订阅成功、设备永远不说话」。 */
  if (rc != 0) {
    om = ble_hs_mbuf_from_flat(d, len);
    if (om) {
      int rc2 = ble_gatts_indicate_custom(s_conn, handle, om);
      if (rc2 == 0) rc = 0;
    }
  }
  if (rc != 0 && s_tx_err < 8) {
    s_tx_err++;
    mj_logf("tx h=%u %uB rc=%d (no cccd/enc?)", (unsigned)handle,
            (unsigned)len, rc);
  }
  return rc;
}

static int mj_notify_0010(void *user, const uint8_t *d, size_t len) {
  (void)user; return mj_notify(s_h10, d, len);
}
static int mj_notify_0019(void *user, const uint8_t *d, size_t len) {
  (void)user; return mj_notify(s_h19, d, len);
}
static int mj_notify_spec(void *user, const uint8_t *d, size_t len) {
  (void)user; return mj_notify(s_h10, d, len);   // spec 帧也走 0x0010（SDK 实测）
}

static void mj_session_drop(void) {
  if (s_conn != BLE_HS_CONN_HANDLE_NONE) ble_presence_link_release(s_conn);
  s_conn = BLE_HS_CONN_HANDLE_NONE;
  s_app_connected = false;
  miot_auth_on_disconnect(&s_auth);
  miot_device_session_reset(&s_dev);
}

// 只做"米家自己的清理"，连接/断开/MTU 全部**交还给 presence** 处理：
//   - CONNECT    presence 记链路（陌生设备 10 s 定时器），App 首次写 0x0010 时再认领
//   - DISCONNECT presence 释放链路并（slot==0xFF 时）不发 EVT_PR_DISC，不会误判离家
bool mijia_gap_event(struct ble_gap_event *event) {
  switch (event->type) {
  case BLE_GAP_EVENT_CONNECT:
    if (event->connect.status == 0) {
      uint16_t h = event->connect.conn_handle;
      mj_logf("gap conn h=%u", (unsigned)h);
      /* ★这里**不再**"窗口内的连接就认领"。曾经这么写，理由看起来也很硬：
       *   窗口期空口是 MiBeacon，HOGP 手机根本不会连。事实是已配对的手机
       *   （presence 那几台）会**周期性地自己回连**，跟空口播什么无关。
       *   一旦把它当成米家 App 认领，s_app_connected 立刻为真，tick 的空口调度
       *   就把广播交还 HOGP —— 米家帧再也没上过空口，手机上"附近设备"永远是空的。
       *   现场（2026-11-30 21:30）：`gap conn h=1` → `sub attr=24`(HID) → `enc chg`
       *   → 设备对着这台手机连发 4 次 device info。
       *   认领只认"真的碰了 0xFE95"的动作：写特征值(见 mj_gatt_access) 或
       *   订阅本模块的特征值(见下面的 SUBSCRIBE 分支)。 */
      if (mj_window_open())
        mj_logf("conn during bind window (not claimed yet, waiting for 0xFE95)");
    } else {
      mj_logf("gap conn FAIL st=%d", (int)event->connect.status);
    }
    return false;
  case BLE_GAP_EVENT_SUBSCRIBE: {
    /* attr_handle 是**特征值句柄**（不是 CCCD 句柄），reason 0=对端写 CCCD、
     * 1=从持久化恢复。两个 bit 都要看：App 可能按 indicate 订阅。 */
    uint16_t a = event->subscribe.attr_handle;
    const char *tag = "?";
    if (a == s_h10) tag = "10";
    else if (a == s_h19) tag = "19";
    else if (a == s_h1a) tag = "1A";
    else if (a == s_h1b) tag = "1B";
    int ready = event->subscribe.cur_notify || event->subscribe.cur_indicate;
    mj_logf("gap sub h=%u attr=%u(%s) n=%d/%d i=%d/%d rsn=%u",
            (unsigned)event->subscribe.conn_handle, (unsigned)a, tag,
            (int)event->subscribe.prev_notify, (int)event->subscribe.cur_notify,
            (int)event->subscribe.prev_indicate, (int)event->subscribe.cur_indicate,
            (unsigned)event->subscribe.reason);
    /* ★只有订阅**本模块的**特征值才算认领。presence 那几台手机连上来是为了 HID，
     *   订阅的是报告句柄（现场日志里的 attr=24），以前一并认领 → 会话被它们占住。
     *   米家 App 的订阅对象是 0x0019（日志里 `attr=35(19)`），两者一眼可分。 */
    int ours = (a == s_h10 || a == s_h19 || a == s_h1a || a == s_h1b);
    if (ready && ours) {
      if (!s_app_connected) {
        s_conn = event->subscribe.conn_handle;
        s_app_connected = true;
        if (ble_presence_link_hold(s_conn))
          st_log("mj: session claimed by sub h=%u", (unsigned)s_conn);
        else
          st_log("mj: session (no hold, sub) h=%u", (unsigned)s_conn);
      }
      s_auth.chan_ready = 1;
      s_tx_err = 0;   // 新通道，允许再记几次发送失败
      if (s_auth.state == MIOT_AUTH_ST_IDLE)
        s_auth.state = MIOT_AUTH_ST_REG_PUBKEY;
      /* ★★必须在订阅这一刻**重新排**一轮 device info。实测（Windows 端复现）：
       *   connect → 系统在 2.5 s 后才写 CCCD，而 connect 时排的 8 次重发
       *   （150 ms + 7×300 ms = 2.25 s）早就发完并归零了 → 订阅之后设备一声不吭，
       *   App 干等到超时，报「标准认证失败」。手机上的米家 App 也是先 connect、
       *   隔一会儿才订阅，所以这条路径是必经之路。
       *   info_sent=1 是压掉 poll 里 250 ms 的兜底，避免同一时刻发两份。 */
      s_auth.info_sent = 1;
      s_auth.info_at_ms = 0;
      s_auth.reg_resend_tries = 1;
      s_auth.reg_resend_at_ms = 1;   // poll: now+150 → 立刻交 device info
      mj_logf("info re-armed by subscribe");
    }
    return false;
  }
  case BLE_GAP_EVENT_MTU:
    /* MTU 决定 device info 走单帧还是分片：App 只接受单帧形态（见 send_device_info
     * 的注释），所以这个值必须真的传进认证层，不能只在日志里看看。 */
    miot_auth_set_mtu(&s_auth, (int)event->mtu.value);
    mj_logf("gap mtu=%u", (unsigned)event->mtu.value);
    return false;
  case BLE_GAP_EVENT_ENC_CHANGE:
    /* 手机侧若还留着这把 MAC 的旧配对信息，会主动发起加密。加密失败时
     * App 照样报「认证失败」，设备侧若不记这一行就完全看不到。rc=0 才是成功。 */
    mj_logf("gap enc chg st=%d", (int)event->enc_change.status);
    return false;
  case BLE_GAP_EVENT_DISCONNECT:
    /* 窗口期内无论有没有认领都记一笔：App 连上多久、以什么原因断开，
     * 是判「它自己放弃（窗口太短）」还是「我们把它踢了」的唯一线索。 */
    if (s_app_connected || mj_window_open())
      mj_logf("gap disc h=%u rc=%d%s", (unsigned)event->disconnect.conn.conn_handle,
              (int)event->disconnect.reason, s_app_connected ? "" : " (unclaimed)");
    /* ★句柄对不上也要清。App 反复连断时 s_conn 会被新连接覆盖（日志里
     *   `disc h=2` 与 `conn h=3` 交错），迟到的断开事件带着旧句柄到达，
     *   `== s_conn` 就永远不成立 —— 会话标志残留为真，tick 便一直走"App 在线"
     *   分支把空口交还 HOGP，绑定窗口里再也装不上 hello 帧。
     *   现场表现：米家删掉设备之后，怎么搜都搜不到。
     *   判据改成"我们记的那条链路是否还活着"，而不是句柄相等。 */
    if (s_app_connected) {
      struct ble_gap_conn_desc d;
      if (event->disconnect.conn.conn_handle == s_conn ||
          s_conn == BLE_HS_CONN_HANDLE_NONE || ble_gap_conn_find(s_conn, &d) != 0)
        mj_session_drop();
    }
    return false;   // presence 还要 link_free / 统计 disc
  default:
    return false;
  }
}

// ---------------------------------------------------------------------------
// 空口调度
// ---------------------------------------------------------------------------
// 把当前 s_frame 装到广播上。返回值 <0 表示没发出去（满槽/关广播/字段超长）。
static int mj_adv_install(void) {
  if (!s_flen) return -1;
  static const ble_uuid16_t uuid_fe95 = BLE_UUID16_INIT(0xFE95);
  uint8_t sd[32];
  int n = 0;
  sd[n++] = 0x95; sd[n++] = 0xFE;
  memcpy(sd + n, s_frame, s_flen);
  n += s_flen;

  struct ble_hs_adv_fields f = {};
  // ★不要加 flags。SDK 里唯一被官方 App 实测添加成功过的形态就是「UUID 列表 + service
  //   data」两段，示例注释明确写了：31B 预算 uuid(4)+svc(2+2+20)=28，所以不放 flags。
  //   加回 flags 多占 3B（总 27B，虽然不超限），但会让 AD 段顺序与那份黄金样本不一致——
  //   米家是按段解析的，多一段就多一个不确定因素，而这里没有任何收益。
  f.uuids16 = &uuid_fe95;
  f.num_uuids16 = 1;
  f.uuids16_is_complete = 1;
  f.svc_data_uuid16 = sd;
  f.svc_data_uuid16_len = (uint8_t)n;

  // 扫描响应：V2 信标头（0x038F），registered 位随绑定状态
  static uint8_t mfr[16];
  static struct ble_hs_adv_fields rsp;
  int m = 0;
  mfr[m++] = 0x8F; mfr[m++] = 0x03; mfr[m++] = 0x30;
  mfr[m++] = (uint8_t)(s_auth.bound ? 0x00 : 0x20);
  mfr[m++] = (uint8_t)(MJ_PID & 0xFF);
  mfr[m++] = (uint8_t)(MJ_PID >> 8);
  mfr[m++] = (uint8_t)s_fcnt;
  for (int i = 0; i < 6; i++) mfr[m++] = s_mac_air[i];
  mfr[m++] = 0x08;
  memset(&rsp, 0, sizeof rsp);
  rsp.mfg_data = mfr;
  rsp.mfg_data_len = (uint8_t)m;

  int rc = ble_presence_adv_custom(&f, &rsp, MJ_ADV_ITVL_MIN, MJ_ADV_ITVL_MAX);
  if (rc == 0) s_adv_on_mj = true;
  return rc;
}

// 发一帧（帧计数递增 → 装帧 → 上空口）
static bool mj_tx_one(uint8_t idx) {
  s_fcnt++;
  mj_frame_load(idx);
  if (!s_flen) return false;
  int rc = mj_adv_install();
  if (rc != 0) {
    if (rc != -2) st_log("mj: adv rc=%d", rc);   // -2=满槽，属于正常（别人正连着）
    return false;
  }
  return true;
}

// 排队 n 轮 4 帧（非阻塞，由 tick 逐帧推进）
static void mj_queue_tx(uint8_t rounds) {
  s_tx_left = (uint8_t)(MJ_SLOT_CNT * (rounds ? rounds : 1));
  s_tx_slot = 0;
  s_tx_due_ms = mj_now();
}

// 把空口交回 HOGP。满槽时 presence 的 restore 会拒绝（它的策略是满槽不广播），
// 那就自己把广播停掉——绝不能把米家帧留在空口上，否则 HOGP 侧再也等不到 adv_start。
static void mj_adv_giveback(void) {
  if (!s_adv_on_mj) return;
  s_adv_on_mj = false;          // 先清标志，adv_poll 才不会以为我们还占着
  if (!ble_presence_adv_restore() && ble_gap_adv_active())
    ble_gap_adv_stop();
}

// 给 ble_presence.cpp 的 adv_poll 用：满槽时别把我们这一帧掐掉
bool mijia_adv_busy(void) { return s_adv_on_mj; }

// ---------------------------------------------------------------------------
// 对外接口
// ---------------------------------------------------------------------------
bool mijia_begin(void) {
  s_diag[0] = 1;   // 到了这里，就排除了"调用点没接上"这一类原因
  // 身份地址：沿用 presence 的随机静态地址（NVS 里那把），没有 EXT_ADV 也只有一个身份。
  // 只在这里取一次——帧里的归属与 nonce 都靠它，中途变一次就是"网关解不开"。
  //
  // ★字节序：ble_hs_id_copy_addr 给的是 ble_addr_t.val，已经是**空中序（LSB first）**，
  //   而 esp_read_mac 给的是"人读序"，两者正好相反。所以：
  //     走 copy_addr      → 直接 memcpy（不要反转）
  //     退回 esp_read_mac → 必须反转
  //   搞错这一处不会报错，只会表现为"设备在线、页面永远没读数"（SDK 踩过同一个坑）。
  uint8_t own_addr_type = 0;
  bool got = false;
  if (ble_hs_id_infer_auto(0, &own_addr_type) == 0) {
    uint8_t own[6];
    if (ble_hs_id_copy_addr(own_addr_type == BLE_ADDR_RANDOM ? BLE_ADDR_RANDOM : BLE_ADDR_PUBLIC,
                            own, NULL) == 0) {
      memcpy(s_mac_air, own, 6);
      got = true;
    }
  }
  if (!got) {
    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_BT);
    for (int i = 0; i < 6; i++) s_mac_air[i] = mac[5 - i];
    st_log("mj: addr fallback to BT mac");
  }
  // 现场核对用：这行应与 presence 的 "ble: sync xx:xx:..." 地址字段完全一致
  // （两处都是人读序 MSB first，可直接逐字比对）。
  st_log("mj: addr %02x:%02x:%02x:%02x:%02x:%02x",
         s_mac_air[5], s_mac_air[4], s_mac_air[3], s_mac_air[2], s_mac_air[1], s_mac_air[0]);

  mj_fcnt_load();
  // 初值来自 presence 的当前状态，别一律当"离家"：开机时成员恰好在家的话，
  // 米家页面上就是 25.0，跟真实状态对着干。未知/可能离家一律按离家编码（保守）。
  for (int i = 0; i < PRESENCE_MAX; i++)
    s_member[i] = (g_st.pr_state[i] == PR_ST_HOME) ? 1 : 0;

  // GATT：0xFE95 加进同一个 host（ble_presence_begin 之后调用，此时 host 已 sync）。
  // ★★这里有个致命的时序坑（2026-11-30 实测定位）：NimBLE 的 GATT server 在 host
  //   任务里由 ble_gatts_start() **冻结**。冻结之后再 ble_gatts_add_svcs() 返回
  //   仍是 0，但属性根本不会进可发现表——客户端枚举只能到冻结那一刻的最后一个
  //   handle（实测 h≤28），0xFE95 整段消失。米家 App 发现不了服务，一个认证字节
  //   都不写，直接报「标准认证失败(102)」，设备侧除了 connect/subscribe 之外零日志。
  //   所以正常路径是：presence 在 nimble_port_freertos_init() 之前就把 mj_svc
  //   并进它的 kSvcs，并调 mijia_gatt_pre_registered(1)；只有没并成时才在这补注册。
  if (!s_svc_prereg) {
    int rc1 = ble_gatts_count_cfg(mj_svc);
    s_diag[1] = rc1;
    int rc2 = rc1 ? MJ_DIAG_UNSET : ble_gatts_add_svcs(mj_svc);
    s_diag[2] = rc2;
    if (rc1 || rc2) {
      st_log("mj: gatt cnt=%d add=%d (mijia disabled)", rc1, rc2);
      return false;
    }
  } else {
    s_diag[1] = 0;
    s_diag[2] = 0;
  }
  s_gatt_ok = true;
  /* 句柄表必须记下来：App 的 subscribe 事件只给「特征值句柄」，没有这张表就
   * 分不清它订阅的到底是我们的 0x0010 还是 HID 那边的特征值（本轮就卡在这里）。 */
  mj_logf("handles 10=%u 19=%u 1a=%u 1b=%u", (unsigned)s_h10, (unsigned)s_h19,
          (unsigned)s_h1a, (unsigned)s_h1b);

  // crypto 后端（mbedTLS → miot_crypto_ops）+ 认证状态机
  extern void miot_port_esp32_crypto_init(void);
  miot_port_esp32_crypto_init();

  static miot_port_t port = {};
  port.send_notify = mj_notify_spec;
  port.random = mj_port_random;
  port.log = mj_port_log;
  // airm_init 内部已经调过 miot_device_init，别再自己调一次
  airm_init(&s_dev, &port, &s_tbl, &s_tbl_cnt);

  static miot_auth_port_t ap = {};
  ap.notify_0010 = mj_notify_0010;
  ap.notify_0019 = mj_notify_0019;
  ap.save = mj_id_save;
  ap.load = mj_id_load;
  ap.random = mj_port_random;
  miot_auth_log_out = mj_auth_log_cb;   // 认证状态机日志 → 环形缓冲（CLI "mijia log"）
  miot_auth_init(&s_auth, &ap);

  // ECDH 预生成（约 390ms；放绑定路径里 App 会超时断开）
  miot_auth_prepare(&s_auth);

  s_started = true;
  s_last_hb_ms = mj_now();
  mj_sync_spec();   // 开机就把 spec 通道对齐当前 presence 状态
  st_log("mj: up %s fcnt=%lu", s_auth.bound ? "bound" : "unbound",
         (unsigned long)s_fcnt);
  return true;
}

void mijia_set_member(uint8_t slot, bool home) {
  if (!s_started || slot >= PRESENCE_MAX) return;
  int8_t v = home ? 1 : 0;
  if (s_member[slot] == v) return;    // 无沿不动作（判定源唯一原则）
  s_member[slot] = v;
  mj_sync_spec();
  if (!s_auth.bound) return;          // 未绑定：米家侧还没有设备实体可更新
  mj_queue_tx(2);                     // 事件沿：两轮 3 帧，抬网关收包率
  st_log("mj: slot%u -> %s", (unsigned)slot, home ? "home" : "away");
}

void mijia_set_heartbeat(uint32_t ms) {
  s_hb_ms = ms ? ms : MJ_HB_DEFAULT_MS;
  st_log("mj: heartbeat %lus", (unsigned long)(s_hb_ms / 1000));
}

void mijia_tick(void) {
  if (!s_started) return;
  uint32_t now = mj_now();

  /* 会话残影自愈（每秒一次）。任何路径漏清都会让 s_app_connected 卡在 true，
   * 而它一旦为真，下面"空口调度"就只会把广播交还 HOGP，绑定窗口形同虚设。
   * 与其信任可能带错句柄的断开事件，不如直接问协议栈这条链路还在不在。 */
  if (s_app_connected) {
    static uint32_t s_alive_ms;
    if ((uint32_t)(now - s_alive_ms) >= 1000) {
      s_alive_ms = now;
      struct ble_gap_conn_desc d;
      if (s_conn == BLE_HS_CONN_HANDLE_NONE || ble_gap_conn_find(s_conn, &d) != 0) {
        mj_logf("session stale (h=%u gone) -> drop", (unsigned)s_conn);
        mj_session_drop();
      }
    }
  }

  // 绑定窗口到期
  if (s_bind_until_ms && (int32_t)(now - s_bind_until_ms) >= 0) {
    s_bind_until_ms = 0;
    st_log("mj: bind window closed");
  }

  // 认证轮询（devConfirm 重发等）
  miot_auth_poll(&s_auth, now);

  // 登录成功 → 会话密钥交给 spec 层
  static bool logged = false;
  if (s_auth.logged_in && !logged) {
    logged = true;
    miot_device_set_session_keys(&s_dev, miot_auth_session_keys(&s_auth));
    st_log("mj: session up");
  } else if (!s_auth.logged_in && logged) {
    logged = false;
  }

  // 绑定状态沿：未绑定帧 → 加密帧；同时立刻发一轮数据帧，米家页面马上有值
  static bool was_bound = false;
  if (s_auth.bound != was_bound) {
    was_bound = s_auth.bound;
    st_log("mj: bind -> %d", was_bound);
    if (s_auth.bound) { mj_queue_tx(2); mj_fcnt_save(); }
  }

  // ---- 桶码 1 Hz 采样（mijia 自己读 g_st，ino 不接事件）----
  // 状态沿：两轮 4 帧；洗涤中：每 MJ_RUN_REFRESH_MS 一轮（剩余分钟才有分辨率）。
  // 注入（mijia wash/focus CLI）时用注入值，TTL 过期回落 g_st 真值。
  static uint16_t s_wash_st = MJ_ST_IDLE;
  static uint16_t s_wash_fo = MJ_FOCUS_NONE;
  static uint32_t s_run_tx_ms;
  static bool s_inj_init = false;
  if (!s_inj_init) { s_inj_init = true; s_wash_st = mj_wash_state(); s_wash_fo = mj_wash_focus(); }
  if (s_inj.until_ms && (int32_t)(now - s_inj.until_ms) >= 0) {
    s_inj.until_ms = 0;
    st_log("mj: wash inject expired");
  }
  {
    uint16_t st = mj_state_eff();
    uint16_t fo = mj_focus_eff();
    if (st != s_wash_st || fo != s_wash_fo) {
      s_wash_st = st; s_wash_fo = fo;
      mj_sync_spec();
      if (s_auth.bound && !s_app_connected) mj_queue_tx(2);
      st_log("mj: wash aqi=%u co2=%u", (unsigned)st, (unsigned)fo);
    } else if ((st == MJ_ST_RUN || st == MJ_ST_PAUSE) &&
               s_auth.bound && !s_app_connected &&
               (uint32_t)(now - s_run_tx_ms) >= MJ_RUN_REFRESH_MS) {
      s_run_tx_ms = now;
      mj_queue_tx(1);
    }
  }

  // ---- 空口：一次只做一件事，优先级 绑定窗口 > 待发帧 > 心跳 ----
  if (s_app_connected) {
    // App 会话在线：广播不用米家帧去抢（它已经在 GATT 上了），空口留给 HOGP
    s_tx_left = 0;
    mj_adv_giveback();
  } else if (s_bind_until_ms) {
    // 绑定窗口：hello 帧连续播（装上就一直发，不用反复 stop/start）。
    // 每 5s 重装一次只是兜底：万一 adv 被 connect/disconnect 或 presence 的
    // adv_poll 拉回 HOGP 帧，这里能把米家帧重新架上去。
    if (now - s_tx_due_ms >= 5000) {
      s_tx_due_ms = now;
      s_tx_left = 0;
      mj_tx_one(0);         // 未绑定时忽略 idx，发 hello
    }
  } else if (s_tx_left) {
    if ((int32_t)(now - s_tx_due_ms) >= 0) {
      mj_tx_one(s_tx_slot);
      s_tx_slot = (uint8_t)((s_tx_slot + 1) % MJ_SLOT_CNT);
      s_tx_left--;
      s_tx_due_ms = now + MJ_FRAME_GAP_MS;
    }
  } else if (s_adv_on_mj && (int32_t)(now - s_tx_due_ms) >= 0) {
    // 最后一帧也要占满一个帧间隔（20~30ms 才够一次广播事件出空口），
    // 所以交还 HOGP 放到下一个 tick，而不是发完立刻 stop。
    mj_adv_giveback();
    mj_fcnt_save();
  } else if (s_auth.bound && !s_adv_on_mj && (now - s_last_hb_ms >= s_hb_ms)) {
    s_last_hb_ms = now;
    mj_queue_tx(1);
  }
}

// ---- CLI ----
void mijia_cli_bind(uint32_t sec) {
  if (!s_started) { st_log("mj: disabled"); return; }
  if (sec < 30) sec = 30;
  if (sec > 1800) sec = 1800;
  s_bind_until_ms = mj_now() + sec * 1000UL;
  s_tx_left = 0;
  s_tx_due_ms = mj_now();
  mj_frame_load(0);
  mj_adv_install();
  st_log("mj: bind window %lus", (unsigned long)sec);
}

void mijia_cli_unbind(void) {
  /* ★先丢掉会话，再清身份。反过来的话 App 侧那条（可能已经死掉的）链路会继续
   *   让 s_app_connected 保持为真，绑定窗口开出来也播不出 hello 帧。 */
  mj_session_drop();
  nvs_handle_t h;
  if (nvs_open(MJ_NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
    nvs_erase_key(h, "ident");
    nvs_commit(h);
    nvs_close(h);
  }
  memset(&s_auth, 0, sizeof(s_auth));
  static miot_auth_port_t ap = {};
  ap.notify_0010 = mj_notify_0010;
  ap.notify_0019 = mj_notify_0019;
  ap.save = mj_id_save;
  ap.load = mj_id_load;
  ap.random = mj_port_random;
  miot_auth_log_out = mj_auth_log_cb;   // 认证状态机日志 → 环形缓冲（CLI "mijia log"）
  miot_auth_init(&s_auth, &ap);
  miot_auth_prepare(&s_auth);
  mj_adv_giveback();
  st_log("mj: unbound (re-pair via 米家App)");
}

const char *mijia_frame_text(void) {
  static char fb[176];
  if (!s_started) { snprintf(fb, sizeof fb, "mj frame: disabled"); return fb; }
  mj_frame_load(0);
  // 空中预算：uuid16 列表 = 1(len)+1(type)+2 = 4；svc data = 1+1+2+帧长
  int air = 8 + (int)s_flen;
  int pos = snprintf(fb, sizeof fb, "mj frame %uB air=%dB/%d %s fcnt=%lu: ",
                     (unsigned)s_flen, air, 31, air > 31 ? "OVER" : "ok",
                     (unsigned long)s_fcnt);
  for (int i = 0; i < (int)s_flen && pos < (int)sizeof(fb) - 4; i++)
    pos += snprintf(fb + pos, sizeof(fb) - pos, "%02X ", s_frame[i]);
  return fb;
}

const char *mijia_status_text(void) {
  if (!s_started) {
    snprintf(s_stat, sizeof s_stat,
             "mijia: disabled in=%ld cnt=%ld add=%ld (in=0 未被调用; cnt/add 为 NimBLE 返回码)",
             s_diag[0], s_diag[1], s_diag[2]);
    return s_stat;
  }
  snprintf(s_stat, sizeof s_stat,
           "mijia: %s gatt=%s conn=%s login=%d air=%s me=%d wife=%d aqi=%u co2=%u",
           s_auth.bound ? "bound" : "unbound", s_gatt_ok ? "ok" : "fail",
           s_app_connected ? "y" : "n", s_auth.logged_in,
           s_adv_on_mj ? "mj" : "hogp",
           s_member[0], s_member[1],
           (unsigned)mj_state_eff(), (unsigned)mj_focus_eff());
  return s_stat;
}

void mijia_test_set(int v) {
  for (int i = 0; i < PRESENCE_MAX; i++) s_member[i] = (int8_t)(v ? 1 : 0);
  mj_sync_spec();
  if (s_auth.bound) mj_queue_tx(2);
  else { mj_frame_load(0); mj_adv_install(); }
  st_log("mj: test all=%d", v);
}

// ---- 桶码注入（CLI 调试用，TTL 5 min，压过 g_st 真值）----
// state = 0 表示"这一项不动 g_st 真值"由调用方决定；这里不做语义解释，
// CLI 的 `mijia focus` 传 state=当前真值即可。
void mijia_wash_inject(uint16_t state, uint16_t focus, uint32_t ttl_ms) {
  s_inj.state = state;
  s_inj.focus = focus;
  s_inj.until_ms = mj_now() + ttl_ms;
  st_log("mj: inject aqi=%u co2=%u (%lus)", (unsigned)state,
         (unsigned)focus, (unsigned long)(ttl_ms / 1000));
}

// ---- 槽位自检（CLI `mijia slots`）：对象号 / 编码 / 当前值 ----
const char *mijia_slots_text(void) {
  static char b[192];
  mj_vals_t v;
  mj_values(&v);
  snprintf(b, sizeof b,
           "S0 0x4C01 f32 3.1001 温度 me %d -> %.1fC | S1 0x4C08 f32 3.1008 湿度 wife %u -> %.1f%%",
           s_member[0] > 0 ? 1 : 0, (double)v.temp,
           s_member[1] > 0 ? 1 : 0, (double)v.hum);
  return b;
}
const char *mijia_slots_text2(void) {
  static char b[192];
  mj_vals_t v;
  mj_values(&v);
  snprintf(b, sizeof b,
           "S2 0x4C1C u16 3.1028 AQI 桶st %u | S3 0x4C1D u16 3.1029 CO2 焦点 %u ppm",
           (unsigned)v.aqi, (unsigned)v.co2);
  return b;
}

// ---- port 回调：随机数 / 日志 ----
int mj_port_random(void *user, uint8_t *out, size_t len) {
  (void)user;
  esp_fill_random(out, len);
  return 0;
}

void mj_port_log(void *user, int level, const char *tag, const char *fmt, ...) {
  (void)user;
  // ★这里原来有 "if (level > 1) return;" —— MIOT_LOG_INFO 恰好等于 2，
  //   于是 REGISTER/LOGIN 的每一条关键日志都被丢掉，认证失败时设备侧零线索。
  //   认证一生只发生一次，日志必须全留。
  char *dst = s_mjlog[s_mjlog_head];
  int n = snprintf(dst, MJ_LOG_CHARS, "%s: ", tag ? tag : "miot");
  if (n < 0) n = 0;
  if (n > MJ_LOG_CHARS - 2) n = MJ_LOG_CHARS - 2;
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(dst + n, MJ_LOG_CHARS - n, fmt, ap);
  va_end(ap);
  s_mjlog_head = (uint8_t)((s_mjlog_head + 1) % MJ_LOG_LINES);
  if (s_mjlog_cnt < MJ_LOG_LINES) s_mjlog_cnt++;
  if (level <= 1) st_log("mj: %s", dst);   // 仅 WARN/ERROR 仍进 LCD
}
