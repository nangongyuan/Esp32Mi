// mijia.h — 米家 BLE 接入（冒充 SS006 树色空气检测仪，PID 0x6651）
//
// 一句话：把「两位成员 presence」+「三桶洗衣机聚合」编码进一台"空气检测仪"的
// 四个广播槽，路由器网关（BE6500 Pro）解密入库，米家自动化按数值阈值触发。
// S3 上 HOGP/presence_sm 一行不改。
//
// 为什么是 0x6651（选型 2026-11-30 第二次，见 docs/米家-0x6651-设计.md）：
//   ① **添加流程没有任何额外步骤** —— 0x0098 花花草草必须绑植物（选绿萝），
//      而这一步实测反复「网络连接失败」，设备绑上了页面却进不去；
//   ② 官方 range 全部实测过（SDK §33.2）：AQI [0,600] 装状态码、
//      CO₂ [0,8000] 装焦点桶码，两个 u16 槽刚好对上；
//   ③ 温湿度是 f32 槽，成员值 26.0/15.0、45.0/20.0 都在 range 内。
//   代价：甲醛 3.1030 / TVOC 3.1031 只接受 [0,2]（超范围会打坏读口，§33.3），
//   本档案故意不上报这两项，米家页面上显示 ``--``。
//
// 槽位（2 成员 + 3 桶聚合；同一 MAC 一个米家实体，三桶不分三台设备）：
//   温度 3.1001 0x4C01 f32 = 成员1   home=26.0℃  away=15.0℃
//   湿度 3.1008 0x4C08 f32 = 成员2   home=45.0%   away=20.0%
//   AQI  3.1028 0x4C1C u16 = 桶状态  10待机/100洗/200暂停/300完成/450故障
//   CO₂  3.1029 0x4C1D u16 = 焦点桶  桶号×1000+剩余分钟（400=无桶在洗）
// AQI 与 CO₂ 职责分离：「桶2 洗完」不会盖掉「桶1 剩 45 分」，两个槽各答各的。
// ★米家自动化只支持阈值条件（高于/低于），码值单调分段保证每个状态可被
//   一对阈值单独圈出，不依赖「等于」。
// ★打包单位是 1000 不是 10000：CO₂ 上限 8000，30000+ 会被云端判 -704220043。
// 第 3 个成员槽留给 BLE 连接（PRESENCE_MAX=3 是连接上限），不上米家。
//
// 链路（对齐 .tmp/miot-ble-sdk/esp32/airm_adv 的实测代码）：
//   未绑定  广播 hello 帧（12B，FC 0x70/0x2A，带 Capability + 0x1011 待绑定对象）
//   绑定    0xA2 REGISTER → ECDH → 云下发 did(92B) → 回 0x11（走 0x0010/0x0019）
//   会话    0x24 LOGIN → devConfirm/appConfirm → 0x21
//   数据    绑定后广播 v5 加密帧（FC 0x58/0x59），bind_key 加密
//
// 与现有 BLE 的共存：
//   - HOGP 服务（0x1812）照常注册；米家服务（0xFE95 四特征值）一起 add_svcs
//   - 米家 App 的连接先走 presence 的"陌生设备"分支（不占成员槽、10s 自踢），
//     等它首次写 0xFE95 的 0x0010 特征值时才被认领为长期会话
//     （ble_presence_link_hold：取消踢出、不发 security request、不计入槽满）
//   - 广播：常态是 HOGP 自己的帧，**一行不碰**；只在状态沿(2×4帧)/心跳(1×4帧)/
//     绑定窗口时借用同一实例发 MiBeacon，发完立刻交还（ble_presence_adv_custom）
//   - 洗涤中每 60 s 补一轮（剩余分钟刷新），占空 0.3%
#pragma once
#include <stdbool.h>
#include <stdint.h>

#include "../config.h"

#ifdef __cplusplus
extern "C" {
#endif

// presence 成员 → 广播槽的值编码：
//   温度槽 = me（slot 0）   26.0℃ home / 15.0℃ away
//   湿度槽 = wife（slot 1） 45% home / 20% away
//   成员3（slot 2）不上米家（无槽位），系统仍识别。
// 桶码（mijia 自己 1 Hz 读 g_st，无需调用方喂值）：
//   AQI = 10/100/200/300/450（待机/洗/暂停/完成/故障，聚合序 故障>完成>暂停>洗）
//   CO₂ = 桶号×1000 + 剩余分钟（正在洗/暂停的桶取剩余最少；400 = 无桶在洗）
// 自动化写法：AQI 250~400 = 有桶洗完；AQI > 400 = 故障；CO₂ > 999 = 有桶在洗。
// CLI 里 mijia test 1 = 全部成员按 home 广播。

// 初始化（setup() 里 ble_presence_begin 之后调用）：
// 注册 0xFE95 GATT 服务、恢复 NVS 身份、预生成 ECDH 密钥。
// 返回 false 仅当 GATT 注册失败（此时米家功能整体停用，presence 不受影响）。
bool mijia_begin(void);

// ---- 0xFE95 服务的注册时机（★这条决定了米家 App 能不能"看见"设备）----
// NimBLE 的 GATT server 在 host 任务里被 ble_gatts_start() 冻结：此后再
// ble_gatts_add_svcs() 返回 0，但属性根本进不去可发现表（客户端只能枚举到
// 冻结那一刻的最后一个 handle）。实测后果是 0xFE95 整段消失 → 米家 App
// 发现不了服务 → 一个认证字节都不写，直接报「标准认证失败(102)」。
// 所以 presence 在 nimble_port_freertos_init() 之前，把 mijia_svc_def() 返回的
// 服务并进它自己的 kSvcs 一起注册，并调用 mijia_gatt_pre_registered(1) 告知；
// 这样 mijia_begin() 里就不必（也不能）再 add_svcs。
struct ble_gatt_svc_def;
const struct ble_gatt_svc_def *mijia_svc_def(void);
void mijia_gatt_pre_registered(int ok);

// 每秒调用（loop() 里，与 ble_presence_tick 并列）：
// 广播调度（MiBeacon 帧与 HOGP 帧交替）、认证轮询、心跳维持。
void mijia_tick(void);

// presence 状态镜像：EVT_PR_CHANGE 处理器里调用（loopTask 上下文）。
// slot: 0..PRESENCE_MAX-1；home: 该成员是否在家。
// 只在状态沿排队一次突发广播（非阻塞），平时心跳重发当前值。
void mijia_set_member(uint8_t slot, bool home);

// 心跳周期（默认 5 min）：米家侧靠它维持在线判定与数值刷新。
// 太短会频繁借空口，太长米家页面会显示离线/数值滞后。
void mijia_set_heartbeat(uint32_t ms);

// ---- CLI（src/cli/cli.cpp 的 "mijia" 命令转发到这里）----
// mijia bind [s]    开绑定窗口（默认 180s）：未绑定 hello 帧 solicited=1 + 20~30ms 快广播。
//                   窗口内空口归米家，窗口一到立刻还 HOGP——所以搜索必须发生在窗口内。
// mijia status      身份/会话/广播状态一行（含当前 aqi/co2 桶码）
// mijia unbind      清 NVS 身份回到未绑定
// mijia test <v>    手动改两成员广播值（验证用，v=0|1）
// mijia hb <sec>    改心跳周期（默认 300s）
// mijia slots       四槽位自检：对象号 / spec 编号 / 当前值（对比米家页面用）
// mijia wash <code> [drum min] 注入桶状态码 10/100/200/300/450（5 min TTL）
// mijia focus <d> <min> 注入焦点桶 d=1..3（CO₂ = d×1000+min；0 0 = 清除）
void mijia_cli_bind(uint32_t sec);
// 当前广播帧自检：帧十六进制 + 空中预算。扫不到时先用它确认"到底发了什么"。
const char *mijia_frame_text(void);
// 独立认证日志（环形，最多 48 行，0 = 最新）。认证只发生一次，出问题只能靠它。
uint8_t mijia_log_count(void);
const char *mijia_log_line(uint8_t i);
// 原始报文 dump 开关（默认开）。关掉可以只留状态机日志。
void mijia_set_raw_dump(bool on);
void mijia_cli_unbind(void);
const char *mijia_status_text(void);   // 静态缓冲，立即消费
void mijia_test_set(int v);
// 桶码注入（state = AQI 状态码；focus = CO₂ 焦点码；ttl 后自动回落 g_st 真值）
void mijia_wash_inject(uint16_t state, uint16_t focus, uint32_t ttl_ms);
// 槽位自检两行（静态缓冲，立即消费）
const char *mijia_slots_text(void);
const char *mijia_slots_text2(void);

// GAP 事件挂钩（ble_presence.cpp 的 gap_event_cb 首先调用）：
// 返回 true = 该事件归米家模块，presence 不再处理。
// 现在只有一种情况会返回 true：会话断开时先做米家侧清理，然后仍返回 false
// 让 presence 归还链路——即当前实现恒返回 false，钩子只用于观测与清理。
struct ble_gap_event;
bool mijia_gap_event(struct ble_gap_event *event);

#ifdef __cplusplus
}
#endif
