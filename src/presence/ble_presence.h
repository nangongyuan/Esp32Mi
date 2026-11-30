// M2：把这块板做成一个"HOGP 键盘"，让家人手机配对后自己回连——回连成功就是"在家"的信号。
//
// 为什么是外设（peripheral）而不是扫描器：iOS 不允许后台持续扫描，但会主动回连已配对的 HID
// 设备，而且回连是系统行为、不需要 App 也不需要用户操作。所以板子只负责"一直可以被连"。
//
// 连接事件不在这里做判定：GAP 回调只 evt_post(EVT_PR_CONN/EVT_PR_DISC)，由 loopTask 调
// presence_sm_conn/disc（去抖、上报都在那边）。这条纪律是上一块板踩过栈重入崩溃后定下的。
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// 起 NimBLE、注册 HOGP 服务、装 NVS bond 镜像、开始广播。返回 false 表示栈没起来
// （此时其余功能照常，presence 只是不可用）。
bool ble_presence_begin(const char *name);

// loop 每秒调：配对窗口倒计时、未加密链路超时踢出、重新挂广播、bond 落盘、槽位存盘。
void ble_presence_tick(void);

// 开 120 s（或指定时长）的配对窗口：窗口内允许陌生手机配对并占用一个成员槽。
void ble_presence_pair_window(uint32_t ms);

uint8_t ble_presence_bonds(void);  // NVS 里的 bond 数（0 = 从没配过对）

// 清掉某成员槽的 bond（同时断开在线链路）。返回 false = 该槽本来就没绑定。
bool ble_presence_unpair(uint8_t slot);

// 把"最近一次连上来的设备"绑到指定槽位：配对顺序和成员顺序不一致时的补救手段。
bool ble_presence_bind_slot(uint8_t slot);

// 槽位当前绑定的身份地址，形如 "P a4c13800b1c2"（P=public / R=random），未绑定则写空串。
bool ble_presence_slot_desc(uint8_t slot, char *out, size_t len);

// 清掉所有 bond 与槽位（换手机/彻底重来）。
void ble_presence_forget_all(void);

bool ble_presence_connected(uint8_t slot);

// 断开所有在线链路（不动 bond）。用途：现场验证"回连→在家 / 断开→可能离家"这条路径，
// 以及让手机强制重新走一次回连流程。
void ble_presence_drop(void);

// 广播总开关（诊断用）：off = 断链路并停广播，对端因此连不回来，可用来复现"人真的走远"；
// on = 恢复广播，已配对的手机会照常回连。不影响 bond 与槽位。
void ble_presence_radio(bool on);
bool ble_presence_radio_on(void);

// ---- 米家模块（src/mijia）共存接口 ----
// 广播恢复：mijia 模块用完广播实例后把 HOGP 帧内容装回去（复用 adv_start 的字段设置）。
// 返回 false = 没恢复（诊断关了广播 / 槽位已满），调用方应自行把广播停掉。
bool ble_presence_adv_restore(void);

// 米家帧正在占用空口（一次 135~270 ms 的突发）。
// adv_poll 靠它避开一件事：满槽时不要立刻把米家帧停掉，否则"第三个人回家"这条
// 最关键的边沿永远发不出去（三台手机连着 = 槽满 = adv 本来该停）。
bool mijia_adv_busy(void);

// 借用同一个 legacy 广播实例发一段自定义字段（MiBeacon）。
// 内部完成 stop→set_fields→set_rsp→start，并**复用本模块的 gap_event_cb**——
// 这一点是硬要求：谁起广播谁就得带回调，否则那段窗口里的连接事件会全部丢失。
// 返回 0 成功；<0 = 当前不该广播（诊断关闭 / 槽位已满 / 字段超长），调用方放弃本次。
struct ble_hs_adv_fields;   // 前置声明，避免本头文件拖入 NimBLE
int ble_presence_adv_custom(const struct ble_hs_adv_fields *adv,
                            const struct ble_hs_adv_fields *rsp,
                            uint16_t itvl_min, uint16_t itvl_max);

// 认领一条不参与 presence 判定的连接（米家 App 的 0xFE95 会话）：
// 取消 10 s 陌生设备踢出定时器、不再向它发 security request、不计入"槽位已满"。
// 返回 false = 该连接不在表里（已被踢或句柄失效）。
bool ble_presence_link_hold(uint16_t conn_handle);
void ble_presence_link_release(uint16_t conn_handle);

// GAP 事件先经米家模块识别（声明在 src/mijia/mijia.h，mijia_gap_event）：
// ble_presence.cpp 的 gap_event_cb 首先调用它，返回 true 表示米家已处理。

#ifdef __cplusplus
}
#endif
