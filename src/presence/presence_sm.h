// 家庭成员在家/离家的判定内核，与 BLE 解耦。
//
// 之所以先于 BLE 落地：这套"连接=在家 / 断开→75s 去抖→离家 / 只在状态沿上报"的逻辑是
// presence 的真正语义，电话回连只是它的输入源。用 CLI 的 `present <n> <0|1>` 就能完整验收
// （含 75 秒去抖），等 M2 把 GAP 回调接上时，只需要调用 presence_sm_conn/disc 两行。
//
// 去抖为什么是 75 s：手机走进电梯、塞进口袋、经过信号死角都会断链，但都在一分钟量级；
// 真人离家会持续断开。宁可晚 75 秒报"离家"，也不要一次误报把家里的自动化全触发。
#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void presence_sm_init(void);                     // 成员名取自 secrets.h 的 PRESENCE_MEMBERS
void presence_sm_conn(uint8_t slot);              // 手机连上：立刻 在家
void presence_sm_disc(uint8_t slot);              // 手机断开：先 可能离家，75 s 后 离家
void presence_sm_force(uint8_t slot, bool home);  // CLI/手工覆盖，跳过去抖
void presence_sm_tick(void);                      // 每秒调用：处理去抖到期
uint8_t presence_sm_slots(void);
const char *presence_sm_name(uint8_t slot);

#ifdef __cplusplus
}
#endif
