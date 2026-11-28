// 把 NimBLE 的 bond 存到 NVS：断电重启后手机才能"静默回连"。
//
// 这块板的 Arduino core（3.3.0）编译时没开 CONFIG_BT_NIMBLE_NVS_PERSIST，所以
// ble_store_config_init() 只装了一个 RAM store——重启即丢 bond，而丢 bond 的后果不是"要重新配对"
// 这么简单：iOS 还留着旧 bond，会拿旧 LTK 来连，我们这边没有，链路加密失败，于是"连上但不通"。
//
// 做法是不改 store 的语义，只在外面包一层：ble_hs_cfg 的三个回调改成我们的包装函数，先转给
// 原来的 ble_store_config_*（RAM 里那份仍是权威），成功后打脏标记；脏了等 loop 里再整块落盘
// （写 flash 有几十毫秒，绝不能在 BLE host task 或 GAP 回调里做）。
//
// 回灌必须走 ble_store_write_peer_sec()：它内部除了写 store 还会把 peer IRK 写进控制器的
// resolving list（ble_store.c 里就是这么调的），这是手机用 RPA 回连时能被认出来的前提。
// 这一步要在 host 和 controller sync 之后做，所以 load 是从 sync 回调里调的。
#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// 包装 RAM store，必须在 ble_store_config_init() 之后、host 启动之前调用。
void nvs_bond_store_begin(void);

// 开机回灌（含控制器 IRK 表）。返回恢复的条目数；由 sync 回调触发，重复调用无副作用。
int nvs_bond_store_load(void);

// loopTask 每秒调：脏了就落盘，内部限速。
void nvs_bond_store_tick(void);

// bond 数（peer_sec 条目），0 = 这块板从没配过对。
uint8_t nvs_bond_store_count(void);

// 列出已绑定身份地址，返回条数。out 每行 21 字节（17 字符地址 + 类型前缀）。
int nvs_bond_store_list(char out[][21], int max);

// 给其它模块用：手工改动 store 后置脏（例如 unpair）。
void nvs_bond_store_mark_dirty(void);

#ifdef __cplusplus
}
#endif
