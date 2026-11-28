// haier_cmd - control one drum through the gateway (BatchCmdReq).
//
// The whitelist is the M3 calibration (属性映射表.md §4): the Mijia switch may start and pause a
// wash, and nothing else. Temperature, spin, detergent, test commands are deliberately absent -
// one switch in 米家 should not be able to author a wash program.
//
//   start : remotePowerOn=true, onOffStatus=true, startProgram=1   (the documented entry point)
//   pause : startProgram=0      <- candidate ① from the calibration; the model has no pause field
//   stop  : onOffStatus=false   <- fallback ③ (cuts the program, door stays locked until it drains)
//
// `pause` is the one behaviour M4 cannot prove without a real machine: the model exposes no pause
// attribute. CLI `wash pause <n> stop` sends the fallback so both can be tried in one session.
#pragma once
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

bool haier_cmd_start(int drum);   // 1-based; false when the gateway is down
bool haier_cmd_pause(int drum);   // startProgram=0
bool haier_cmd_stop(int drum);    // onOffStatus=false (hard stop)

#ifdef __cplusplus
}
#endif
