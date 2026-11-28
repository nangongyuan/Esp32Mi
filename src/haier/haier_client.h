// haier_client.h - the REST calls that need a ready token: device discovery and the digital
// model dump (M3), plus the WSS gateway assignment stub for M4. Everything runs on the haier
// task via a command queue so the HTTP path stays single-threaded (one TLS at a time).
//
// 三桶洗衣机: the appliance shows up as a *set* of washer devices (one per drum), not one device
// with three sections - that is what the account's deviceinfos list decides, so discovery keeps
// every washer it finds (up to HAIER_MAX_DRUMS) and dumps each model separately. Drum order is
// the order the cloud returns them; `haier dump` prints the mapping so the index can be checked
// against the physical drums before M4 wires the topics.
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  HR_CL_IDLE = 0,
  HR_CL_RUNNING,
} hr_cl_state_t;

// Queue a discovery: deviceinfos -> collect every washer (1..HAIER_MAX_DRUMS) -> save their
// deviceIds to NVS -> pull each digital model -> dump to the serial console (that dump is the
// M3 calibration artifact). `raw` also prints the verbatim JSON of deviceinfos and of each
// model, which is how a drum whose structure is not "one device per drum" gets diagnosed.
bool haier_cl_discover(void);
bool haier_cl_discover_raw(bool raw);
void haier_cl_begin(void);   // start the client task (after haier_token_begin)

// Compact read: one line per known drum with runningMode / onOff / remaining / door / startProgram.
// This is the M4 read path and the cheapest way to poll "did the state actually change".
bool haier_cl_state(void);

// Silent poll: same fetch as `haier state`, no console dump, feeds haier_model. This is what the
// gateway calls after subscribing and whenever pushes have been quiet for a while.
bool haier_cl_poll(void);

// Gateway assignment (M4): POST /gmsWS/wsag/assign, then haier_cl_gw_addr() returns
// "wss://host:port" (the agAddr with its scheme rewritten, as the reference does). Both run on
// the client task so HTTPS stays single-threaded - the gateway task never touches TLS directly.
bool haier_cl_gw_assign(void);
bool haier_cl_gw_addr(char *out, size_t cap);

// deviceId -> 0-based drum index, -1 when it is not one of ours (pushes also carry other devices).
int haier_cl_drum_index(const char *device_id);

// Query: last discovery results (also filled into g_st where applicable).
bool haier_cl_running(void);
int haier_cl_devices_seen(void);      // all devices in the account (any type)
int haier_cl_drums(void);             // washers found, 0..HAIER_MAX_DRUMS
const char *haier_cl_drum_id(int i);  // "" when i >= haier_cl_drums()
const char *haier_cl_drum_name(int i);
const char *haier_cl_wash_id(void);   // drum 0, kept for the single-device M4 path
const char *haier_cl_wash_name(void);

// Fix the drum order without re-discovering: 1-based indices, persisted to NVS. The cloud's
// order need not match the physical drums, and M4 binds topics to indices.
bool haier_cl_swap(int a, int b);

// Rename a drum (1-based). The cloud names are useless for telling drums apart
// (they are 滚筒洗衣机 / 滚筒洗衣机3 / 滚筒洗衣机2), so the calibrated order usually gets
// relabelled to 左桶/右桶/下桶. Persisted; survives reflash because it lives in NVS.
bool haier_cl_rename(int idx, const char *name);

#ifdef __cplusplus
}
#endif
