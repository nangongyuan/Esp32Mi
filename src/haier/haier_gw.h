// haier_gw - the Haier device gateway (WSS) and the push decoder.
//
// Wire facts (banto6/haier core/device_gateway.py, verified shape):
//   POST /gmsWS/wsag/assign {"clientId","token"} -> {"agAddr":"http://1.2.3.4:port"}
//   connect  wss://<agAddr>/userag?token=<t>&agClientId=<t>
//   subscribe {"agClientId":c,"topic":"BoundDevs","content":{"devs":[<deviceId>...]}}
//   heartbeat {"agClientId":c,"topic":"HeartBeat","content":{"sn":"<32 rand>","duration":0}} / 60 s
//   push      {"agClientId":c,"topic":"GenMsgDown","content":{"businType":"DigitalModel",
//              "data":"<b64>"}}  ->  b64 -> {"args":"<b64>","dev":"<id>"}
//                                 -> b64(args) -> deflate -> {"attributes":[{name,value,..}]}
//   notify    businType DevOnlineNotify / DevOfflineNotify, data -> {"devs":[...]}
//
// Task layout: this module's task owns the connection lifecycle (assign, connect, subscribe,
// heartbeat, backoff). The socket itself belongs to link/ws_client, which also runs on_text -
// decoding happens there because the decoded document is only valid inside that callback.
//
// Memory: the whole decoder works out of PSRAM (two 24 KB base64 stages, one 128 KB inflate
// output, one 11 KB tinfl state). Nothing here allocates from the internal heap per message.
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

void haier_gw_begin(void);
bool haier_gw_up(void);

// Queue one text frame (JSON) to the gateway. Used by haier_cmd.
bool haier_gw_send(const char *json);

// Drop the session and reconnect (CLI `haier ws kick`; exercises backoff/subscribe/snapshot).
void haier_gw_kick(void);

// Force a REST snapshot now (the same poll the idle timer would do later).
void haier_gw_request_snapshot(void);

// Feed a canned GenMsgDown through the real decoder (CLI `haier ws fake`). Validates b64/inflate/
// attribute mapping without waiting for the cloud to push something.
void haier_gw_fake_push(void);

// Decode the canned frame n times in a row (CLI `haier ws soak <n>`), which is how the decode chain
// is actually validated: one run can pass by luck, a hundred cannot.
void haier_gw_fake_soak(int n);

#ifdef __cplusplus
}
#endif
