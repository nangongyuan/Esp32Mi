// See haier_cmd.h.
#include "haier_cmd.h"

#include <Arduino.h>
#include <esp_random.h>
#include <stdio.h>
#include <string.h>

#include "../net/status.h"
#include "haier_client.h"
#include "haier_gw.h"
#include "haier_token.h"

static void rand_hex(char *out, int n) {
  static const char k[] = "0123456789abcdef";
  for (int i = 0; i < n; i++) out[i] = k[esp_random() & 0x0F];
  out[n] = 0;
}

// One BatchCmdReq envelope carrying one attribute set for one drum. Shape from
// banto6/haier device_gateway.py::_send_command; note sn/subSn/trace are independent randoms
// except subSn, which must be "<sn>:<index>".
static bool send_args(int drum, const char *args_json, const char *what) {
  if (!haier_gw_up()) {
    st_log("cmd: gateway down, %s dropped", what);
    return false;
  }
  const char *dev = haier_cl_drum_id(drum);
  if (!dev || !dev[0]) {
    st_log("cmd: drum %d unknown", drum + 1);
    return false;
  }
  char trace[33], sn[33];
  rand_hex(trace, 32);
  rand_hex(sn, 32);

  char msg[768];
  int n = snprintf(msg, sizeof msg,
                   "{\"agClientId\":\"%s\",\"topic\":\"BatchCmdReq\",\"content\":{\"trace\":\"%s\","
                   "\"sn\":\"%s\",\"data\":[{\"sn\":\"%s\",\"index\":0,\"delaySeconds\":0,"
                   "\"subSn\":\"%s:0\",\"deviceId\":\"%s\",\"cmdArgs\":{%s}}]}}",
                   haier_token_get(), trace, sn, sn, sn, dev, args_json);
  if (n <= 0 || (size_t)n >= sizeof msg) {
    st_log("cmd: envelope overflow");
    return false;
  }
  bool ok = haier_gw_send(msg);
  st_log("cmd: %s drum%d -> %s", what, drum + 1, ok ? "sent" : "queue full");
  if (ok) {
    // Optimistic: a pause/start changes nothing in the model until the cloud echoes it back, so
    // there is nothing to fake here - the next push or poll is the truth.
    g_st.bf_last_tx_ms = millis();
  }
  return ok;
}

bool haier_cmd_start(int drum) {
  if (drum < 0 || drum >= haier_cl_drums()) return false;
  return send_args(drum, "\"remotePowerOn\":\"true\",\"onOffStatus\":\"true\",\"startProgram\":\"1\"",
                   "start");
}

bool haier_cmd_pause(int drum) {
  if (drum < 0 || drum >= haier_cl_drums()) return false;
  return send_args(drum, "\"startProgram\":\"0\"", "pause");
}

bool haier_cmd_stop(int drum) {
  if (drum < 0 || drum >= haier_cl_drums()) return false;
  return send_args(drum, "\"onOffStatus\":\"false\"", "stop");
}
