// MQTT 3.1.1 control-packet encoders, nothing else.
//
// Kept as plain C on purpose: a packet builder is the one part of the link that can be checked
// byte for byte against a capture, and it must not drag WiFiClient or FreeRTOS into that check.
// QoS is fixed at 0 - every 巴法云 topic this firmware uses (sensor text, on/off switch) is
// fire-and-forget, and QoS 0 is what the platform documents for plain publishes. Anything the
// broker sends with QoS 1 is still acked, so a 米家 command is never redelivered for ever.
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Each returns the packet length written to `out`, or -1 if `cap` cannot hold it.
int mqtt_connect(uint8_t *out, size_t cap, const char *client_id, uint16_t keepalive_s);
int mqtt_subscribe(uint8_t *out, size_t cap, uint16_t pid, const char *topic);
int mqtt_publish(uint8_t *out, size_t cap, const char *topic, const char *payload, bool retain);
int mqtt_puback(uint8_t *out, size_t cap, uint16_t pid);
int mqtt_ping(uint8_t *out, size_t cap);
int mqtt_disconnect(uint8_t *out, size_t cap);

#ifdef __cplusplus
}
#endif
