// See mqtt_pkt.h. Every packet is: 1 byte type|flags, 1..4 byte remaining length, then the body.
// The body length is computed first (so the varint can be written in front of it) instead of
// building backwards - fewer moves, and the arithmetic is small enough to eyeball.
#include "mqtt_pkt.h"

#include <string.h>

static size_t varint_len(size_t v) {
  if (v < 128) return 1;
  if (v < 16384) return 2;
  if (v < 2097152) return 3;
  return 4;
}

// Writes the remaining-length varint, returns bytes written.
static size_t varint_put(uint8_t *p, size_t v) {
  size_t n = 0;
  do {
    uint8_t b = (uint8_t)(v % 128);
    v /= 128;
    if (v) b |= 0x80;
    p[n++] = b;
  } while (v);
  return n;
}

// Puts "1 byte header + varint(bodylen)" at out, returns the total prefix size.
static size_t put_header(uint8_t *out, size_t cap, uint8_t hdr, size_t body) {
  size_t hl = 1 + varint_len(body);
  if (hl > cap) return 0;
  out[0] = hdr;
  varint_put(out + 1, body);
  return hl;
}

static size_t put_str(uint8_t *p, const char *s) {
  size_t n = strlen(s);
  if (n > 0xFFFF) n = 0xFFFF;
  p[0] = (uint8_t)(n >> 8);
  p[1] = (uint8_t)(n & 0xFF);
  memcpy(p + 2, s, n);
  return n + 2;
}

int mqtt_connect(uint8_t *out, size_t cap, const char *client_id, uint16_t keepalive_s) {
  if (!client_id) return -1;
  size_t idlen = strlen(client_id);
  if (idlen > 0xFFFF) return -1;
  // "MQTT" + level + flags(clean session) + keepalive + client id
  size_t body = 2 + 4 + 1 + 1 + 2 + 2 + idlen;
  size_t hl = put_header(out, cap, 0x10, body);
  if (!hl || hl + body > cap) return -1;
  uint8_t *p = out + hl;
  size_t n = put_str(p, "MQTT");
  p[n++] = 4;     // protocol level 3.1.1
  p[n++] = 0x02;  // clean session; no will, no user/pass (巴法云 authenticates on client id)
  p[n++] = (uint8_t)(keepalive_s >> 8);
  p[n++] = (uint8_t)(keepalive_s & 0xFF);
  n += put_str(p + n, client_id);
  return (int)(hl + n);
}

int mqtt_subscribe(uint8_t *out, size_t cap, uint16_t pid, const char *topic) {
  if (!topic) return -1;
  size_t tlen = strlen(topic);
  size_t body = 2 + 2 + tlen + 1;
  size_t hl = put_header(out, cap, 0x82, body);  // type 8 (subscribe) | flags 0x02
  if (!hl || hl + body > cap) return -1;
  uint8_t *p = out + hl;
  size_t n = 0;
  p[n++] = (uint8_t)(pid >> 8);
  p[n++] = (uint8_t)(pid & 0xFF);
  n += put_str(p + n, topic);
  p[n++] = 0;  // requested QoS 0
  return (int)(hl + n);
}

int mqtt_publish(uint8_t *out, size_t cap, const char *topic, const char *payload, bool retain) {
  if (!topic) return -1;
  if (!payload) payload = "";
  size_t tlen = strlen(topic), plen = strlen(payload);
  size_t body = 2 + tlen + plen;
  size_t hl = put_header(out, cap, (uint8_t)(0x30 | (retain ? 1 : 0)), body);
  if (!hl || hl + body > cap) return -1;
  uint8_t *p = out + hl;
  size_t n = put_str(p, topic);
  memcpy(p + n, payload, plen);
  return (int)(hl + n + plen);
}

int mqtt_puback(uint8_t *out, size_t cap, uint16_t pid) {
  if (cap < 4) return -1;
  out[0] = 0x40;
  out[1] = 0x02;
  out[2] = (uint8_t)(pid >> 8);
  out[3] = (uint8_t)(pid & 0xFF);
  return 4;
}

int mqtt_ping(uint8_t *out, size_t cap) {
  if (cap < 2) return -1;
  out[0] = 0xC0;
  out[1] = 0x00;
  return 2;
}

int mqtt_disconnect(uint8_t *out, size_t cap) {
  if (cap < 2) return -1;
  out[0] = 0xE0;
  out[1] = 0x00;
  return 2;
}
