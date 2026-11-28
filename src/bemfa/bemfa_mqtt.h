// 巴法云 link: one MQTT session carrying wash state/commands and one presence topic per member.
//
// Why MQTT and not the classic raw-TCP protocol on 8344: this 巴法云 account is an MQTT (type=1)
// account - subscribing over 8344 answers "res=0" and the topic never goes online, while the
// same topics created as type=1 work over MQTT (online=true, downlink delivered). The wire
// format below is therefore MQTT 3.1.1 with client id = 用户私钥, no user/pass, QoS 0.
//
// Everything runs in one dedicated task pinned to core 0 (next to the Wi-Fi stack) so a blocking
// socket read can never stall loopTask. The public API is queue-only: publishing copies the
// message and returns, so a caller inside the event handler or the CLI never touches the socket.
#pragma once
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

void bemfa_begin(void);   // create the outbox and start the link task
void bemfa_tick(void);    // loop-side housekeeping (currently only stats that need no work)
bool bemfa_up(void);      // MQTT session established and subscribed

// Drop the session on purpose. Exercises the same path a broker-side close takes (backoff,
// reconnect, resubscribe, snapshot) without having to unplug the router.
void bemfa_kick(void);

// Queue one message. `retain` is on for all state topics: a subscriber that joins later then
// reads the current value instead of waiting for the next edge.
bool bemfa_publish(const char *topic, const char *msg);

// Same, but the send is deferred by BEMFA_MERGE_MS and a later call for the same topic replaces
// the pending body. 海尔 pushes arrive in bursts of several attributes; without this, one wash
// edge would cost four publishes and trip the platform's rate limit.
bool bemfa_publish_soon(const char *topic, const char *msg);

// Topics this session subscribes to (the command side; uplink topics need no subscription).
int bemfa_sub_count(void);
const char *bemfa_sub(int i);

#ifdef __cplusplus
}
#endif
