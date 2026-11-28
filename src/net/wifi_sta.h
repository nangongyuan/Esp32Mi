// Wi-Fi STA with several saved profiles (iPhone hotspot / home router), reconnect backoff
// and SNTP. Non-blocking: net_begin() only scans and kicks the state machine, net_tick()
// advances it, so the LCD and the rest of loop() keep running while Wi-Fi comes up.
#pragma once
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

void net_begin(void);
void net_tick(void);
bool net_up(void);        // joined and got an IP
bool net_time_synced(void);  // SNTP done (wss:// certificate dates need this)
const char *net_ip(void);  // "0.0.0.0" while down

#ifdef __cplusplus
}
#endif
