// web_ui - see web_ui.cpp. Two calls: bring the server up once, then let loop() pump it.
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

void web_begin(void);
void web_tick(void);  // call from loop(): serves at most one pending request per call

#ifdef __cplusplus
}
#endif
