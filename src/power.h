// Battery voltage + charger detection, see power.cpp.
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

void power_begin(void);
void power_tick(void);  // cheap: samples at most once a second, writes g_st.vbat_mv/charging/batt_pct

#ifdef __cplusplus
}
#endif
