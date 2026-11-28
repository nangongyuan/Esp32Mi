// The mono LED: the half of the UI nobody has to look up for.
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

void led_begin(void);
void led_tick(void);  // derives the pattern from lcd_mode(); call from loop()

#ifdef __cplusplus
}
#endif
