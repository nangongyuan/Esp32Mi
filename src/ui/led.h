// The mono LED: the half of the UI nobody has to look up for.
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

void led_begin(void);
void led_tick(void);  // derives the pattern from lcd_mode(); call from loop()

// Identification/diagnostic overrides. Which pin the board's "always on" white light belongs to
// (the GPIO48 status LED or the charger's own indicator on GPIO3) cannot be read off a datasheet
// - it has to be poked. -1 = back to the pattern, 0..255 = force that duty on GPIO48.
void led_force(int level);
int led_forced(void);     // -1 = pattern, else the forced white level (CLI readback)
void led_chg(int state);  // 0 = drive low, 1 = drive high, -1 = hand the pin back to the charger

#ifdef __cplusplus
}
#endif
