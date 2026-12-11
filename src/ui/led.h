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

// 小爱的"测试灯"接管这个像素: -1 = not taken over (status pattern), 0 = forced off, 1 = on.
// It outranks the idle ladder on purpose - a lamp the voice assistant can switch has to stay
// lit while the panel is asleep, otherwise "打开测试灯" looks like nothing happened.
void led_lamp(int st);
int led_lamp_state(void);  // -1 = pattern, 0 = off, 1 = on

#ifdef __cplusplus
}
#endif
