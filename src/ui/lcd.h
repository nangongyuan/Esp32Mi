// The 240x240 status UI: the only output once the board is stuck behind a washing machine.
// Pages are HOME / WASH / WHO / LOG, cycled by a BOOT tap.
//
// The panel is output-only (no touch driver is compiled in): BOOT is the single local input and
// the serial CLI is the real console. Nothing on screen is drawn as if it could be tapped.
#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void lcd_begin(void);
void lcd_blank(void);
void lcd_splash(const char *line1, const char *line2);
void lcd_tick(void);       // redraw cadence, alerts, page timeout, dimming
void lcd_next_page(void);  // BOOT tap: HOME -> WASH -> WHO -> LOG -> HOME
int lcd_page(void);

void lcd_activity(void);
void lcd_hold(uint16_t held_ms);  // BOOT held: progress bar; 0 = released
bool lcd_dimmed(void);            // backlight below full (dim or asleep)
bool lcd_asleep(void);            // backlight off and the panel in SLPIN: no power at all

// Panel orientation: 0..3, persisted in NVS. Only needed to answer "which way is this glass
// mounted"; the firmware ships with the value measured on the reference unit.
void lcd_set_rotation(int r);
int lcd_rotation(void);

// Coarse state, shared with the LED so the panel and the light can never disagree.
// Order matters: it is a severity ranking.
#define LCD_MODE_BOOT 0
#define LCD_MODE_NO_WIFI 1
#define LCD_MODE_NO_CLOUD 2  // Bemfa (the 米家 bridge) is down
#define LCD_MODE_NO_HAIER 3  // Wi-Fi and Bemfa fine, Haier token/WSS is not
#define LCD_MODE_READY 4
#define LCD_MODE_WASHING 5
int lcd_mode(void);

#ifdef __cplusplus
}
#endif
