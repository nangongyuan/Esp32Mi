// The status light: the half of the UI nobody has to look up for.
//
// GPIO48 on this board is NOT a plain LED - it is a WS2812, one addressable pixel on an 800 kHz
// one-wire bus. LEDC PWM cannot drive it: the pixel decodes the edges it sees as a colour and
// latches it, which is how a board ends up with a permanently white light that ignores every
// level the pin is set to. rgbLedWrite() (core 3.3.0) emits a real frame on RMT, so "off" is
// really off and the colour can carry meaning.
//
// The pattern is derived from lcd_mode() rather than from g_st directly, so the light and the
// panel can never disagree (docs/ui-design.md 第七节).
#include "led.h"

#include <Arduino.h>

#include "esp32-hal-rgb-led.h"  // rgbLedWrite(): RMT-generated WS2812 frame

#include "../config.h"
#include "lcd.h"

// A pixel at full white is ~20 mA, which is more than this board should spend on a status light
// when the whole point of the idle ladder is to stop drawing power. 120 of 255 is still obvious
// from across the room.
#define LED_MAX 120

static uint32_t s_next;
static int s_force = -1;  // -1 = run the pattern; 0..255 = a fixed white level (pin identification)
static int s_lamp = -1;   // -1 = pattern; 0 = 小爱 said off; 1 = 小爱 said on
static uint8_t s_r = 0xFF, s_g = 0xFF, s_b = 0xFF;

// One frame per change only: repeating the same 24 RMT symbols at 25 Hz buys nothing.
static void show(uint8_t r, uint8_t g, uint8_t b) {
  if (r == s_r && g == s_g && b == s_b) return;
  s_r = r;
  s_g = g;
  s_b = b;
  rgbLedWrite(PIN_LED, r, g, b);
}

// Triangle wave, so the "breathing" is smooth without a sine table.
static uint8_t breathe(uint32_t t, uint32_t period, uint8_t lo, uint8_t hi) {
  uint32_t p = t % period;
  uint32_t half = period / 2;
  uint32_t x = p < half ? p * 2 : (period - p) * 2;
  return (uint8_t)(lo + (uint32_t)(hi - lo) * x / period);
}

// n flashes of 120 ms on / 120 ms off at the head of every period.
static uint8_t blinks(uint32_t t, uint32_t period, int n) {
  uint32_t p = t % period;
  for (int i = 0; i < n; i++) {
    uint32_t s = (uint32_t)i * 240;
    if (p >= s && p < s + 120) return LED_MAX;
  }
  return 0;
}

void led_begin(void) {
  // The pixel keeps whatever it latched across a reset (only a power cut clears it), so the first
  // frame of every boot is black rather than "whatever the last life left on the glass".
  s_r = s_g = s_b = 0xFF;
  show(0, 0, 0);
}

void led_force(int level) { s_force = level < 0 ? -1 : (level > 255 ? 255 : level); }
int led_forced(void) { return s_force; }

void led_lamp(int st) { s_lamp = st < 0 ? -1 : (st ? 1 : 0); }
int led_lamp_state(void) { return s_lamp; }

// GPIO3 is the charger's indicator. On most of these boards the IC drives it and the pin is left
// alone here - but a light that survives a dark screen has to be ruled in or out, and the only
// way is to sink/source the pin from software and look at the board.
void led_chg(int state) {
  if (state < 0) {
    pinMode(PIN_CHG_LED, INPUT);  // back to the charger IC (power.cpp reads CHG_DET, not this)
    return;
  }
  pinMode(PIN_CHG_LED, OUTPUT);
  digitalWrite(PIN_CHG_LED, state ? HIGH : LOW);
}

void led_tick(void) {
  uint32_t now = millis();
  if (now < s_next) return;
  s_next = now + 40;  // 25 Hz: invisible to the eye, and each frame is only 24 RMT symbols

  if (s_force >= 0) {
    show((uint8_t)s_force, (uint8_t)s_force, (uint8_t)s_force);
    return;
  }

  // 小爱 owned the pixel: obey it and nothing else. Warm white rather than full white, because
  // "on" is meant to be looked at, and LED_MAX is already the power budget of this battery board.
  if (s_lamp >= 0) {
    if (!s_lamp) show(0, 0, 0);
    else show(LED_MAX, LED_MAX * 3 / 4, LED_MAX / 4);
    return;
  }

  // The light follows the panel into the dark: while the screen is asleep the board is supposed
  // to draw nothing at all, and a glowing pixel in a bedroom is exactly what that rule is about.
  if (lcd_asleep()) {
    show(0, 0, 0);
    return;
  }
  if (lcd_dimmed()) {
    uint8_t l = breathe(now, 4000, 0, 8);
    show(l, l, l);
    return;
  }

  switch (lcd_mode()) {
    case LCD_MODE_NO_WIFI: {  // 3 red flashes: no network at all
      uint8_t l = blinks(now, 1500, 3);
      show(l, 0, 0);
      break;
    }
    case LCD_MODE_NO_CLOUD: {  // 2 amber: Wi-Fi fine, 巴法云 gone
      uint8_t l = blinks(now, 1500, 2);
      show(l, l * 3 / 8, 0);
      break;
    }
    case LCD_MODE_NO_HAIER: {  // 1 amber: the washer is not observable
      uint8_t l = blinks(now, 1500, 1);
      show(l, l * 3 / 8, 0);
      break;
    }
    case LCD_MODE_WASHING:  // steady green: busy, readable from 2 m
      show(0, LED_MAX, 0);
      break;
    case LCD_MODE_READY: {  // cyan breathing: alive
      uint8_t l = breathe(now, 2400, 16, LED_MAX);
      show(0, l, l);
      break;
    }
    default: {  // boot: one white blink per 2 s
      uint8_t l = blinks(now, 2000, 1);
      show(l, l, l);
      break;
    }
  }
}
