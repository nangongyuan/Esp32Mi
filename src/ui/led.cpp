// GPIO48 is a single colour, so the only two things it can say are "how bright" and "in what
// rhythm". Those turn out to be enough: the board is usually stuck to the back of a phone or
// lying face down, and the LED is then the only output still visible.
//
// The pattern is derived from lcd_mode() rather than from g_st directly, so the light and the
// panel can never disagree (docs/ui-design.md 第七节).
#include "led.h"

#include <Arduino.h>

#include "driver/ledc.h"

#include "../config.h"
#include "lcd.h"

#define LED_CH LEDC_CHANNEL_1
#define LED_TIMER LEDC_TIMER_1

static uint32_t s_next;

static void duty(uint8_t level) {
  if (!PIN_LED_ACTIVE_HIGH) level = (uint8_t)(255 - level);
  ledc_set_duty(LEDC_LOW_SPEED_MODE, LED_CH, level);
  ledc_update_duty(LEDC_LOW_SPEED_MODE, LED_CH);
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
    if (p >= s && p < s + 120) return 255;
  }
  return 0;
}

void led_begin(void) {
  ledc_timer_config_t t = {};
  t.speed_mode = LEDC_LOW_SPEED_MODE;
  t.duty_resolution = LEDC_TIMER_8_BIT;
  t.timer_num = LED_TIMER;
  t.freq_hz = 5000;  // well above anything visible, well below the LED's own bandwidth
  t.clk_cfg = LEDC_AUTO_CLK;
  ledc_timer_config(&t);

  ledc_channel_config_t ch = {};
  ch.gpio_num = PIN_LED;
  ch.speed_mode = LEDC_LOW_SPEED_MODE;
  ch.channel = LED_CH;
  ch.timer_sel = LED_TIMER;
  ch.duty = 0;
  ch.hpoint = 0;
  ledc_channel_config(&ch);
  duty(0);
}

void led_tick(void) {
  uint32_t now = millis();
  if (now < s_next) return;
  s_next = now + 20;  // 50 Hz: fast enough for a 120 ms flash, cheap enough to ignore

  uint8_t level;
  if (lcd_dimmed()) level = breathe(now, 4000, 0, 8);
  else {
    switch (lcd_mode()) {
      case LCD_MODE_NO_WIFI: level = blinks(now, 1500, 3); break;
      case LCD_MODE_NO_CLOUD: level = blinks(now, 1500, 2); break;
      case LCD_MODE_NO_HAIER: level = blinks(now, 1500, 1); break;
      case LCD_MODE_WASHING: level = 255; break;                 // busy: steady, reads from 2 m
      case LCD_MODE_READY: level = breathe(now, 2400, 16, 200); break;
      default: level = blinks(now, 2000, 1); break;              // boot: one blink per 2 s
    }
  }
  duty(level);
}
