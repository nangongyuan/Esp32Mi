// The 240x240 status UI. Two functions live in one small box, so the panel has to answer at a
// glance: is the bridge up, is the washer doing something, and who is home.
//   2 m  -> backlight colour and the LED say "fine / busy / broken"
//   50 cm-> one 72 px icon and one word say what state it is in
//   20 cm-> four pages of numbers say which link broke
// There is no touch on this unit, so nothing on screen pretends to be a control.
#include "lcd.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include <Arduino.h>
#include <Preferences.h>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/spi_master.h"
#include "esp_heap_caps.h"
#include "esp_lcd_io_spi.h"
#include "esp_lcd_panel_io.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "../config.h"
#include "../net/status.h"
#include "font6x10.h"

#define W LCD_W
#define H LCD_H
#define STRIP_H 16  // rows per SPI DMA transfer: 240*16*2 = 7.5 KB of internal RAM
#define HOLD_H 30   // the bottom strip that shows the press-progress bar

// ------------------------------------------------------------------ palette
// RGB565, dark base on purpose: an IPS panel reflects whatever is above it, and black is both
// the least glare and the least current.
#define C_BG 0x0000     // #05070A
#define C_CARD 0x0883   // #0E1218
#define C_LINE 0x1926   // #1E2632
#define C_FG 0xE71D     // #E5E7EB
#define C_DIM 0x7413    // #74839B
#define C_OK 0x262B     // #22C55E
#define C_ACC 0x26BD    // #22D3EE
#define C_WARN 0xF4E1   // #F59E0B
#define C_ERR 0xEA28    // #EF4444
#define C_ERRBG 0x1021  // #14060A

// ------------------------------------------------------------------ orientation
// One entry per 90 deg step. `gx`/`gy` are where the visible 240x240 window starts inside the
// controller's 240x320 GRAM: with MV set the address space is transposed, so the 80-row offset in
// the physical panel shows up on the *other* axis, and the mirror bits decide which end of the
// 320-row range it lands on. These four are the complete set of upright candidates for this glass;
// a wrong guess is fixed at runtime (CLI `rot`, or 3 quick BOOT taps) instead of by a reflash.
typedef struct {
  uint8_t madctl;  // MY|MX|MV|BGR
  uint8_t gx;
  uint8_t gy;
} rot_t;

static const rot_t k_rot[4] = {
    {0xC8, 0, 80},   // 0: MX|MY|BGR - landscape, offset along Y
    {0xA8, 80, 0},   // 1: MY|MV|BGR - transposed, offset along X
    {0x08, 0x00, 80},// 2: BGR only   - the iPhoneAgent orientation
    {0x68, 0, 0},    // 3: MX|MV|BGR - transposed, mirrored, no offset
};

static int s_rot = LCD_ROT_DEFAULT;
static uint8_t s_gap_x, s_gap_y;

// ------------------------------------------------------------------ state
static uint16_t *s_fb;       // 240*240 RGB565, byte-swapped on write, in PSRAM
static uint16_t *s_hold_bg;  // the bottom strip as it was before the hold bar covered it
static uint8_t *s_strip;     // STRIP_H lines, internal RAM: the DMA source
static esp_lcd_panel_io_handle_t s_io;
static SemaphoreHandle_t s_tx_done;  // one strip in flight at a time: the buffer is reused

static int s_page;                // 0 HOME / 1 WASH / 2 WHO / 3 LOG
static uint32_t s_last_draw;
static uint32_t s_last_activity;  // page timeout and dimming both hang off this
static uint32_t s_alert_until;    // millis; while in the future an alert overlay owns the screen
static int s_alert_kind;

// Backlight ladder, lowest first. `s_dim` is true for both of the lower steps (the LED breathes
// on it), `s_off` only for the floor where the panel is asleep as well as dark.
enum { BL_OFF, BL_DIM, BL_BRIGHT };
static bool s_dim;
static bool s_off;
static bool s_hold_on;
static uint32_t s_hold_draw;
static bool s_pulse;  // 500 ms square wave: proof of life for the running washer

// ST7789 wants the high byte of every pixel first; storing the swapped value means a plain
// memcpy into the DMA buffer already has the right byte order.
static inline uint16_t sw(uint16_t c) { return (uint16_t)((c >> 8) | (c << 8)); }
static inline uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

// ------------------------------------------------------------------ primitives
static void px(int x, int y, uint16_t c) {
  if (x < 0 || y < 0 || x >= W || y >= H) return;
  s_fb[y * W + x] = sw(c);
}

static void fill_rect(int x, int y, int w, int h, uint16_t c) {
  if (x < 0) {
    w += x;
    x = 0;
  }
  if (y < 0) {
    h += y;
    y = 0;
  }
  if (x + w > W) w = W - x;
  if (y + h > H) h = H - y;
  if (w <= 0 || h <= 0) return;
  uint16_t v = sw(c);
  for (int j = 0; j < h; j++) {
    uint16_t *row = s_fb + (y + j) * W + x;
    for (int i = 0; i < w; i++) row[i] = v;
  }
}

// Rounded rectangle, filled. Every row is one span, so this is a handful of fill_rect calls:
// cheap enough to use for cards, tiles and the hold bar on every redraw.
static void rrect(int x, int y, int w, int h, int r, uint16_t c) {
  if (r <= 0 || h <= 0) {
    fill_rect(x, y, w, h, c);
    return;
  }
  if (r * 2 > h) r = h / 2;
  if (r * 2 > w) r = w / 2;
  for (int j = 0; j < h; j++) {
    float dy = 0;
    if (j < r) dy = r - (j + 0.5f);
    else if (j >= h - r) dy = (j + 0.5f) - (h - r);
    int inset = 0;
    if (dy > 0) {
      float f = (float)r * r - dy * dy;
      inset = f > 0 ? (int)(r - sqrtf(f) + 0.5f) : r;
    }
    fill_rect(x + inset, y + j, w - 2 * inset, 1, c);
  }
}

// Same shape, stroked: `t` px of border, inside the box.
static void rrect_line(int x, int y, int w, int h, int r, int t, uint16_t c) {
  if (t < 1) t = 1;
  if (r <= 0) {
    fill_rect(x, y, w, t, c);
    fill_rect(x, y + h - t, w, t, c);
    fill_rect(x, y, t, h, c);
    fill_rect(x + w - t, y, t, h, c);
    return;
  }
  if (r * 2 > h) r = h / 2;
  if (r * 2 > w) r = w / 2;
  for (int j = 0; j < h; j++) {
    float dy = 0;
    if (j < r) dy = r - (j + 0.5f);
    else if (j >= h - r) dy = (j + 0.5f) - (h - r);
    int inset = 0;
    if (dy > 0) {
      float f = (float)r * r - dy * dy;
      inset = f > 0 ? (int)(r - sqrtf(f) + 0.5f) : r;
    }
    int x0 = x + inset, x1 = x + w - 1 - inset;
    if (x1 < x0) continue;
    if (j < t || j >= h - t) {
      fill_rect(x0, y + j, x1 - x0 + 1, 1, c);
    } else {
      fill_rect(x0, y + j, t, 1, c);
      fill_rect(x1 - t + 1, y + j, t, 1, c);
    }
  }
}

static void circle(int cx, int cy, int r, uint16_t c) {
  if (r <= 0) {
    px(cx, cy, c);
    return;
  }
  for (int j = -r; j <= r; j++) {
    float f = (float)r * r - (float)j * j;
    if (f < 0) continue;
    int dx = (int)sqrtf(f);
    fill_rect(cx - dx, cy + j, 2 * dx + 1, 1, c);
  }
}

// Annulus, used for the hollow dots in the status strip and the page indicator.
static void ring(int cx, int cy, int r, int t, uint16_t c) {
  for (int j = -r; j <= r; j++) {
    float f = (float)r * r - (float)j * j;
    if (f < 0) continue;
    int dx = (int)sqrtf(f);
    if (dx * 2 <= t) {
      px(cx, cy + j, c);
      continue;
    }
    px(cx - dx, cy + j, c);
    px(cx + dx, cy + j, c);
    px(cx - dx + 1, cy + j, c);
    px(cx + dx - 1, cy + j, c);
  }
}

static void line(int x0, int y0, int x1, int y1, int thick, uint16_t c) {
  int dx = abs(x1 - x0), dy = abs(y1 - y0);
  int steps = dx > dy ? dx : dy;
  if (steps == 0) {
    circle(x0, y0, thick / 2, c);
    return;
  }
  int r = thick / 2;
  for (int i = 0; i <= steps; i++)
    circle(x0 + (x1 - x0) * i / steps, y0 + (y1 - y0) * i / steps, r, c);
}

// Dotted arc: stamping small circles along the curve is far cheaper than testing every pixel
// in the bounding box against sqrt+atan2, and at 72 px nobody can tell the difference.
static void arc(int cx, int cy, int r, int thick, float a0, float a1, uint16_t c) {
  int n = (int)(fabsf(a1 - a0) * (float)r / (thick > 1 ? thick : 2)) + 2;
  if (n > 96) n = 96;
  for (int i = 0; i <= n; i++) {
    float a = (a0 + (a1 - a0) * i / n) * 0.017453293f;
    circle((int)(cx + r * cosf(a) + 0.5f), (int)(cy - r * sinf(a) + 0.5f), thick / 2, c);
  }
}

static void tri(int x0, int y0, int x1, int y1, int x2, int y2, uint16_t c) {
  int minx = x0 < x1 ? (x0 < x2 ? x0 : x2) : (x1 < x2 ? x1 : x2);
  int maxx = x0 > x1 ? (x0 > x2 ? x0 : x2) : (x1 > x2 ? x1 : x2);
  int miny = y0 < y1 ? (y0 < y2 ? y0 : y2) : (y1 < y2 ? y1 : y2);
  int maxy = y0 > y1 ? (y0 > y2 ? y0 : y2) : (y1 > y2 ? y1 : y2);
  float d = (float)(y1 - y2) * (x0 - x2) + (float)(x2 - x1) * (y0 - y2);
  if (fabsf(d) < 0.001f) return;
  for (int y = miny; y <= maxy; y++) {
    for (int x = minx; x <= maxx; x++) {
      float a = ((float)(y1 - y2) * (x - x2) + (float)(x2 - x1) * (y - y2)) / d;
      float b = ((float)(y2 - y0) * (x - x2) + (float)(x0 - x2) * (y - y2)) / d;
      float cc = 1 - a - b;
      if (a >= -0.002f && b >= -0.002f && cc >= -0.002f) px(x, y, c);
    }
  }
}

// ------------------------------------------------------------------ text
static int text_w(int scale, const char *s) { return (int)strlen(s) * FONT_W * scale; }

// Only lit pixels are written, so the same call works on black, on a card, and on the alert
// background without needing transparency logic.
static void text(int x, int y, int scale, uint16_t fg, const char *s) {
  for (; *s; s++) {
    int code = (unsigned char)*s;
    if (code < FONT_FIRST || code > FONT_LAST) code = '?';
    const uint8_t *g = &font6x10[(code - FONT_FIRST) * FONT_H];
    for (int row = 0; row < FONT_H; row++) {
      uint8_t bits = g[row];
      for (int col = 0; col < FONT_W; col++) {
        if (!(bits & (1 << (FONT_W - 1 - col)))) continue;
        if (scale == 1) px(x + col, y + row, fg);
        else fill_rect(x + col * scale, y + row * scale, scale, scale, fg);
      }
    }
    x += FONT_W * scale;
    if (x >= W) break;
  }
}

static void text_c(int cx, int y, int scale, uint16_t fg, const char *s) {
  text(cx - text_w(scale, s) / 2, y, scale, fg, s);
}

// Left-aligned with a hard width budget: truncates with ".." instead of running off the panel.
static void text_fit(int x, int y, int maxw, int scale, uint16_t fg, const char *s) {
  char buf[48];
  snprintf(buf, sizeof buf, "%s", s);
  int fit = maxw / (FONT_W * scale);
  if (fit < 1) return;
  int n = (int)strlen(buf);
  if (n > fit) {
    if (fit <= 2) {
      buf[fit] = 0;
    } else {
      buf[fit - 2] = '.';
      buf[fit - 1] = '.';
      buf[fit] = 0;
    }
  }
  text(x, y, scale, fg, buf);
}

// ------------------------------------------------------------------ panel plumbing
static void cmd(uint8_t c, const uint8_t *params, size_t n) { esp_lcd_panel_io_tx_param(s_io, c, params, n); }

static bool IRAM_ATTR on_color_done(esp_lcd_panel_io_handle_t io, esp_lcd_panel_io_event_data_t *ed, void *ctx) {
  (void)io;
  (void)ed;
  (void)ctx;
  BaseType_t higher = pdFALSE;
  if (s_tx_done) xSemaphoreGiveFromISR(s_tx_done, &higher);
  return higher == pdTRUE;
}

static void panel_init(void) {
  cmd(0x01, NULL, 0);  // SWRESET
  delay(120);
  cmd(0x11, NULL, 0);  // SLPOUT
  delay(120);

  const uint8_t colmod[] = {0x55};  // 16 bit/px
  cmd(0x3A, colmod, 1);
  const uint8_t madctl[] = {k_rot[s_rot].madctl};
  cmd(0x36, madctl, 1);
  if (LCD_INV_ON) cmd(0x21, NULL, 0);
  else cmd(0x20, NULL, 0);

  // RAMCTRL: pin the pixel byte order instead of inheriting the power-on default.
  const uint8_t ramctrl[] = {0x00, 0xF0};
  cmd(0xB0, ramctrl, sizeof ramctrl);

  const uint8_t vcom[] = {0x38};
  cmd(0xBB, vcom, 1);
  const uint8_t porctrl[] = {0x0C, 0x0C, 0x00, 0x33, 0x33};
  cmd(0xB2, porctrl, sizeof porctrl);
  const uint8_t gctrl[] = {0x35};
  cmd(0xB7, gctrl, 1);
  const uint8_t vdvvrh[] = {0x19};
  cmd(0xC0, vdvvrh, 1);
  const uint8_t vdvvren[] = {0x01};
  cmd(0xC2, vdvvren, 1);
  const uint8_t vrhs[] = {0x12};
  cmd(0xC3, vrhs, 1);
  const uint8_t vdvs[] = {0x20};
  cmd(0xC4, vdvs, 1);
  const uint8_t frctrl[] = {0x0F};
  cmd(0xC6, frctrl, 1);
  const uint8_t pwctrl[] = {0xA4, 0xA1};
  cmd(0xD0, pwctrl, sizeof pwctrl);

  const uint8_t gamma_p[] = {0xD0, 0x04, 0x0D, 0x11, 0x13, 0x2B, 0x3F, 0x54, 0x4C, 0x18, 0x0D, 0x0B, 0x1F, 0x23};
  cmd(0xE0, gamma_p, sizeof gamma_p);
  const uint8_t gamma_n[] = {0xD0, 0x04, 0x0C, 0x11, 0x13, 0x2C, 0x3F, 0x44, 0x51, 0x2F, 0x1F, 0x1F, 0x20, 0x23};
  cmd(0xE1, gamma_n, sizeof gamma_n);

  cmd(0x29, NULL, 0);  // DISPON
  delay(20);
}

static void backlight(int percent) {
  // The backlight input is inverted: a low duty means bright. 1..100 is a visible level; 0 is a
  // real off (full duty on the inverted line), which is what the idle floor uses.
  if (percent < 0) percent = 0;
  if (percent > 100) percent = 100;
  uint32_t duty_max = (1u << 10) - 1;
  uint32_t duty = duty_max * (uint32_t)(100 - percent) / 100;
  if (LCD_BL_INVERT) ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);
  else ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty_max - duty);
  ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}

// Idle floor is "not drawing power", so the backlight alone is not enough: a panel that keeps
// scanning GRAM still burns a few mA in the source/gate drivers and the charge pump. SLPIN gates
// all of that. GRAM survives sleep, but waking repaints the whole frame anyway - 50 ms for one
// frame is not worth trusting a controller detail.
static void panel_sleep(void) {
  if (!s_io) return;
  cmd(0x28, NULL, 0);  // DISPOFF: stop driving the glass
  delay(20);           // let the frame in flight finish
  cmd(0x10, NULL, 0);  // SLPIN: oscillator, booster and gate driver off
}

static void panel_wake(void) {
  if (!s_io) return;
  cmd(0x11, NULL, 0);  // SLPOUT
  delay(120);          // ST7789 requirement before DISPON
  cmd(0x29, NULL, 0);  // DISPON
}

// A dirty rectangle instead of the whole frame: the hold bar and the pulse only need a few
// hundred bytes, and sending 115 KB for them would cost 25 ms of blocked loop() each time.
static void flush_rect(int x0, int y0, int w, int h) {
  if (!s_io || !s_fb) return;
  if (x0 < 0) {
    w += x0;
    x0 = 0;
  }
  if (y0 < 0) {
    h += y0;
    y0 = 0;
  }
  if (x0 + w > W) w = W - x0;
  if (y0 + h > H) h = H - y0;
  if (w <= 0 || h <= 0) return;

  // The panel's visible window is offset inside a 240x320 GRAM (k_rot[] decides where).
  const int gx = x0 + s_gap_x;
  const uint8_t caset[4] = {(uint8_t)(gx >> 8), (uint8_t)gx, (uint8_t)((gx + w - 1) >> 8), (uint8_t)(gx + w - 1)};
  cmd(0x2A, caset, sizeof caset);
  for (int y = y0; y < y0 + h; y += STRIP_H) {
    int rows = (y0 + h - y) < STRIP_H ? (y0 + h - y) : STRIP_H;
    const int gy = y + s_gap_y;
    const uint8_t raset[4] = {(uint8_t)(gy >> 8), (uint8_t)gy, (uint8_t)((gy + rows - 1) >> 8), (uint8_t)(gy + rows - 1)};
    cmd(0x2B, raset, sizeof raset);
    cmd(0x2C, NULL, 0);
    for (int j = 0; j < rows; j++) memcpy(s_strip + j * w * 2, s_fb + (y + j) * W + x0, (size_t)w * 2);
    esp_lcd_panel_io_tx_color(s_io, -1, s_strip, (size_t)w * rows * 2);
    if (s_tx_done) xSemaphoreTake(s_tx_done, pdMS_TO_TICKS(100));
  }
}

static void flush(void) { flush_rect(0, 0, W, H); }

// ------------------------------------------------------------------ icons
// All icons are drawn from primitives: no image assets, no extra flash, and they scale by
// passing a different box size.
#define ICON_WIFI 0
#define ICON_CLOUD 1
#define ICON_WASHER 2
#define ICON_WARN 3
#define ICON_PEOPLE 4

static void icon_wifi(int cx, int cy, int s, uint16_t c) {
  int h = s / 2;
  int bx = cx, by = cy + h * 62 / 100;
  int thick = s / 14 > 2 ? s / 14 : 2;
  circle(bx, by, thick, c);
  arc(bx, by, h * 34 / 100, thick, 35, 145, c);
  arc(bx, by, h * 62 / 100, thick, 35, 145, c);
  arc(bx, by, h * 90 / 100, thick, 35, 145, c);
}

static void icon_cloud(int cx, int cy, int s, uint16_t c) {
  int h = s / 2;
  rrect(cx - h * 82 / 100, cy - h * 6 / 100, h * 164 / 100, h * 62 / 100, h * 31 / 100, c);
  circle(cx - h * 34 / 100, cy - h * 16 / 100, h * 34 / 100, c);
  circle(cx + h * 20 / 100, cy - h * 26 / 100, h * 42 / 100, c);
}

// A front loader: body, door ring, and a drum that rotates while the washer is actually running
// (s_pulse decides, so the panel has one animated element and it means something).
static void icon_washer(int cx, int cy, int s, uint16_t c) {
  int h = s / 2;
  int bw = h * 88 / 100, bh = h * 96 / 100;
  int x = cx - bw, y = cy - bh;
  rrect_line(x, y, bw * 2, bh * 2, s / 9, s / 20 > 2 ? s / 20 : 2, c);
  fill_rect(x + bw / 4, y + bh * 6 / 100, bw / 2, bh * 4 / 100, c);  // detergent drawer
  int dr = h * 54 / 100;
  ring(cx, cy + h * 8 / 100, dr, s / 16 > 2 ? s / 16 : 2, c);
  circle(cx, cy + h * 8 / 100, dr / 3, c);
  if (s_pulse) {
    int a0 = (int)((now_ms() / 90) % 360);
    arc(cx, cy + h * 8 / 100, dr * 2 / 3, s / 22 > 1 ? s / 22 : 1, (float)a0, (float)a0 + 70, c);
  }
}

static void icon_warn(int cx, int cy, int s, uint16_t c) {
  int h = s / 2;
  tri(cx, cy - h, cx - h * 95 / 100, cy + h * 82 / 100, cx + h * 95 / 100, cy + h * 82 / 100, c);
  int bw = s / 10 > 2 ? s / 10 : 2;
  fill_rect(cx - bw / 2, cy - h * 32 / 100, bw, h * 62 / 100, C_ERRBG);
  fill_rect(cx - bw / 2, cy + h * 44 / 100, bw, bw, C_ERRBG);
}

static void icon_people(int cx, int cy, int s, uint16_t c) {
  int h = s / 2;
  int r = h * 26 / 100;
  // Two heads and two shoulders, the back one drawn dimmer by the caller.
  circle(cx - h * 30 / 100, cy - h * 42 / 100, r, c);
  rrect(cx - h * 66 / 100, cy - h * 6 / 100, h * 72 / 100, h * 60 / 100, r, c);
  circle(cx + h * 34 / 100, cy - h * 36 / 100, r * 84 / 100, c);
  rrect(cx + h * 4 / 100, cy - h * 2 / 100, h * 62 / 100, h * 52 / 100, r, c);
}

static void icon(int kind, int cx, int cy, int s, uint16_t c, bool slash) {
  switch (kind) {
    case ICON_WIFI: icon_wifi(cx, cy, s, c); break;
    case ICON_CLOUD: icon_cloud(cx, cy, s, c); break;
    case ICON_WASHER: icon_washer(cx, cy, s, c); break;
    case ICON_WARN: icon_warn(cx, cy, s, c); break;
    case ICON_PEOPLE: icon_people(cx, cy, s, c); break;
    default: break;
  }
  if (!slash) return;
  int h = s / 2;
  int t = s / 12 > 2 ? s / 12 : 2;
  // Two passes: the background-coloured stroke first cuts a gap, so the red line reads as a
  // "not this" mark rather than just another shape on top of the icon.
  line(cx - h, cy + h, cx + h, cy - h, t + 3, C_BG);
  line(cx - h, cy + h, cx + h, cy - h, t, C_ERR);
}

// ------------------------------------------------------------------ chrome
static uint8_t online_count(void) {
  uint8_t n = 0;
  for (int i = 0; i < PRESENCE_MAX; i++)
    if ((g_st.pr_online >> i) & 1) n++;
  return n;
}

static void draw_status_strip(void) {
  // Four dots, left to right: Wi-Fi, 巴法云, 海尔 WSS, presence (advertising or a link up).
  uint16_t c0 = g_st.wifi_up ? C_OK : (g_st.uptime_s > 12 ? C_ERR : C_DIM);
  uint16_t c1 = g_st.bf_up ? C_OK : (g_st.wifi_up ? C_WARN : C_DIM);
  uint16_t c2 = g_st.hr_ws_up ? C_OK : (g_st.hr_token == 2 ? C_ACC : C_DIM);
  uint16_t c3 = g_st.pr_online ? C_OK : (g_st.pr_bonds ? C_ACC : C_DIM);
  circle(11, 9, 3, c0);
  circle(29, 9, 3, c1);
  circle(47, 9, 3, c2);
  circle(65, 9, 3, c3);

  // Battery: outline + 4 segments + nub, then a bolt on top while charging. A reading under
  // 3.2 V means "no battery / not measured yet", which is not the same as "empty".
  const int bx = 198, by = 4, bw = 24, bh = 11;
  bool known = g_st.vbat_mv > 3200;
  uint16_t bc = !known ? C_LINE : g_st.batt_pct > 20 ? C_OK : (g_st.batt_pct > 8 ? C_WARN : C_ERR);
  rrect_line(bx, by, bw, bh, 3, 2, bc);
  fill_rect(bx + bw, by + 3, 2, bh - 6, bc);
  int seg = known ? (g_st.batt_pct + 12) / 25 : 0;
  if (seg > 4) seg = 4;
  for (int i = 0; i < seg; i++) fill_rect(bx + 4 + i * 5, by + 4, 4, bh - 8, bc);
  if (g_st.charging) {
    tri(192, 2, 186, 9, 191, 9, C_WARN);
    tri(190, 8, 195, 8, 189, 15, C_WARN);
  }
}

static void draw_page_dots(void) {
  for (int i = 0; i < 4; i++) {
    if (i == s_page) circle(13 + i * 11, 226, 3, C_ACC);
    else ring(13 + i * 11, 226, 3, 2, C_LINE);
  }
  text(196, 221, 1, C_DIM, "BOOT");
  int ax = 224;
  tri(ax, 222, ax, 230, ax + 6, 226, C_DIM);
}

// ------------------------------------------------------------------ HOME
enum { HS_BOOT, HS_NO_WIFI, HS_NO_CLOUD, HS_NO_HAIER, HS_READY, HS_WASHING };

static bool haier_ready(void) { return g_st.hr_token == 2 || g_st.hr_token == 3; }

static int home_state(void) {
  if (!g_st.wifi_up) return g_st.uptime_s < 12 ? HS_BOOT : HS_NO_WIFI;
  if (!g_st.bf_up) return HS_NO_CLOUD;
  if (!haier_ready()) return HS_NO_HAIER;
  if (g_st.wash_state == WASH_RUN || g_st.wash_state == WASH_PAUSE) return HS_WASHING;
  return HS_READY;
}

static void tile(int x, int y, int w, int h, const char *value, const char *label, uint16_t vc) {
  rrect(x, y, w, h, 6, C_CARD);
  text_fit(x + 6, y + 3, w - 12, 2, vc, value);
  text_fit(x + 6, y + 24, w - 12, 1, C_DIM, label);
}

static void draw_home(void) {
  const int st = home_state();
  uint16_t acc = C_ACC;
  const char *title = "BOOTING";
  int ic = ICON_CLOUD;
  bool slash = false;
  char detail[32] = "";
  char hint[40] = "";

  switch (st) {
    case HS_NO_WIFI:
      title = "NO WI-FI";
      ic = ICON_WIFI;
      acc = C_ERR;
      slash = true;
      snprintf(detail, sizeof detail, "ssid %.14s", g_st.ssid);
      snprintf(hint, sizeof hint, "join the 2.4G ssid");
      break;
    case HS_NO_CLOUD:
      title = "NO BEMFA";
      ic = ICON_CLOUD;
      acc = C_WARN;
      slash = true;
      snprintf(detail, sizeof detail, "ip %s", g_st.ip);
      snprintf(hint, sizeof hint, "check bemfa uid + topics");
      break;
    case HS_NO_HAIER:
      title = "NO HAIER";
      ic = ICON_WASHER;
      acc = C_WARN;
      slash = true;
      snprintf(detail, sizeof detail, "token %.10s", g_st.hr_token_state);
      snprintf(hint, sizeof hint, "check account in secrets.h");
      break;
    case HS_WASHING:
      title = g_st.wash_state == WASH_PAUSE ? "PAUSED" : "WASHING";
      ic = ICON_WASHER;
      acc = C_OK;
      if (g_st.wash_remain_min) snprintf(detail, sizeof detail, "%u min left", (unsigned)g_st.wash_remain_min);
      else snprintf(detail, sizeof detail, "%u online", (unsigned)online_count());
      snprintf(hint, sizeof hint, "xiaoi: how long left?");
      break;
    case HS_READY:
      title = "READY";
      ic = ICON_WASHER;
      acc = C_ACC;
      snprintf(detail, sizeof detail, "%s  %ddBm", g_st.ip[0] ? g_st.ip : "--", (int)g_st.rssi);
      snprintf(hint, sizeof hint, "%u of %u home", (unsigned)online_count(), (unsigned)g_st.pr_slots);
      break;
    default:
      title = "BOOTING";
      ic = ICON_CLOUD;
      acc = C_DIM;
      snprintf(detail, sizeof detail, "%lus", (unsigned long)g_st.uptime_s);
      snprintf(hint, sizeof hint, "wait for wi-fi");
      break;
  }

  draw_status_strip();

  s_pulse = (now_ms() / 500) & 1;
  icon(ic, 120, 58, 72, acc, slash);

  text_c(120, 100, 3, acc, title);
  text_c(120, 134, 1, C_DIM, detail);

  char v[3][10];
  const char *l[3];
  uint16_t vc[3];

  // Tiles answer the three questions this box exists for: who is home, what is the washer doing,
  // and how much heap is left (the third one is for the 72 h run, not for daily use).
  snprintf(v[0], sizeof v[0], "%u/%u", (unsigned)online_count(), (unsigned)g_st.pr_slots);
  l[0] = "home";
  vc[0] = online_count() ? C_OK : C_DIM;

  if (g_st.wash_state == WASH_RUN || g_st.wash_state == WASH_PAUSE)
    snprintf(v[1], sizeof v[1], "%um", (unsigned)g_st.wash_remain_min);
  else if (g_st.wash_state == WASH_DONE) snprintf(v[1], sizeof v[1], "done");
  else if (g_st.wash_state == WASH_FAULT) snprintf(v[1], sizeof v[1], "E%u", (unsigned)g_st.wash_fault);
  else snprintf(v[1], sizeof v[1], "--");
  l[1] = "wash";
  vc[1] = g_st.wash_state == WASH_FAULT ? C_ERR : (g_st.wash_state == WASH_RUN ? C_OK : C_FG);

  snprintf(v[2], sizeof v[2], "%luk", (unsigned long)(g_st.heap_free >> 10));
  l[2] = "heap";
  vc[2] = g_st.heap_min < HEAP_LOW_WARN ? C_WARN : C_FG;

  tile(12, 150, 68, 36, v[0], l[0], vc[0]);
  tile(86, 150, 68, 36, v[1], l[1], vc[1]);
  tile(160, 150, 68, 36, v[2], l[2], vc[2]);

  text_c(120, 192, 1, st == HS_READY || st == HS_WASHING ? C_DIM : C_WARN, hint);
  draw_page_dots();
}

// ------------------------------------------------------------------ WASH
static const char *wash_word(uint8_t s) {
  switch (s) {
    case WASH_OFF: return "OFF";
    case WASH_RUN: return "RUNNING";
    case WASH_PAUSE: return "PAUSED";
    case WASH_DONE: return "DONE";
    case WASH_FAULT: return "FAULT";
    default: return "UNKNOWN";
  }
}

static void row(int y, const char *label, const char *value, uint16_t vc) {
  text(8, y, 1, C_DIM, label);
  text_fit(52, y, 168, 1, vc, value);
}

static void draw_wash(void) {
  draw_status_strip();
  text(8, 22, 2, C_FG, "WASH");

  // The one number worth reading from across the room.
  char big[8];
  uint16_t bc = C_DIM;
  if (g_st.wash_state == WASH_RUN || g_st.wash_state == WASH_PAUSE) {
    snprintf(big, sizeof big, "%u", (unsigned)g_st.wash_remain_min);
    bc = g_st.wash_state == WASH_RUN ? C_OK : C_WARN;
  } else if (g_st.wash_state == WASH_DONE) {
    snprintf(big, sizeof big, "0");
    bc = C_ACC;
  } else if (g_st.wash_state == WASH_FAULT) {
    snprintf(big, sizeof big, "E%u", (unsigned)g_st.wash_fault);
    bc = C_ERR;
  } else {
    snprintf(big, sizeof big, "--");
  }
  text_c(60, 44, 5, bc, big);
  text_c(60, 84, 1, C_DIM, "minutes left");

  s_pulse = (now_ms() / 500) & 1;
  icon(ICON_WASHER, 168, 62, 56, g_st.wash_state == WASH_RUN ? C_OK : C_DIM,
       g_st.wash_state == WASH_FAULT);

  fill_rect(8, 104, 224, 1, C_LINE);

  char b[40];
  int y = 112;
  row(y, "state", wash_word(g_st.wash_state), g_st.wash_state == WASH_FAULT ? C_ERR : C_FG);
  y += 13;
  snprintf(b, sizeof b, "%s %s", g_st.hr_token_state, g_st.hr_ws_up ? "ws up" : "no ws");
  row(y, "haier", b, g_st.hr_ws_up ? C_OK : C_WARN);
  y += 13;
  if (g_st.hr_expire_s > 3600)
    snprintf(b, sizeof b, "%luh %lum left", (unsigned long)(g_st.hr_expire_s / 3600),
             (unsigned long)(g_st.hr_expire_s / 60 % 60));
  else if (g_st.hr_expire_s) snprintf(b, sizeof b, "%lum left", (unsigned long)(g_st.hr_expire_s / 60));
  else snprintf(b, sizeof b, "no expiry");
  row(y, "token", b, C_FG);
  y += 13;
  snprintf(b, sizeof b, "%lu msg %lu err", (unsigned long)g_st.hr_msgs, (unsigned long)g_st.hr_msgs_err);
  row(y, "push", b, g_st.hr_msgs_err ? C_WARN : C_FG);
  y += 13;
  if (g_st.hr_last_msg_ms) {
    uint32_t age = (now_ms() - g_st.hr_last_msg_ms) / 1000;
    snprintf(b, sizeof b, "%lus ago", (unsigned long)age);
  } else {
    snprintf(b, sizeof b, "none yet");
  }
  row(y, "last", b, C_FG);
  y += 13;
  snprintf(b, sizeof b, "%s %s", g_st.bf_state, g_st.bf_up ? "up" : "down");
  row(y, "bemfa", b, g_st.bf_up ? C_OK : C_ERR);
  y += 13;
  snprintf(b, sizeof b, "%lu pub / %lu rx", (unsigned long)g_st.bf_pubs, (unsigned long)g_st.bf_recv);
  row(y, "mqtt", b, C_FG);
  y += 13;
  snprintf(b, sizeof b, "%lu edges", (unsigned long)g_st.wash_updates);
  row(y, "events", b, C_FG);

  draw_page_dots();
}

// ------------------------------------------------------------------ WHO
static const char *pr_word(uint8_t s) {
  switch (s) {
    case PR_ST_HOME: return "home";
    case PR_ST_MAYBE_AWAY: return "leaving?";
    case PR_ST_AWAY: return "away";
    default: return "unknown";
  }
}

static void member_card(int y, int slot) {
  bool online = (g_st.pr_online >> slot) & 1;
  uint8_t st = g_st.pr_state[slot];
  uint16_t border = online ? C_OK : (st == PR_ST_AWAY ? C_LINE : C_WARN);
  rrect(8, y, 224, 30, 6, C_CARD);
  if (online) rrect_line(8, y, 224, 30, 6, 2, border);
  if (online) circle(20, y + 15, 4, C_OK);
  else ring(20, y + 15, 4, 2, border);

  const char *name = slot < g_st.pr_slots && g_st.pr_name[slot][0] ? g_st.pr_name[slot] : "-";
  // Scale 2 for the name (a name is the one thing you read from 50 cm), scale 1 for the state.
  text_fit(34, y + 4, 96, 2, online ? C_FG : C_DIM, name);
  char b[24];
  if (slot >= g_st.pr_slots) {
    snprintf(b, sizeof b, "unused");
  } else if (online) {
    snprintf(b, sizeof b, "%ddBm", (int)g_st.pr_rssi[slot]);
  } else {
    snprintf(b, sizeof b, "%s", pr_word(st));
  }
  text_fit(34, y + 20, 190, 1, online ? C_ACC : (st == PR_ST_AWAY ? C_DIM : C_WARN), b);
}

static void draw_who(void) {
  draw_status_strip();
  text(8, 22, 2, C_FG, "WHO");
  icon(ICON_PEOPLE, 214, 30, 26, C_DIM, false);

  for (int i = 0; i < PRESENCE_MAX; i++) member_card(44 + i * 34, i);

  char b[40];
  int y = 150;
  snprintf(b, sizeof b, "%u bonded / %u slots", (unsigned)g_st.pr_bonds, (unsigned)g_st.pr_slots);
  row(y, "bonds", b, g_st.pr_bonds ? C_FG : C_WARN);
  y += 13;
  snprintf(b, sizeof b, "%s conn %lu disc %lu", g_st.pr_adv_state, (unsigned long)g_st.pr_conns,
           (unsigned long)g_st.pr_discs);
  row(y, "ble", b, g_st.pr_adv_state[0] == 'a' ? C_ACC : C_FG);
  y += 13;
  if (g_st.pr_pair_window)
    snprintf(b, sizeof b, "open %us", (unsigned)g_st.pr_pair_left_s);
  else snprintf(b, sizeof b, "closed (hold BOOT 2s)");
  row(y, "pair", b, g_st.pr_pair_window ? C_WARN : C_DIM);
  y += 13;
  snprintf(b, sizeof b, "%lu edges", (unsigned long)g_st.pr_events);
  row(y, "events", b, C_FG);

  text_c(120, 200, 1, C_DIM, "home = phone reconnected");
  draw_page_dots();
}

// ------------------------------------------------------------------ LOG
static void draw_log(void) {
  draw_status_strip();
  text(8, 22, 2, C_FG, "LOG");
  int n = st_log_count();
  int start = n > UI_LOG_ROWS ? n - UI_LOG_ROWS : 0;
  for (int i = start, r = 0; i < n && r < UI_LOG_ROWS; i++, r++)
    text_fit(8, 44 + r * 11, 224, 1, C_DIM, st_log_line(i));
  if (n == 0) text(8, 44, 1, C_LINE, "(no entries yet)");
  draw_page_dots();
}

// ------------------------------------------------------------------ ALERT
enum { AL_NONE, AL_WIFI, AL_BEMFA, AL_HAIER };

static const char *alert_title(int k) {
  switch (k) {
    case AL_WIFI: return "WI-FI LOST";
    case AL_BEMFA: return "BEMFA LOST";
    case AL_HAIER: return "HAIER LOST";
    default: return "";
  }
}

static void draw_alert(void) {
  fill_rect(0, 0, W, H, C_ERRBG);
  rrect_line(0, 0, W, H, 0, 2, C_ERR);
  icon(ICON_WARN, 120, 46, 44, C_ERR, false);
  text_c(120, 80, 2, C_ERR, alert_title(s_alert_kind));

  char b[40];
  switch (s_alert_kind) {
    case AL_WIFI:
      snprintf(b, sizeof b, "ssid %.18s", g_st.ssid);
      text_c(120, 116, 1, C_FG, b);
      text_c(120, 132, 1, C_DIM, "reconnect the 2.4G ap");
      text_c(120, 146, 1, C_DIM, "5G-only ssids are invisible");
      break;
    case AL_BEMFA:
      snprintf(b, sizeof b, "retry %lu", (unsigned long)g_st.bf_drops);
      text_c(120, 116, 1, C_FG, b);
      text_c(120, 132, 1, C_DIM, "bemfa.com:8344 unreachable?");
      text_c(120, 146, 1, C_DIM, "uid wrong / topic missing");
      break;
    case AL_HAIER:
      text_c(120, 116, 1, C_FG, "token or wss failed");
      text_c(120, 132, 1, C_DIM, "the washer is not observable");
      text_c(120, 146, 1, C_DIM, "cli: haier login | status");
      break;
    default: break;
  }
  text_c(120, 196, 1, 0xA2AC, "any press to dismiss");
}

// ------------------------------------------------------------------ HOLD bar
static void draw_hold_bar(uint16_t held_ms) {
  // Two meaningful thresholds: 1 s pages (with the bar showing it), 2 s opens the BLE pairing
  // window (M2), 3 s reboots into the ROM so the board can be flashed without the power key.
  const int y0 = H - HOLD_H;
  fill_rect(0, y0, W, HOLD_H, C_BG);
  uint16_t c = held_ms < 1000 ? C_DIM : (held_ms < 2000 ? C_ACC : (held_ms < 3000 ? C_WARN : C_ERR));
  const char *label = held_ms < 1000 ? "release: next page"
                      : held_ms < 2000 ? "release: pair window"
                      : held_ms < 3000 ? "release: nothing"
                                       : "RELEASE = DOWNLOAD";
  text(10, y0 + 4, 1, c, label);

  const int tx = 10, tw = 220, ty = y0 + 19, th = 6;
  rrect(tx, ty, tw, th, 3, C_LINE);
  uint32_t t = held_ms > 3500 ? 3500 : held_ms;
  int fw = (int)((uint32_t)tw * t / 3500);
  if (fw > 0) rrect(tx, ty, fw, th, 3, c);
  fill_rect(tx + tw * 1000 / 3500, ty - 2, 1, th + 4, C_BG);
  fill_rect(tx + tw * 2000 / 3500, ty - 2, 1, th + 4, C_BG);
  fill_rect(tx + tw * 3000 / 3500, ty - 2, 1, th + 4, C_BG);
}

// ------------------------------------------------------------------ dispatch
static void draw_current(void) {
  if (!s_fb) return;
  fill_rect(0, 0, W, H, C_BG);
  if (s_alert_until) {
    draw_alert();
  } else {
    switch (s_page) {
      case 1: draw_wash(); break;
      case 2: draw_who(); break;
      case 3: draw_log(); break;
      default: draw_home(); break;
    }
  }
  flush();
  s_last_draw = millis();
}

static uint32_t page_period(void) {
  switch (s_page) {
    case 1:
    case 2: return (uint32_t)UI_REFRESH_MS * 5 / 3;  // 500 ms: these numbers move slowly
    case 3: return (uint32_t)UI_REFRESH_MS * 4 / 3;  // 400 ms: the log can change any time
    default: return UI_REFRESH_MS;
  }
}

// ------------------------------------------------------------------ public API
void lcd_begin(void) {
  spi_bus_config_t bus = {};
  bus.sclk_io_num = LCD_PIN_SCLK;
  bus.mosi_io_num = LCD_PIN_MOSI;
  bus.miso_io_num = -1;
  bus.quadwp_io_num = -1;
  bus.quadhd_io_num = -1;
  bus.max_transfer_sz = W * STRIP_H * 2;
  spi_bus_initialize(LCD_HOST, &bus, SPI_DMA_CH_AUTO);

  esp_lcd_panel_io_spi_config_t io = {};
  io.dc_gpio_num = LCD_PIN_DC;
  io.cs_gpio_num = LCD_PIN_CS;
  io.pclk_hz = LCD_SPI_HZ;
  io.lcd_cmd_bits = 8;
  io.lcd_param_bits = 8;
  io.spi_mode = 0;
  io.trans_queue_depth = 4;
  esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)LCD_HOST, &io, &s_io);

  s_tx_done = xSemaphoreCreateBinary();
  esp_lcd_panel_io_callbacks_t cbs = {};
  cbs.on_color_trans_done = on_color_done;
  esp_lcd_panel_io_register_event_callbacks(s_io, &cbs, NULL);

  gpio_config_t rst = {};
  rst.pin_bit_mask = 1ull << LCD_PIN_RST;
  rst.mode = GPIO_MODE_OUTPUT;
  gpio_config(&rst);
  gpio_set_level((gpio_num_t)LCD_PIN_RST, 0);
  delay(20);
  gpio_set_level((gpio_num_t)LCD_PIN_RST, 1);
  delay(120);

  s_fb = (uint16_t *)heap_caps_malloc(W * H * 2, MALLOC_CAP_SPIRAM);
  s_hold_bg = (uint16_t *)heap_caps_malloc(W * HOLD_H * 2, MALLOC_CAP_SPIRAM);
  s_strip = (uint8_t *)heap_caps_malloc(W * STRIP_H * 2, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
  if (!s_fb || !s_strip) return;  // nothing sensible to do without memory; status still logs
  memset(s_fb, 0, W * H * 2);

  // The mounting of this glass is a property of the shell, not of the firmware, so the last
  // orientation that looked right is remembered and used from the first frame after a power cut.
  Preferences prefs;
  if (prefs.begin("ui", true)) {
    int saved = prefs.getInt("rot", LCD_ROT_DEFAULT);
    prefs.end();
    if (saved >= 0 && saved < 4) s_rot = saved;
  }
  s_gap_x = k_rot[s_rot].gx;
  s_gap_y = k_rot[s_rot].gy;

  panel_init();

  ledc_timer_config_t t = {};
  t.speed_mode = LEDC_LOW_SPEED_MODE;
  t.duty_resolution = LEDC_TIMER_10_BIT;
  t.timer_num = LEDC_TIMER_0;
  t.freq_hz = 20000;
  t.clk_cfg = LEDC_AUTO_CLK;
  ledc_timer_config(&t);
  ledc_channel_config_t ch = {};
  ch.gpio_num = LCD_PIN_BL;
  ch.speed_mode = LEDC_LOW_SPEED_MODE;
  ch.channel = LEDC_CHANNEL_0;
  ch.timer_sel = LEDC_TIMER_0;
  ch.duty = 0;
  ch.hpoint = 0;
  ledc_channel_config(&ch);
  backlight(LCD_BL_LEVEL);

  uint32_t t0 = millis();
  s_last_activity = t0;
  s_last_draw = t0;
}

void lcd_blank(void) {
  if (!s_fb) return;
  fill_rect(0, 0, W, H, C_BG);
  flush();
}

void lcd_splash(const char *line1, const char *line2) {
  if (!s_fb) return;
  s_alert_until = 0;
  fill_rect(0, 0, W, H, C_BG);
  icon(ICON_WASHER, 120, 74, 56, C_ACC, false);
  text_c(120, 116, 2, C_ACC, line1);
  fill_rect(88, 146, 64, 2, C_ACC);
  text_c(120, 160, 1, C_DIM, line2 ? line2 : "");
  flush();
  s_last_draw = millis();
}

// Any wake path goes through here: the panel may be asleep (SLPIN), so it has to be brought back
// before the backlight, and the frame is repainted from the buffer rather than trusted to GRAM.
static void screen_wake(void) {
  if (!s_dim && !s_off) return;
  if (s_off) {
    panel_wake();
    st_log("ui: screen on (SLPOUT)");
  }
  s_off = false;
  s_dim = false;
  backlight(LCD_BL_LEVEL);
  s_last_draw = 0;  // force a full repaint on the next tick
}

void lcd_activity(void) {
  s_last_activity = millis();
  if (s_dim || s_off) {
    screen_wake();
    draw_current();
  }
}

bool lcd_dimmed(void) { return s_dim || s_off; }
bool lcd_asleep(void) { return s_off; }

int lcd_mode(void) {
  switch (home_state()) {
    case HS_NO_WIFI: return LCD_MODE_NO_WIFI;
    case HS_NO_CLOUD: return LCD_MODE_NO_CLOUD;
    case HS_NO_HAIER: return LCD_MODE_NO_HAIER;
    case HS_WASHING: return LCD_MODE_WASHING;
    case HS_READY: return LCD_MODE_READY;
    default: return LCD_MODE_BOOT;
  }
}

void lcd_hold(uint16_t held_ms) {
  if (!s_fb || !s_hold_bg) return;
  if (held_ms == 0) {
    if (!s_hold_on) return;
    memcpy(s_fb + (H - HOLD_H) * W, s_hold_bg, (size_t)W * HOLD_H * 2);
    flush_rect(0, H - HOLD_H, W, HOLD_H);
    s_hold_on = false;
    s_last_draw = millis();
    return;
  }
  if (!s_hold_on) {
    if (s_dim) lcd_activity();  // wake first: the snapshot has to match what is on the glass
    memcpy(s_hold_bg, s_fb + (H - HOLD_H) * W, (size_t)W * HOLD_H * 2);
    s_hold_on = true;
    s_hold_draw = 0;
  }
  uint32_t now = millis();
  if (now - s_hold_draw < 40) return;  // 25 fps is plenty for a 6 px bar
  s_hold_draw = now;
  memcpy(s_fb + (H - HOLD_H) * W, s_hold_bg, (size_t)W * HOLD_H * 2);
  draw_hold_bar(held_ms);
  flush_rect(0, H - HOLD_H, W, HOLD_H);
}

void lcd_tick(void) {
  if (!s_fb) return;
  uint32_t now = millis();

  // --- alerts: only on a real edge, and never during the first seconds of a boot (a board that
  // has not joined the wifi yet is not in a failure state, it is just starting). A link that
  // drops while the screen is asleep still lights it: that is the one thing worth waking for.
  static bool wifi_prev = true, bf_prev = true;
  static uint8_t tok_prev = 2;
  if (g_st.uptime_s * 1000 > UI_ALERT_GRACE_MS && !s_hold_on) {
    if (wifi_prev && !g_st.wifi_up) {
      s_alert_kind = AL_WIFI;
      s_alert_until = now + UI_ALERT_MS;
      s_last_draw = 0;
    } else if (bf_prev && !g_st.bf_up && g_st.wifi_up) {
      s_alert_kind = AL_BEMFA;
      s_alert_until = now + UI_ALERT_MS;
      s_last_draw = 0;
    } else if (tok_prev != 4 && g_st.hr_token == 4) {
      s_alert_kind = AL_HAIER;
      s_alert_until = now + UI_ALERT_MS;
      s_last_draw = 0;
    }
  }
  wifi_prev = g_st.wifi_up;
  bf_prev = g_st.bf_up;
  tok_prev = g_st.hr_token;

  static bool chg_prev = false;
  if (chg_prev != g_st.charging) {  // plugging in / pulling the cable counts as activity
    chg_prev = g_st.charging;
    lcd_activity();
  }

  if (s_alert_until && now > s_alert_until) {
    s_alert_until = 0;
    s_last_draw = 0;  // repaint the page underneath immediately
  }

  // --- idle ladder: bright -> dim -> off (backlight 0 *and* the panel in SLPOUT=off/sleep).
  // The screen is the biggest load this board carries, and it is a status box: nobody is looking
  // at it 10 s after the last press, so it stops drawing power instead of glowing at the wall.
  // Nothing "uses" this panel - there is no touch - so washing, charging and a running BLE link
  // all leave it alone; only a BOOT press or a link alert brings it back. A charger being
  // plugged in counts as a press (see the chg_prev edge above), which is when you want to look.
  const bool idle_ok = !s_hold_on && !s_alert_until;
  const uint32_t idle = now - s_last_activity;
  const int want = !idle_ok ? BL_BRIGHT
                   : idle > (uint32_t)UI_SCREEN_OFF_MS ? BL_OFF
                   : idle > (uint32_t)UI_DIM_MS       ? BL_DIM
                                                      : BL_BRIGHT;
  const int have = s_off ? BL_OFF : s_dim ? BL_DIM : BL_BRIGHT;
  if (want != have) {
    if (want == BL_DIM) {
      s_off = false;
      s_dim = true;
      backlight(UI_DIM_BL);
      return;
    }
    if (want == BL_OFF) {
      // Dark first, then sleep: the DISPOFF/SLPIN sequence must never be visible as a flash.
      s_dim = true;
      s_off = true;
      backlight(0);
      panel_sleep();
      st_log("ui: screen off (bl 0, SLPIN) after %lus idle", (unsigned long)(idle / 1000));
      return;
    }
    screen_wake();  // want == BL_BRIGHT: SLPOUT + light + repaint
  }
  if (want != BL_BRIGHT) return;

  // --- manual pages fall back to HOME: the board must not sit on a debug page while the thing
  // the operator actually needs to see is happening on the home card.
  if (s_page != 0 && (now - s_last_activity) > (uint32_t)UI_PAGE_TIMEOUT_MS) {
    s_page = 0;
    s_last_draw = 0;
  }

  if (s_hold_on) return;  // the hold bar owns the bottom strip; a full repaint would fight it

  if (s_alert_until) {
    if (s_last_draw == 0) draw_current();
    return;
  }
  if (now - s_last_draw < page_period()) return;
  draw_current();
}

void lcd_next_page(void) {
  s_last_activity = millis();
  if (s_alert_until) s_alert_until = 0;  // the first press dismisses the alert, it does not page
  else s_page = (s_page + 1) % 4;
  s_last_draw = 0;
  screen_wake();  // a press from the sleep floor has to bring the panel back first
  draw_current();
}

int lcd_page(void) { return s_page; }

// Runtime orientation. Every step repaints the whole frame, so this is only for the one-off
// "which way is this glass mounted" question - it is not a hot path.
void lcd_set_rotation(int r) {
  if (r < 0 || r > 3 || r == s_rot) return;
  s_rot = r;
  s_gap_x = k_rot[s_rot].gx;
  s_gap_y = k_rot[s_rot].gy;
  if (!s_io) return;  // called before lcd_begin(): the value still sticks for panel_init
  const uint8_t madctl[] = {k_rot[s_rot].madctl};
  cmd(0x36, madctl, 1);
  if (s_fb) {
    s_hold_on = false;
    s_last_draw = 0;
    screen_wake();  // a rotated frame is useless if the panel is still in SLPIN
    draw_current();
  }
  Preferences prefs;
  if (prefs.begin("ui", false)) {
    prefs.putInt("rot", r);
    prefs.end();
  }
  st_log("lcd: rot=%d madctl=0x%02x", r, k_rot[r].madctl);
}

int lcd_rotation(void) { return s_rot; }
