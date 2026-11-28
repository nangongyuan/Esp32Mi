// The shared status snapshot and the LCD log ring, see status.h.
#include "status.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"

st_t g_st;

static char s_log[UI_LOG_LINES][40];
static int s_log_head;   // next slot to write
static int s_log_count;  // how many valid lines (<= UI_LOG_LINES)

// ---------------------------------------------------------------- crash breadcrumb
// The panic handler does not talk to the USB CDC console, so a crash used to leave nothing
// behind but "rst":"crash". The last formatted line - ours or the BLE stack's - is mirrored
// into RTC memory, which survives a reboot, and is reported once as status.crash_log.
#define CRASH_LOG_LEN 96
#define CRASH_MAGIC 0x1A2B3C4Du
RTC_NOINIT_ATTR static uint32_t s_crash_magic;
RTC_NOINIT_ATTR static char s_crash_log[CRASH_LOG_LEN];
static char s_crash_saved[CRASH_LOG_LEN];

static void crash_note(const char *msg) {
  if (!msg || !*msg) return;
  strncpy(s_crash_log, msg, CRASH_LOG_LEN - 1);
  s_crash_log[CRASH_LOG_LEN - 1] = 0;
  s_crash_magic = CRASH_MAGIC;
}

static int log_hook(const char *fmt, va_list ap) {
  char buf[CRASH_LOG_LEN];
  vsnprintf(buf, sizeof buf, fmt, ap);
  crash_note(buf);
  return (int)strlen(buf);
}

// assert() bypasses esp_log entirely: newlib calls __assert_func, which prints to the UART and
// aborts. build_opt.h adds -Wl,--wrap=__assert_func, so every assert() lands in the same RTC
// breadcrumb instead - that is the only way a NimBLE assert leaves a trace on this board.
extern void __real___assert_func(const char *file, int line, const char *func, const char *expr);
void __wrap___assert_func(const char *file, int line, const char *func, const char *expr) {
  char buf[CRASH_LOG_LEN];
  snprintf(buf, sizeof buf, "assert(%s) %s:%d", expr ? expr : "?", file ? file : "?", line);
  crash_note(buf);
  __real___assert_func(file, line, func, expr);
}

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

void st_init(void) {
  memset(&g_st, 0, sizeof g_st);
  s_log_head = s_log_count = 0;
  memset(s_log, 0, sizeof s_log);
  g_st.reset_reason = "unknown";
  g_st.hr_token = 0;
  g_st.hr_last_code = 0;
  g_st.pr_slots = 0;
  g_st.pr_last_slot = 0xFF;
  for (int i = 0; i < PRESENCE_MAX; i++) g_st.pr_state[i] = PR_ST_UNKNOWN;
  // What the previous life wrote down just before it died (if anything).
  s_crash_saved[0] = 0;
  if (s_crash_magic == CRASH_MAGIC) {
    memcpy(s_crash_saved, s_crash_log, CRASH_LOG_LEN);
    s_crash_saved[CRASH_LOG_LEN - 1] = 0;
    s_crash_magic = 0;  // reported once, never twice
    for (char *p = s_crash_saved; *p; p++) {
      unsigned char c = (unsigned char)*p;
      if (c < 0x20 || c == '"' || c == '\\') *p = ' ';  // keep CLI output well-formed
    }
  }
  g_st.crash_log = s_crash_saved;
  esp_log_set_vprintf(log_hook);
  st_tick();
}

void st_tick(void) {
  g_st.uptime_s = now_ms() / 1000;
  g_st.heap_free = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
  g_st.heap_min = heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL);
  g_st.psram_free = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
}

void st_log(const char *fmt, ...) {
  char buf[sizeof s_log[0]];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof buf, fmt, ap);
  va_end(ap);
  strncpy(s_log[s_log_head], buf, sizeof s_log[0] - 1);
  s_log[s_log_head][sizeof s_log[0] - 1] = 0;
  s_log_head = (s_log_head + 1) % UI_LOG_LINES;
  if (s_log_count < UI_LOG_LINES) s_log_count++;
  crash_note(buf);
}

int st_log_count(void) { return s_log_count; }

const char *st_log_line(int i) {
  if (i < 0 || i >= s_log_count) return "";
  int first = (s_log_head - s_log_count + UI_LOG_LINES) % UI_LOG_LINES;
  return s_log[(first + i) % UI_LOG_LINES];
}
