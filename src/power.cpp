// Battery + charger, for the two things the UI needs to be honest about: how much is left,
// and whether the cable is in. Both are cosmetic-only: nothing in the protocol depends on
// them, and a wrong VBAT_DIV just shifts the percentage (config.h).
#include "power.h"

#include <Arduino.h>

#include "config.h"
#include "net/status.h"

// ADC1_CH0 (GPIO1) sits behind the battery divider. analogReadMilliVolts() already applies the
// eFuse calibration, so the only correction left is the divider ratio.
static uint16_t read_mv(void) {
  uint32_t sum = 0;
  for (int i = 0; i < 8; i++) sum += analogReadMilliVolts(PIN_VBAT);
  uint32_t pin_mv = sum / 8;
  uint32_t mv = pin_mv * VBAT_DIV;
  if (mv > 5000) mv = 5000;  // a LiPo never gets here: clamp instead of showing nonsense
  return (uint16_t)mv;
}

// Piecewise LiPo discharge curve. A single linear map from 4.2 V to 3.3 V reads 30% at a very
// healthy 3.8 V, which is exactly the kind of lie that makes people distrust the icon.
static uint8_t pct_from_mv(uint16_t mv) {
  static const struct {
    uint16_t mv;
    uint8_t pct;
  } kCurve[] = {
      {4200, 100}, {4100, 92}, {4000, 84}, {3950, 74}, {3900, 64}, {3850, 54},
      {3800, 44},  {3750, 34}, {3700, 25}, {3650, 17}, {3600, 11}, {3500, 5},
      {3300, 0},
  };
  if (mv >= kCurve[0].mv) return 100;
  for (size_t i = 1; i < sizeof kCurve / sizeof kCurve[0]; i++) {
    if (mv >= kCurve[i].mv) {
      uint16_t hi = kCurve[i - 1].mv, lo = kCurve[i].mv;
      uint8_t phi = kCurve[i - 1].pct, plo = kCurve[i].pct;
      return (uint8_t)(plo + (uint32_t)(mv - lo) * (phi - plo) / (hi - lo));
    }
  }
  return 0;
}

void power_begin(void) {
  pinMode(PIN_CHG_DET, INPUT);  // driven by the charger IC; no pull, the board has one
  analogReadResolution(12);     // default is already 12; explicit so a future reorder cannot break it
  g_st.charging = false;
  g_st.batt_pct = 0;
  g_st.vbat_mv = 0;
}

void power_tick(void) {
  static uint32_t last;
  static bool armed;
  uint32_t now = millis();
  if (!armed) {  // the first call only arms the timer: readings before ADC warm-up are noise
    armed = true;
    last = now;
    return;
  }
  if (now - last < 1000) return;
  last = now;

  g_st.charging = digitalRead(PIN_CHG_DET) == (CHG_ACTIVE_HIGH ? HIGH : LOW);
  g_st.vbat_mv = read_mv();
  g_st.batt_pct = pct_from_mv(g_st.vbat_mv);
  // Charging does not pin the percentage to 100: a phone charger feeds the board through a
  // diode drop, so 4.00 V while charging still honestly means 84%.
}
