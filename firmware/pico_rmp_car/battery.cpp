#include "battery.h"

#include "pins.h"
#include "rmp_config.h"

namespace battery {

namespace {

const uint8_t N = 5;

uint16_t g_ring[N] = {0, 0, 0, 0, 0};
uint8_t  g_count   = 0;   // saturates at N — also the "filter is full" flag
uint8_t  g_head    = 0;
uint16_t g_raw     = 0;
uint16_t g_minRaw  = 0xFFFF;

// Median of the ring, by insertion sort into a scratch copy. N is 5 and it runs
// once a second.
uint16_t median() {
  uint16_t s[N];
  for (uint8_t i = 0; i < N; ++i) s[i] = g_ring[i];
  for (uint8_t i = 1; i < N; ++i) {
    const uint16_t v = s[i];
    int8_t j = static_cast<int8_t>(i) - 1;
    while (j >= 0 && s[j] > v) { s[j + 1] = s[j]; --j; }
    s[j + 1] = v;
  }
  return s[N / 2];
}

// A median, not a mean: the motors pull tens of amps in bursts and the pack sags
// with them. A mean smears those dips into the reading; a median discards them.
// The resting voltage is what says how much charge is left.
uint16_t toMilliVolts(uint16_t raw) {
  // raw -> millivolts at the ADC pin, then undo the divider. 32-bit throughout:
  // 4095 * 3300 overflows 16 bits.
  const uint32_t atPin = (static_cast<uint32_t>(raw) * cfg::ADC_VREF_MV) / cfg::ADC_FULL_SCALE;
  return static_cast<uint16_t>((atPin * cfg::BATTERY_DIVIDER_X1000) / 1000);
}

}  // namespace

void begin() {
  pinMode(PIN_BATTERY_ADC, INPUT);
  analogReadResolution(12);
  g_count = 0;
  g_head  = 0;
  g_raw   = 0;
}

void sample() {
  g_raw            = static_cast<uint16_t>(analogRead(PIN_BATTERY_ADC));
  if (g_raw < g_minRaw) g_minRaw = g_raw;
  g_ring[g_head]   = g_raw;
  g_head           = static_cast<uint8_t>((g_head + 1) % N);
  if (g_count < N) ++g_count;
}

uint16_t milliVolts() {
  if (g_count < N) return 0;  // "not yet", distinct from "flat"
  return toMilliVolts(median());
}

uint16_t rawCounts() { return g_raw; }

uint16_t takeMinCounts() {
  // 0 rather than 0xFFFF when nothing has been sampled yet: this prints on every
  // [stat] line, and a sentinel that looks like a full-scale reading is worse
  // than an obviously empty one.
  const uint16_t v = (g_minRaw == 0xFFFF) ? 0 : g_minRaw;
  g_minRaw = 0xFFFF;
  return v;
}

bool latchAllowed() { return cfg::BATTERY_LATCH; }

}  // namespace battery
