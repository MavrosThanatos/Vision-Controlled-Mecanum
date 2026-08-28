#include "mecanum.h"

namespace mecanum {

namespace {

int16_t  g_vx = 0, g_vy = 0, g_wz = 0;
int16_t  g_target[WHEEL_COUNT] = {0, 0, 0, 0};
int16_t  g_out[WHEEL_COUNT]    = {0, 0, 0, 0};
int16_t  g_omegaGain = DEFAULT_OMEGA_GAIN;
int32_t  g_slew      = SLEW_MILLI_PER_S;
bool     g_estop = true;  // start braked; nothing moves until commanded
uint32_t g_lastMs = 0;

int16_t clampV(int32_t v) {
  if (v >  V_RANGE) return  V_RANGE;
  if (v < -V_RANGE) return -V_RANGE;
  return static_cast<int16_t>(v);
}

// Mixer, then normalisation.
void mix() {
  const int32_t kw = (static_cast<int32_t>(g_omegaGain) * g_wz) / 1000;

  int32_t w[WHEEL_COUNT];
  w[WHEEL_LF] = static_cast<int32_t>(g_vx) - g_vy - kw;
  w[WHEEL_LR] = static_cast<int32_t>(g_vx) + g_vy - kw;
  w[WHEEL_RF] = static_cast<int32_t>(g_vx) + g_vy + kw;
  w[WHEEL_RR] = static_cast<int32_t>(g_vx) - g_vy + kw;

  // Scale, never clip. A diagonal saturates two wheels first; clipping silently
  // rotates the commanded heading, scaling preserves it and only reduces speed.
  int32_t m = V_RANGE;
  for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
    const int32_t mag = w[i] < 0 ? -w[i] : w[i];
    if (mag > m) m = mag;
  }
  for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
    g_target[i] = static_cast<int16_t>((w[i] * V_RANGE) / m);
  }
}

}  // namespace

void begin() {
  motors::begin();
  g_lastMs = millis();
  emergencyStop();
}

void setVelocity(int16_t vx, int16_t vy, int16_t wz) {
  g_vx = clampV(vx);
  g_vy = clampV(vy);
  g_wz = clampV(wz);
  g_estop = false;
  mix();
}

void update(uint32_t nowMs) {
  // Hold the brake until something commands motion again. Returning early here is
  // what makes the stop latch rather than decay back to coast on the next tick.
  if (g_estop) {
    g_lastMs = nowMs;
    return;
  }

  uint32_t dt = nowMs - g_lastMs;
  g_lastMs = nowMs;
  if (dt > 100) dt = 100;  // a long stall must not authorise one huge jump

  int32_t maxStep = (g_slew * static_cast<int32_t>(dt)) / 1000;
  if (maxStep < 1) maxStep = 1;

  for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
    int32_t d = static_cast<int32_t>(g_target[i]) - g_out[i];
    if (d >  maxStep) d =  maxStep;
    if (d < -maxStep) d = -maxStep;
    g_out[i] = static_cast<int16_t>(g_out[i] + d);
    motors::drive(static_cast<Wheel>(i), g_out[i]);
  }
}

void emergencyStop() {
  g_vx = g_vy = g_wz = 0;
  for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
    g_target[i] = 0;
    g_out[i]    = 0;
  }
  g_estop = true;
  motors::brakeAll();
}

bool stopped() { return g_estop; }

void setOmegaGain(int16_t milli) {
  if (milli < 0)    milli = 0;
  if (milli > 3000) milli = 3000;
  g_omegaGain = milli;
  if (!g_estop) mix();
}

int16_t omegaGain() { return g_omegaGain; }

void setSlew(int32_t milliPerS) {
  if (milliPerS < 100)   milliPerS = 100;
  if (milliPerS > 50000) milliPerS = 50000;
  g_slew = milliPerS;
}

int32_t slew() { return g_slew; }

int16_t target(Wheel w) { return g_target[w]; }
int16_t output(Wheel w) { return g_out[w]; }

void commanded(int16_t& vx, int16_t& vy, int16_t& wz) {
  vx = g_vx;
  vy = g_vy;
  wz = g_wz;
}

}  // namespace mecanum
