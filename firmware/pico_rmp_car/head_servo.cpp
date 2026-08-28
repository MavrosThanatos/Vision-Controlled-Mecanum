#include "head_servo.h"

#include <Servo.h>

#include "pins.h"

namespace head_servo {

namespace {

Servo    g_servo;
uint16_t g_us          = cfg::SERVO_US_CENTRE;
uint32_t g_settledAtMs = 0;

uint16_t clampUs(uint16_t us) {
  if (us < cfg::SERVO_US_RIGHT) return cfg::SERVO_US_RIGHT;
  if (us > cfg::SERVO_US_LEFT)  return cfg::SERVO_US_LEFT;
  return us;
}

}  // namespace

void begin(uint32_t nowMs) {
  // attach() with explicit limits. The library's defaults are narrower than the
  // measured travel and are stated in its own idea of degrees; passing the real
  // endpoints keeps writeMicroseconds() honest across the whole range.
  g_servo.attach(PIN_SERVO, cfg::SERVO_US_RIGHT, cfg::SERVO_US_LEFT);

  g_us = cfg::SERVO_US_CENTRE;
  g_servo.writeMicroseconds(g_us);

  // Park is a full-travel move in the worst case, since we do not know where the
  // horn was left. Budget for the whole range so the first ping is not taken
  // mid-swing.
  const uint32_t worstCase =
      (static_cast<uint32_t>(cfg::SERVO_US_LEFT - cfg::SERVO_US_RIGHT) /
       cfg::SERVO_US_PER_MS) +
      cfg::SERVO_SETTLE_BASE_MS;
  g_settledAtMs = nowMs + worstCase;
}

void aim(uint16_t microseconds, uint32_t nowMs) {
  const uint16_t target = clampUs(microseconds);

  // Already there. Returning without touching the deadline lets a caller
  // re-assert its target every loop without becoming unsettled, which is what
  // "hold centre and ping continuously" needs.
  if (target == g_us) return;

  const uint16_t delta = (target > g_us) ? (target - g_us) : (g_us - target);

  g_us = target;
  g_servo.writeMicroseconds(g_us);

  g_settledAtMs =
      nowMs + (delta / cfg::SERVO_US_PER_MS) + cfg::SERVO_SETTLE_BASE_MS;
}

bool settled(uint32_t nowMs) {
  // Signed difference, so this stays correct across the millis() wrap.
  return static_cast<int32_t>(nowMs - g_settledAtMs) >= 0;
}

uint16_t us() { return g_us; }

}  // namespace head_servo
