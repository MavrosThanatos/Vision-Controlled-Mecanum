#include "motors.h"

namespace motors {

namespace {

int16_t g_lastDuty[WHEEL_COUNT] = {0, 0, 0, 0};

int16_t clampDuty(int32_t d) {
  if (d >  PWM_RANGE) return  PWM_RANGE;
  if (d < -PWM_RANGE) return -PWM_RANGE;
  return static_cast<int16_t>(d);
}

// Phase/magnitude: PWM on one pin, the other held hard low. digitalWrite takes a
// pin back from the PWM block (gpio_set_function(SIO)), so the idle pin is a real
// logic low and not a stale 0-duty PWM output.
void applyPhaseMagnitude(Wheel w, int16_t duty) {
  const WheelPins& p = WHEEL_PINS[w];
  if (duty > 0) {
    digitalWrite(p.rev, LOW);
    analogWrite(p.fwd, duty);
  } else if (duty < 0) {
    digitalWrite(p.fwd, LOW);
    analogWrite(p.rev, -duty);
  } else {
    coast(w);
  }
}

}  // namespace

void begin() {
  analogWriteFreq(PWM_FREQ_HZ);
  analogWriteRange(PWM_RANGE);
  for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
    pinMode(WHEEL_PINS[i].fwd, OUTPUT);
    pinMode(WHEEL_PINS[i].rev, OUTPUT);
  }
  coastAll();  // motors are stopped before anything else can command them
}

void drive(Wheel w, int16_t duty) {
  duty = clampDuty(duty);
  const int16_t mag = duty < 0 ? -duty : duty;

  int16_t out;
  if (mag <= ZERO_EPS) {
    out = 0;
  } else {
    // Remap (ZERO_EPS, PWM_RANGE] -> [MIN_DUTY, PWM_RANGE].
    const int32_t span = PWM_RANGE - MIN_DUTY;
    out = static_cast<int16_t>(MIN_DUTY + (static_cast<int32_t>(mag) * span) / PWM_RANGE);
    if (duty < 0) out = -out;
  }

  g_lastDuty[w] = out;
  applyPhaseMagnitude(w, out);
}

void driveRaw(Wheel w, int16_t duty) {
  duty = clampDuty(duty);
  g_lastDuty[w] = duty;
  applyPhaseMagnitude(w, duty);
}

void brake(Wheel w) {
  const WheelPins& p = WHEEL_PINS[w];
  digitalWrite(p.fwd, HIGH);
  digitalWrite(p.rev, HIGH);
  g_lastDuty[w] = 0;
}

void coast(Wheel w) {
  const WheelPins& p = WHEEL_PINS[w];
  digitalWrite(p.fwd, LOW);
  digitalWrite(p.rev, LOW);
  g_lastDuty[w] = 0;
}

void driveAll(int16_t duty) {
  for (uint8_t i = 0; i < WHEEL_COUNT; ++i) drive(static_cast<Wheel>(i), duty);
}

void brakeAll() {
  for (uint8_t i = 0; i < WHEEL_COUNT; ++i) brake(static_cast<Wheel>(i));
}

void coastAll() {
  for (uint8_t i = 0; i < WHEEL_COUNT; ++i) coast(static_cast<Wheel>(i));
}

int16_t lastDuty(Wheel w) { return g_lastDuty[w]; }

}  // namespace motors
