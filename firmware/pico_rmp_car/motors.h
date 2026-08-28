// motors.h — per-wheel phase/magnitude motor driver. Nothing above this layer
// knows about pins, PWM or deadband; nothing in it knows about mecanum
// kinematics, safety or the protocol.

#pragma once

#include <Arduino.h>

#include "pins.h"
#include "rmp_config.h"

namespace motors {

// Range 1000 makes duty and the RMP wire format (milli-units, -1000..+1000) the
// same number, so no rescaling happens anywhere.
static const uint32_t PWM_FREQ_HZ = cfg::PWM_FREQ_HZ;
static const int16_t  PWM_RANGE   = cfg::PWM_RANGE;

// Deadband: below this duty the motors buzz and heat without turning.
static const int16_t MIN_DUTY = cfg::MIN_DUTY;

// Commands with magnitude below this are treated as "stop", not as "creep".
static const int16_t ZERO_EPS = cfg::ZERO_EPS;

void begin();

// Deadband-compensated drive. `duty` is -PWM_RANGE..+PWM_RANGE, positive =
// forward. |duty| <= ZERO_EPS coasts; anything above is remapped linearly onto
// [MIN_DUTY, PWM_RANGE].
void drive(Wheel w, int16_t duty);

// Same, minus the deadband remap: `duty` reaches the pin as given. This is how
// MIN_DUTY is measured, so it is not a debug-only path.
void driveRaw(Wheel w, int16_t duty);

void brake(Wheel w);  // both pins high — active short across the motor
void coast(Wheel w);  // both pins low — motor free-wheels

void driveAll(int16_t duty);
void brakeAll();
void coastAll();

// Last value passed to drive()/driveRaw(), for telemetry and the test harness.
int16_t lastDuty(Wheel w);

inline const char* name(Wheel w) { return WHEEL_NAMES[w]; }

}  // namespace motors
