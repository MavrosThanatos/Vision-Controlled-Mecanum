// head_servo.h — the pan servo that aims the sonar. GPIO 13.
//
// Named head_servo and not servo because Windows filesystems are
// case-insensitive: a file named servo.h shares an include search with the
// Arduino core's Servo.h, and `#include "servo.h"` can resolve to the wrong one.
//
// Driven by the `Servo` library, never analogWrite — analogWriteFreq(50) +
// analogWriteRange(20000) does not give microsecond units. Servo.h is PIO-driven
// and uses no PWM slice, so it cannot collide with the motor carriers (GPIO 13
// shares slice 6 with GPIO 12).
//
// CORE 1 ONLY: core 0 never touches GPIO 13. us() is a plain aligned scalar and
// is safe to read from core 0 for telemetry.

#pragma once

#include <Arduino.h>

#include "rmp_config.h"

namespace head_servo {

// Core 1. Attaches and parks at centre — straight ahead.
void begin(uint32_t nowMs);

// Core 1. Command a pulse width, clamped into [SERVO_US_RIGHT, SERVO_US_LEFT].
// The mechanical stops are only ~20 us beyond those endpoints, and a servo
// driven into its bracket stalls and draws locked-rotor current off the pack
// that also runs the motors.
//
// Re-commanding the angle it is already holding does not restart the settle
// timer, so a caller that re-asserts its target every loop stays settled.
void aim(uint16_t microseconds, uint32_t nowMs);

// True once the horn has had time to reach the last commanded position and stop
// ringing. Until then, a sonar reading belongs to an angle between the old
// target and the new one, and to no sector in particular.
bool settled(uint32_t nowMs);

// Last commanded pulse width, post-clamp. Safe from core 0.
uint16_t us();

// LEFT is higher microseconds, measured by driving the servo and observing the
// head. Getting it backwards does not fail loudly.
inline uint16_t leftUs()   { return cfg::SERVO_US_LEFT; }
inline uint16_t centreUs() { return cfg::SERVO_US_CENTRE; }
inline uint16_t rightUs()  { return cfg::SERVO_US_RIGHT; }

}  // namespace head_servo
