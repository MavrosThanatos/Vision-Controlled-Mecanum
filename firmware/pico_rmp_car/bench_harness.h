// bench_harness.h -- the bench console used to verify pins.h (wheel identity and
// polarity), measure MIN_DUTY, and run the mixer checks on the floor. Not part
// of the robot.
//
// Compiled out entirely unless RMP_BENCH_HARNESS is 1 in rmp_config.h. It must
// stay off in normal operation: it drives the motors straight from the keyboard,
// bypassing the safety FSM that is meant to be the only path to the wheels.
//
// Two modes, toggled with 'm':
//   WHEEL -- one wheel at a time, raw or deadband-compensated duty.
//   MIX   -- body velocity (vx, vy, wz) through mecanum.cpp.
// Plus the BOOTSEL untethered floor test: one press runs the next check, the
// buzzer announces which, a second press aborts.
//
// PUT THE ROBOT ON BLOCKS unless you are running the floor checks. Motors need
// battery power; USB alone will not turn them.

#pragma once

#include <Arduino.h>

#include "rmp_config.h"

namespace bench {

#if RMP_BENCH_HARNESS

void begin();
void update(uint32_t nowMs);   // serial pump + deadman + self-test, no blocking
bool moving();                 // true while the harness is commanding motion

#else

inline void begin() {}
inline void update(uint32_t) {}
inline bool moving() { return false; }

#endif

}  // namespace bench
