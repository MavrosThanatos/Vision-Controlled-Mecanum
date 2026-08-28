// mecanum.h — body-frame velocity -> wheel duties.
//
// Everything above this layer speaks (vx, vy, wz) and never wheel values; this
// layer is the only place that knows a mecanum wheel exists. It knows nothing
// about the protocol, the safety FSM or the sensors.
//
// Body frame: +vx forward, +vy LEFT, +wz counter-clockwise.
// All three are integer milli-units, -1000..+1000 — the RMP wire format, so no
// conversion happens between the socket and the motors.

#pragma once

#include <Arduino.h>

#include "motors.h"
#include "pins.h"
#include "rmp_config.h"

namespace mecanum {

static const int16_t V_RANGE = cfg::PWM_RANGE;  // == motors::PWM_RANGE

// Slew limit: 4.0 full-ranges per second = full range in 250 ms. Applied to the
// wheel outputs, after normalisation. emergencyStop() bypasses it entirely.
static const int32_t SLEW_MILLI_PER_S = cfg::SLEW_MILLI_PER_S;

// Rotation gain `k`, milli-units (1000 == 1.0).
static const int16_t DEFAULT_OMEGA_GAIN = cfg::DEFAULT_OMEGA_GAIN;

void begin();

// Set the commanded body velocity. Takes effect on the next update().
void setVelocity(int16_t vx, int16_t vy, int16_t wz);

// Control tick. Slews the wheel outputs toward the mixed target and writes them
// to the motors. Call at a steady rate (50 Hz); dt is derived from `nowMs`.
void update(uint32_t nowMs);

// Immediate stop: zeroes the command, bypasses the slew limiter, brakes all four
// wheels and holds the brake. Cleared by the next setVelocity().
void emergencyStop();
bool stopped();

void    setOmegaGain(int16_t milli);
int16_t omegaGain();

// Slew rate in milli-units per second, so 4000 is full range in 250 ms. Runtime
// tunable via CFG,SLEW. emergencyStop() bypasses it regardless of the value.
void    setSlew(int32_t milliPerS);
int32_t slew();

// Introspection for telemetry and bench tests.
int16_t target(Wheel w);   // post-mix, post-normalise, pre-slew
int16_t output(Wheel w);   // what was actually commanded to motors::drive()
void    commanded(int16_t& vx, int16_t& vy, int16_t& wz);

}  // namespace mecanum
