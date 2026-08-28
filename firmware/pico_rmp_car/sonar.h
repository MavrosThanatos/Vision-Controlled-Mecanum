// sonar.h — HC-SR04 on GPIO 4/5, echo captured by interrupt.
//
// The trigger is fired and forgotten, a CHANGE interrupt on the echo pin times
// both edges, and the result is collected whenever the caller next looks. The
// only busy-wait is the 10 us trigger pulse itself.
//
// OWNERSHIP. begin(), update(), requestPing() and take() are CORE 1 ONLY. Core 0
// may read lastCm(), lastStampMs() and the counters: they are 32-bit aligned
// scalars, so no lock is needed. Core 0 must tolerate reading a distance and its
// timestamp one ping apart, which the per-sector age in SECT exposes.
//
// USAGE. The driver has no cadence of its own; the scan schedule owns that:
//
//     sonar::update(now);                        // times out a dead ping
//     if (sonar::requestPing(now)) { ... }       // fires if the guard allows
//     sonar::Reading r;
//     if (sonar::take(r)) { publish(r); }        // one result per ping, once
//
// requestPing() silently refuses while a ping is in flight or inside the 50 ms
// reverberation guard, so a caller that asks every loop gets the fastest legal
// rate.

#pragma once

#include <Arduino.h>

namespace sonar {

// No echo came back before the timeout. NOT the same as "far": a soft or angled
// surface reflects away from the sensor and reads identical to an empty room, so
// this value must never be treated as clear space.
static const int32_t NO_ECHO = -1;

struct Reading {
  int32_t  cm;       // distance, or NO_ECHO
  uint32_t stampMs;  // millis() when the result was published
  bool     valid;    // false == NO_ECHO or an out-of-range echo width
};

// Core 1. Configures the pins and attaches the echo interrupt.
void begin();

// Core 1, every loop. Turns a ping that never came back into a NO_ECHO result;
// without it a lost echo would leave the driver busy forever.
void update(uint32_t nowMs);

// Core 1. Fire a ping if one is not already in flight and the reverberation
// guard has expired. Returns true if the trigger actually went out.
bool requestPing(uint32_t nowMs);

// True while a trigger has gone out and neither the echo nor the timeout has
// landed. The scan schedule uses this to know when it may move the servo.
bool busy();

// Core 1. Consume the result of the most recent completed ping. Returns false if
// nothing new has completed since the last call, so a caller can poll freely.
bool take(Reading& out);

// Cross-core reads — the published view of the last completed ping. lastCm() is
// NO_ECHO when that ping found nothing.
int32_t  lastCm();
uint32_t lastStampMs();

// Bring-up counters. echoes + timeouts == pings once settled; a gap between them
// means triggers are being lost.
uint32_t pings();
uint32_t echoes();
uint32_t timeouts();

}  // namespace sonar
