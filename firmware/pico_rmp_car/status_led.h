// status_led.h — eight WS2812s as a state display for the safety FSM.
//
// Non-blocking throughout: pulse and blink phase is derived from `nowMs` on the
// control tick, never from delay().
//
// Only the states this build can reach are listed. CAUTION, BLOCKED, ESCAPING
// and GIVE_UP arrive with the directional escape sweep.

#pragma once

#include <Arduino.h>

namespace status_led {

enum Mode : uint8_t {
  M_WIFI_WAIT = 0,  // blue, slow pulse — no link yet
  M_LISTENING,      // blue, slow pulse — associated, no client
  M_SAFE,           // amber
  M_ARMED_IDLE,     // green, dim
  M_ARMED_MOVING,   // green, bright
  M_FAULT,          // red, fast blink
};

void begin();

// Cheap and idempotent: safe to call every tick with the same value.
void set(Mode m);

// Drives animation. Call from the control tick.
void update(uint32_t nowMs);

}  // namespace status_led
