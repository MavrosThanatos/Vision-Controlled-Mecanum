// rmp_session.h — the link session: RMP verbs in, motion and telemetry out.
//
// Turns a validated Frame into a decision. It sits between the socket (owned by
// the sketch) and the mixer, and owns exactly three things:
//
//   * the arm state — SAFE / ARMED_IDLE / ARMED_MOVING
//   * the 250 ms watchdog, the one safety guarantee that depends on nothing
//     outside the Pico
//   * outbound telemetry — HELLO on accept, STAT at 5 Hz, ACK for STOP, NACK
//     for anything rejected
//
// It does not own the socket. The sketch hands it bytes and a write function, so
// the session cannot tell a WiFiClient from a serial port or a test harness —
// which makes "the Pi died" and "the cable fell out" the same event here.

#pragma once

#include <Arduino.h>

#include "rmp_config.h"
#include "rmp_frame.h"

namespace rmp_session {

// Error codes decided above the codec. rmp_frame.h owns 1..4, the ones the
// parser itself can produce; these are the rest, in the same numbering so a NACK
// code means one thing across the system.
enum SessErr : uint8_t {
  E_NOT_ARMED     = 5,
  E_WATCHDOG      = 6,
  E_BATTERY       = 7,
  E_ERROR_STORM   = 8,
  E_SECOND_CLIENT = 9,
  E_TIER1         = 10,
  E_SONAR_DEAD    = 11,
  E_SERVO_FAILED  = 12,
  // A verb that is valid protocol but has no implementation in this build.
  // Distinct from E_UNKNOWN_VERB (2), which means the verb is not RMP at all.
  E_UNIMPLEMENTED = 13,

  // Retained diagnostics, replayed once on connect. These are reports about the
  // past, not events happening now — the Pi displays them and does not react.
  // They are latched in RAM because the interesting faults happen with the USB
  // cable off, where the serial console is unreadable.
  E_RPT_WDOG_MS    = 14,  // detail = ms of silence on the most recent trip
  E_RPT_WDOG_COUNT = 15,  // detail = watchdog trips since boot
  E_RPT_LAST_FAULT = 16,  // detail = the reason code of the last latched FAULT
};

// Recoverable -> SAFE, latched -> FAULT. A watchdog trip or a dropped socket
// needs only a fresh ARM; a flat pack or a stream of corrupt frames latches and
// clears only on DISARM then ARM, or a power cycle.
enum State : uint8_t {
  S_SAFE = 0,
  S_ARMED_IDLE,
  S_ARMED_MOVING,
  S_FAULT,
};

// Returns bytes written. The sketch's implementation returns 0 when there is no
// client, which is how the session stays valid with nobody connected.
typedef uint16_t (*WriteFn)(const char* data, uint16_t len);

void begin(WriteFn writer);

// Transport events. The sketch calls these from its accept/close handling.
void onConnect(uint32_t nowMs);
void onDisconnect(uint32_t nowMs, const char* why);

// Feed received bytes. Frames are dispatched as they complete; a chunk that
// straddles a frame boundary is handled by the streaming parser, so this may be
// called with any number of bytes including zero.
void feed(const char* data, uint16_t len, uint32_t nowMs);

// Control tick, 50 Hz. Runs the watchdog and the STAT scheduler. Must be called
// whether or not a client is connected — the watchdog is what makes "no client"
// safe, so it cannot be gated on having one.
void update(uint32_t nowMs);

State       state();
const char* stateName(State s);

// True only in ARMED_IDLE / ARMED_MOVING — i.e. "MV would be accepted". Not
// `state != S_SAFE`: FAULT is also not armed.
bool armed();

// Counters for the console. `dropped` is frames rejected by the codec;
// `rejected` is frames that parsed but were refused (not armed, unimplemented).
uint32_t accepted();
uint32_t dropped();
uint32_t rejected();
uint32_t watchdogTrips();

// Why the last FAULT latched: E_BATTERY, E_ERROR_STORM, or 0 if never faulted.
// Survives the return to SAFE.
uint8_t faultReason();

// The value that came with the fault — for E_BATTERY, the millivolts that
// tripped it. Latched alongside the reason, since a fault with no client
// connected sends its EVT nowhere.
int32_t faultDetail();

// True while the tier-1 reflex is holding the forward component at zero. Only
// forward is affected; lateral and reverse remain available, so the clamp cannot
// trap the robot anywhere.
bool tier1Engaged();

// Largest forward component that has survived the clamp, in milli-units, once
// the slew ramp has had time to finish. The four wheel outputs sum to the
// forward axis and nothing else, so this isolates what tier 1 is responsible for
// while leaving the operator free to strafe and rotate.
//
// MUST STAY 0. Anything else means forward motion outlived the reflex.
int32_t tier1Leak();

// True while nothing has echoed from straight ahead for SONAR_NOECHO_WARN_MS.
// Reported, not acted on — an empty room and a dead sensor are the same reading
// on this hardware. See rmp_session.cpp::tier1Blocked().
bool sonarQuiet();

}  // namespace rmp_session
