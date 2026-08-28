// scanner_core1.h — core 1: the servo and the sonar, and nothing else.
//
// This file defines setup1()/loop1(), so core 1 starts the moment this
// translation unit is linked in. Core 0 never touches GPIO 4, 5 or 13 and never
// calls into the core-1 half of sonar or head_servo; it reads the published
// scalars below. They are 32-bit aligned, so no lock is needed — core 0 must
// only tolerate reading a distance and its stamp one ping apart, which the
// per-sector age in SECT exposes.
//
// While CLEAR the head holds centre, so the side sectors stop updating and their
// ages climb past SECTOR_MAX_AGE_MS, at which point the Pi treats them as
// unknown rather than as clear.
//
// SWEEP SHAPE. The head walks LEFT, CENTRE, RIGHT, CENTRE, LEFT, ... reversing at
// the endpoints without re-measuring them, which gives CENTRE double the refresh
// rate of the sides. Centre is the sector the tier-1 clamp reads.

#pragma once

#include <Arduino.h>

namespace scanner {

// Order matches the SECT frame's l,c,r argument order, so the telemetry builder
// is a loop rather than three hand-written lines that can disagree.
enum Sector : uint8_t {
  SECTOR_LEFT = 0,
  SECTOR_CENTRE,
  SECTOR_RIGHT,
  SECTOR_COUNT
};

// Last reading for a sector, in cm, or sonar::NO_ECHO. Safe from core 0.
int32_t sectorCm(Sector s);

// millis() at which that reading was published. Age is nowMs - this; anything
// past SECTOR_MAX_AGE_MS is unknown rather than clear. Zero means the sector has
// never been measured, which is also not clear.
uint32_t sectorStampMs(Sector s);

// Scan schedule. The head's behaviour is a function of the CENTRE distance,
// because a sweeping head is a forward-blind head.
//
//   CLEAR    centre > CAUTION_CM   hold centre, ping at 10 Hz
//   CAUTION  STOP_CM..CAUTION_CM   sweep, so the sides are fresh before use
//   BLOCKED  centre < STOP_CM      sweep; forward motion is already clamped
//
// ESCAPING (hold toward the escape side) arrives with the SCAN verb.
enum ScanMode : uint8_t {
  SCAN_CLEAR = 0,
  SCAN_CAUTION,
  SCAN_BLOCKED
};

ScanMode    mode();
const char* modeName(ScanMode m);

// Where the head is currently commanded, in microseconds. Higher is LEFT.
uint16_t servoUs();

// Completed sweep half-cycles. NOT a liveness indicator — it stops while CLEAR,
// where the head does not sweep. Use the centre sector's age for liveness.
uint32_t sweeps();

// millis() of the last centre reading that was a REAL echo, not NO_ECHO. Zero if
// there has never been one.
//
// Not the same as sectorStampMs(SECTOR_CENTRE), which advances on every completed
// ping including the empty ones: that one says the scanner is alive, this one
// says when something was last seen ahead. Tier 1 reads both.
uint32_t lastValidCentreMs();

// ------------------------------------------------------- tier-1 thresholds
//
// STOP_CM and CAUTION_CM as they are right now, in cm. rmp_config.h holds the
// boot defaults; CFG,STOPCM and CFG,CAUTCM move them at run time, so nothing may
// read cfg::SONAR_STOP_CM directly — a compile-time read would ignore every CFG
// the operator sent.
//
// The two live in ONE 32-bit word so a reader can never see a new stop against
// an old caution: core 0 writes them and core 1 reads them, and a torn pair
// would put the scan schedule into a state the validator would have rejected.
// Callers that need both MUST take them from a single thresholds() call.
struct Thresholds {
  int32_t stopCm;
  int32_t cautionCm;
};

Thresholds thresholds();

// Validate and install a new pair. Returns false and changes NOTHING if the pair
// is out of bounds or violates STOP + HYST < CAUTION — the runtime half of the
// static_assert in rmp_config.h.
//
// Both values are passed every time, even when only one is changing, so the
// invariant is checked against the pair that will be in force. CFG sets one key
// at a time, so raising both thresholds requires CAUTCM first; the intermediate
// pair is invalid and is rejected rather than reordered.
bool setThresholds(int32_t stopCm, int32_t cautionCm);

}  // namespace scanner
