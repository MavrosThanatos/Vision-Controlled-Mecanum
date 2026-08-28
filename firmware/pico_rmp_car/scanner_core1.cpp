#include "scanner_core1.h"

#include "head_servo.h"
#include "rmp_config.h"
#include "sonar.h"

namespace scanner {

namespace {

volatile int32_t  g_cm[SECTOR_COUNT]      = {sonar::NO_ECHO, sonar::NO_ECHO,
                                             sonar::NO_ECHO};
volatile uint32_t g_stampMs[SECTOR_COUNT] = {0, 0, 0};
volatile uint32_t g_sweeps                = 0;

// Where each sector points. Indexed by Sector, so aiming is a table lookup and
// the l,c,r ordering in SECT cannot drift from the physical ordering here.
// HIGHER MICROSECONDS IS LEFT — measured, see rmp_config.h.
uint16_t sectorUs(Sector s) {
  switch (s) {
    case SECTOR_LEFT:  return cfg::SERVO_US_LEFT;
    case SECTOR_RIGHT: return cfg::SERVO_US_RIGHT;
    default:           return cfg::SERVO_US_CENTRE;
  }
}

// One sector visit, as a four-step handshake. Explicit states rather than waits,
// because each step takes a variable and occasionally long time and none of
// them may block: the servo settle is ~170 ms for a hop, and a dead ping takes
// the full 18 ms to admit it.
enum Phase : uint8_t {
  P_AIM = 0,  // command the angle
  P_SETTLE,   // wait for the horn to arrive and stop ringing
  P_PING,     // fire, once the reverberation guard allows
  P_ECHO      // wait for a result — valid or NO_ECHO, both count
};

Phase  g_phase = P_AIM;
int8_t g_cur   = SECTOR_CENTRE;  // start from park, which is where begin() left it
int8_t g_dir   = -1;             // ...and head for LEFT first (see advance())

// Start CAUTION, not CLEAR. At boot the centre distance is NO_ECHO and unknown,
// and holding centre is a privilege earned by knowing the way ahead is open.
volatile ScanMode g_mode = SCAN_CAUTION;

// Tier-1 thresholds, packed stop<<16 | caution, both in cm. ONE word, because
// core 0 writes it (CFG) and core 1 reads it (the schedule): a 32-bit aligned
// store is atomic on RP2040, so core 1 can never observe a new stop paired with
// an old caution.
volatile uint32_t g_thresholds =
    (static_cast<uint32_t>(cfg::SONAR_STOP_CM) << 16) |
    static_cast<uint32_t>(cfg::SONAR_CAUTION_CM);

// Stamp of the last centre reading that was a real echo, as opposed to NO_ECHO.
// Separate from g_stampMs[SECTOR_CENTRE], which advances on every completed
// ping including the empty ones: that one answers "is the scanner alive", this
// one answers "when did we last see anything ahead".
volatile uint32_t g_lastValidCentreMs = 0;

uint32_t g_lastPublishMs = 0;

// When the centre first read clear enough to park. 0 means "not currently
// eligible" — see SCAN_CLEAR_DWELL_MS.
uint32_t g_clearSinceMs = 0;

// Ping-pong across the three sectors, turning around one step early so the
// endpoints are not measured twice in a row. Yields LEFT, CENTRE, RIGHT, CENTRE,
// LEFT, ... — centre at double the rate of the sides.
void advance() {
  g_cur += g_dir;
  if (g_cur >= SECTOR_COUNT) {
    g_cur = SECTOR_CENTRE;
    g_dir = -1;
    ++g_sweeps;
  } else if (g_cur < 0) {
    g_cur = SECTOR_CENTRE;
    g_dir = +1;
    ++g_sweeps;
  }
}

// Re-evaluate the schedule from the centre reading. Called once per completed
// visit, so the mode can only change on fresh evidence.
//
// Thresholds bite immediately on the way in and need SONAR_HYST_CM of extra
// clearance on the way out, so a boundary reading cannot make the head
// oscillate between holding and sweeping.
void updateMode(uint32_t nowMs) {
  const int32_t c = g_cm[SECTOR_CENTRE];

  // Read the pair ONCE. Two reads would let a CFG landing between them mix old
  // and new values.
  const Thresholds th = thresholds();

  // Every path that is not "clear enough to park" clears the dwell timer, so the
  // 500 ms has to be earned continuously rather than accumulated across dips.
  bool eligible = false;

  // NO_ECHO ahead means nothing within ~3 m returned a reflection. For SCHEDULING
  // that is CLEAR, and holding centre is also the best way to get a valid
  // reading back. It is NOT proof of clearance for tier 1; see rmp_session.cpp.
  if (c == sonar::NO_ECHO) {
    eligible = true;
  } else if (c < th.stopCm) {
    g_mode         = SCAN_BLOCKED;
    g_clearSinceMs = 0;
    return;
  } else if (c < th.cautionCm) {
    // Leaving BLOCKED needs the extra margin; entering CAUTION from CLEAR does
    // not, hence the one-sided test.
    if (g_mode != SCAN_BLOCKED || c >= th.stopCm + cfg::SONAR_HYST_CM) {
      g_mode = SCAN_CAUTION;
    }
    g_clearSinceMs = 0;
    return;
  } else if (g_mode == SCAN_CLEAR ||
             c >= th.cautionCm + cfg::SONAR_HYST_CM) {
    eligible = true;
  } else {
    return;  // inside the hysteresis band, already sweeping — keep sweeping
  }

  // Already parked: nothing to wait for.
  if (g_mode == SCAN_CLEAR) return;

  // Two gates in series on the way out. The hysteresis band stops a reading that
  // straddles the threshold from flipping the mode; the dwell stops a target
  // that genuinely crosses the band repeatedly from turning the head into a
  // metronome.
  if (g_clearSinceMs == 0) {
    g_clearSinceMs = nowMs;
    if (g_clearSinceMs == 0) g_clearSinceMs = 1;  // 0 is the sentinel
    return;
  }
  if ((nowMs - g_clearSinceMs) >= cfg::SCAN_CLEAR_DWELL_MS) {
    g_mode         = SCAN_CLEAR;
    g_clearSinceMs = 0;
  }
}

// Where to look next. In CLEAR the answer is always centre; otherwise ping-pong.
void chooseNext(uint32_t nowMs) {
  updateMode(nowMs);
  if (g_mode == SCAN_CLEAR) {
    g_cur = SECTOR_CENTRE;
    // Reset the sweep so that leaving CLEAR starts a fresh half-cycle from the
    // middle rather than resuming a direction chosen before the head parked.
    g_dir = -1;
    return;
  }
  advance();
}

}  // namespace

ScanMode mode() { return g_mode; }

const char* modeName(ScanMode m) {
  switch (m) {
    case SCAN_CLEAR:   return "CLEAR";
    case SCAN_CAUTION: return "CAUTION";
    case SCAN_BLOCKED: return "BLOCKED";
    default:           return "?";
  }
}

int32_t sectorCm(Sector s) {
  return (s < SECTOR_COUNT) ? g_cm[s] : sonar::NO_ECHO;
}

uint32_t sectorStampMs(Sector s) {
  return (s < SECTOR_COUNT) ? g_stampMs[s] : 0;
}

uint16_t servoUs()           { return head_servo::us(); }
uint32_t sweeps()            { return g_sweeps; }
uint32_t lastValidCentreMs() { return g_lastValidCentreMs; }

Thresholds thresholds() {
  // Single read of the packed word, then unpack. Two reads would reintroduce the
  // tear the packing prevents.
  const uint32_t w = g_thresholds;
  Thresholds t;
  t.stopCm    = static_cast<int32_t>((w >> 16) & 0xFFFFu);
  t.cautionCm = static_cast<int32_t>(w & 0xFFFFu);
  return t;
}

bool setThresholds(int32_t stopCm, int32_t cautionCm) {
  if (stopCm < cfg::SONAR_STOP_MIN_CM || stopCm > cfg::SONAR_STOP_MAX_CM) {
    return false;
  }
  if (cautionCm < cfg::SONAR_CAUTION_MIN_CM ||
      cautionCm > cfg::SONAR_CAUTION_MAX_CM) {
    return false;
  }

  // The runtime half of rmp_config.h's static_assert. If the release threshold
  // reaches CAUTION_CM there is no CAUTION band to leave into, and the mode
  // jumps BLOCKED -> CLEAR with the sides never swept. Over the wire that is
  // one well-formed frame away, so it is checked here too.
  if (stopCm + cfg::SONAR_HYST_CM >= cautionCm) return false;

  // Validated as a pair, installed as one word. Nothing above this line has
  // touched g_thresholds, so a rejected CFG leaves the previous pair intact
  // rather than half-applied.
  g_thresholds = (static_cast<uint32_t>(stopCm) << 16) |
                 static_cast<uint32_t>(cautionCm);
  return true;
}

// One pass of core 1's work. Lives inside the namespace so it can reach the
// published scalars; setup1()/loop1() below are just the core's entry points and
// hold no logic of their own.
void tick() {
  const uint32_t now = millis();

  // Unconditional, every pass and in every phase. This is the only thing that
  // turns a ping with no echo into a result; gating it on P_ECHO would let a
  // phase bug strand the driver busy forever.
  sonar::update(now);

  const Sector s = static_cast<Sector>(g_cur);

  switch (g_phase) {
    case P_AIM:
      head_servo::aim(sectorUs(s), now);
      g_phase = P_SETTLE;
      break;

    case P_SETTLE:
      // Nothing is measured while the head is in motion. A ping fired mid-travel
      // describes an angle between two sectors and would be filed under
      // whichever one we were walking towards.
      if (head_servo::settled(now)) g_phase = P_PING;
      break;

    case P_PING:
      // Holding centre, the servo imposes no cost, so the only thing pacing us is
      // this: 10 Hz, matching SECT. The reverberation guard would allow 20.
      if (g_mode == SCAN_CLEAR &&
          (now - g_lastPublishMs) < cfg::SONAR_PING_PERIOD_MS) {
        break;
      }
      // requestPing() refuses inside the 50 ms reverberation guard, so this can
      // spin for a few passes.
      if (sonar::requestPing(now)) g_phase = P_ECHO;
      break;

    case P_ECHO: {
      sonar::Reading r;
      if (sonar::take(r)) {
        // Published even when invalid. A dead sector has to read as dead rather
        // than simply stop updating, or a stale "clear" is indistinguishable
        // from a healthy sector that has not changed.
        g_cm[s]         = r.cm;
        g_stampMs[s]    = r.stampMs;
        g_lastPublishMs = r.stampMs;
        if (s == SECTOR_CENTRE && r.valid) {
          g_lastValidCentreMs = r.stampMs;
          if (g_lastValidCentreMs == 0) g_lastValidCentreMs = 1;
        }
        chooseNext(now);
        g_phase = P_AIM;
      }
      break;
    }
  }
}

}  // namespace scanner

// ------------------------------------------------------- core 1 entry points
//
// The arduino-pico core declares these weak and starts core 1 for us. No Serial
// here: the USB CDC port belongs to core 0, and two cores writing it interleave
// mid-line. Core 1 reports by publishing scalars; core 0 prints them.

void setup1() {
#if RMP_SCANNER_CORE1
  sonar::begin();
  head_servo::begin(millis());
#endif
}

void loop1() {
#if RMP_SCANNER_CORE1
  scanner::tick();
#endif
  // With the scanner off, core 1 exists but does nothing: no interrupt is
  // attached and the servo is never energised.
}
