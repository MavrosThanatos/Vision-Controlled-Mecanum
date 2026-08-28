#include "rmp_session.h"

#include "battery.h"
#include "buzzer.h"
#include "mecanum.h"
#include "motors.h"
#include "scanner_core1.h"
#include "sonar.h"

namespace rmp_session {

namespace {

rmp::Parser g_parser;
WriteFn     g_write = nullptr;

State    g_state       = S_SAFE;
bool     g_connected   = false;
uint16_t g_txSeq       = 0;
uint32_t g_lastFrameMs = 0;   // last VALID inbound frame — the watchdog's clock
uint32_t g_lastStatMs  = 0;
uint32_t g_rejected    = 0;
uint32_t g_wdogTrips   = 0;

uint8_t  g_faultReason = 0;
int32_t  g_faultDetail = 0;

// The operator's last command, kept so the tier-1 clamp can be re-applied every
// tick against changing sector data rather than only when a frame arrives.
int16_t  g_cmdVx = 0;
int16_t  g_cmdVy = 0;
int16_t  g_cmdWz = 0;

bool     g_tier1Engaged = false;
uint32_t g_tier1SinceMs = 0;
int32_t  g_tier1Leak    = 0;   // see noteTier1Leak()
bool     g_sonarQuiet   = false;
uint32_t g_lastSilentMs = 0;  // silence that caused the most recent wdog trip
uint32_t g_lastSectMs  = 0;
uint32_t g_lastBattMs  = 0;
uint8_t  g_battStrikes = 0;
uint8_t  g_stormCount  = 0;
uint32_t g_stormWinMs  = 0;

// CFG-tunable. Defaults come from rmp_config.h.
uint32_t g_watchdogMs = cfg::WATCHDOG_MS;
int16_t  g_maxSpeed   = 1000;  // MAXSPD, milli-units: scales every MV

char g_out[rmp::MAX_FRAME];

// HELLO's caps field: a bitmask of what this build can actually do, so the Pi
// configures itself from the firmware in front of it. Bit 0 is the only one
// defined so far, and it separates "SECT has not arrived yet" from "SECT is
// never going to arrive".
static const int CAP_SECT = 1 << 0;   // scanner is live; expect SECT at 10 Hz

#if RMP_SCANNER_CORE1
static const int CAPS = CAP_SECT;
#else
static const int CAPS = 0;
#endif

void send(const char* s, int n) {
  if (n > 0 && g_write) g_write(s, static_cast<uint16_t>(n));
}

uint16_t nextSeq() {
  const uint16_t s = g_txSeq;
  g_txSeq = (g_txSeq + 1) % (rmp::SEQ_MAX + 1);
  return s;
}

void sendInts(rmp::Verb v, const int32_t* args, uint8_t argc) {
  send(g_out, rmp::encode(g_out, sizeof(g_out), nextSeq(), v, args, argc));
}

void sendNack(uint16_t seq, uint8_t code) {
  const int32_t a[2] = {static_cast<int32_t>(seq), static_cast<int32_t>(code)};
  ++g_rejected;
  sendInts(rmp::V_NACK, a, 2);
}

void sendAck(uint16_t seq) {
  const int32_t a[1] = {static_cast<int32_t>(seq)};
  sendInts(rmp::V_ACK, a, 1);
}

void sendEvt(uint8_t code, int32_t detail) {
  const int32_t a[2] = {static_cast<int32_t>(code), detail};
  sendInts(rmp::V_EVT, a, 2);
}

// Brake and drop to SAFE. Every path out of motion goes through here.
void toSafe(uint32_t nowMs) {
  mecanum::emergencyStop();

  // Forget the operator's command, so applyVelocity() on a later tick cannot
  // push the pre-stop velocity back into the mixer the instant anything re-arms.
  g_cmdVx = 0;
  g_cmdVy = 0;
  g_cmdWz = 0;

  // Release the tier-1 flag on the way out of armed. applyVelocity() returns
  // early when not armed and so cannot clear it itself. The edge is reported
  // rather than dropped: a client that saw "engaged" is owed the "released".
  if (g_tier1Engaged) {
    g_tier1Engaged = false;
    g_tier1SinceMs = nowMs;
    sendEvt(E_TIER1, 0);
  }

  // FAULT outranks SAFE and survives this call. Every transport event funnels
  // through here, so without this guard a latched fault would clear on the Pi
  // merely reconnecting. Only DISARM clears it, by setting the state itself.
  if (g_state != S_FAULT) g_state = S_SAFE;

  g_lastFrameMs = nowMs;
}

// Latch. Same braking path as toSafe(), but only DISARM gets out of here.
void toFault(uint32_t nowMs, uint8_t reason, int32_t detail) {
  mecanum::emergencyStop();
  g_state       = S_FAULT;
  g_faultReason = reason;
  g_faultDetail = detail;
  g_lastFrameMs = nowMs;
  sendEvt(reason, detail);

  // Also to serial. A fault that latches with no client connected sends its EVT
  // into a socket that does not exist, and the detail is the only record of
  // why -- for E_BATTERY, the millivolts that tripped it.
  Serial.print(F("[evt] FAULT reason="));
  Serial.print(reason);
  Serial.print(F(" detail="));
  Serial.print(detail);
  Serial.print(F(" at t="));
  Serial.println(nowMs);

  // Distinct patterns, the only channel when untethered:
  //   battery      two long notes
  //   error storm  four fast
  // Unlike the watchdog's three short beeps, which is the common pattern.
  if (reason == E_BATTERY) {
    buzzer::beep(2, 600, 200);
  } else {
    buzzer::beep(4, 80, 60);
  }

  Serial.print(F("[fault] latched reason="));
  Serial.print(reason);
  Serial.print(F(" detail="));
  Serial.println(detail);
}

// ------------------------------------------------------------- tier-1 reflex
//
// This may only REMOVE motion, and only the forward component, which is what
// makes it safe to run unconditionally with no Pi attached. Choosing a
// direction to escape in is tier 2 and lives on the Pi.
//
// Sustained no-echo does NOT clamp. Pointed at open floor every ping times out
// indefinitely, so an empty room and an unplugged sensor produce identical
// traces; clamping on that would stop the robot in exactly the environment it
// exists to cross. It warns instead (EVT code 11).
//
// What does clamp: positive evidence of an obstacle, and loss of the sensor
// LOOP rather than of its echoes -- if core 1 stops publishing, the last
// distance it left behind must not go on authorising forward motion.
// Long enough for the slew limiter to have finished bringing a commanded 500
// down to 0 (125 ms at SLEW_MILLI_PER_S), with margin. Only used to decide when
// a wheel output still counts as evidence rather than as deceleration.
const uint32_t TIER1_SETTLE_MS = 200;

void noteTier1Leak(uint32_t nowMs);

bool tier1Blocked(uint32_t nowMs) {
  const uint32_t stamp = scanner::sectorStampMs(scanner::SECTOR_CENTRE);

  // Never published, or the scanner has stopped. Both mean the reading in front
  // of us is not evidence of anything.
  if (stamp == 0 || (nowMs - stamp) > cfg::SECTOR_MAX_AGE_MS) return true;

  const int32_t c = scanner::sectorCm(scanner::SECTOR_CENTRE);
  // scanner::thresholds(), not cfg::SONAR_STOP_CM: the threshold is runtime
  // state, and reading the compile-time default here would make the clamp
  // ignore every CFG,STOPCM the operator sent.
  return (c != sonar::NO_ECHO && c < scanner::thresholds().stopCm);
}

// Push the operator's last command through the clamp. Called on every MV and on
// every control tick, because the obstacle can arrive while the command is
// unchanged — MV is re-asserted at 10 Hz but the reflex owes a response in
// <=100 ms, and the tick is 50 Hz.
void applyVelocity(uint32_t nowMs) {
  // NEVER touch the mixer unless armed. mecanum::setVelocity() clears the
  // latching E-STOP, and that latch is what keeps the brake asserted instead of
  // decaying to a coast.
  if (!armed()) return;

  const bool blocked = tier1Blocked(nowMs);

  int16_t vx = g_cmdVx;
  if (blocked && vx > 0) vx = 0;

  // vy, wz and REVERSE are untouched: only forward is constrained, which is
  // also why the clamp cannot trap the robot.
  mecanum::setVelocity(vx, g_cmdVy, g_cmdWz);

  // Edge-triggered both ways; a 50 Hz stream of "still blocked" would drown the
  // link it is reported on.
  if (blocked != g_tier1Engaged) {
    g_tier1Engaged = blocked;
    g_tier1SinceMs = nowMs;
    sendEvt(E_TIER1, blocked ? 1 : 0);
  }

  noteTier1Leak(nowMs);
}

// Does any forward motion survive the clamp?
//
// The four wheel outputs sum to the forward component and nothing else: pure
// strafe is (-vy, +vy, +vy, -vy) and pure rotation is (-k.wz, -k.wz, +k.wz,
// +k.wz), and both sum to zero. So |sum| isolates exactly the axis tier 1 owns,
// while the operator stays free to strafe and rotate underneath it.
//
// Only sampled once the clamp has been engaged longer than the slew ramp needs,
// so legitimate deceleration is not reported as a leak. Should read 0 forever.
void noteTier1Leak(uint32_t nowMs) {
  if (!g_tier1Engaged) return;
  if ((nowMs - g_tier1SinceMs) < TIER1_SETTLE_MS) return;

  int32_t sum = 0;
  for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
    sum += mecanum::output(static_cast<Wheel>(i));
  }
  if (sum < 0) sum = -sum;
  if (sum > g_tier1Leak) g_tier1Leak = sum;
}

// Sustained no-echo ahead. Reported, never acted on — see the note above.
void checkSonarAlive(uint32_t nowMs) {
  const uint32_t lastValid = scanner::lastValidCentreMs();
  const bool     dead = (lastValid == 0)
                            ? (nowMs > cfg::SONAR_NOECHO_WARN_MS)
                            : ((nowMs - lastValid) > cfg::SONAR_NOECHO_WARN_MS);

  if (dead == g_sonarQuiet) return;
  g_sonarQuiet = dead;
  sendEvt(E_SONAR_DEAD, dead ? 1 : 0);
}

// Three consecutive 1 Hz samples below the threshold. Consecutive, not
// cumulative -- a single dip as the motors start is not a flat pack.
void checkBattery(uint32_t nowMs) {
  if ((nowMs - g_lastBattMs) < cfg::BATTERY_SAMPLE_MS) return;
  g_lastBattMs = nowMs;

  battery::sample();

  const uint16_t mv = battery::milliVolts();
  if (mv == 0) return;  // filter still filling — no opinion yet

  if (mv >= cfg::BATTERY_LOW_MV) {
    g_battStrikes = 0;
    return;
  }
  if (g_battStrikes < 255) ++g_battStrikes;

  if (g_battStrikes < cfg::BATTERY_LOW_STRIKES || g_state == S_FAULT) return;

  // The gate that keeps an unmeasured divider ratio from stopping the robot.
  if (!battery::latchAllowed()) {
    Serial.print(F("[batt] LOW ("));
    Serial.print(mv);
    Serial.print(F(" mV, raw="));
    Serial.print(battery::rawCounts());
    Serial.println(F(") — NOT latching, divider ratio uncalibrated"));
    g_battStrikes = 0;
    return;
  }

  toFault(nowMs, E_BATTERY, static_cast<int32_t>(mv));
}

// Frame-error storm: ERROR_STORM_COUNT bad frames inside a rolling window.
// Called once per rejected frame from feed().
void noteFrameError(uint32_t nowMs) {
  if ((nowMs - g_stormWinMs) > cfg::ERROR_STORM_WIN_MS) {
    g_stormWinMs = nowMs;
    g_stormCount = 0;
  }
  if (g_stormCount < 255) ++g_stormCount;

  if (g_stormCount >= cfg::ERROR_STORM_COUNT && g_state != S_FAULT) {
    toFault(nowMs, E_ERROR_STORM, static_cast<int32_t>(g_stormCount));
  }
}

// ------------------------------------------------------------------- verb work

void doMv(const rmp::Frame& f, uint32_t nowMs) {
  // Motion while not armed is dropped, and the Pi is told why. In FAULT the
  // NACK carries the fault code instead, since "not armed" would invite the Pi
  // to send ARM and retry forever.
  if (g_state == S_FAULT) {
    sendNack(f.seq, g_faultReason);
    return;
  }
  if (g_state != S_ARMED_IDLE && g_state != S_ARMED_MOVING) {
    sendNack(f.seq, E_NOT_ARMED);
    return;
  }

  // MAXSPD scales the command before the mixer sees it, so it limits the body
  // velocity rather than the wheels. Scaling after normalisation would let a
  // saturated diagonal come back over the limit.
  g_cmdVx = static_cast<int16_t>(f.argi[0] * g_maxSpeed / 1000);
  g_cmdVy = static_cast<int16_t>(f.argi[1] * g_maxSpeed / 1000);
  g_cmdWz = static_cast<int16_t>(f.argi[2] * g_maxSpeed / 1000);

  applyVelocity(nowMs);

  // State reflects what the OPERATOR asked for, not what the clamp allowed.
  g_state = (g_cmdVx == 0 && g_cmdVy == 0 && g_cmdWz == 0) ? S_ARMED_IDLE
                                                           : S_ARMED_MOVING;
}

void doStop(const rmp::Frame& f, uint32_t nowMs) {
  toSafe(nowMs);

  // mode 1 = coast. emergencyStop() has already braked; coasting afterwards is
  // safe because the mixer stays latched off and will not re-drive the pins.
  if (f.argi[0] == 1) motors::coastAll();

  // Always acked: STOP is the one frame the Pi retransmits until it hears back,
  // regardless of ACK_MODE.
  sendAck(f.seq);
  buzzer::beep(1, 200, 0);
}

void doCfg(const rmp::Frame& f) {
  const char*   key = f.arg(0);
  const int32_t val = f.argi[1];

  if (strcmp(key, "MAXSPD") == 0) {
    if (val < 0 || val > 1000) { sendNack(f.seq, rmp::E_RANGE); return; }
    g_maxSpeed = static_cast<int16_t>(val);
  } else if (strcmp(key, "WDOG") == 0) {
    // Floor at 50 ms: below the control tick plus one MV refresh interval, the
    // watchdog would trip on a healthy link.
    if (val < 50 || val > 2000) { sendNack(f.seq, rmp::E_RANGE); return; }
    g_watchdogMs = static_cast<uint32_t>(val);
  } else if (strcmp(key, "KROT") == 0) {
    if (val < 0 || val > 3000) { sendNack(f.seq, rmp::E_RANGE); return; }
    mecanum::setOmegaGain(static_cast<int16_t>(val));
  } else if (strcmp(key, "SLEW") == 0) {
    if (val < 500 || val > 20000) { sendNack(f.seq, rmp::E_RANGE); return; }
    mecanum::setSlew(val);
#if RMP_SCANNER_CORE1
  } else if (strcmp(key, "STOPCM") == 0 || strcmp(key, "CAUTCM") == 0) {
    // Both thresholds go in together even though CFG names one at a time: the
    // invariant is a property of the pair.
    const scanner::Thresholds t = scanner::thresholds();
    const bool isStop = (key[0] == 'S');
    const int32_t stop    = isStop ? val : t.stopCm;
    const int32_t caution = isStop ? t.cautionCm : val;

    // E_RANGE covers out-of-bounds and both directions of STOP + HYST >= CAUTION.
    // Moving both thresholds up means raising CAUTCM first; the intermediate
    // pair is invalid and is refused rather than reordered.
    if (!scanner::setThresholds(stop, caution)) {
      sendNack(f.seq, rmp::E_RANGE);
      return;
    }
#endif
  } else {
    // Unknown key. Also where STOPCM/CAUTCM land when the scanner is compiled out.
    sendNack(f.seq, E_UNIMPLEMENTED);
  }
}

void dispatch(const rmp::Frame& f, uint32_t nowMs) {
  // Any valid frame feeds the watchdog, not just MV and PING.
  g_lastFrameMs = nowMs;

  switch (f.verb) {
    case rmp::V_MV:
      doMv(f, nowMs);
      break;

    case rmp::V_STOP:
      doStop(f, nowMs);
      break;

    case rmp::V_ARM:
      // A fresh ARM is required after every reconnect, and ARM never starts
      // motion by itself -- it only makes MV legal.
      if (g_state == S_SAFE) {
        g_state = S_ARMED_IDLE;
        buzzer::beep(2, 60, 70);
      } else if (g_state == S_FAULT) {
        // FAULT clears on DISARM then ARM, in that order.
        sendNack(f.seq, g_faultReason);
      }
      break;

    case rmp::V_DISARM:
      // The one way out of FAULT short of a power cycle, and the only place that
      // may write S_SAFE over it.
      toSafe(nowMs);
      g_state       = S_SAFE;
      g_battStrikes = 0;
      g_stormCount  = 0;
      buzzer::beep(1, 300, 0);
      break;

    case rmp::V_PING:
      break;  // the timestamp above was the entire point

    case rmp::V_BEEP: {
      int32_t ms = f.argi[0];
      if (ms > 2000) ms = 2000;  // the codec allows 10 s; nobody wants 10 s
      if (ms > 0) buzzer::beep(1, static_cast<uint16_t>(ms), 0);
      break;
    }

    case rmp::V_CFG:
      doCfg(f);
      break;

    case rmp::V_SCAN:
      // Not implemented: the scan schedule runs autonomously on core 1, so
      // there is nothing for the Pi to drive.
      sendNack(f.seq, E_UNIMPLEMENTED);
      break;

    default:
      // A Pico -> Pi verb arriving on the Pi -> Pico direction. Valid RMP,
      // nonsense here.
      sendNack(f.seq, rmp::E_UNKNOWN_VERB);
      break;
  }
}

void sendStat(uint32_t nowMs) {
  const int32_t a[7] = {
      static_cast<int32_t>(g_state),
      // vbat_mv. 0 means "no reading yet", i.e. the filter is still filling.
      cfg::BATTERY_REPORT ? static_cast<int32_t>(battery::milliVolts()) : 0,
      mecanum::output(WHEEL_LF),
      mecanum::output(WHEEL_LR),
      mecanum::output(WHEEL_RF),
      mecanum::output(WHEEL_RR),
      static_cast<int32_t>(nowMs),
  };
  sendInts(rmp::V_STAT, a, 7);
}

#if RMP_SCANNER_CORE1
// SECT -- three sector distances in cm, three ages in ms, head position. This is
// the whole input to tier 2 on the Pi, sent at 10 Hz rather than STAT's 5 Hz so
// avoidance is not paced by the camera loop.
//
// Two sentinels, meaning different things:
//
//   cm  = -1 (sonar::NO_ECHO)  the ping found nothing. NOT "far" -- an empty
//                              room and an unplugged sensor read identically,
//                              so this is never clearance.
//   age = -1 (AGE_NEVER)       this sector has never been measured.
//
// On the wire an age of 0 is a reading taken this millisecond, so a
// never-measured sector needs its own negative value or it arrives looking
// fresher than everything else in the frame.
static const int32_t AGE_NEVER = -1;

// Ages are capped: past SECTOR_MAX_AGE_MS everything is equally unknown, and the
// extra digits cost frame budget against MAX_FRAME. While CLEAR the sides age
// indefinitely by design.
static const int32_t AGE_MAX_MS = 60000;

// The loop below writes l,c,r into [0..2] and their ages into [3..5]. That is
// only correct while the enum and the frame agree on both order and count.
static_assert(scanner::SECTOR_COUNT == 3,
              "SECT carries exactly three sectors; see scanner::Sector");
static_assert(scanner::SECTOR_LEFT == 0 && scanner::SECTOR_CENTRE == 1 &&
                  scanner::SECTOR_RIGHT == 2,
              "SECT argument order is l,c,r and follows the enum");

void sendSect(uint32_t nowMs) {
  int32_t a[7];
  for (uint8_t i = 0; i < scanner::SECTOR_COUNT; ++i) {
    const scanner::Sector s = static_cast<scanner::Sector>(i);
    a[i] = scanner::sectorCm(s);

    const uint32_t stamp = scanner::sectorStampMs(s);
    if (stamp == 0) {
      a[3 + i] = AGE_NEVER;
    } else {
      const uint32_t age = nowMs - stamp;
      a[3 + i] = static_cast<int32_t>(age > static_cast<uint32_t>(AGE_MAX_MS)
                                          ? static_cast<uint32_t>(AGE_MAX_MS)
                                          : age);
    }
  }
  // Microseconds, not degrees: the config endpoints and the [stat] line are all
  // in us, and "higher us = LEFT" is the measured fact. Purely
  // diagnostic -- it answers where the head was when these were taken.
  a[6] = static_cast<int32_t>(scanner::servoUs());

  sendInts(rmp::V_SECT, a, 7);
}
#endif  // RMP_SCANNER_CORE1

}  // namespace

// ------------------------------------------------------------------- interface

void begin(WriteFn writer) {
  g_write = writer;
  g_parser.reset();
  g_state     = S_SAFE;
  g_connected = false;
  mecanum::emergencyStop();
}

void onConnect(uint32_t nowMs) {
  g_parser.reset();
  g_connected   = true;
  g_lastFrameMs = nowMs;
  g_lastStatMs  = nowMs;
  g_lastSectMs  = nowMs;

  // A new client inherits nothing: a robot that resumes driving the instant the
  // link returns, executing whatever came before, is a hazard.
  toSafe(nowMs);

  // fwver,proto,caps. caps is a bitmask of what this build actually has; bit 0
  // is the scanner, so 0 means the Pi must not expect SECT.
  char caps[40];
  snprintf(caps, sizeof(caps), "%s,1,%d", cfg::BUILD_TAG, CAPS);
  send(g_out, rmp::encodeRaw(g_out, sizeof(g_out), nextSeq(), rmp::V_HELLO, caps));

  // Retained diagnostics from before this client existed. Sent only when there
  // is something to say, so a clean boot stays quiet.
  if (g_wdogTrips > 0) {
    sendEvt(E_RPT_WDOG_COUNT, static_cast<int32_t>(g_wdogTrips));
    sendEvt(E_RPT_WDOG_MS, static_cast<int32_t>(g_lastSilentMs));
  }
  if (g_faultReason != 0) {
    sendEvt(E_RPT_LAST_FAULT, static_cast<int32_t>(g_faultReason));
  }
}

void onDisconnect(uint32_t nowMs, const char* why) {
  (void)why;
  g_connected = false;
  g_parser.reset();
  toSafe(nowMs);
}

void feed(const char* data, uint16_t len, uint32_t nowMs) {
  for (uint16_t i = 0; i < len; ++i) {
    if (!g_parser.feed(data[i])) continue;

    if (g_parser.error() != rmp::E_OK) {
      // Dropped whole, never partially applied. The previous command stands until
      // the watchdog decides otherwise, and a bad frame does NOT feed it.
      noteFrameError(nowMs);
      continue;
    }
    dispatch(g_parser.frame(), nowMs);
  }
}

void update(uint32_t nowMs) {
  // The watchdog. The only mitigation in the system that depends on nothing
  // outside this chip. It runs whenever we are not already SAFE, including when
  // the socket is gone: a Pi that loses power closes nothing, and TCP will not
  // admit the peer is dead for minutes.
  if (armed() && (nowMs - g_lastFrameMs) >= g_watchdogMs) {
    const uint32_t silent = nowMs - g_lastFrameMs;
    g_lastSilentMs = silent;
    ++g_wdogTrips;
    toSafe(nowMs);
    sendEvt(E_WATCHDOG, static_cast<int32_t>(silent));
    buzzer::beep(3, 60, 60);

    // Print as well as send. The EVT goes to the Pi, which in the case this
    // mitigation exists for no longer exists; serial is the one channel that
    // survives the failure it is reporting.
    Serial.print(F("[wdog] trip #"));
    Serial.print(g_wdogTrips);
    Serial.print(F(" after "));
    Serial.print(silent);
    Serial.print(F(" ms of silence (limit "));
    Serial.print(g_watchdogMs);
    Serial.println(F(" ms)"));
  }

  checkBattery(nowMs);

  // Tier 1 runs on the control tick, not on frame arrival: the obstacle can
  // arrive while the operator's command is unchanged. No-op unless armed.
  applyVelocity(nowMs);
  checkSonarAlive(nowMs);

  if (g_connected && (nowMs - g_lastStatMs) >= cfg::STAT_PERIOD_MS) {
    g_lastStatMs = nowMs;
    sendStat(nowMs);
  }

#if RMP_SCANNER_CORE1
  // 10 Hz, twice STAT's rate, on a separate deadline so the two can be retuned
  // independently.
  if (g_connected && (nowMs - g_lastSectMs) >= cfg::SECT_PERIOD_MS) {
    g_lastSectMs = nowMs;
    sendSect(nowMs);
  }
#endif
}

State state() { return g_state; }

const char* stateName(State s) {
  switch (s) {
    case S_SAFE:         return "SAFE";
    case S_ARMED_IDLE:   return "ARMED_IDLE";
    case S_ARMED_MOVING: return "ARMED_MOVING";
    case S_FAULT:        return "FAULT";
    default:             return "?";
  }
}

// Not `g_state != S_SAFE`: that spelling would silently let FAULT accept MV.
bool armed() { return g_state == S_ARMED_IDLE || g_state == S_ARMED_MOVING; }

uint32_t accepted()      { return g_parser.accepted(); }
uint32_t dropped()       { return g_parser.dropped(); }
uint32_t rejected()      { return g_rejected; }
uint32_t watchdogTrips() { return g_wdogTrips; }
uint8_t  faultReason()   { return g_faultReason; }
int32_t  faultDetail()   { return g_faultDetail; }
bool     tier1Engaged()  { return g_tier1Engaged; }
int32_t  tier1Leak()     { return g_tier1Leak; }
bool     sonarQuiet()    { return g_sonarQuiet; }

}  // namespace rmp_session
