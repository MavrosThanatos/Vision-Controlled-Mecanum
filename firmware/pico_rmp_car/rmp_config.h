// rmp_config.h — tunable constants, timings, thresholds and feature flags.

#pragma once

#include <Arduino.h>

namespace cfg {

// Reported in [stat], in the self-test banner, and as the first HELLO argument,
// so the Pi can tell which firmware it is talking to.
static const char* const BUILD_TAG = "v1.0";

// ---------------------------------------------------------------- feature flags

// Serial wheel+mixer console and the untethered BOOTSEL floor test.
// Drives the motors directly from the keyboard; leave OFF for normal operation.
#define RMP_BENCH_HARNESS 0

// Run the shared RMP conformance vectors at boot and report over serial.
#define RMP_SELFTEST 1

// Core 1's peripheral loop — sonar, servo, and the scan schedule.
// Setting this to 0 leaves core 1 idle in the same binary.
#define RMP_SCANNER_CORE1 1

// ------------------------------------------------------------------------ Wi-Fi

// Ordered fallback list. Entry 0 is the real link and takes the static IP below;
// the rest are DHCP fallbacks. On a fallback the Pi cannot assume PICO_IP.
struct WifiNetwork {
  const char* ssid;
  const char* psk;
  bool        useStaticIp;
};

// wifi_secrets.h is generated from the repo-root .env by
// firmware/gen_wifi_secrets.py, which flash.bat runs before every compile.
// Both that header and .env are gitignored.
//
// __has_include rather than a bare #include: when the header is absent the
// preprocessor's own error names the file but not .env, so the #error below is
// what gets reported instead.
#if defined(__has_include)
#  if __has_include("wifi_secrets.h")
#    include "wifi_secrets.h"
#  endif
#endif

#ifndef WIFI_SECRETS_PRESENT
#error "wifi_secrets.h is missing. Copy .env.example to .env, fill it in, then run: python firmware/gen_wifi_secrets.py  (flash.bat does this for you on every build)."
#endif

static const WifiNetwork WIFI_NETWORKS[] = { WIFI_NETWORK_TABLE };
static const uint8_t WIFI_NETWORK_COUNT =
    sizeof(WIFI_NETWORKS) / sizeof(WIFI_NETWORKS[0]);

// Fallback entries must be 2.4 GHz SSIDs: the Pico W has no 5 GHz radio and
// reports a 5 GHz-only network as NONET, not as a wrong password.

// Static address on the Pi's AP. Low in the subnet, clear of the DHCP pool
// NetworkManager's shared mode leases from. Must match PICO_HOST on the Pi.
static const uint8_t PICO_IP[4]     = {192, 168, 42, 5};
static const uint8_t PI_GATEWAY[4]  = {192, 168, 42, 1};
static const uint8_t NET_MASK[4]    = {255, 255, 255, 0};

static const char* const HOSTNAME = "picocar";

// One association attempt gets this long before we move to the next SSID.
static const uint32_t WIFI_ATTEMPT_TIMEOUT_MS = 12000;

// Pause after the whole list fails, before going round again.
static const uint32_t WIFI_CYCLE_PAUSE_MS = 3000;

// How often to sample link health.
static const uint32_t WIFI_CHECK_MS = 500;

// Consecutive bad samples before the link is declared lost. Motion safety does
// not depend on this timer; the 250 ms RMP watchdog runs independently.
static const uint8_t WIFI_LOSS_STRIKES = 4;

// Consecutive good samples before an association is declared online, i.e. a
// 1.5 s dwell at WIFI_CHECK_MS. Both WiFi.status() and the CYW43 join state read
// good the moment WiFi.begin() is called, before the radio can discover the SSID
// is absent, so promotion needs more than one sample.
static const uint8_t WIFI_JOIN_CONFIRM = 3;

// How long to sit on a fallback network before probing for entry 0 again. The
// probe costs an outage, so it only runs while no RMP client is connected
// (wifi_link::setBusy).
static const uint32_t WIFI_PREFER_RECHECK_MS = 60000;

// --------------------------------------------------------------------- protocol

static const uint16_t RMP_PORT = 8899;

static const uint32_t CONTROL_TICK_MS   = 20;   // 50 Hz
static const uint32_t WATCHDOG_MS       = 250;  // 2.5 missed MV refreshes
static const uint32_t STAT_PERIOD_MS    = 200;  // 5 Hz
static const uint32_t SECT_PERIOD_MS    = 100;  // 10 Hz
static const uint32_t MV_REFRESH_MS     = 100;  // Pi re-asserts this often
static const uint16_t RMP_MAX_FRAME     = 64;   // bytes, one TCP segment

// ----------------------------------------------------------------------- motors

// Deadband floor: 280 = 28 % duty. Measured on the bench with the wheels free on
// blocks, so it is a lower bound — breakaway under load is higher. Every nonzero
// command is lifted onto [280, 1000], so there is no gentle end to the speed
// range on any axis.
static const int16_t MIN_DUTY = 280;

static const uint32_t PWM_FREQ_HZ = 500;
static const int16_t  PWM_RANGE   = 1000;  // == RMP milli-units, so no rescaling
static const int16_t  ZERO_EPS    = 5;     // below this, "stop" not "creep"

// ---------------------------------------------------------------------- mecanum

// Rotation gain k, milli-units (1000 == 1.0). Measured: a rotation-authority
// trim, not a coupling correction. MIN_DUTY dominates below ~150 deg/s.
static const int16_t DEFAULT_OMEGA_GAIN = 400;

// Full range in 250 ms. emergencyStop() bypasses it.
static const int32_t SLEW_MILLI_PER_S = 4000;

// ---------------------------------------------------------------------- battery

// 12-bit because battery.cpp sets analogReadResolution(12); the core's default
// is 10-bit, so these two must move together.
static const uint32_t ADC_VREF_MV    = 3300;
static const uint32_t ADC_FULL_SCALE = 4095;

// Divider ratio x1000, i.e. 4200 == the pin sees pack/4.2. Calibrated on
// hardware: a pack fresh off charge read 2482 raw and a 2S pack at the end of
// its charger's CV stage is 8.4 V by definition.
//
//     4095 * 8400 * 1000 / (2482 * 3300) = 4200
//
// To re-derive after a hardware change:
//     BATTERY_DIVIDER_X1000 = pack_mV * 4095 * 1000 / (raw * 3300)
static const uint32_t BATTERY_DIVIDER_X1000 = 4200;

// REPORT: send the scaled voltage in STAT and print it on serial.
// LATCH: allow a low reading to force FAULT and stop the robot.
static const bool BATTERY_REPORT = true;
static const bool BATTERY_LATCH  = true;

// Brake to FAULT below this, on 3 consecutive 1 Hz samples. 6.4 V is 3.2 V/cell
// on the 2S pack, well above the ~2.5 V/cell where damage starts.
static const uint16_t BATTERY_LOW_MV     = 6400;
static const uint8_t  BATTERY_LOW_STRIKES = 3;
static const uint32_t BATTERY_SAMPLE_MS   = 1000;

// ------------------------------------------------------------------------ servo
//
// HIGHER MICROSECONDS = THE ROBOT'S LEFT. Measured by driving the servo by pulse
// width and observing the head.
//
// Drive with the Arduino Servo library (PIO-driven, exact microseconds), NOT
// analogWrite — analogWriteFreq(50) + analogWriteRange(20000) does not give
// microsecond units. Servo.h uses no PWM slice, so it cannot collide with the
// motor carriers (GPIO 13 shares slice 6 with GPIO 12).
//
// Sweep endpoints sit just inside the mechanical stops, which are only ~20 us
// beyond these values.
static const uint16_t SERVO_US_LEFT   = 2150;  // measured limit 2167, stop ~2187
static const uint16_t SERVO_US_CENTRE = 1500;  // straight ahead
static const uint16_t SERVO_US_RIGHT  = 850;   // measured limit 833,  stop ~813

// Settle model: a travel term proportional to distance plus a fixed ring-down,
// so the scanner knows when a reading describes where the head is now. A full
// 850->2150 sweep budgets 300 ms, a sector hop ~170 ms.
//
// These two are estimates, not measurements. If sector readings look smeared
// across neighbouring angles, this is the knob.
static const uint32_t SERVO_US_PER_MS      = 5;
static const uint32_t SERVO_SETTLE_BASE_MS = 40;

// ------------------------------------------------------------------------ sonar
//
// HC-SR04 on GPIO 4/5, echo captured by interrupt. Each of these is a timing
// bound: change one and check the others still make sense.

// Trigger pulse width. The datasheet minimum is 10 us. The driver busy-waits
// here, on core 1.
static const uint32_t SONAR_TRIG_US = 10;

// No falling edge within this long after the trigger means no echo. 18 ms of
// flight is ~308 cm.
static const uint32_t SONAR_TIMEOUT_US = 18000;

// Echoes shorter than this are rejected as artifacts. 116 us is ~2 cm, inside
// the sensor's blind spot, where the receiver is still ringing from its own
// transmit burst.
static const uint32_t SONAR_MIN_ECHO_US = 116;

// Minimum spacing between pings. Below ~50 ms the previous burst's reverberation
// returns as a phantom close reading. Enforced by timestamp, not by a delay.
static const uint32_t SONAR_MIN_PERIOD_MS = 50;

// Ping cadence when the scanner is holding an angle: 10 Hz, matching
// SECT_PERIOD_MS so every telemetry frame carries a fresh centre reading.
static const uint32_t SONAR_PING_PERIOD_MS = 100;

// Scan-schedule thresholds, on the CENTRE sector. These decide where the head
// points; the tier-1 clamp uses STOP_CM for forward motion. One pair, so the
// schedule and the reflex cannot disagree about what "blocked" means.
//
// The stopping budget at 0.5 m/s:
//
//   centre staleness while sweeping   354 ms   17.7 cm
//   control tick                       20 ms    1.0 cm
//   slew ramp 1000 -> 0                250 ms   6.3 cm   (SLEW_MILLI_PER_S)
//                                              -------
//                                               25.0 cm  before braking at all
static const int32_t SONAR_STOP_CM    = 40;
static const int32_t SONAR_CAUTION_CM = 60;

// Hysteresis on the way back out only. Crossing a threshold inward is immediate;
// leaving requires this much extra clearance, so a reading hovering on the
// boundary cannot make the head oscillate between holding and sweeping.
static const int32_t SONAR_HYST_CM = 10;

// Leaving BLOCKED needs STOP_CM + HYST_CM of clearance (scanner_core1.cpp). If
// that reaches CAUTION_CM there is no CAUTION band to leave into, and the mode
// jumps BLOCKED -> CLEAR with the sides never swept.
static_assert(SONAR_STOP_CM + SONAR_HYST_CM < SONAR_CAUTION_CM,
              "SONAR_STOP_CM + SONAR_HYST_CM must leave a CAUTION band below "
              "SONAR_CAUTION_CM, or BLOCKED releases straight to CLEAR");

// ---- runtime bounds for CFG,STOPCM and CFG,CAUTCM -------------------------
//
// The two thresholds above are defaults: both are tunable over CFG at runtime
// (scanner::setThresholds). The static_assert checks the pair this firmware
// boots with; it cannot see a CFG frame, so the same invariant is enforced again
// at run time.
//
// The floor exists because STOPCM is a safety threshold reachable over the
// network: CFG,STOPCM,0 would switch the tier-1 reflex off while every status
// line still reported a healthy, armed robot. It is deliberately below the
// ~25 cm computed stopping distance — it enforces that the reflex exists, not
// that it is well tuned.
static const int32_t SONAR_STOP_MIN_CM = 20;
static const int32_t SONAR_STOP_MAX_CM = 150;

// Above ~250 cm the schedule would sweep almost permanently, since CAUTION means
// "sweep the sides".
static const int32_t SONAR_CAUTION_MIN_CM = 30;
static const int32_t SONAR_CAUTION_MAX_CM = 250;

static_assert(SONAR_STOP_MIN_CM >= 1,
              "a zero floor would let CFG disable the tier-1 reflex");
static_assert(SONAR_STOP_CM >= SONAR_STOP_MIN_CM &&
                  SONAR_STOP_CM <= SONAR_STOP_MAX_CM,
              "the compiled default must itself be a legal CFG value");
static_assert(SONAR_CAUTION_CM >= SONAR_CAUTION_MIN_CM &&
                  SONAR_CAUTION_CM <= SONAR_CAUTION_MAX_CM,
              "the compiled default must itself be a legal CFG value");

// How long the centre must stay clear before the head parks. Entering CAUTION is
// still immediate; this only slows the way out. Measured need: with hysteresis
// alone, a target held near the boundary flipped the mode on five of six
// consecutive samples, and each flip is a full servo round trip.
static const uint32_t SCAN_CLEAR_DWELL_MS = 500;

// -------------------------------------------------------------- tier-1 reflex
//
// Tier 1 only ever REMOVES motion: it clamps the forward component and touches
// nothing else, which is what makes it safe to run with no Pi attached.

// A sector older than this is unknown, not clear. For tier 1 this is a liveness
// check on core 1: if the scanner stops publishing, the last distance it left
// behind must not go on authorising forward motion.
static const uint32_t SECTOR_MAX_AGE_MS = 800;

// Sustained no-echo ahead. Warned about, not clamped on — an empty room and a
// dead sensor return the identical reading. See rmp_session.cpp::tier1Blocked().
static const uint32_t SONAR_NOECHO_WARN_MS = 2000;

// ------------------------------------------------------------------ error storm

// A sustained run of malformed frames latches FAULT. TCP already guarantees
// delivery and ordering, so corrupt bytes mean something retransmission cannot
// fix. A handful of bad frames at connect is normal and the parser's `$` resync
// handles it; a persistent rate is not.
static const uint8_t  ERROR_STORM_COUNT  = 20;    // bad frames...
static const uint32_t ERROR_STORM_WIN_MS = 2000;  // ...within this window

// ----------------------------------------------------------------------- buzzer

static const uint16_t BUZZER_TONE_HZ = 2000;  // the passive buzzer's resonance

}  // namespace cfg
