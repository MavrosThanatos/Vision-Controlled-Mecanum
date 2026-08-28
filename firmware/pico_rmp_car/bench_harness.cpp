// bench_harness.cpp -- the bench console. See bench_harness.h.
//
// No delay() outside setup(); everything is a serial pump plus millis()
// deadlines.

#include "bench_harness.h"

#if RMP_BENCH_HARNESS

#include "buzzer.h"
#include "mecanum.h"
#include "motors.h"
#include "pins.h"

namespace bench {

static const uint32_t TICK_MS        = 20;    // 50 Hz control tick, as in 4
static const uint32_t STATUS_EVERY   = 500;
static const uint32_t DEADMAN_MS     = 3000;
static const int16_t  STEP_COARSE    = 50;
static const int16_t  STEP_FINE      = 5;

static const uint8_t SEL_ALL = WHEEL_COUNT;

enum UiMode : uint8_t { UI_WHEEL, UI_MIX };
enum WheelMode : uint8_t { W_COAST, W_FORWARD, W_REVERSE, W_BRAKE };

static UiMode   g_ui        = UI_WHEEL;
static uint32_t g_lastKeyMs = 0;
static uint32_t g_lastTickMs = 0;
static uint32_t g_lastStatusMs = 0;

// --- WHEEL mode state ---
static uint8_t   g_sel      = WHEEL_LF;
static int16_t   g_duty     = 300;
static WheelMode g_wmode    = W_COAST;
static bool      g_deadband = false;  // raw by default — that's how MIN_DUTY is found

// --- MIX mode state ---
static int16_t g_mag = 500;

// --- untethered self-test (scaffolding) ---
//
// The console is useless once the USB cable is off, and on blocks "translates
// left" and "rotates CCW" are hard to read off four wheels at once. So the
// robot paces the checks itself: BOOTSEL starts one, the buzzer says which and
// counts you in, the motion runs for a fixed short burst, then stops. Run these
// on the FLOOR.
struct SelfCheck {
  int16_t     vx, vy, wz;
  uint16_t    runMs;
  const char* label;
};

static const SelfCheck SELF_CHECKS[] = {
  { 400,    0,   0,  900, "1: forward"},
  {   0,  400,   0,  900, "2: strafe LEFT (no rotation)"},
  {   0,    0, 400,  800, "3: rotate CCW in place (expect roughly a half turn)"},
  { 400, -400,   0,  900, "4: diagonal forward-RIGHT (LR + RF idle)"},
};
static const uint8_t SELF_CHECK_COUNT = sizeof(SELF_CHECKS) / sizeof(SELF_CHECKS[0]);

static const uint32_t SELF_READY_MS  = 1500;  // pause between the beeps and moving
static const uint32_t SELF_REARM_MS  = 600;   // settle before the next press counts
static const uint32_t BOOTSEL_LOCK_MS = 300;  // crude debounce

enum SelfState : uint8_t { SELF_OFF, SELF_ANNOUNCE, SELF_READY, SELF_RUN, SELF_DONE };

static SelfState g_self      = SELF_OFF;
static uint8_t   g_selfIdx   = 0;
static uint32_t  g_selfMs    = 0;
static bool      g_btnPrev   = false;
static uint32_t  g_btnLockMs = 0;

static bool wheelMoving() { return g_wmode == W_FORWARD || g_wmode == W_REVERSE; }

static bool mixMoving() {
  int16_t vx, vy, wz;
  mecanum::commanded(vx, vy, wz);
  return !mecanum::stopped() && (vx || vy || wz);
}

bool moving() { return g_ui == UI_WHEEL ? wheelMoving() : mixMoving(); }

// ---------------------------------------------------------------- WHEEL mode

static void wheelApply() {
  for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
    const Wheel w = static_cast<Wheel>(i);
    if (g_sel != SEL_ALL && g_sel != i) {
      motors::coast(w);
      continue;
    }
    switch (g_wmode) {
      case W_FORWARD: g_deadband ? motors::drive(w,  g_duty) : motors::driveRaw(w,  g_duty); break;
      case W_REVERSE: g_deadband ? motors::drive(w, -g_duty) : motors::driveRaw(w, -g_duty); break;
      case W_BRAKE:   motors::brake(w); break;
      case W_COAST:   motors::coast(w); break;
    }
  }
}

static const char* wheelModeName() {
  switch (g_wmode) {
    case W_FORWARD: return "FWD";
    case W_REVERSE: return "REV";
    case W_BRAKE:   return "BRAKE";
    default:        return "coast";
  }
}

static void wheelStatus() {
  Serial.print(F("[wheel] sel="));
  if (g_sel == SEL_ALL) {
    Serial.print(F("ALL"));
  } else {
    Serial.print(WHEEL_NAMES[g_sel]);
    Serial.print(F("(fwd=GP"));
    Serial.print(WHEEL_PINS[g_sel].fwd);
    Serial.print(F(",rev=GP"));
    Serial.print(WHEEL_PINS[g_sel].rev);
    Serial.print(')');
  }
  Serial.print(F("  duty="));
  Serial.print(g_duty);
  Serial.print('/');
  Serial.print(motors::PWM_RANGE);
  Serial.print(F("  mode="));
  Serial.print(wheelModeName());
  Serial.print(F("  deadband="));
  Serial.print(g_deadband ? F("on") : F("OFF(raw)"));
  Serial.print(F("  applied="));
  for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
    Serial.print(WHEEL_NAMES[i]);
    Serial.print(':');
    Serial.print(motors::lastDuty(static_cast<Wheel>(i)));
    if (i + 1 < WHEEL_COUNT) Serial.print(' ');
  }
  Serial.println();
}

static bool wheelKey(char k) {
  switch (k) {
    case '1': g_sel = WHEEL_LF; g_wmode = W_COAST; break;
    case '2': g_sel = WHEEL_LR; g_wmode = W_COAST; break;
    case '3': g_sel = WHEEL_RF; g_wmode = W_COAST; break;
    case '4': g_sel = WHEEL_RR; g_wmode = W_COAST; break;
    case '0': g_sel = SEL_ALL;  g_wmode = W_COAST; break;
    case 'f': case 'F': g_wmode = W_FORWARD; break;
    case 'r': case 'R': g_wmode = W_REVERSE; break;
    case 'b': case 'B': g_wmode = W_BRAKE;   break;
    case 'c': case 'C': g_wmode = W_COAST;   break;
    case '+': case '=': g_duty += STEP_COARSE; break;
    case '-': case '_': g_duty -= STEP_COARSE; break;
    case ']':           g_duty += STEP_FINE;   break;
    case '[':           g_duty -= STEP_FINE;   break;
    case 'd': case 'D': g_deadband = !g_deadband; break;
    default: return false;
  }
  if (g_duty < 0) g_duty = 0;
  if (g_duty > motors::PWM_RANGE) g_duty = motors::PWM_RANGE;
  wheelApply();
  wheelStatus();
  return true;
}

// ------------------------------------------------------------------ MIX mode

static void mixStatus() {
  int16_t vx, vy, wz;
  mecanum::commanded(vx, vy, wz);
  Serial.print(F("[mix] vx="));
  Serial.print(vx);
  Serial.print(F(" vy="));
  Serial.print(vy);
  Serial.print(F(" wz="));
  Serial.print(wz);
  Serial.print(F("  k="));
  Serial.print(mecanum::omegaGain());
  Serial.print(F("  mag="));
  Serial.print(g_mag);
  if (mecanum::stopped()) Serial.print(F("  [E-STOP]"));
  Serial.print(F("  target="));
  for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
    Serial.print(WHEEL_NAMES[i]);
    Serial.print(':');
    Serial.print(mecanum::target(static_cast<Wheel>(i)));
    if (i + 1 < WHEEL_COUNT) Serial.print(' ');
  }
  Serial.print(F("  out="));
  for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
    Serial.print(WHEEL_NAMES[i]);
    Serial.print(':');
    Serial.print(mecanum::output(static_cast<Wheel>(i)));
    if (i + 1 < WHEEL_COUNT) Serial.print(' ');
  }
  Serial.println();
}

static bool mixKey(char k) {
  switch (k) {
    case 'w': case 'W': mecanum::setVelocity( g_mag, 0, 0); break;  // forward
    case 's': case 'S': mecanum::setVelocity(-g_mag, 0, 0); break;  // back
    case 'a': case 'A': mecanum::setVelocity(0,  g_mag, 0); break;  // strafe left
    case 'd': case 'D': mecanum::setVelocity(0, -g_mag, 0); break;  // strafe right
    case 'q': case 'Q': mecanum::setVelocity(0, 0,  g_mag); break;  // rotate CCW
    case 'e': case 'E': mecanum::setVelocity(0, 0, -g_mag); break;  // rotate CW

    // Bench checks, in order.
    case '1': mecanum::setVelocity(500, 0, 0);    break;  // all four tops forward
    case '2': mecanum::setVelocity(0, 500, 0);    break;  // translate left, no spin
    case '3': mecanum::setVelocity(0, 0, 500);    break;  // spin CCW in place
    case '4': mecanum::setVelocity(500, -500, 0); break;  // diagonal: LR, RF idle

    case 'c': case 'C': mecanum::setVelocity(0, 0, 0); break;  // ramp to zero
    case 'k': mecanum::setOmegaGain(mecanum::omegaGain() - STEP_COARSE); break;
    case 'l': mecanum::setOmegaGain(mecanum::omegaGain() + STEP_COARSE); break;
    case '+': case '=': g_mag += STEP_COARSE; break;
    case '-': case '_': g_mag -= STEP_COARSE; break;
    default: return false;
  }
  if (g_mag < 0) g_mag = 0;
  if (g_mag > mecanum::V_RANGE) g_mag = mecanum::V_RANGE;
  mixStatus();
  return true;
}

// ---------------------------------------------------------------------- shell

// ------------------------------------------------------------ self-test (temp)

static void selfAbort(const char* why) {
  mecanum::emergencyStop();
  buzzer::beep(1, 500, 100);  // one long note = aborted
  g_self = SELF_OFF;
  Serial.print(F("[self] abort: "));
  Serial.println(why);
}

static void selfStart() {
  g_wmode = W_COAST;  // the wheel-mode harness must not fight the mixer
  motors::coastAll();
  g_self   = SELF_ANNOUNCE;
  g_selfMs = millis();
  buzzer::beep(g_selfIdx + 1);  // N beeps == check N
  Serial.print(F("[self] check "));
  Serial.println(SELF_CHECKS[g_selfIdx].label);
}

static void selfUpdate(uint32_t now) {
  switch (g_self) {
    case SELF_OFF:
      break;

    case SELF_ANNOUNCE:
      if (!buzzer::busy()) {
        g_self   = SELF_READY;
        g_selfMs = now;
      }
      break;

    case SELF_READY:
      if (now - g_selfMs >= SELF_READY_MS) {
        const SelfCheck& c = SELF_CHECKS[g_selfIdx];
        mecanum::setVelocity(c.vx, c.vy, c.wz);
        buzzer::beep(1, 250, 80);  // one short note = moving now
        g_self   = SELF_RUN;
        g_selfMs = now;
      }
      break;

    case SELF_RUN:
      if (now - g_selfMs >= SELF_CHECKS[g_selfIdx].runMs) {
        mecanum::emergencyStop();
        buzzer::beep(2, 60, 90);  // two short notes = check complete
        g_self   = SELF_DONE;
        g_selfMs = now;
      }
      break;

    case SELF_DONE:
      if (now - g_selfMs >= SELF_REARM_MS) {
        g_selfIdx = (g_selfIdx + 1) % SELF_CHECK_COUNT;
        g_self    = SELF_OFF;
        Serial.print(F("[self] next: "));
        Serial.println(SELF_CHECKS[g_selfIdx].label);
      }
      break;
  }
}

// BOOTSEL as the untethered input. Safe to read at runtime -- it only selects the
// bootloader at power-on. Polled from the 50 Hz tick rather than the raw loop,
// because reading it briefly stalls XIP.
static void pollButton(uint32_t now) {
  if (now - g_btnLockMs < BOOTSEL_LOCK_MS) return;

  const bool down = BOOTSEL;
  const bool edge = down && !g_btnPrev;
  g_btnPrev = down;
  if (!edge) return;

  g_btnLockMs = now;
  if (g_self == SELF_OFF) {
    selfStart();
  } else {
    selfAbort("button");  // second press is the panic button
  }
}

static void stopEverything(const char* why) {
  if (g_self != SELF_OFF) g_self = SELF_OFF;
  g_wmode = W_COAST;
  mecanum::emergencyStop();
  motors::coastAll();
  Serial.print(F("[stop] "));
  Serial.println(why);
}

static void printHelp() {
  Serial.println();
  if (g_ui == UI_WHEEL) {
    Serial.println(F("=== WHEEL mode — identity, polarity, MIN_DUTY ==="));
    Serial.println(F("  1 2 3 4  select LF/LR/RF/RR    0  all"));
    Serial.println(F("  f fwd    r rev    b brake      c  coast"));
    Serial.println(F("  + -      duty +/-50            ] [  duty +/-5"));
    Serial.println(F("  d        toggle deadband remap (off = raw duty to the pin)"));
  } else {
    Serial.println(F("=== MIX mode — mecanum mixer ==="));
    Serial.println(F("  w s      forward / back        a d  strafe left / right"));
    Serial.println(F("  q e      rotate CCW / CW       c    ramp to zero"));
    Serial.println(F("  1        vx=+500  -> all four wheel tops move forward"));
    Serial.println(F("  2        vy=+500  -> translates LEFT, no rotation"));
    Serial.println(F("  3        wz=+500  -> rotates CCW in place (tune k if it drifts)"));
    Serial.println(F("  4        diagonal -> forward-right; LR and RF stay still"));
    Serial.println(F("  k l      omega gain -/+ 50     + -  magnitude +/-50"));
  }
  Serial.println(F("  m        switch mode            SPACE  E-STOP (brakes, bypasses slew)"));
  Serial.println(F("  p pins   t status               ?  help"));
  Serial.println(F("  auto-stop after 3 s with no keypress while moving"));
  Serial.println();
  Serial.println(F("  BOOTSEL button = untethered self-test, no cable needed."));
  Serial.println(F("  Press once to run the next 3.4 check; N beeps announce which"));
  Serial.println(F("  check, then a 1.5 s pause, then one beep and it moves. Press"));
  Serial.println(F("  again at any time to abort. Run these on the FLOOR."));
  Serial.println();
}

static void printPinTable() {
  Serial.println(F("wheel  fwd  rev"));
  for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
    Serial.print(F("  "));
    Serial.print(WHEEL_NAMES[i]);
    Serial.print(F("  GP"));
    Serial.print(WHEEL_PINS[i].fwd);
    Serial.print(F("  GP"));
    Serial.println(WHEEL_PINS[i].rev);
  }
  Serial.print(F("MIN_DUTY="));
  Serial.print(motors::MIN_DUTY);
  Serial.print(F("  PWM="));
  Serial.print(motors::PWM_FREQ_HZ);
  Serial.print(F("Hz range="));
  Serial.println(motors::PWM_RANGE);
}

static void printStatus() { g_ui == UI_WHEEL ? wheelStatus() : mixStatus(); }

static void handleKey(char k) {
  // Global keys first, so E-STOP works identically in both modes.
  switch (k) {
    case ' ':
      stopEverything("space");
      g_lastKeyMs = millis();
      return;
    case 'm': case 'M':
      stopEverything("mode switch");
      g_ui = (g_ui == UI_WHEEL) ? UI_MIX : UI_WHEEL;
      printHelp();
      printStatus();
      g_lastKeyMs = millis();
      return;
    case 'p': case 'P': printPinTable(); return;
    case 't': case 'T': printStatus();   return;
    case '?': case 'h': case 'H': printHelp(); return;
    default: break;
  }

  const bool handled = (g_ui == UI_WHEEL) ? wheelKey(k) : mixKey(k);
  if (handled) g_lastKeyMs = millis();
}

// Serial, mecanum and buzzer are already initialised by the sketch before this
// runs.
void begin() {
  printHelp();
  printPinTable();
  printStatus();
  g_lastKeyMs = g_lastTickMs = millis();
}

void update(uint32_t now) {
  while (Serial.available() > 0) {
    const int c = Serial.read();
    if (c == '\r' || c == '\n') continue;
    handleKey(static_cast<char>(c));
  }

  // The self-test has its own bounded durations, so the keyboard deadman must not
  // cut it short -- there is nobody at the keyboard during an untethered run.
  if (g_self == SELF_OFF && moving() && now - g_lastKeyMs >= DEADMAN_MS) {
    stopEverything("deadman timeout");
  }

  if (now - g_lastTickMs >= TICK_MS) {
    g_lastTickMs = now;
    pollButton(now);
    selfUpdate(now);
  }

  if (moving() && now - g_lastStatusMs >= STATUS_EVERY) {
    g_lastStatusMs = now;
    printStatus();
  }
}

}  // namespace bench

#endif  // RMP_BENCH_HARNESS
