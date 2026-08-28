#include "sonar.h"

#include "pins.h"
#include "rmp_config.h"

namespace sonar {

namespace {

// ------------------------------------------------------------- ISR-shared state
//
// Written by the echo interrupt, read by core 1. Aligned 32-bit scalars plus one
// bool, and the completion is announced by a sequence number rather than a flag
// so a result can never be consumed twice or missed once.
volatile uint32_t g_riseUs   = 0;
volatile uint32_t g_widthUs  = 0;
volatile bool     g_haveRise = false;
volatile uint32_t g_doneSeq  = 0;

// ----------------------------------------------------------- core 1 local state
uint32_t g_seenSeq     = 0;
bool     g_inFlight    = false;
uint32_t g_trigUs      = 0;
uint32_t g_lastPingMs  = 0;

Reading  g_pending     = {NO_ECHO, 0, false};
bool     g_hasPending  = false;

// ------------------------------------------------------------- published to core 0
volatile int32_t  g_pubCm      = NO_ECHO;
volatile uint32_t g_pubStampMs = 0;
volatile uint32_t g_pings      = 0;
volatile uint32_t g_echoes     = 0;
volatile uint32_t g_timeouts   = 0;

// Speed of sound 343 m/s, halved for the round trip: 0.01715 cm per microsecond.
// Integer throughout -- 18000 * 1715 is 31 M, well inside int32.
int32_t widthToCm(uint32_t us) {
  return static_cast<int32_t>((us * 1715UL) / 100000UL);
}

// Both edges, one handler. Rising stamps the start; falling turns the pair into
// a width and bumps the sequence. Nothing here allocates, prints, or calls
// millis(); micros() reads a hardware timer directly.
//
// In RAM rather than flash: an XIP cache miss inside the handler would land in
// the measurement as extra microseconds of apparent flight.
void __not_in_flash_func(echoIsr)() {
  const uint32_t t = micros();
  if (digitalRead(PIN_SONAR_ECHO)) {
    g_riseUs   = t;
    g_haveRise = true;
  } else if (g_haveRise) {
    g_haveRise = false;
    g_widthUs  = t - g_riseUs;
    ++g_doneSeq;
  }
}

void publish(int32_t cm, bool valid, uint32_t nowMs) {
  g_pubCm      = cm;
  g_pubStampMs = nowMs;
  g_pending    = {cm, nowMs, valid};
  g_hasPending = true;
}

}  // namespace

void begin() {
  pinMode(PIN_SONAR_TRIG, OUTPUT);
  digitalWrite(PIN_SONAR_TRIG, LOW);
  pinMode(PIN_SONAR_ECHO, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_SONAR_ECHO), echoIsr, CHANGE);

  g_seenSeq    = g_doneSeq;
  g_inFlight   = false;
  g_hasPending = false;
  g_pubCm      = NO_ECHO;
  g_pubStampMs = 0;
}

bool requestPing(uint32_t nowMs) {
  if (g_inFlight) return false;
  if (nowMs - g_lastPingMs < cfg::SONAR_MIN_PERIOD_MS) return false;

  // The line should be idle before we shout into it. If it is still high we are
  // inside somebody's echo -- our own reverberation, or another HC-SR04 in the
  // room -- and triggering now would time the wrong pulse.
  if (digitalRead(PIN_SONAR_ECHO) == HIGH) return false;

  // Discard anything the ISR completed while we were not listening, so the
  // sequence check below can only ever see this ping's echo.
  g_seenSeq = g_doneSeq;

  // The one busy-wait in the driver, 10 microseconds long.
  digitalWrite(PIN_SONAR_TRIG, HIGH);
  delayMicroseconds(cfg::SONAR_TRIG_US);
  digitalWrite(PIN_SONAR_TRIG, LOW);

  g_trigUs     = micros();
  g_lastPingMs = nowMs;
  g_inFlight   = true;
  ++g_pings;
  return true;
}

void update(uint32_t nowMs) {
  if (!g_inFlight) {
    // Nothing of ours is outstanding, so any completion is a late echo from a
    // ping we already gave up on, or line noise. Step past it rather than let
    // it masquerade as the next reading.
    g_seenSeq = g_doneSeq;
    return;
  }

  // Read the sequence either side of the width. If it did not move, the width
  // belongs to that sequence; if it did, the ISR ran mid-read and we try again
  // next loop, 20 us later against a 100 ms ping period.
  const uint32_t seqBefore = g_doneSeq;
  const uint32_t width     = g_widthUs;
  const uint32_t seqAfter  = g_doneSeq;

  if (seqBefore == seqAfter && seqBefore != g_seenSeq) {
    g_seenSeq  = seqBefore;
    g_inFlight = false;
    ++g_echoes;

    // An echo too short to be a target is the transmit burst still ringing in the
    // receiver. Report it as no reading rather than as a wall 2 cm away.
    if (width < cfg::SONAR_MIN_ECHO_US || width > cfg::SONAR_TIMEOUT_US) {
      publish(NO_ECHO, false, nowMs);
    } else {
      publish(widthToCm(width), true, nowMs);
    }
    return;
  }

  // No falling edge in time. NO_ECHO is a result, not an absence of one: the scan
  // schedule needs the sector to move on, and consecutive dead reads have to be
  // countable.
  if (micros() - g_trigUs > cfg::SONAR_TIMEOUT_US) {
    g_inFlight = false;
    ++g_timeouts;
    publish(NO_ECHO, false, nowMs);
  }
}

bool busy() { return g_inFlight; }

bool take(Reading& out) {
  if (!g_hasPending) return false;
  out          = g_pending;
  g_hasPending = false;
  return true;
}

int32_t  lastCm()      { return g_pubCm; }
uint32_t lastStampMs() { return g_pubStampMs; }
uint32_t pings()       { return g_pings; }
uint32_t echoes()      { return g_echoes; }
uint32_t timeouts()    { return g_timeouts; }

}  // namespace sonar
