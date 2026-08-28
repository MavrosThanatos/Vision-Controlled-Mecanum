// pico_rmp_car.ino -- RMP over TCP.
//
// This file owns only the transport: Wi-Fi, the listening socket and
// accept-with-eviction. It hands bytes to rmp_session.cpp, which owns the ARM
// gate and the 250 ms watchdog.
//
// That split is what makes "the Pi crashed", "Wi-Fi dropped" and "the operator
// walked out of range" one event down there: frames stopped arriving, so the
// wheels stop.
//
// Core 0 owns Wi-Fi and the control tick. Core 1 owns the sonar and servo and
// lives in scanner_core1.cpp; nothing here may touch GPIO 4, 5 or 13.
//
//   boot -> brake -> join Wi-Fi (SSID list, retry forever, motors OFF)
//        -> listen on :8899
//        -> accept, evicting any previous client -> HELLO -> await ARM
//        -> on close/error/watchdog: brake, SAFE, back to accept
//
// No delay() outside setup(). Every periodic action is a millis() deadline.

#include <WiFi.h>

#include "battery.h"
#include "bench_harness.h"
#include "buzzer.h"
#include "mecanum.h"
#include "motors.h"
#include "pins.h"
#include "rmp_config.h"
#include "rmp_selftest.h"
#include "rmp_session.h"
#include "scanner_core1.h"
#include "sonar.h"
#include "status_led.h"
#include "wifi_link.h"

static const uint32_t SERIAL_BAUD  = 115200;
static const uint32_t SERIAL_WAIT  = 3000;  // setup() only
static const uint32_t STATUS_EVERY = 5000;

static WiFiServer g_server(cfg::RMP_PORT);
static WiFiClient g_client;
static bool       g_listening = false;

static uint32_t g_lastTickMs   = 0;
static uint32_t g_lastStatusMs = 0;
static uint32_t g_rxBytes      = 0;

// Worst control-tick interval since the last [stat] line, in ms. Reset every
// print, so the number is "worst recently" rather than a session-long maximum.
//
// 20 is the floor, not zero: the tick fires when the deadline has PASSED, so a
// healthy loop reports 20 or 21.
static uint32_t g_tickMaxMs = 0;

// Latched so the result survives into [stat]. The self-test prints once, in
// setup(), before USB CDC has finished enumerating, so attaching the monitor
// after boot misses it.
static uint16_t g_selftestFails = 0;

// ------------------------------------------------------------------ TCP server

// The session's only way out. Returning 0 with no client is deliberate: the
// session stays valid with nobody connected, which is the state the watchdog
// exists to police.
static uint16_t rmpWrite(const char* data, uint16_t len) {
  if (!g_client || !g_client.connected()) return 0;
  return static_cast<uint16_t>(
      g_client.write(reinterpret_cast<const uint8_t*>(data), len));
}

static void startListening() {
  g_server.begin();
  g_server.setNoDelay(true);  // rule 11: Nagle would add up to 40 ms of jitter,
                              // directly inside the 250 ms watchdog margin
  g_listening = true;

  Serial.print(F("[rmp] listening on "));
  Serial.print(wifi_link::ip());
  Serial.print(':');
  Serial.println(cfg::RMP_PORT);
}

static void stopListening(const char* why) {
  if (g_client) {
    g_client.stop();
    g_client = WiFiClient();
    rmp_session::onDisconnect(millis(), why);
  }
  g_server.end();
  g_listening = false;
  Serial.print(F("[rmp] stopped listening: "));
  Serial.println(why);
}

static void acceptClients() {
  WiFiClient incoming = g_server.accept();
  if (!incoming) return;

  // Last-connection-wins. A Pi that died mid-session leaves a socket TCP will
  // not declare dead for minutes; without eviction the restarted Pi is locked
  // out of its own robot. Safe because the watchdog governs motion
  // independently, and the new client must ARM before anything moves.
  if (g_client && g_client.connected()) {
    Serial.println(F("[rmp] evicting previous client"));
    g_client.stop();
  }
  // Unconditionally, not just on eviction: whatever the old client had armed
  // dies with it. The new one starts at SAFE and must ARM for itself.
  rmp_session::onDisconnect(millis(), "replaced");

  g_client = incoming;
  g_client.setNoDelay(true);
  g_rxBytes = 0;

  Serial.print(F("[rmp] client connected from "));
  Serial.println(g_client.remoteIP());

  rmp_session::onConnect(millis());  // sends HELLO
  buzzer::beep(1, 60, 80);
}

// Drain whatever the client sends into the RMP parser.
static void pumpClient(uint32_t now) {
  if (!g_client) return;

  if (!g_client.connected()) {
    Serial.print(F("[rmp] client disconnected after "));
    Serial.print(g_rxBytes);
    Serial.println(F(" bytes"));
    g_client.stop();
    g_client = WiFiClient();
    rmp_session::onDisconnect(now, "closed");
    buzzer::beep(2, 50, 70);
    return;
  }

  // Bounded per tick, so a flood cannot starve the control loop. Reading into a
  // buffer keeps the socket call count down; the parser is a byte pump either
  // way, so frame boundaries are not assumed to line up with reads.
  char buf[128];
  int  n = g_client.read(reinterpret_cast<uint8_t*>(buf), sizeof(buf));
  if (n > 0) {
    g_rxBytes += static_cast<uint32_t>(n);
    rmp_session::feed(buf, static_cast<uint16_t>(n), now);
  }
}

// ---------------------------------------------------------------------- status

static void printStatus() {
  Serial.print(F("[stat] build="));
  Serial.print(cfg::BUILD_TAG);
  Serial.print(F(" wifi="));
  switch (wifi_link::state()) {
    case wifi_link::WL_ONLINE:      Serial.print(F("online"));  break;
    case wifi_link::WL_ASSOCIATING: Serial.print(F("joining")); break;
    case wifi_link::WL_BACKOFF:     Serial.print(F("backoff")); break;
    default:                        Serial.print(F("idle"));    break;
  }

  if (wifi_link::online()) {
    Serial.print(F(" ssid=\""));
    Serial.print(wifi_link::networkSsid());
    Serial.print(F("\" ip="));
    Serial.print(wifi_link::ip());
    Serial.print(F(" rssi="));
    Serial.print(WiFi.RSSI());
    Serial.print(F(" blips="));
    Serial.print(wifi_link::blips());
    Serial.print(F(" drops="));
    Serial.print(wifi_link::drops());
    Serial.print(F(" up="));
    Serial.print(wifi_link::uptimeMs(millis()) / 1000);
    Serial.print('s');
    // Loud, because this state looks healthy and is unreachable: the Pi looks
    // for PICO_IP and we are on a DHCP address somewhere else.
    if (!wifi_link::onPreferredNetwork()) {
      Serial.print(F(" !!FALLBACK-PI-CANNOT-FIND-US!!"));
    }
  }

#if RMP_SELFTEST
  Serial.print(F("  codec="));
  if (g_selftestFails == 0) {
    Serial.print(F("PASS"));
  } else {
    Serial.print(F("FAIL:"));
    Serial.print(g_selftestFails);
  }
#endif

  Serial.print(F("  client="));
  Serial.print((g_client && g_client.connected()) ? F("yes") : F("no"));
  Serial.print(F("  state="));
  Serial.print(rmp_session::stateName(rmp_session::state()));
  Serial.print(F("  rx="));
  Serial.print(rmp_session::accepted());
  Serial.print(F(" drop="));
  Serial.print(rmp_session::dropped());
  Serial.print(F(" nack="));
  Serial.print(rmp_session::rejected());
  Serial.print(F(" wdog="));
  Serial.print(rmp_session::watchdogTrips());

  // Raw counts, always -- this is the calibration channel. The scaled millivolts
  // print only once the ratio is real, so an uncalibrated build cannot be
  // misread as a working fuel gauge.
  Serial.print(F("  bat="));
  Serial.print(battery::rawCounts());
  Serial.print('/');
  Serial.print(battery::milliVolts());
  Serial.print(battery::latchAllowed() ? F("mV") : F("mV~"));

  // Unfiltered floor since the last line. The median exists to hide sag, so the
  // gap between this and the raw count beside it is the sag.
  Serial.print(F(" min="));
  Serial.print(battery::takeMinCounts());

  if (rmp_session::faultReason() != 0) {
    Serial.print(F("  faulted="));
    Serial.print(rmp_session::faultReason());
    Serial.print('(');
    Serial.print(rmp_session::faultDetail());
    Serial.print(')');
  }
  // Each sector as distance/age in cm/ms, then the head position and the ping
  // ledger. echoes+timeouts should equal pings minus the one in flight; a
  // shortfall means triggers are being refused. `-1` cm is NO_ECHO, not "far"
  // (see sonar.h). servo: higher us is LEFT.
  Serial.print(F("  sect(l,c,r)="));
  for (uint8_t i = 0; i < scanner::SECTOR_COUNT; ++i) {
    const scanner::Sector s = static_cast<scanner::Sector>(i);
    if (i) Serial.print(',');
    Serial.print(scanner::sectorCm(s));
    Serial.print('/');
    // Age, not the raw stamp. A never-measured sector prints 0 rather than a
    // huge number that would read as merely stale.
    const uint32_t stamp = scanner::sectorStampMs(s);
    Serial.print(stamp == 0 ? 0 : (millis() - stamp));
  }
  Serial.print(F("  scan="));
  Serial.print(scanner::modeName(scanner::mode()));
  if (rmp_session::tier1Engaged()) Serial.print(F("/TIER1"));
  if (rmp_session::sonarQuiet())   Serial.print(F("/QUIET"));
  // Must read 0 forever. Non-zero means forward motion survived the clamp past
  // the slew ramp. Printed only when it has, so a clean run stays quiet.
  if (rmp_session::tier1Leak() != 0) {
    Serial.print(F(" LEAK="));
    Serial.print(rmp_session::tier1Leak());
  }
  // Live tier-1 thresholds, stop/caution in cm. Printed because CFG can move
  // them at run time, so "what is in force right now" has to be answerable
  // from the console.
  {
    const scanner::Thresholds th = scanner::thresholds();
    Serial.print(F(" thr="));
    Serial.print(th.stopCm);
    Serial.print('/');
    Serial.print(th.cautionCm);
  }
  Serial.print(F(" servo="));
  Serial.print(scanner::servoUs());
  Serial.print(F("us sw="));
  Serial.print(scanner::sweeps());
  Serial.print(F(" p="));
  Serial.print(sonar::pings());
  Serial.print(F(" e="));
  Serial.print(sonar::echoes());
  Serial.print(F(" to="));
  Serial.print(sonar::timeouts());

  // 20-21 is healthy; anything above says core 1 is stalling the control tick,
  // and the watchdog margin is measured on this tick.
  Serial.print(F("  tickmax="));
  Serial.print(g_tickMaxMs);
  g_tickMaxMs = 0;

  Serial.print(F("  wheels="));
  for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
    if (i) Serial.print(',');
    Serial.print(mecanum::output(static_cast<Wheel>(i)));
  }
  Serial.println();
}

// ------------------------------------------------------------------------ LEDs

// The FSM state is the display, with one addition this layer owns: the session
// cannot tell WIFI_WAIT from LISTENING, because it knows nothing about the
// socket. Both are blue; only the sketch knows which.
static status_led::Mode ledModeFor() {
  switch (rmp_session::state()) {
    case rmp_session::S_FAULT:        return status_led::M_FAULT;
    case rmp_session::S_ARMED_MOVING: return status_led::M_ARMED_MOVING;
    case rmp_session::S_ARMED_IDLE:   return status_led::M_ARMED_IDLE;
    case rmp_session::S_SAFE:
    default:
      if (!wifi_link::online()) return status_led::M_WIFI_WAIT;
      if (!(g_client && g_client.connected())) return status_led::M_LISTENING;
      return status_led::M_SAFE;  // client here, just not armed
  }
}

// ----------------------------------------------------------------------- setup

void setup() {
  // Brake first, before anything that can fail or block, so a setup() that dies
  // halfway leaves the wheels held rather than floating.
  mecanum::begin();          // calls motors::begin(); starts braked
  mecanum::emergencyStop();
  buzzer::begin();
  status_led::begin();
  battery::begin();
  rmp_session::begin(&rmpWrite);  // SAFE until a client connects and ARMs

  Serial.begin(SERIAL_BAUD);

  // The only permitted delay: lets USB CDC enumerate so the banner isn't lost.
  // Bounded, so a headless boot with no host is not delayed beyond this.
  const uint32_t start = millis();
  while (!Serial && millis() - start < SERIAL_WAIT) {
    delay(10);
  }

  Serial.println();
  Serial.println(F("=== picocar ==="));
  Serial.print(F("target static IP "));
  Serial.print(cfg::PICO_IP[0]); Serial.print('.');
  Serial.print(cfg::PICO_IP[1]); Serial.print('.');
  Serial.print(cfg::PICO_IP[2]); Serial.print('.');
  Serial.print(cfg::PICO_IP[3]);
  Serial.print(F(" port "));
  Serial.println(cfg::RMP_PORT);
  Serial.println(F("motors CAN move: connect, ARM, then MV. Watchdog 250 ms."));
#if RMP_BENCH_HARNESS
  Serial.println(F("!! BENCH HARNESS IS ON — the keyboard can drive the motors."));
#endif
  Serial.println();

  // Codec conformance, before the radio comes up. Pure computation on const
  // data -- no hardware but the serial port, and the motors are already braked.
  g_selftestFails = rmp_selftest::run();
  if (g_selftestFails != 0) {
    buzzer::beep(5, 120, 100);  // five beeps = codec self-test failed
  }

  wifi_link::begin();
  bench::begin();

  g_lastTickMs = millis();

  // Two beeps at boot. With no console attached this is the only thing that
  // distinguishes "firmware is running" from "battery is flat".
  buzzer::beep(2, 70, 90);
}

// ------------------------------------------------------------------------ loop

void loop() {
  const uint32_t now = millis();

  buzzer::update(now);

  if (now - g_lastTickMs >= cfg::CONTROL_TICK_MS) {
    const uint32_t interval = now - g_lastTickMs;
    if (interval > g_tickMaxMs) g_tickMaxMs = interval;
    g_lastTickMs = now;

    wifi_link::update(now);

    // N beeps == which SSID we landed on. Untethered, "connected to the wrong
    // network" and "not connected at all" are otherwise indistinguishable.
    // Entry 1 is the Pi's AP and the only one where the Pi can find us at the
    // static address.
    if (wifi_link::takeJustConnected()) {
      buzzer::beep(wifi_link::networkIndex() + 1);
      if (!g_listening) startListening();
    }

    if (wifi_link::takeJustDisconnected()) {
      if (g_listening) stopListening("wifi dropped");
      buzzer::beep(1, 400, 120);  // one long note = link lost
    }

    if (g_listening) {
      acceptClients();
      pumpClient(now);
    }

    // Both run unconditionally, every tick, even with no client and no network:
    // the watchdog's job is precisely the case where the link is gone, so it
    // cannot be gated on the link being up. While E-STOPped the mixer returns
    // immediately, which keeps the brake asserted rather than decaying to coast.
    // Suppresses the preference probe while someone is driving. Set every tick
    // rather than on the connect/close edges, so no path can leave it true and
    // strand the Pico on a fallback network.
    wifi_link::setBusy(g_client && g_client.connected());

    rmp_session::update(now);
    mecanum::update(now);
    status_led::set(ledModeFor());
    status_led::update(now);
  }

  bench::update(now);

#if RMP_SELFTEST && !RMP_BENCH_HARNESS
  // Re-run the vectors on any keypress. The boot run happens before USB CDC
  // finishes enumerating, so its detail lines -- the part naming which vector
  // broke -- are unreadable in practice.
  if (Serial.available() > 0) {
    while (Serial.available() > 0) Serial.read();
    g_selftestFails = rmp_selftest::run();
  }
#endif

  if (now - g_lastStatusMs >= STATUS_EVERY) {
    g_lastStatusMs = now;
    printStatus();
  }
}
