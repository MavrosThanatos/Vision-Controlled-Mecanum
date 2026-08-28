// wifi_link.h — Wi-Fi association with an ordered SSID fallback list.
//
// Non-blocking by construction: association is a state machine driven from the
// 50 Hz tick, so the control loop runs and the brake stays asserted the whole
// time the radio is looking for a network.
//
// Core 0 only — the arduino-pico network stack is not designed to be driven from
// core 1.

#pragma once

#include <Arduino.h>

#include "rmp_config.h"

namespace wifi_link {

enum State : uint8_t {
  WL_IDLE,        // not started
  WL_ASSOCIATING, // attempt in flight against networkIndex()
  WL_ONLINE,      // associated, IP held
  WL_BACKOFF,     // whole list failed, pausing before another sweep
};

void begin();

// Drive the state machine. Call every control tick. Never blocks.
void update(uint32_t nowMs);

bool     online();
State    state();

// Tell the link an RMP client is connected. While busy, the periodic probe for
// the preferred network (entry 0) is suppressed, since that probe costs an
// outage. Set it from the sketch's accept/close handling.
void     setBusy(bool busy);

// Are we on entry 0, the Pi's AP with the static IP? False means we are on a
// DHCP fallback where PICO_HOST will not find us.
bool     onPreferredNetwork();

// Transient bad health samples that recovered before WIFI_LOSS_STRIKES was hit,
// i.e. flaps the debounce filtered out.
uint32_t blips();

// Confirmed link losses since boot, and how long the current association has
// held.
uint32_t drops();
uint32_t uptimeMs(uint32_t nowMs);

// Which entry of cfg::WIFI_NETWORKS we are on / last connected to. This is what
// the buzzer reports. On any entry but 0 the Pico has a DHCP address rather than
// cfg::PICO_IP, so the Pi cannot assume where to find it.
uint8_t     networkIndex();
const char* networkSsid();
bool        onStaticIp();

IPAddress ip();

// Rising edge of "just came online", latched until read. Lets the sketch beep
// and log once per connection without tracking previous state itself.
bool takeJustConnected();

// Rising edge of "just dropped", same contract.
bool takeJustDisconnected();

}  // namespace wifi_link
