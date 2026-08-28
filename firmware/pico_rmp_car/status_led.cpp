#include "status_led.h"

#include <Adafruit_NeoPixel.h>

#include "pins.h"

namespace status_led {

namespace {

const uint8_t  LED_COUNT = 8;
const uint32_t PULSE_MS  = 2000;  // full breath, WIFI_WAIT / LISTENING
const uint32_t BLINK_MS  = 250;   // half period, FAULT

// Global brightness cap. Eight WS2812s at full white is ~480 mA, on a pack that
// is also running four motors.
const uint8_t BRIGHTNESS = 60;

Adafruit_NeoPixel g_strip(LED_COUNT, PIN_WS2812, NEO_GRB + NEO_KHZ800);

Mode     g_mode      = M_WIFI_WAIT;
uint32_t g_lastShown = 0;
uint32_t g_lastPush  = 0;

struct Rgb { uint8_t r, g, b; };

// Amber is deliberately not yellow: SAFE and CAUTION sit next to each other in
// the table, and two similar yellows would defeat reading state by colour.
Rgb colourFor(Mode m) {
  switch (m) {
    case M_WIFI_WAIT:
    case M_LISTENING:    return {  0,  40, 255};  // blue
    case M_SAFE:         return {255, 120,   0};  // amber
    case M_ARMED_IDLE:   return {  0, 255,   0};  // green (scaled dim below)
    case M_ARMED_MOVING: return {  0, 255,   0};  // green
    case M_FAULT:        return {255,   0,   0};  // red
  }
  return {0, 0, 0};
}

// 0..255 envelope for the current mode. This is where "dim", "pulse" and "blink"
// live, so colourFor() stays a plain table.
uint8_t envelope(Mode m, uint32_t nowMs) {
  switch (m) {
    case M_WIFI_WAIT:
    case M_LISTENING: {
      // Triangle rather than a sine: no float, no lookup table, and the eye
      // cannot tell the difference at 0.5 Hz.
      const uint32_t p = nowMs % PULSE_MS;
      const uint32_t h = PULSE_MS / 2;
      const uint32_t up = (p < h) ? p : (PULSE_MS - p);
      return static_cast<uint8_t>(30 + (up * 225) / h);
    }
    case M_SAFE:         return 255;
    case M_ARMED_IDLE:   return 60;   // dim: armed but not moving
    case M_ARMED_MOVING: return 255;  // bright: wheels are live
    case M_FAULT:        return ((nowMs / BLINK_MS) & 1) ? 255 : 0;
  }
  return 0;
}

}  // namespace

void begin() {
  g_strip.begin();
  g_strip.setBrightness(BRIGHTNESS);
  g_strip.clear();
  g_strip.show();
}

void set(Mode m) { g_mode = m; }

void update(uint32_t nowMs) {
  const uint8_t e = envelope(g_mode, nowMs);

  // Rate-limit the wire. Pushing 8 pixels takes ~240 us with interrupts masked,
  // and nobody can see the display change faster than ~30 Hz. Skipping
  // unchanged frames keeps it off the critical path.
  if (e == g_lastShown && (nowMs - g_lastPush) < 100) return;
  g_lastShown = e;
  g_lastPush  = nowMs;

  const Rgb c = colourFor(g_mode);
  const uint8_t r = static_cast<uint8_t>((c.r * e) / 255);
  const uint8_t g = static_cast<uint8_t>((c.g * e) / 255);
  const uint8_t b = static_cast<uint8_t>((c.b * e) / 255);

  for (uint8_t i = 0; i < LED_COUNT; ++i) g_strip.setPixelColor(i, r, g, b);
  g_strip.show();
}

}  // namespace status_led
