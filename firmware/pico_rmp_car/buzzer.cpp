#include "buzzer.h"

#include "pins.h"

namespace buzzer {

namespace {

uint8_t  g_remaining = 0;
bool     g_on        = false;
uint16_t g_onMs      = 90;
uint16_t g_offMs     = 130;
uint32_t g_nextMs    = 0;

}  // namespace

void begin() {
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);
}

void beep(uint8_t count, uint16_t onMs, uint16_t offMs) {
  g_remaining = count;
  g_onMs      = onMs;
  g_offMs     = offMs;
  g_on        = false;
  g_nextMs    = millis();  // first beep starts on the next update()
}

void silence() {
  noTone(PIN_BUZZER);
  digitalWrite(PIN_BUZZER, LOW);
  g_remaining = 0;
  g_on        = false;
}

void update(uint32_t nowMs) {
  if (g_remaining == 0 && !g_on) return;
  if (static_cast<int32_t>(nowMs - g_nextMs) < 0) return;

  if (g_on) {
    noTone(PIN_BUZZER);
    digitalWrite(PIN_BUZZER, LOW);
    g_on     = false;
    g_nextMs = nowMs + g_offMs;
  } else {
    if (g_remaining == 0) return;
    --g_remaining;
    tone(PIN_BUZZER, TONE_HZ);
    g_on     = true;
    g_nextMs = nowMs + g_onMs;
  }
}

bool busy() { return g_remaining > 0 || g_on; }

}  // namespace buzzer
