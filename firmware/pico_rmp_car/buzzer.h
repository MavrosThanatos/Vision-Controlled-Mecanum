// buzzer.h — non-blocking beep patterns on GPIO 2.
//
// The buzzer is passive (~2 kHz resonant) and needs an AC drive. Uses the core's
// tone(), which runs on PIO: GPIO 2 and GPIO 18 (LF reverse) share PWM slice 1,
// so a PWM-based tone would retune a wheel's carrier frequency.
//
// Everything here is deadline-driven from update(). Nothing blocks.

#pragma once

#include <Arduino.h>

#include "rmp_config.h"

namespace buzzer {

static const uint16_t TONE_HZ = cfg::BUZZER_TONE_HZ;  // resonant frequency

void begin();

// Queue `count` beeps. Replaces whatever was playing.
void beep(uint8_t count, uint16_t onMs = 90, uint16_t offMs = 130);

void silence();
void update(uint32_t nowMs);
bool busy();

}  // namespace buzzer
