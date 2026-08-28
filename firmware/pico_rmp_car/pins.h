// pins.h — hardware pin map for the Freenove 4WD mecanum PCB (Pico W).
//
// THIS FILE IS THE SINGLE SOURCE OF TRUTH FOR WHEEL IDENTITY AND POLARITY.
// If a wheel spins the wrong way, swap that row's two pins here — never encode a
// sign correction in the mixer or anywhere downstream.
//
// Drive is phase/magnitude: one pin of the pair carries the PWM duty, the other
// is held low. Brake = both pins high. Coast = both pins low.
//
// The `fwd` column already encodes the harness polarity measured on the bench:
// driving the PCB's "positive" pin rotates each wheel backwards, on all four
// motors. That fact lives here and nowhere else — no REVERSE_MOTOR macro, no
// inversion flag.

#pragma once

#include <Arduino.h>

// Wheel identity. LF/LR/RF/RR everywhere; the PCB silkscreen's M1..M4 labels are
// not used, as its M3/M4 are mislabelled.
enum Wheel : uint8_t {
  WHEEL_LF = 0,  // left front
  WHEEL_LR,      // left rear
  WHEEL_RF,      // right front
  WHEEL_RR,      // right rear
  WHEEL_COUNT
};

struct WheelPins {
  uint8_t fwd;  // drive PWM here for forward rotation
  uint8_t rev;  // drive PWM here for reverse rotation
};

static const WheelPins WHEEL_PINS[WHEEL_COUNT] = {
  {19, 18},  // LF
  {20, 21},  // LR
  { 8,  9},  // RF
  { 6,  7},  // RR
};

static const char* const WHEEL_NAMES[WHEEL_COUNT] = {"LF", "LR", "RF", "RR"};

// Device pins.
static const uint8_t PIN_BUZZER      = 2;
static const uint8_t PIN_BATTERY_ADC = 26;  // ADC0
static const uint8_t PIN_SONAR_TRIG  = 4;
static const uint8_t PIN_SONAR_ECHO  = 5;
static const uint8_t PIN_SERVO       = 13;
static const uint8_t PIN_WS2812      = 16;  // 8 LEDs
