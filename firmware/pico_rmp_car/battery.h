// battery.h — pack voltage on ADC0.
//
// Sampled at 1 Hz from the control tick, median-of-5 filtered, reported in
// millivolts. The safety FSM turns three consecutive low readings into a latched
// FAULT; this module only measures and never decides.

#pragma once

#include <Arduino.h>

namespace battery {

void begin();

// Take one sample into the median filter. Call at ~1 Hz. The filter length sets
// the response time, so five samples at 1 Hz is a five-second view.
void sample();

// Filtered pack voltage in millivolts. 0 until the filter has filled, so a
// consumer can tell "no reading yet" from "flat pack" without a second flag.
uint16_t milliVolts();

// Last raw ADC count, unfiltered and unscaled. Read this against a multimeter on
// the pack to derive the divider ratio.
uint16_t rawCounts();

// Lowest raw count seen since the last takeMinCounts(), which clears it. The
// median-of-5 discards sag by design, so this is the unfiltered floor kept
// beside the filtered value.
uint16_t takeMinCounts();

// False while BATTERY_DIVIDER_X1000 is a nominal rather than a measured value.
// The FSM refuses to latch FAULT on an uncalibrated reading, though the voltage
// is still reported.
bool latchAllowed();

}  // namespace battery
