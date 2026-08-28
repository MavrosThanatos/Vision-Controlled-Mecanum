// rmp_selftest.h — runs tests/rmp_vectors.json against the C++ codec on the
// Pico itself, reporting over serial. The toolchain ships only arm-none-eabi, so
// the vectors run on the target's real int widths and alignment.
//
// Compiled out entirely unless RMP_SELFTEST is 1 in rmp_config.h. Runs once at
// the end of setup(), before Wi-Fi, and touches no hardware but the serial port.

#pragma once

#include <Arduino.h>

#include "rmp_config.h"

namespace rmp_selftest {

#if RMP_SELFTEST

// Returns the number of FAILED checks; 0 means the codec conforms.
uint16_t run();

#else

inline uint16_t run() { return 0; }

#endif

}  // namespace rmp_selftest
