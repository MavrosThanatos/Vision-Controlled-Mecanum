// rmp_frame.h — RMP v1 codec.
//
// Freestanding C++: no Arduino.h, no String, no dynamic allocation. Fixed-size
// buffers and integer arithmetic only, so this file behaves identically on the
// Pico and in a host test.
//
// Frame:  $<seq>,<VERB>[,<arg>]*<CK>\n
//   $     start delimiter — any byte before it is discarded, which is what makes
//         the stream auto-resync after a truncated frame
//   seq   decimal 0..9999, wraps, per-sender
//   VERB  uppercase, <= 6 chars
//   CK    two hex digits, XOR of every byte strictly between '$' and '*'
//   \n    terminator; '\r' is accepted and ignored
//   <= 64 bytes total, so a frame is always one TCP segment
//
// A corrupt frame becomes nothing at all. Validation completes before the caller
// sees a Frame, so there is no window in which half a command has been applied:
// callers get either a fully valid frame or an error code.

#pragma once

#include <stdint.h>
#include <stddef.h>

namespace rmp {

static const uint8_t MAX_FRAME = 64;  // bytes, including '$' and '\n'
static const uint8_t MAX_ARGS  = 7;   // STAT and SECT both carry 7
static const uint8_t MAX_VERB  = 6;
static const uint16_t SEQ_MAX  = 9999;

enum Verb : uint8_t {
  // Pi -> Pico
  V_MV = 0, V_STOP, V_ARM, V_DISARM, V_PING, V_CFG, V_SCAN, V_BEEP,
  // Pico -> Pi
  V_HELLO, V_ACK, V_NACK, V_STAT, V_SECT, V_EVT,
  V_COUNT,
  V_UNKNOWN = 0xFF,
};

// Only 1..4 are produced by the codec; the rest are decided by layers above it
// and live here so there is one numbering.
enum Err : uint8_t {
  E_OK          = 0,
  E_MALFORMED   = 1,  // bad checksum, bad framing, oversized, bad seq
  E_UNKNOWN_VERB= 2,
  E_ARGC        = 3,  // wrong argument count
  E_RANGE       = 4,  // argument outside its permitted range
};

struct Frame {
  uint16_t seq;
  Verb     verb;
  uint8_t  argc;
  int32_t  argi[MAX_ARGS];   // parsed integer value, valid where argIsInt
  bool     argIsInt[MAX_ARGS];

  // The frame owns its argument text. `text` holds the payload with each
  // argument NUL-terminated in place, and argOff[] indexes into it. Offsets
  // rather than pointers, so a Frame survives being copied by value and does not
  // depend on the caller's buffer outliving it.
  //
  // Needed because CFG's first argument is a key name, not a number.
  char    text[MAX_FRAME];
  uint8_t argOff[MAX_ARGS];

  const char* arg(uint8_t i) const { return text + argOff[i]; }
};

const char* verbName(Verb v);
Verb        verbFromName(const char* s, uint8_t len);
const char* errName(Err e);

// XOR of every byte in [begin, end).
uint8_t checksum(const char* begin, const char* end);

// Parse one complete frame body: from '$' through the two checksum digits, with
// the terminator already stripped. Returns E_OK and fills `out`, or an error and
// leaves `out` untouched.
Err parseLine(const char* line, size_t len, Frame& out);

// ---- encoding -------------------------------------------------------------
// All encoders write a NUL-terminated frame INCLUDING the trailing '\n', and
// return the length written, or -1 if it would not fit in `cap` or in MAX_FRAME.

int encode(char* out, size_t cap, uint16_t seq, Verb v,
           const int32_t* args, uint8_t argc);

// For arguments that are not all integers — CFG's key, HELLO's version string.
// `argsCsv` is the already-joined argument list, or nullptr for none.
int encodeRaw(char* out, size_t cap, uint16_t seq, Verb v, const char* argsCsv);

// ---- streaming decoder ----------------------------------------------------
// Byte pump for the TCP socket. Handles resync, oversized lines and '\r'. Not a
// "read a line then parse it" helper: the socket delivers arbitrary chunks, and
// frame boundaries do not align with reads.
class Parser {
 public:
  void reset();

  // Feed one byte. Returns true when a complete line has been consumed, at which
  // point error() and frame() describe it. A true return with error() != E_OK is
  // a frame that must be counted and dropped — never partially applied.
  bool feed(char c);

  Err          error() const { return err_; }
  const Frame& frame() const { return frame_; }

  // Frames dropped since reset(), by cause. The frame-error storm trip is
  // decided by the layer above from these counters.
  uint32_t dropped() const { return dropped_; }
  uint32_t accepted() const { return accepted_; }

 private:
  char     buf_[MAX_FRAME + 1] = {0};
  uint8_t  len_       = 0;
  bool     inFrame_   = false;
  bool     overflow_  = false;
  Err      err_       = E_OK;
  uint32_t dropped_   = 0;
  uint32_t accepted_  = 0;
  Frame    frame_{};
};

}  // namespace rmp
