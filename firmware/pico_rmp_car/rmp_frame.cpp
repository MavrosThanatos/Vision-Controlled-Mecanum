#include "rmp_frame.h"

#include <string.h>

namespace rmp {
namespace {

struct VerbSpec {
  const char* name;
  uint8_t     minArgc;
  uint8_t     maxArgc;
};

// Order must match enum Verb exactly.
const VerbSpec SPECS[V_COUNT] = {
  {"MV",     3, 3},
  {"STOP",   1, 1},
  {"ARM",    0, 0},
  {"DISARM", 0, 0},
  {"PING",   0, 0},
  {"CFG",    2, 2},
  {"SCAN",   1, 1},
  {"BEEP",   1, 1},
  {"HELLO",  3, 3},
  {"ACK",    1, 1},
  {"NACK",   2, 2},
  {"STAT",   7, 7},
  {"SECT",   7, 7},
  {"EVT",    2, 2},
};

// Recognised CFG keys. An unknown key is a range error, not a silent no-op: a
// typo'd tuning key that quietly does nothing can survive an entire session.
const char* const CFG_KEYS[] = {"MAXSPD", "SLEW", "WDOG", "KROT", "STOPCM", "CAUTCM"};
const uint8_t CFG_KEY_COUNT = sizeof(CFG_KEYS) / sizeof(CFG_KEYS[0]);

bool isDigit(char c) { return c >= '0' && c <= '9'; }

int hexVal(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;  // accept lowercase on the wire
  return -1;
}

char hexDigit(uint8_t v) { return v < 10 ? char('0' + v) : char('A' + v - 10); }

// Strict signed-integer parse. Rejects empty, lone "-", "+", stray characters,
// and anything that would overflow. "007" is fine; " 7", "7 " and "7.0" are not.
bool parseInt(const char* s, int32_t& out) {
  if (!s || !*s) return false;

  bool neg = false;
  if (*s == '-' || *s == '+') {
    neg = (*s == '-');
    s++;
    if (!*s) return false;
  }

  int64_t acc = 0;
  uint8_t digits = 0;
  for (; *s; ++s) {
    if (!isDigit(*s)) return false;
    acc = acc * 10 + (*s - '0');
    if (++digits > 10) return false;
    if (acc > 2147483648LL) return false;
  }

  if (!neg && acc > 2147483647LL) return false;
  out = static_cast<int32_t>(neg ? -acc : acc);
  return true;
}

bool inRange(int32_t v, int32_t lo, int32_t hi) { return v >= lo && v <= hi; }

// Per-verb argument validation. Runs only after argc is known correct.
Err validate(const Frame& f) {
  switch (f.verb) {
    case V_MV:
      for (uint8_t i = 0; i < 3; ++i) {
        if (!f.argIsInt[i] || !inRange(f.argi[i], -1000, 1000)) return E_RANGE;
      }
      return E_OK;

    case V_STOP:
      if (!f.argIsInt[0] || !inRange(f.argi[0], 0, 1)) return E_RANGE;
      return E_OK;

    case V_SCAN:
      if (!f.argIsInt[0] || !inRange(f.argi[0], 0, 2)) return E_RANGE;
      return E_OK;

    case V_BEEP:
      if (!f.argIsInt[0] || !inRange(f.argi[0], 0, 10000)) return E_RANGE;
      return E_OK;

    case V_CFG: {
      // arg0 is a key name, arg1 an integer value.
      bool known = false;
      for (uint8_t i = 0; i < CFG_KEY_COUNT && !known; ++i) {
        known = (strcmp(f.arg(0), CFG_KEYS[i]) == 0);
      }
      if (!known) return E_RANGE;
      if (!f.argIsInt[1]) return E_RANGE;
      return E_OK;
    }

    case V_ACK:
      if (!f.argIsInt[0] || !inRange(f.argi[0], 0, SEQ_MAX)) return E_RANGE;
      return E_OK;

    case V_NACK:
    case V_EVT:
      for (uint8_t i = 0; i < 2; ++i) {
        if (!f.argIsInt[i]) return E_RANGE;
      }
      return E_OK;

    case V_STAT:
    case V_SECT:
      for (uint8_t i = 0; i < 7; ++i) {
        if (!f.argIsInt[i]) return E_RANGE;
      }
      return E_OK;

    // HELLO carries a version string; ARM/DISARM/PING carry nothing.
    default:
      return E_OK;
  }
}

}  // namespace

const char* verbName(Verb v) {
  return (v < V_COUNT) ? SPECS[v].name : "?";
}

Verb verbFromName(const char* s, uint8_t len) {
  if (len == 0 || len > MAX_VERB) return V_UNKNOWN;
  for (uint8_t i = 0; i < V_COUNT; ++i) {
    if (strlen(SPECS[i].name) == len && strncmp(SPECS[i].name, s, len) == 0) {
      return static_cast<Verb>(i);
    }
  }
  return V_UNKNOWN;
}

const char* errName(Err e) {
  switch (e) {
    case E_OK:           return "OK";
    case E_MALFORMED:    return "MALFORMED";
    case E_UNKNOWN_VERB: return "UNKNOWN_VERB";
    case E_ARGC:         return "ARGC";
    case E_RANGE:        return "RANGE";
    default:             return "?";
  }
}

uint8_t checksum(const char* begin, const char* end) {
  uint8_t ck = 0;
  for (const char* p = begin; p < end; ++p) ck ^= static_cast<uint8_t>(*p);
  return ck;
}

Err parseLine(const char* line, size_t len, Frame& out) {
  if (!line || len < 5) return E_MALFORMED;       // "$0,X*CK" is the shortest shape
  if (len > MAX_FRAME - 1) return E_MALFORMED;    // -1 leaves room for '\n'
  if (line[0] != '$') return E_MALFORMED;

  // '*' must be exactly three from the end: '*', then two hex digits.
  const size_t starPos = len - 3;
  if (line[starPos] != '*') return E_MALFORMED;

  const int hi = hexVal(line[len - 2]);
  const int lo = hexVal(line[len - 1]);
  if (hi < 0 || lo < 0) return E_MALFORMED;

  const uint8_t want = static_cast<uint8_t>((hi << 4) | lo);
  const uint8_t got  = checksum(line + 1, line + starPos);
  if (want != got) return E_MALFORMED;

  // Payload is everything strictly between '$' and '*'.
  const char*  p       = line + 1;
  const size_t payload = starPos - 1;
  if (payload == 0) return E_MALFORMED;

  // Build straight into the scratch frame's own storage, so the fields can be
  // NUL-terminated in place without touching the caller's buffer and without
  // the result depending on that buffer staying alive.
  Frame f{};
  memcpy(f.text, p, payload);
  f.text[payload] = '\0';
  char* work = f.text;

  // Split on ',' — at most MAX_ARGS + 2 fields (seq, verb, args...).
  char*   fields[MAX_ARGS + 2];
  uint8_t nFields = 0;
  char*   cur     = work;
  for (size_t i = 0; i <= payload; ++i) {
    if (work[i] == ',' || work[i] == '\0') {
      if (nFields >= MAX_ARGS + 2) return E_ARGC;  // too many fields to hold
      work[i]          = '\0';
      fields[nFields++] = cur;
      cur              = work + i + 1;
    }
  }

  if (nFields < 2) return E_MALFORMED;  // need at least seq and verb

  // Sequence number: 1..4 digits, no sign, 0..9999.
  const char* seqStr = fields[0];
  const size_t seqLen = strlen(seqStr);
  if (seqLen == 0 || seqLen > 4) return E_MALFORMED;
  for (size_t i = 0; i < seqLen; ++i) {
    if (!isDigit(seqStr[i])) return E_MALFORMED;
  }
  int32_t seq = 0;
  if (!parseInt(seqStr, seq) || seq < 0 || seq > SEQ_MAX) return E_MALFORMED;

  const Verb verb = verbFromName(fields[1], static_cast<uint8_t>(strlen(fields[1])));
  if (verb == V_UNKNOWN) return E_UNKNOWN_VERB;

  const uint8_t argc = static_cast<uint8_t>(nFields - 2);
  if (argc < SPECS[verb].minArgc || argc > SPECS[verb].maxArgc) return E_ARGC;

  // `out` is only written once everything passes, so a corrupt frame is never
  // partially applied.
  f.seq  = static_cast<uint16_t>(seq);
  f.verb = verb;
  f.argc = argc;
  for (uint8_t i = 0; i < argc; ++i) {
    f.argOff[i]   = static_cast<uint8_t>(fields[i + 2] - work);
    f.argIsInt[i] = parseInt(fields[i + 2], f.argi[i]);
    if (!f.argIsInt[i]) f.argi[i] = 0;
  }

  const Err verr = validate(f);
  if (verr != E_OK) return verr;

  out = f;
  return E_OK;
}

// ------------------------------------------------------------------ encoding

namespace {

// Append a signed decimal. Returns false if it would not fit.
bool putInt(char* out, size_t cap, size_t& n, int32_t v) {
  char tmp[12];
  uint8_t t = 0;
  bool neg = v < 0;
  uint32_t u = neg ? static_cast<uint32_t>(-static_cast<int64_t>(v))
                   : static_cast<uint32_t>(v);
  do {
    tmp[t++] = char('0' + (u % 10));
    u /= 10;
  } while (u);
  if (neg) tmp[t++] = '-';
  if (n + t >= cap) return false;
  while (t) out[n++] = tmp[--t];
  return true;
}

bool putStr(char* out, size_t cap, size_t& n, const char* s) {
  while (*s) {
    if (n + 1 >= cap) return false;
    out[n++] = *s++;
  }
  return true;
}

// Shared tail: seal the payload with '*', the checksum and '\n'.
int seal(char* out, size_t cap, size_t n) {
  const uint8_t ck = checksum(out + 1, out + n);
  if (n + 4 >= cap) return -1;
  out[n++] = '*';
  out[n++] = hexDigit(uint8_t(ck >> 4));
  out[n++] = hexDigit(uint8_t(ck & 0x0F));
  out[n++] = '\n';
  out[n]   = '\0';
  if (n > MAX_FRAME) return -1;
  return static_cast<int>(n);
}

// Header: '$', four-digit zero-padded seq, ',', verb.
bool putHeader(char* out, size_t cap, size_t& n, uint16_t seq, Verb v) {
  if (v >= V_COUNT) return false;
  if (seq > SEQ_MAX) return false;
  if (cap < 8) return false;

  out[n++] = '$';
  out[n++] = char('0' + (seq / 1000) % 10);
  out[n++] = char('0' + (seq / 100) % 10);
  out[n++] = char('0' + (seq / 10) % 10);
  out[n++] = char('0' + seq % 10);
  out[n++] = ',';
  return putStr(out, cap, n, SPECS[v].name);
}

}  // namespace

int encode(char* out, size_t cap, uint16_t seq, Verb v,
           const int32_t* args, uint8_t argc) {
  if (!out || cap < 8) return -1;
  if (v >= V_COUNT) return -1;
  if (argc < SPECS[v].minArgc || argc > SPECS[v].maxArgc) return -1;
  if (argc > MAX_ARGS) return -1;

  size_t n = 0;
  if (!putHeader(out, cap, n, seq, v)) return -1;

  for (uint8_t i = 0; i < argc; ++i) {
    if (n + 1 >= cap) return -1;
    out[n++] = ',';
    if (!putInt(out, cap, n, args[i])) return -1;
  }
  return seal(out, cap, n);
}

int encodeRaw(char* out, size_t cap, uint16_t seq, Verb v, const char* argsCsv) {
  if (!out || cap < 8) return -1;
  if (v >= V_COUNT) return -1;

  size_t n = 0;
  if (!putHeader(out, cap, n, seq, v)) return -1;

  if (argsCsv && *argsCsv) {
    if (n + 1 >= cap) return -1;
    out[n++] = ',';
    if (!putStr(out, cap, n, argsCsv)) return -1;
  }
  return seal(out, cap, n);
}

// ------------------------------------------------------------------- Parser

void Parser::reset() {
  len_      = 0;
  inFrame_  = false;
  overflow_ = false;
  err_      = E_OK;
}

bool Parser::feed(char c) {
  if (c == '\r') return false;  // accepted and ignored

  // '$' always restarts the frame, wherever it appears. This is the auto-resync
  // property: a truncated frame costs the next frame nothing.
  if (c == '$') {
    len_      = 0;
    inFrame_  = true;
    overflow_ = false;
    buf_[len_++] = c;
    return false;
  }

  if (c == '\n') {
    if (!inFrame_) return false;  // terminator with no start — nothing to report

    const bool over = overflow_;
    const uint8_t n = len_;
    inFrame_  = false;
    overflow_ = false;
    len_      = 0;

    if (over) {
      err_ = E_MALFORMED;  // oversized line -> ERR,1
      dropped_++;
      return true;
    }

    buf_[n] = '\0';
    err_ = parseLine(buf_, n, frame_);
    if (err_ == E_OK) {
      accepted_++;
    } else {
      dropped_++;
    }
    return true;
  }

  if (!inFrame_) return false;  // pre-'$' noise is discarded

  // Keep consuming to end-of-line so the overflow does not corrupt the next
  // frame, but remember that this one is already too long to be valid.
  if (len_ >= MAX_FRAME - 1) {
    overflow_ = true;
    return false;
  }

  buf_[len_++] = c;
  return false;
}

}  // namespace rmp
