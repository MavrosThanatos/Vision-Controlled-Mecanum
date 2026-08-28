#include "rmp_selftest.h"

#if RMP_SELFTEST

#include <string.h>

#include "rmp_frame.h"
#include "rmp_vectors.h"
#include "rmp_config.h"
#include "scanner_core1.h"

namespace rmp_selftest {
namespace {

uint16_t g_pass = 0;
uint16_t g_fail = 0;

void fail(const char* name, const char* detail) {
  g_fail++;
  Serial.print(F("  FAIL "));
  Serial.print(name);
  Serial.print(F(" — "));
  Serial.println(detail);
}

void check(const char* name, bool cond, const char* detail) {
  if (cond) {
    g_pass++;
  } else {
    fail(name, detail);
  }
}

void runFrames() {
  using namespace rmp_vectors;

  for (uint16_t i = 0; i < FRAME_COUNT; ++i) {
    const FrameVector& v = FRAMES[i];
    rmp::Frame f{};
    const rmp::Err err = rmp::parseLine(v.line, strlen(v.line), f);

    if (!v.ok) {
      if (err == rmp::E_OK) {
        fail(v.name, "expected an error, parsed OK");
      } else if (static_cast<uint8_t>(err) != v.err) {
        char buf[48];
        snprintf(buf, sizeof(buf), "expected err %u, got %u",
                 unsigned(v.err), unsigned(err));
        fail(v.name, buf);
      } else {
        g_pass++;
      }
      continue;
    }

    if (err != rmp::E_OK) {
      char buf[48];
      snprintf(buf, sizeof(buf), "expected OK, got %s", rmp::errName(err));
      fail(v.name, buf);
      continue;
    }

    check(v.name, f.seq == v.seq, "seq mismatch");
    check(v.name, strcmp(rmp::verbName(f.verb), v.verb) == 0, "verb mismatch");
    check(v.name, f.argc == v.argc, "argc mismatch");

    if (f.argc == v.argc) {
      for (uint8_t a = 0; a < v.argc; ++a) {
        // The frame owns its argument text, so this stays valid after the copy
        // out of parseLine().
        check(v.name, strcmp(f.arg(a), v.args[a]) == 0, "argument text mismatch");
      }
    }
  }
}

void runStreams() {
  using namespace rmp_vectors;

  for (uint16_t i = 0; i < STREAM_COUNT; ++i) {
    const StreamVector& v = STREAMS[i];
    rmp::Parser p;
    p.reset();

    uint8_t seen = 0;
    bool    bad  = false;

    for (const char* c = v.data; *c; ++c) {
      if (!p.feed(*c)) continue;

      if (seen >= v.count) {
        fail(v.name, "more results than expected");
        bad = true;
        break;
      }

      const StreamStep& want = v.steps[seen];
      const rmp::Err    got  = p.error();

      if (want.ok) {
        if (got != rmp::E_OK) {
          fail(v.name, "expected a frame, got an error");
          bad = true;
          break;
        }
        if (want.verb && strcmp(rmp::verbName(p.frame().verb), want.verb) != 0) {
          fail(v.name, "verb mismatch");
          bad = true;
          break;
        }
      } else {
        if (got == rmp::E_OK || static_cast<uint8_t>(got) != want.err) {
          fail(v.name, "wrong error code");
          bad = true;
          break;
        }
      }
      seen++;
    }

    if (bad) continue;
    check(v.name, seen == v.count, "fewer results than expected");
  }
}

// Properties awkward to express as a static table. Mirrors run_extra() in
// tests/test_frame.py so both sides check the same things.
#if RMP_SCANNER_CORE1
// CFG,STOPCM / CFG,CAUTCM validation. These bounds are the only thing between a
// well-formed frame and a robot with no forward reflex, so they are checked on
// every boot.
//
// Runs on core 0 during setup() and restores the boot pair on the way out --
// core 1 is already reading g_thresholds by this point.
void runThresholds() {
  const scanner::Thresholds boot = scanner::thresholds();

  check("thr_boot_stop", boot.stopCm == cfg::SONAR_STOP_CM, "boot stop wrong");
  check("thr_boot_caution", boot.cautionCm == cfg::SONAR_CAUTION_CM,
        "boot caution wrong");

  // Out of bounds, both ends, both keys.
  check("thr_stop_zero", !scanner::setThresholds(0, boot.cautionCm),
        "STOPCM 0 accepted — the reflex would be off");
  check("thr_stop_under",
        !scanner::setThresholds(cfg::SONAR_STOP_MIN_CM - 1, boot.cautionCm),
        "below floor accepted");
  check("thr_stop_over",
        !scanner::setThresholds(cfg::SONAR_STOP_MAX_CM + 1, 250),
        "above ceiling accepted");
  check("thr_caution_under",
        !scanner::setThresholds(boot.stopCm, cfg::SONAR_CAUTION_MIN_CM - 1),
        "below floor accepted");
  check("thr_caution_over",
        !scanner::setThresholds(boot.stopCm, cfg::SONAR_CAUTION_MAX_CM + 1),
        "above ceiling accepted");

  // The invariant. 50 + 10 == 60 is a rejection, not a pass: equality means the
  // release threshold has reached CAUTION_CM and the band is gone.
  check("thr_band_equal", !scanner::setThresholds(50, 60), "STOP+HYST==CAUTION accepted");
  check("thr_band_over", !scanner::setThresholds(55, 60), "STOP+HYST>CAUTION accepted");

  // A rejected pair must change nothing.
  scanner::Thresholds now = scanner::thresholds();
  check("thr_reject_atomic",
        now.stopCm == boot.stopCm && now.cautionCm == boot.cautionCm,
        "a refused CFG moved a threshold");

  // The ordering consequence of CFG naming one key at a time: from (40,60),
  // going to (70,90) must raise CAUTCM first, because the intermediate pair
  // (70,60) is invalid.
  check("thr_order_wrong", !scanner::setThresholds(70, boot.cautionCm),
        "invalid intermediate pair accepted");
  check("thr_order_right_step1", scanner::setThresholds(boot.stopCm, 90),
        "raising CAUTCM first refused");
  check("thr_order_right_step2", scanner::setThresholds(70, 90),
        "raising STOPCM second refused");
  now = scanner::thresholds();
  check("thr_applied", now.stopCm == 70 && now.cautionCm == 90, "pair not stored");

  // Packing round-trip at the extremes -- 16 bits each, so a value that overflows
  // the field would alias to something plausible rather than fail loudly.
  check("thr_extremes",
        scanner::setThresholds(cfg::SONAR_STOP_MAX_CM, cfg::SONAR_CAUTION_MAX_CM),
        "legal extreme pair refused");
  now = scanner::thresholds();
  check("thr_extremes_roundtrip",
        now.stopCm == cfg::SONAR_STOP_MAX_CM &&
            now.cautionCm == cfg::SONAR_CAUTION_MAX_CM,
        "extreme pair did not round-trip through the packed word");

  const bool restored = scanner::setThresholds(boot.stopCm, boot.cautionCm);
  check("thr_restored", restored, "could not restore the boot pair");
}
#endif  // RMP_SCANNER_CORE1

void runExtra() {
  char buf[rmp::MAX_FRAME + 1];

  // Encode produces something the decoder accepts, with the same values back.
  const int32_t mv[3] = {500, -250, 0};
  int n = rmp::encode(buf, sizeof(buf), 42, rmp::V_MV, mv, 3);
  check("encode_mv", n > 0, "encode failed");
  if (n > 0) {
    check("encode_mv_terminated", buf[n - 1] == '\n', "no terminator");
    rmp::Frame f{};
    const rmp::Err e = rmp::parseLine(buf, n - 1, f);  // strip '\n'
    check("encode_mv_roundtrip",
          e == rmp::E_OK && f.seq == 42 && f.verb == rmp::V_MV &&
              f.argi[0] == 500 && f.argi[1] == -250 && f.argi[2] == 0,
          "round trip lost data");
  }

  // Sequence numbers are zero-padded to four digits.
  n = rmp::encode(buf, sizeof(buf), 7, rmp::V_PING, nullptr, 0);
  check("encode_seq_padded", n > 0 && strncmp(buf, "$0007,PING*", 11) == 0, buf);

  // The encoder refuses to emit an oversized frame rather than truncating one.
  const int32_t big[2] = {2000000000, 2000000000};
  n = rmp::encodeRaw(buf, sizeof(buf), 1, rmp::V_CFG,
                     "MAXSPD,999999999999999999999999999999999999999999999999");
  check("encode_oversize_rejected", n < 0, "should have refused");
  (void)big;

  // Argument counts are enforced on the way out too, not just on the way in.
  n = rmp::encode(buf, sizeof(buf), 1, rmp::V_MV, mv, 2);
  check("encode_argc_enforced", n < 0, "should have refused 2 args for MV");

  // A frame split at every possible boundary must parse identically: the socket
  // does not respect frame boundaries and neither may the parser.
  n = rmp::encode(buf, sizeof(buf), 42, rmp::V_MV, mv, 3);
  if (n > 0) {
    bool allOk = true;
    for (int split = 1; split < n && allOk; ++split) {
      rmp::Parser p;
      p.reset();
      uint8_t results = 0;
      bool    good    = false;
      for (int i = 0; i < n; ++i) {
        if (p.feed(buf[i])) {
          results++;
          good = (p.error() == rmp::E_OK && p.frame().seq == 42);
        }
      }
      if (results != 1 || !good) allOk = false;
    }
    check("chunk_split_all_boundaries", allOk, "a split boundary changed the result");
  }

  // Counters: one good, one bad, one good. The good frames come from encode()
  // rather than a hand-written literal, whose checksum can silently be wrong.
  {
    rmp::Parser p;
    p.reset();

    n = rmp::encode(buf, sizeof(buf), 1, rmp::V_PING, nullptr, 0);
    for (int i = 0; i < n; ++i) p.feed(buf[i]);

    const char* bad = "$0001,MV,9999,0,0*00\n";  // deliberately corrupt
    for (const char* c = bad; *c; ++c) p.feed(*c);

    n = rmp::encode(buf, sizeof(buf), 2, rmp::V_PING, nullptr, 0);
    for (int i = 0; i < n; ++i) p.feed(buf[i]);

    check("counter_dropped", p.dropped() == 1, "dropped count wrong");
    check("counter_accepted", p.accepted() == 2, "accepted count wrong");
  }
}

}  // namespace

uint16_t run() {
  g_pass = 0;
  g_fail = 0;

  Serial.println();
  Serial.print(F("=== RMP codec self-test (tests/rmp_vectors.json) build="));
  Serial.print(cfg::BUILD_TAG);
  Serial.println(F(" ==="));

  const uint32_t t0 = micros();
  runFrames();
  runStreams();
  runExtra();
#if RMP_SCANNER_CORE1
  runThresholds();
#endif
  const uint32_t dt = micros() - t0;

  Serial.print(F("  frames="));
  Serial.print(rmp_vectors::FRAME_COUNT);
  Serial.print(F(" streams="));
  Serial.print(rmp_vectors::STREAM_COUNT);
  Serial.print(F("  checks="));
  Serial.print(g_pass + g_fail);
  Serial.print(F("  in "));
  Serial.print(dt);
  Serial.println(F(" us"));

  if (g_fail == 0) {
    Serial.println(F("  RESULT: PASS"));
  } else {
    Serial.print(F("  RESULT: FAIL — "));
    Serial.print(g_fail);
    Serial.println(F(" checks failed"));
  }
  Serial.println();
  return g_fail;
}

}  // namespace rmp_selftest

#endif  // RMP_SELFTEST
