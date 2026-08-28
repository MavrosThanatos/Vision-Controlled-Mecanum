"""Generate tests/rmp_vectors.json -- the shared RMP conformance table.

Generated rather than hand-written: a table of ~50 frames with hand-computed
XOR checksums would contain typos, and every typo would look exactly like a
codec bug. Here the valid frames get correct checksums by construction, and
the invalid ones are corrupted deliberately, one property at a time.

The generator is not the thing under test -- it only knows how to XOR bytes.
Both codecs are then checked against its output independently.

Run:  python tests/make_vectors.py
"""

from __future__ import annotations

import json
from pathlib import Path

OUT = Path(__file__).parent / "rmp_vectors.json"


def ck(payload: str) -> str:
    """Two uppercase hex digits: XOR of every byte strictly between $ and *."""
    x = 0
    for b in payload.encode("ascii"):
        x ^= b
    return f"{x:02X}"


def good(payload: str) -> str:
    """A well-formed frame body (no terminator) around this payload."""
    return f"${payload}*{ck(payload)}"


cases: list[dict] = []


def ok(name: str, payload: str, seq: int, verb: str, args: list[str]) -> None:
    cases.append({
        "name": name,
        "line": good(payload),
        "expect": {"ok": True, "seq": seq, "verb": verb, "args": args},
    })


def bad(name: str, line: str, err: int, why: str) -> None:
    cases.append({
        "name": name,
        "line": line,
        "expect": {"ok": False, "err": err},
        "why": why,
    })


# --------------------------------------------------------------- valid frames

ok("mv_example_from_spec", "0042,MV,500,-250,0", 42, "MV", ["500", "-250", "0"])
ok("mv_zero", "0001,MV,0,0,0", 1, "MV", ["0", "0", "0"])
ok("mv_max", "0002,MV,1000,1000,1000", 2, "MV", ["1000", "1000", "1000"])
ok("mv_min", "0003,MV,-1000,-1000,-1000", 3, "MV", ["-1000", "-1000", "-1000"])
ok("mv_plus_signed", "0004,MV,+500,0,0", 4, "MV", ["+500", "0", "0"])
ok("mv_leading_zeros", "0005,MV,007,0,0", 5, "MV", ["007", "0", "0"])

ok("stop_brake", "0010,STOP,0", 10, "STOP", ["0"])
ok("stop_coast", "0011,STOP,1", 11, "STOP", ["1"])
ok("arm", "0012,ARM", 12, "ARM", [])
ok("disarm", "0013,DISARM", 13, "DISARM", [])
ok("ping", "0014,PING", 14, "PING", [])

ok("cfg_maxspd", "0020,CFG,MAXSPD,800", 20, "CFG", ["MAXSPD", "800"])
ok("cfg_wdog", "0021,CFG,WDOG,250", 21, "CFG", ["WDOG", "250"])
ok("cfg_krot", "0022,CFG,KROT,400", 22, "CFG", ["KROT", "400"])

ok("scan_hold", "0030,SCAN,0", 30, "SCAN", ["0"])
ok("scan_auto", "0031,SCAN,1", 31, "SCAN", ["1"])
ok("scan_sweep", "0032,SCAN,2", 32, "SCAN", ["2"])

ok("beep_zero", "0040,BEEP,0", 40, "BEEP", ["0"])
ok("beep_max", "0041,BEEP,10000", 41, "BEEP", ["10000"])

ok("hello", "0000,HELLO,1,1,7", 0, "HELLO", ["1", "1", "7"])
ok("ack", "0050,ACK,42", 50, "ACK", ["42"])
ok("nack", "0051,NACK,42,3", 51, "NACK", ["42", "3"])
ok("stat", "0060,STAT,2,7400,0,0,0,0,12345",
   60, "STAT", ["2", "7400", "0", "0", "0", "0", "12345"])
ok("sect", "0070,SECT,80,40,120,10,20,30,90",
   70, "SECT", ["80", "40", "120", "10", "20", "30", "90"])
ok("evt_tier1", "0080,EVT,10,1", 80, "EVT", ["10", "1"])

ok("seq_min", "0000,PING", 0, "PING", [])
ok("seq_max", "9999,PING", 9999, "PING", [])
ok("seq_unpadded", "7,PING", 7, "PING", [])

# The spec says two hex digits; it does not say uppercase. Accepting lowercase
# means a frame typed by hand into `nc` works.
_p = "0090,PING"
cases.append({
    "name": "checksum_lowercase_hex",
    "line": f"${_p}*{ck(_p).lower()}",
    "expect": {"ok": True, "seq": 90, "verb": "PING", "args": []},
})

# ------------------------------------------------- malformed / framing (err 1)

_p = "0042,MV,500,-250,0"
bad("checksum_wrong", f"${_p}*00", 1, "checksum digits do not match the payload")
bad("checksum_one_digit", f"${_p}*3", 1, "checksum must be exactly two digits")
bad("checksum_non_hex", f"${_p}*ZZ", 1, "non-hex checksum digits")
bad("no_star", f"${_p}3C", 1, "no '*' separator")
bad("no_dollar", f"{_p}*{ck(_p)}", 1, "missing start delimiter")
bad("truncated_early", "$00", 1, "cut off before the checksum")
bad("empty_payload", "$*00", 1, "nothing between '$' and '*'")
bad("only_seq", good("0042"), 1, "seq present but no verb")

_p = "10000,PING"
bad("seq_five_digits", f"${_p}*{ck(_p)}", 1, "seq exceeds 4 digits")
_p = "abcd,PING"
bad("seq_not_numeric", f"${_p}*{ck(_p)}", 1, "seq is not decimal")
_p = "-1,PING"
bad("seq_negative", f"${_p}*{ck(_p)}", 1, "seq is unsigned")

# 64 bytes total including '\n', so 63 is the longest valid body.
_p = "0001,CFG,MAXSPD," + "9" * 60
bad("oversized", f"${_p}*{ck(_p)}", 1, "frame longer than 64 bytes")

# ----------------------------------------------------- unknown verb (err 2)

_p = "0042,XYZZY,1"
bad("verb_unknown", f"${_p}*{ck(_p)}", 2, "verb not in the table")
_p = "0042,MOVE,1,2,3"
bad("verb_plausible_but_wrong", f"${_p}*{ck(_p)}", 2, "MOVE is not MV")
_p = "0042,TOOLONGV"
bad("verb_too_long", f"${_p}*{ck(_p)}", 2, "verb exceeds 6 characters")
_p = "0042,mv,0,0,0"
bad("verb_lowercase", f"${_p}*{ck(_p)}", 2, "verbs are uppercase")

# ------------------------------------------------------ argument count (err 3)

_p = "0042,MV,500,-250"
bad("mv_too_few", f"${_p}*{ck(_p)}", 3, "MV needs 3 arguments")
_p = "0042,MV,500,-250,0,7"
bad("mv_too_many", f"${_p}*{ck(_p)}", 3, "MV takes exactly 3")
_p = "0042,ARM,1"
bad("arm_with_arg", f"${_p}*{ck(_p)}", 3, "ARM takes none")
_p = "0042,STOP"
bad("stop_no_arg", f"${_p}*{ck(_p)}", 3, "STOP needs a mode")
_p = "0042,CFG,MAXSPD"
bad("cfg_one_arg", f"${_p}*{ck(_p)}", 3, "CFG needs key and value")
_p = "0060,STAT,1,2,3,4,5,6,7,8"
bad("too_many_fields", f"${_p}*{ck(_p)}", 3, "more arguments than any verb takes")

# ------------------------------------------------------ argument range (err 4)

_p = "0042,MV,1001,0,0"
bad("mv_over_max", f"${_p}*{ck(_p)}", 4, "vx above +1000")
_p = "0042,MV,0,-1001,0"
bad("mv_under_min", f"${_p}*{ck(_p)}", 4, "vy below -1000")
_p = "0042,MV,abc,0,0"
bad("mv_not_a_number", f"${_p}*{ck(_p)}", 4, "non-numeric argument")
_p = "0042,MV, 500,0,0"
bad("mv_leading_space", f"${_p}*{ck(_p)}", 4, "whitespace is not stripped")
_p = "0042,MV,5.0,0,0"
bad("mv_float", f"${_p}*{ck(_p)}", 4, "no floats on the wire (rule 14)")
_p = "0042,MV,,0,0"
bad("mv_empty_arg", f"${_p}*{ck(_p)}", 4, "empty argument")
_p = "0042,MV,-,0,0"
bad("mv_lone_sign", f"${_p}*{ck(_p)}", 4, "sign with no digits")
_p = "0042,STOP,2"
bad("stop_bad_mode", f"${_p}*{ck(_p)}", 4, "STOP mode is 0 or 1")
_p = "0042,SCAN,3"
bad("scan_bad_mode", f"${_p}*{ck(_p)}", 4, "SCAN mode is 0..2")
_p = "0042,BEEP,10001"
bad("beep_too_long", f"${_p}*{ck(_p)}", 4, "BEEP capped at 10000 ms")
_p = "0042,CFG,NOSUCH,1"
bad("cfg_unknown_key", f"${_p}*{ck(_p)}", 4, "unknown key is an error, not a no-op")
_p = "0042,CFG,MAXSPD,abc"
bad("cfg_non_int_value", f"${_p}*{ck(_p)}", 4, "CFG value must be an integer")
_p = "0050,ACK,10000"
bad("ack_seq_out_of_range", f"${_p}*{ck(_p)}", 4, "ACK seq is 0..9999")

# ------------------------------------------------------------- stream cases
# These exercise the Parser rather than parse_line: chunking, resync, noise.

streams: list[dict] = []


def stream(name: str, data: str, results: list, why: str) -> None:
    streams.append({"name": name, "data": data, "expect": results, "why": why})


_mv = good("0042,MV,500,-250,0")
_ping = good("0001,PING")

stream("two_frames", _mv + "\n" + _ping + "\n",
       [{"ok": True, "verb": "MV"}, {"ok": True, "verb": "PING"}],
       "back-to-back frames in one read")

stream("crlf_accepted", _mv + "\r\n",
       [{"ok": True, "verb": "MV"}],
       "'\\r' is accepted and ignored, so a serial terminal works")

stream("leading_noise", "garbage bytes " + _mv + "\n",
       [{"ok": True, "verb": "MV"}],
       "anything before '$' is discarded")

stream("resync_after_truncation", "$0042,MV,500" + _ping + "\n",
       [{"ok": True, "verb": "PING"}],
       "a '$' mid-frame restarts it — a truncated frame costs the NEXT one nothing")

stream("bare_newline", "\n\n" + _ping + "\n",
       [{"ok": True, "verb": "PING"}],
       "terminator with no start delimiter reports nothing")

stream("bad_then_good", good("0042,MV,9999,0,0") + "\n" + _ping + "\n",
       [{"ok": False, "err": 4}, {"ok": True, "verb": "PING"}],
       "a rejected frame must not poison the one after it")

stream("oversized_then_good", "$" + "0001,CFG,MAXSPD," + "9" * 80 + "*00\n" + _ping + "\n",
       [{"ok": False, "err": 1}, {"ok": True, "verb": "PING"}],
       "overflow is consumed to end-of-line, not spilled into the next frame")

stream("no_trailing_newline", _mv,
       [],
       "an unterminated frame yields nothing until its '\\n' arrives")

# --------------------------------------------------------------------- write

doc = {
    "_comment": (
        "RMP v1 conformance vectors. "
        "GENERATED by tests/make_vectors.py — edit that, not this. "
        "Run against BOTH codecs: tests/test_frame.py for Python, and the "
        "on-device runner for C++ (see tests/gen_vectors_h.py). "
        "'line' excludes the terminator; 'err' values are RMP error codes."
    ),
    "frames": cases,
    "streams": streams,
}

OUT.write_text(json.dumps(doc, indent=2) + "\n", encoding="utf-8")
print(f"wrote {OUT} — {len(cases)} frame cases, {len(streams)} stream cases")
