"""RMP v1 codec -- Python side. Mirror of firmware/pico_rmp_car/rmp_frame.cpp.

Frame::

    $<seq>,<VERB>[,<arg>]*<CK>\\n

* ``$``   start delimiter; any byte before it is discarded, which auto-resyncs
  the stream after a truncated frame
* ``seq`` decimal 0..9999, wraps, per-sender
* ``CK``  two hex digits, XOR of every byte strictly between ``$`` and ``*``
* ``\\n``  terminator; ``\\r`` accepted and ignored
* <= 64 bytes total, so a frame is always one TCP segment

A deliberate reimplementation rather than shared code: there is an MCU boundary
in the middle and no way to share a C++ source file with CPython. What keeps
the two honest is ``tests/rmp_vectors.json`` -- both implementations run the
same table, so a behavioural difference shows up as a test failure.

A corrupt frame becomes nothing at all: :func:`parse_line` either returns a
fully valid :class:`Frame` or raises :class:`RmpError`, never a partial one.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import IntEnum
from typing import Iterator, Sequence

MAX_FRAME = 64  # bytes, including '$' and '\n'
MAX_ARGS = 7    # STAT and SECT both carry 7
MAX_VERB = 6
SEQ_MAX = 9999


class Err(IntEnum):
    """Error codes.

    Only 1..4 are produced by the codec; the rest are decided by layers above
    it and are listed so there is a single numbering.
    """

    OK = 0
    MALFORMED = 1        # bad checksum, bad framing, oversized, bad seq
    UNKNOWN_VERB = 2
    ARGC = 3             # wrong argument count
    RANGE = 4            # argument outside its permitted range
    NOT_ARMED = 5
    WATCHDOG = 6
    BATTERY = 7
    ERROR_STORM = 8
    SECOND_CLIENT = 9
    TIER1_REFLEX = 10
    SONAR_DEAD = 11
    SERVO_FAILED = 12
    # Valid protocol, no implementation in this build. Distinct from
    # UNKNOWN_VERB (2): "not built yet" and "not a thing" want different
    # reactions from the Pi.
    UNIMPLEMENTED = 13

    # Retained diagnostics, replayed once on connect. Reports about the past,
    # not live events -- display them, never react to them. They exist because
    # the faults worth catching happen with the USB cable off.
    RPT_WDOG_MS = 14      # detail = ms of silence on the most recent trip
    RPT_WDOG_COUNT = 15   # detail = watchdog trips since the Pico booted
    RPT_LAST_FAULT = 16   # detail = reason code of the last latched FAULT


class RmpError(ValueError):
    """A frame that must be dropped whole. Carries its error code."""

    def __init__(self, code: Err, detail: str = "") -> None:
        super().__init__(f"{code.name}: {detail}" if detail else code.name)
        self.code = code


# verb -> (min_argc, max_argc). Order is irrelevant here but the contents must
# match SPECS[] in rmp_frame.cpp exactly.
SPECS: dict[str, tuple[int, int]] = {
    # Pi -> Pico
    "MV": (3, 3),
    "STOP": (1, 1),
    "ARM": (0, 0),
    "DISARM": (0, 0),
    "PING": (0, 0),
    "CFG": (2, 2),
    "SCAN": (1, 1),
    "BEEP": (1, 1),
    # Pico -> Pi
    "HELLO": (3, 3),
    "ACK": (1, 1),
    "NACK": (2, 2),
    "STAT": (7, 7),
    "SECT": (7, 7),
    "EVT": (2, 2),
}

# An unrecognised CFG key is a range error rather than a silent no-op: a typo'd
# tuning key that quietly does nothing can survive a whole session.
CFG_KEYS = ("MAXSPD", "SLEW", "WDOG", "KROT", "STOPCM", "CAUTCM")


@dataclass
class Frame:
    seq: int
    verb: str
    args: list[str] = field(default_factory=list)

    @property
    def argc(self) -> int:
        return len(self.args)

    def argi(self, i: int) -> int:
        """Argument *i* as an int. Raises if it isn't one — but by the time a
        Frame exists, validation has already guaranteed the numeric ones are."""
        return _parse_int(self.args[i])

    @property
    def ints(self) -> list[int]:
        return [_parse_int(a) for a in self.args]


def checksum(payload: str) -> int:
    """XOR of every byte strictly between '$' and '*'."""
    ck = 0
    for b in payload.encode("ascii", errors="strict"):
        ck ^= b
    return ck


def _parse_int(s: str) -> int:
    """Strict signed-integer parse, matching parseInt() in the C++.

    Rejects empty, lone sign, whitespace, underscores and anything Python's
    ``int()`` would otherwise wave through. ``"007"`` is fine; ``" 7"``,
    ``"7 "``, ``"7.0"`` and ``"1_0"`` are not -- Python accepts several of
    those and the firmware does not.
    """
    if not s:
        raise RmpError(Err.RANGE, "empty integer")
    body = s[1:] if s[0] in "+-" else s
    if not body or not body.isascii() or not body.isdigit():
        raise RmpError(Err.RANGE, f"not an integer: {s!r}")
    v = int(s)
    if not -2147483648 <= v <= 2147483647:
        raise RmpError(Err.RANGE, f"out of int32 range: {s!r}")
    return v


def _is_int(s: str) -> bool:
    try:
        _parse_int(s)
        return True
    except RmpError:
        return False


def _in_range(v: int, lo: int, hi: int) -> bool:
    return lo <= v <= hi


def _validate(verb: str, args: Sequence[str]) -> None:
    """Per-verb argument checks. Runs only once argc is known correct."""
    if verb == "MV":
        for a in args:
            if not _is_int(a) or not _in_range(_parse_int(a), -1000, 1000):
                raise RmpError(Err.RANGE, f"MV arg {a!r}")
    elif verb == "STOP":
        if not _is_int(args[0]) or not _in_range(_parse_int(args[0]), 0, 1):
            raise RmpError(Err.RANGE, f"STOP mode {args[0]!r}")
    elif verb == "SCAN":
        if not _is_int(args[0]) or not _in_range(_parse_int(args[0]), 0, 2):
            raise RmpError(Err.RANGE, f"SCAN mode {args[0]!r}")
    elif verb == "BEEP":
        if not _is_int(args[0]) or not _in_range(_parse_int(args[0]), 0, 10000):
            raise RmpError(Err.RANGE, f"BEEP ms {args[0]!r}")
    elif verb == "CFG":
        if args[0] not in CFG_KEYS:
            raise RmpError(Err.RANGE, f"unknown CFG key {args[0]!r}")
        if not _is_int(args[1]):
            raise RmpError(Err.RANGE, f"CFG value {args[1]!r}")
    elif verb == "ACK":
        if not _is_int(args[0]) or not _in_range(_parse_int(args[0]), 0, SEQ_MAX):
            raise RmpError(Err.RANGE, f"ACK seq {args[0]!r}")
    elif verb in ("NACK", "EVT"):
        for a in args:
            if not _is_int(a):
                raise RmpError(Err.RANGE, f"{verb} arg {a!r}")
    elif verb in ("STAT", "SECT"):
        for a in args:
            if not _is_int(a):
                raise RmpError(Err.RANGE, f"{verb} arg {a!r}")
    # HELLO carries a version string; ARM/DISARM/PING carry nothing.


def parse_line(line: str) -> Frame:
    """Parse one complete frame body: '$' through the checksum digits, with the
    terminator already stripped. Raises :class:`RmpError` on anything invalid."""
    if line is None:
        raise RmpError(Err.MALFORMED, "no data")

    # Non-ASCII can't be checksummed byte-for-byte the way the firmware does it.
    if not line.isascii():
        raise RmpError(Err.MALFORMED, "non-ascii")
    if len(line) < 5:
        raise RmpError(Err.MALFORMED, "too short")
    if len(line) > MAX_FRAME - 1:  # -1 leaves room for '\n'
        raise RmpError(Err.MALFORMED, "oversized")
    if line[0] != "$":
        raise RmpError(Err.MALFORMED, "no '$'")

    # '*' must be exactly three from the end: '*' then two hex digits.
    if line[-3] != "*":
        raise RmpError(Err.MALFORMED, "no '*CK'")
    ck_text = line[-2:]
    if not all(c in "0123456789abcdefABCDEF" for c in ck_text):
        raise RmpError(Err.MALFORMED, "bad checksum digits")

    payload = line[1:-3]
    if not payload:
        raise RmpError(Err.MALFORMED, "empty payload")

    want = int(ck_text, 16)
    got = checksum(payload)
    if want != got:
        raise RmpError(Err.MALFORMED, f"checksum {want:02X} != {got:02X}")

    fields = payload.split(",")
    if len(fields) < 2:
        raise RmpError(Err.MALFORMED, "need seq and verb")
    if len(fields) > MAX_ARGS + 2:
        raise RmpError(Err.ARGC, "too many fields")

    seq_text, verb = fields[0], fields[1]
    if not 1 <= len(seq_text) <= 4 or not seq_text.isascii() or not seq_text.isdigit():
        raise RmpError(Err.MALFORMED, f"bad seq {seq_text!r}")
    seq = int(seq_text)
    if not 0 <= seq <= SEQ_MAX:
        raise RmpError(Err.MALFORMED, f"seq out of range {seq}")

    if len(verb) > MAX_VERB or verb not in SPECS:
        raise RmpError(Err.UNKNOWN_VERB, f"verb {verb!r}")

    args = fields[2:]
    lo, hi = SPECS[verb]
    if not lo <= len(args) <= hi:
        raise RmpError(Err.ARGC, f"{verb} takes {lo}..{hi}, got {len(args)}")

    _validate(verb, args)
    return Frame(seq=seq, verb=verb, args=list(args))


def encode(seq: int, verb: str, *args: object) -> str:
    """Build a frame, terminator included. Arguments are stringified as-is, so
    ints go out as plain decimals and CFG keys go out as names."""
    if verb not in SPECS:
        raise RmpError(Err.UNKNOWN_VERB, verb)
    if not 0 <= seq <= SEQ_MAX:
        raise RmpError(Err.MALFORMED, f"seq {seq}")

    lo, hi = SPECS[verb]
    if not lo <= len(args) <= hi:
        raise RmpError(Err.ARGC, f"{verb} takes {lo}..{hi}, got {len(args)}")

    parts = [f"{seq:04d}", verb] + [str(a) for a in args]
    payload = ",".join(parts)
    out = f"${payload}*{checksum(payload):02X}\n"
    if len(out) > MAX_FRAME:
        raise RmpError(Err.MALFORMED, f"frame too long ({len(out)} > {MAX_FRAME})")
    return out


class Parser:
    """Streaming byte pump for the socket. Mirror of ``rmp::Parser``.

    Deliberately not a "read a line, then parse it" helper: the socket delivers
    arbitrary chunks, and code that assumes frame boundaries align with reads
    fails under load.

    :meth:`feed` yields ``(frame, error)`` pairs -- exactly one of the two is
    ``None``. An error result is a frame that must be counted and dropped,
    never partially applied.
    """

    def __init__(self) -> None:
        self._buf: list[str] = []
        self._in_frame = False
        self._overflow = False
        self.accepted = 0
        self.dropped = 0

    def reset(self) -> None:
        self._buf.clear()
        self._in_frame = False
        self._overflow = False

    def feed(self, data: bytes | str) -> Iterator[tuple[Frame | None, Err | None]]:
        if isinstance(data, bytes):
            data = data.decode("ascii", errors="replace")

        for c in data:
            if c == "\r":  # accepted and ignored
                continue

            # '$' always restarts the frame, wherever it appears. This is the
            # auto-resync property: a truncated frame costs the next one
            # nothing.
            if c == "$":
                self._buf = ["$"]
                self._in_frame = True
                self._overflow = False
                continue

            if c == "\n":
                if not self._in_frame:
                    continue  # terminator with no start — nothing to report
                line = "".join(self._buf)
                over = self._overflow
                self._in_frame = False
                self._overflow = False
                self._buf = []

                if over:
                    self.dropped += 1
                    yield (None, Err.MALFORMED)  # oversized -> ERR,1
                    continue
                try:
                    frame = parse_line(line)
                except RmpError as exc:
                    self.dropped += 1
                    yield (None, exc.code)
                else:
                    self.accepted += 1
                    yield (frame, None)
                continue

            if not self._in_frame:
                continue  # pre-'$' noise is discarded

            # Keep consuming to end-of-line so the overflow can't corrupt the
            # next frame, but remember this one is already too long to be valid.
            if len(self._buf) >= MAX_FRAME - 1:
                self._overflow = True
                continue

            self._buf.append(c)
