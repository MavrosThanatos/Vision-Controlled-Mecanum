"""Run tests/rmp_vectors.json against the Python codec.

The same table runs against the C++ codec on the Pico (tests/gen_vectors_h.py
generates the header, and the firmware runs it at boot with RMP_SELFTEST=1).
Two implementations, one table, which is what stops them drifting apart.

Run:  python tests/test_frame.py
Exit code is 0 only if every vector passes.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "raspberry_pi"))

from tcp_client.frame import Err, Parser, RmpError, encode, parse_line  # noqa: E402

VECTORS = Path(__file__).parent / "rmp_vectors.json"

passed = 0
failed: list[str] = []


def check(name: str, cond: bool, detail: str = "") -> None:
    global passed
    if cond:
        passed += 1
    else:
        failed.append(f"{name}: {detail}")


def run_frames(cases: list[dict]) -> None:
    for c in cases:
        name, line, exp = c["name"], c["line"], c["expect"]
        try:
            f = parse_line(line)
        except RmpError as exc:
            if exp["ok"]:
                check(name, False, f"expected OK, got {exc.code.name} ({exc})")
            else:
                check(name, exc.code == exp["err"],
                      f"expected err {exp['err']}, got {int(exc.code)} ({exc})")
            continue

        if not exp["ok"]:
            check(name, False, f"expected err {exp['err']}, parsed OK as {f}")
            continue

        check(f"{name}/seq", f.seq == exp["seq"], f"seq {f.seq} != {exp['seq']}")
        check(f"{name}/verb", f.verb == exp["verb"], f"verb {f.verb} != {exp['verb']}")
        check(f"{name}/args", f.args == exp["args"], f"args {f.args} != {exp['args']}")


def run_streams(cases: list[dict]) -> None:
    for c in cases:
        name, data, exp = c["name"], c["data"], c["expect"]
        p = Parser()
        got = list(p.feed(data))

        if len(got) != len(exp):
            check(name, False, f"expected {len(exp)} results, got {len(got)}")
            continue

        for i, ((frame, err), e) in enumerate(zip(got, exp)):
            if e["ok"]:
                check(f"{name}[{i}]", frame is not None and err is None,
                      f"expected a frame, got err {err}")
                if frame is not None and "verb" in e:
                    check(f"{name}[{i}]/verb", frame.verb == e["verb"],
                          f"verb {frame.verb} != {e['verb']}")
            else:
                check(f"{name}[{i}]", frame is None and err == e["err"],
                      f"expected err {e['err']}, got frame={frame} err={err}")


def run_roundtrip(cases: list[dict]) -> None:
    """Every valid vector must survive encode(parse(x)) unchanged.

    This is the check that catches an encoder and decoder that are wrong in
    matching ways. The vectors' checksums come from the generator, not from
    encode(), so agreement here is evidence rather than a tautology.
    """
    for c in cases:
        if not c["expect"]["ok"]:
            continue
        name, exp = c["name"], c["expect"]
        try:
            out = encode(exp["seq"], exp["verb"], *exp["args"])
        except RmpError as exc:
            check(f"{name}/roundtrip", False, f"encode failed: {exc}")
            continue

        # The vector line has no terminator, and unpadded-seq / lowercase-hex
        # vectors are deliberately non-canonical, so compare by re-parsing
        # rather than by string equality.
        try:
            f = parse_line(out.rstrip("\n"))
        except RmpError as exc:
            check(f"{name}/roundtrip", False, f"re-parse failed: {exc} on {out!r}")
            continue

        check(f"{name}/roundtrip",
              f.seq == exp["seq"] and f.verb == exp["verb"] and f.args == exp["args"],
              f"{out!r} re-parsed to {f}")


def run_extra() -> None:
    """Properties that are awkward to express as a static table."""
    # Encoder refuses to emit anything over 64 bytes rather than truncating.
    try:
        encode(1, "CFG", "MAXSPD", "9" * 60)
        check("encode_oversize_rejected", False, "should have raised")
    except RmpError as exc:
        check("encode_oversize_rejected", exc.code == Err.MALFORMED, str(exc))

    # Encoder enforces argument counts too, not just the decoder.
    try:
        encode(1, "MV", 1, 2)
        check("encode_argc_enforced", False, "should have raised")
    except RmpError as exc:
        check("encode_argc_enforced", exc.code == Err.ARGC, str(exc))

    # Sequence numbers are 4 digits, zero-padded, and wrap at 9999.
    check("encode_seq_padded", encode(7, "PING").startswith("$0007,PING*"),
          encode(7, "PING"))

    # A frame split across arbitrary chunk boundaries must parse identically:
    # the socket does not respect frame boundaries and neither may the parser.
    whole = encode(42, "MV", 500, -250, 0)
    for split in range(1, len(whole)):
        p = Parser()
        got = list(p.feed(whole[:split])) + list(p.feed(whole[split:]))
        ok = len(got) == 1 and got[0][0] is not None and got[0][0].seq == 42
        check(f"chunk_split_at_{split}", ok, f"got {got}")

    # Counters: one good, one bad, one good.
    p = Parser()
    list(p.feed(encode(1, "PING")))
    list(p.feed("$0001,MV,9999,0,0*00\n"))
    list(p.feed(encode(2, "PING")))
    check("counter_accepted", p.accepted == 2, f"accepted={p.accepted}")
    check("counter_dropped", p.dropped == 1, f"dropped={p.dropped}")


def main() -> int:
    doc = json.loads(VECTORS.read_text(encoding="utf-8"))
    run_frames(doc["frames"])
    run_streams(doc["streams"])
    run_roundtrip(doc["frames"])
    run_extra()

    total = passed + len(failed)
    if failed:
        print(f"FAILED {len(failed)}/{total}\n")
        for f in failed:
            print(f"  {f}")
        return 1

    print(f"ok — {passed}/{total} checks passed "
          f"({len(doc['frames'])} frame vectors, {len(doc['streams'])} stream vectors)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
