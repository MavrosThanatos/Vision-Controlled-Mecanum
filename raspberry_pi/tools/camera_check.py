"""Camera acceptance run.

The gate is three numbers: 15+ FPS sustained, MJPEG viewable on the laptop,
RSS < 350 MB. This runs all three at once and prints them once a second.

    python3 -m tools.camera_check                  # 60 s, then a verdict
    python3 -m tools.camera_check --seconds 300    # soak
    python3 -m tools.camera_check --no-stream      # cost of the stream

Browse to http://192.168.42.1:8080/ from a laptop on the robot's AP.

Run it with a client attached and without. `Capture` skips producing the
320x240 buffer entirely when nobody is watching, so the difference between
those two runs is the price of the debug stream.
"""

from __future__ import annotations

import argparse
import sys
import time

sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parents[1]))

from camera.capture import Capture, Settings  # noqa: E402
from camera.debug_stream import DebugStream, rss_mb  # noqa: E402

FPS_GATE = 15.0
RSS_GATE_MB = 350.0


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--seconds", type=float, default=60.0)
    p.add_argument("--port", type=int, default=8080)
    p.add_argument("--no-stream", action="store_true", help="skip the MJPEG server")
    p.add_argument("--lock", action="store_true", help="lock 3A from auto before measuring")
    p.add_argument("--max-exposure", type=int, default=16000, metavar="US",
                   help="exposure ceiling in microseconds, which is also a frame-rate "
                        "ceiling (default 16000 = 1/62 s). Raise it if the scene is dark.")
    p.add_argument("--saturation", type=float, default=None, metavar="X",
                   help="ISP chroma gain, to match a card calibration")
    args = p.parse_args(argv)

    stream: DebugStream | None = None
    cap = Capture(Settings(max_exposure_us=args.max_exposure,
                           saturation=args.saturation))
    if not args.no_stream:
        stream = DebugStream(cap, port=args.port)
        cap.set_want_main(stream.has_clients)

    cap.start()
    if stream is not None:
        stream.start()
        print(f"stream on http://<pi>:{args.port}/  (encode is idle until you open it)")

    try:
        if args.lock:
            time.sleep(1.0)
            s = cap.lock_from_auto()
            print(cap.exposure_report())
            print(f"      colour gains {tuple(round(g, 2) for g in s.colour_gains)}")

        # Let the pipeline reach steady state before anything counts. The first
        # second includes camera start-up and libcamera's own allocation.
        time.sleep(1.0)

        worst_fps = 1e9
        worst_age = 0
        peak_rss = 0.0
        stalls = 0
        end = time.monotonic() + args.seconds
        print(f"\n{'t':>5} {'fps':>6} {'age_ms':>7} {'rss_mb':>7} {'clients':>8} "
              f"{'restarts':>9} {'errors':>7}")
        t0 = time.monotonic()
        while time.monotonic() < end:
            time.sleep(1.0)
            st = cap.stats()
            rss = rss_mb()
            clients = int(stream.has_clients()) if stream else 0
            if cap.stalled():
                stalls += 1
            worst_fps = min(worst_fps, st["fps"])
            worst_age = max(worst_age, st["age_ms"])
            peak_rss = max(peak_rss, rss)
            print(f"{time.monotonic() - t0:5.0f} {st['fps']:6.1f} {st['age_ms']:7d} "
                  f"{rss:7.1f} {clients:8d} {st['restarts']:9d} {st['errors']:7d}")

        print()
        ok = True
        for label, value, gate, worse in (
            ("fps (worst)", worst_fps, FPS_GATE, "below"),
            ("rss_mb (peak)", peak_rss, RSS_GATE_MB, "above"),
        ):
            good = value >= gate if worse == "below" else value <= gate
            ok &= good
            print(f"  {'PASS' if good else 'FAIL'}  {label:<14} {value:8.1f}  "
                  f"gate {'>=' if worse == 'below' else '<='} {gate}")
        print(f"  {'PASS' if stalls == 0 else 'FAIL'}  {'stalls':<14} {stalls:8d}  gate == 0")
        print(f"        {'worst frame age':<14} {worst_age:8d} ms")
        ok &= stalls == 0
        print(f"\ncapture gate: {'PASS' if ok else 'FAIL'}")
        return 0 if ok else 1
    except KeyboardInterrupt:
        return 130
    finally:
        if stream is not None:
            stream.stop()
        cap.stop()


if __name__ == "__main__":
    raise SystemExit(main())
