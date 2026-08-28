"""Focus bring-up for the OV5647 motorized-focus module.

A throwaway tool whose only job is to turn one hardware unknown into a number.

This project wants a FIXED focus at the operating distance, roughly 0.5 to 2 m.
It does not want autofocus and must not have it: refocusing changes apparent
edge sharpness frame to frame, which moves contour area and the detector's
other geometric features.

So the motor only matters if the power-on lens position is bad at that
distance. Run this first with no motor involved (`--watch`); if the sharpness
at arm's length is already near the best this lens can do, the motorized part
can be declined.

libcamera does not drive this lens: there is no AF support for OV5647, so
`AfMode` and `LensPosition` do not exist on this camera. The VCM is a separate
I2C device (DW9714-style, addr 0x0C, 0-1023) on the camera bus, /dev/i2c-10 on
this Pi.

Usage:
    python3 -m tools.focus_check --watch          # sharpness only, no I2C writes
    python3 -m tools.focus_check --probe          # is a VCM present?
    python3 -m tools.focus_check --sweep          # find best position, needs VCM
    python3 -m tools.focus_check --set 512        # park it somewhere
"""

from __future__ import annotations

import argparse
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parents[1]))

from camera.capture import Capture, Settings  # noqa: E402

VCM_BUS = 10
VCM_ADDR = 0x0C
VCM_MIN, VCM_MAX = 0, 1023


def sharpness(y: np.ndarray) -> float:
    """Variance of the Laplacian over the centre half of the luma plane.

    Centre-weighted on purpose: the operator's hand is what we need in focus, and
    a background wall that happens to be crisp would otherwise outvote it. The
    absolute value is meaningless across scenes -- only comparisons within one
    run, on one subject, at one distance.
    """
    h, w = y.shape
    roi = y[h // 4: 3 * h // 4, w // 4: 3 * w // 4]
    return float(cv2.Laplacian(roi, cv2.CV_64F).var())


class Focuser:
    """DW9714-style VCM. Absent hardware is a normal outcome, not an error."""

    def __init__(self, bus: int = VCM_BUS, addr: int = VCM_ADDR):
        self.addr = addr
        self.bus = None
        try:
            from smbus2 import SMBus

            self.bus = SMBus(bus)
        except Exception as e:
            self.error = f"{type(e).__name__}: {e}"

    @property
    def available(self) -> bool:
        return self.bus is not None

    def probe(self) -> bool:
        if not self.available:
            return False
        try:
            self.bus.read_byte(self.addr)
            return True
        except Exception:
            return False

    def set(self, value: int) -> None:
        value = max(VCM_MIN, min(VCM_MAX, int(value)))
        # Arducam's focuser encoding: 10 bits split across two bytes.
        self.bus.write_byte_data(self.addr, (value >> 4) & 0x3F, (value << 4) & 0xF0)


def _grab(cap: Capture, settle_s: float = 0.0) -> np.ndarray:
    if settle_s:
        time.sleep(settle_s)
    deadline = time.monotonic() + 2.0
    seen = cap.latest()
    start_seq = seen.seq if seen else -1
    while time.monotonic() < deadline:
        f = cap.latest()
        if f is not None and f.seq > start_seq:
            return f.y
        time.sleep(0.005)
    raise RuntimeError("no frame within 2 s — camera stalled")


def cmd_watch(cap: Capture, args) -> int:
    print("sharpness at the current lens position — hold a hand at your operating")
    print("distance and watch the number. Ctrl-C to stop.\n")
    best = 0.0
    try:
        while True:
            s = sharpness(_grab(cap))
            best = max(best, s)
            bar = "#" * min(60, int(s / 20))
            print(f"\r{s:8.1f}  (best {best:8.1f})  {bar:<60}", end="", flush=True)
            time.sleep(0.1)
    except KeyboardInterrupt:
        print("\n")
    return 0


def cmd_probe(cap: Capture, args) -> int:
    f = Focuser(args.bus)
    if not f.available:
        print(f"no I2C access: {getattr(f, 'error', 'unknown')}")
        print("try: sudo apt install -y python3-smbus2   (or add your user to the i2c group)")
        return 1
    if f.probe():
        print(f"VCM responds at 0x{VCM_ADDR:02X} on /dev/i2c-{args.bus}.")
        return 0
    print(f"nothing at 0x{VCM_ADDR:02X} on /dev/i2c-{args.bus} with the camera streaming.")
    print("If --watch already shows good sharpness at operating distance, this does")
    print("not matter: a fixed lens at the right distance is what the design wants.")
    return 1


def cmd_sweep(cap: Capture, args) -> int:
    f = Focuser(args.bus)
    if not (f.available and f.probe()):
        print("no VCM — run --probe. Nothing was written to the bus.")
        return 1
    print("sweeping; keep the subject still at the operating distance\n")
    results: list[tuple[int, float]] = []
    for v in range(VCM_MIN, VCM_MAX + 1, args.step):
        f.set(v)
        # The lens needs time to physically arrive, and the ISP needs a frame or
        # two to deliver what it sees afterwards. Measuring too early scores
        # the previous position and produces a smooth, confident, wrong curve.
        time.sleep(0.12)
        _grab(cap)
        s = sharpness(_grab(cap))
        results.append((v, s))
        bar = "#" * min(50, int(s / 20))
        print(f"{v:5d}  {s:8.1f}  {bar}")
    best_v, best_s = max(results, key=lambda r: r[1])
    f.set(best_v)
    print(f"\nbest {best_v} at {best_s:.1f} — lens parked there.")
    print("Write it to config as the fixed focus position; do not autofocus.")
    return 0


def cmd_set(cap: Capture, args) -> int:
    f = Focuser(args.bus)
    if not (f.available and f.probe()):
        print("no VCM — run --probe. Nothing was written to the bus.")
        return 1
    f.set(args.set)
    time.sleep(0.2)
    print(f"{args.set} -> sharpness {sharpness(_grab(cap)):.1f}")
    return 0


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--watch", action="store_true", help="live sharpness, no I2C writes")
    p.add_argument("--probe", action="store_true", help="is a VCM present?")
    p.add_argument("--sweep", action="store_true", help="scan lens positions for the sharpest")
    p.add_argument("--set", type=int, metavar="N", help=f"park the lens at N ({VCM_MIN}-{VCM_MAX})")
    p.add_argument("--step", type=int, default=32, help="sweep granularity (default 32)")
    p.add_argument("--bus", type=int, default=VCM_BUS, help=f"I2C bus (default {VCM_BUS})")
    p.add_argument("--max-exposure", type=int, default=16000, metavar="US",
                   help="exposure ceiling in microseconds (default 16000 = 1/62 s). "
                        "Raise it if the scene is too dark to reach.")
    args = p.parse_args(argv)

    # Lock 3A before measuring anything. An AE still hunting changes exposure
    # between samples, and exposure changes sharpness, so the sweep would be
    # scoring the auto-exposure algorithm rather than the lens.
    with Capture(Settings(max_exposure_us=args.max_exposure)) as cap:
        _grab(cap)
        cap.lock_from_auto()
        print(cap.exposure_report())
        print()

        if args.probe:
            return cmd_probe(cap, args)
        if args.sweep:
            return cmd_sweep(cap, args)
        if args.set is not None:
            return cmd_set(cap, args)
        return cmd_watch(cap, args)


if __name__ == "__main__":
    raise SystemExit(main())
