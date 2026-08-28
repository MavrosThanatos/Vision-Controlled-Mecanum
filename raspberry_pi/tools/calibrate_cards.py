"""Card calibration.

Hold each card in the middle of frame; this records what the camera actually
believes its colour is, and writes `cards.json`.

Textbook YCbCr primaries would be fiction here: the printed ink, the paper, the
room's illuminant and the locked AWB gains all move the observed hue. Since AWB
is frozen at calibration time so the threshold can be fixed, the hue table and
the AWB lock have to be produced together or they disagree.

So recalibrate the cards whenever you relock 3A, and treat `cards.json` as
belonging to a particular lighting setup rather than to the cards.

    python3 -m tools.calibrate_cards                      # all five, in order
    python3 -m tools.calibrate_cards --only STOP ROTATE   # redo two
    python3 -m tools.calibrate_cards --check              # test what you have
    python3 -m tools.calibrate_cards --no-stream          # blind, if 8080 is busy

Open http://192.168.42.1:8080/ before you start. The debug stream shows the
sampled centre box with the live hue, saturation and a swatch of the colour
being measured during calibration, and the contour, centroid and identified
command during --check.

The tolerance written per card is the measured 90th-percentile hue spread with
a margin, floored so a suspiciously tight sample cannot produce a threshold too
narrow to survive the card being tilted.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from camera.capture import Capture, Settings  # noqa: E402
from camera.debug_stream import DebugStream  # noqa: E402
from cards.detect import (  # noqa: E402
    AREA_MAX_FRAC,
    AREA_MIN_FRAC,
    CARD_COMMANDS,
    CardDetector,
    CardSpec,
    SAT_FLOOR,
    sample_patch,
)
from cards.overlay import draw_centre_patch, draw_detection  # noqa: E402

CONFIG = Path(__file__).resolve().parents[1] / "cards.json"

SAMPLES = 20

# Calibration measures hue spread on a centre patch of a card held close under
# even light, which is the most favourable reading available, so every measured
# spread floors at TOL_MIN. In use the spread is larger, and confidence is
# `1 - spread/tol`, so a tolerance set from the easy case scores the real case
# badly.
#
# 20 is bounded by separation, not chosen for comfort: the tightest measured
# gap is red/yellow at 49.1 deg, and two 20 deg buckets need 40.
TOL_MIN_DEG = 20.0
TOL_MARGIN = 1.6

# Hard ceiling on a measured tolerance. Anything wider is a bad measurement
# rather than a wide card, and a wide bucket on TRANSLATE is the fail-dangerous
# direction. check_separation() only catches pairs that overlap -- a single
# enormous tolerance swallows hues nothing else claims and no pair test sees
# it.
TOL_MAX_DEG = 25.0

# Colour each card should be. Held here rather than in detect.py because it is
# operator instruction, not detection logic: the detector only ever works from
# the measured hue.
CARD_COLOURS = {
    "STOP": "RED",
    "ARM": "YELLOW",
    "TRANSLATE": "GREEN",
    "DISARM": "VIOLET",
    "ROTATE": "BLUE",
}


# 15 % of frame width. The box has to be fillable by the card at a sane working
# distance: at 1 m the FOV spans ~100 cm, so a 25 % box wants a 25 cm card and
# A4 is 21 cm. At 15 % an A4 fills it out to ~1.4 m.
SAMPLE_FRAC = 0.15

# Below this, the box is not full of card and no other number from it is worth
# reading. Not 1.0: the card's edges land mid-pixel on a 12x9 patch.
FILL_MIN = 0.90


class LiveView:
    """Feeds the debug stream a picture of whatever this tool is doing now.

    Calibration and --check want different overlays, and the operator wants to
    watch both: holding a card centred is guesswork without seeing the sampled
    box.

    The stream calls `annotate` on its own thread at ~12 fps, so this
    recomputes rather than sharing state with the measuring loop -- a lock
    between a debug overlay and a measurement would let the overlay perturb
    the thing it is drawing.
    """

    def __init__(self, cap):
        self.cap = cap
        self.detector = None
        self.prompt = ""

    def annotate(self, img) -> None:
        f = self.cap.latest()
        if f is None:
            return
        if self.detector is not None:
            draw_detection(img, self.detector.detect(f.cb, f.cr), f.cb.shape)
        else:
            hue, sat, _, fill = sample_patch(f.cb, f.cr, SAMPLE_FRAC)
            draw_centre_patch(img, SAMPLE_FRAC, hue, sat, fill,
                              SAT_FLOOR, FILL_MIN, self.prompt)

    def status(self) -> dict:
        return {"mode": "check" if self.detector else "calibrate"}


def measure(cap: Capture, name: str, live=None) -> CardSpec:
    colour = CARD_COLOURS.get(name, "?")
    if live is not None:
        live.prompt = f"{colour} ({name})"
    input(f"  hold the {colour} card ({name}) centred, then press Enter... ")
    hues, sats, spreads, fills = [], [], [], []
    last_seq = -1
    while len(hues) < SAMPLES:
        f = cap.latest()
        if f is None or f.seq == last_seq:
            time.sleep(0.01)
            continue
        last_seq = f.seq
        h, s, sp, fl = sample_patch(f.cb, f.cr, SAMPLE_FRAC)
        hues.append(h)
        sats.append(s)
        spreads.append(sp)
        fills.append(fl)

    import numpy as np

    hue = float(np.median(hues))
    sat = float(np.median(sats))
    tol = min(TOL_MAX_DEG,
              max(TOL_MIN_DEG, float(np.median(spreads)) * TOL_MARGIN))
    tol_raw = float(np.median(spreads)) * TOL_MARGIN
    # Accept a card dimmer than calibration but never below the global floor.
    sat_min = max(SAT_FLOOR, int(sat * 0.6))

    fill = float(np.median(fills))

    # Order matters: a box that is not full of card explains a low saturation and
    # a wild tolerance by itself, so say that instead of blaming the stock.
    if fill < FILL_MIN:
        flag = "   <-- BOX NOT FULL OF CARD, come closer"
    elif sat < SAT_FLOOR * 1.5:
        flag = "   <-- LOW SATURATION: pastel stock, see note below"
    else:
        flag = ""
    if tol_raw > TOL_MAX_DEG and not flag:
        flag = f"   <-- spread {tol_raw:.0f} deg clamped to {TOL_MAX_DEG:.0f}"
    print(f"    hue {hue:+7.1f} deg   sat {sat:5.1f}   tol {tol:5.1f}"
          f"   fill {fill:4.0%}{flag}")
    return CardSpec(name=name, hue_deg=hue, tol_deg=tol, sat_min=sat_min), sat, fill


def check_detectable(specs: list[CardSpec], measured: dict) -> bool:
    """A card must be able to clear its own saturation threshold.

    `sat_min` is floored at SAT_FLOOR, so a card measuring below that floor is
    handed a threshold it can never reach: it would be written to cards.json,
    reported as calibrated, and then simply never detected.

    A low fill on a full box says the same thing from the other direction: no
    pixel in the sample cleared the floor. Either way the honest answer is
    that this card does not work in this light, and writing the file anyway
    turns a loud calibration failure into a quiet runtime one.
    """
    ok = True
    for spec in specs:
        sat, fill = measured.get(spec.name, (None, None))
        if sat is None:
            continue
        if sat < SAT_FLOOR:
            ok = False
            print(f"  TOO DIM  {spec.name}: saturation {sat:.1f} is below the "
                  f"floor of {SAT_FLOOR}, so sat_min {spec.sat_min} can never "
                  f"be reached")
        elif fill < FILL_MIN:
            ok = False
            print(f"  TOO DIM  {spec.name}: only {fill:.0%} of the box cleared "
                  f"the saturation floor")
    return ok


def check_separation(specs: list[CardSpec]) -> bool:
    """Every pair must be further apart than their tolerances allow.

    Overlapping buckets do not produce an error at runtime -- they produce a card
    that intermittently reads as its neighbour, which on TRANSLATE or ROTATE
    is a motion command arriving unasked.
    """
    from cards.detect import _angdiff
    import numpy as np

    ok = True
    for i, a in enumerate(specs):
        for b in specs[i + 1:]:
            gap = float(_angdiff(np.array([a.hue_deg]), b.hue_deg)[0])
            need = a.tol_deg + b.tol_deg
            if gap < need:
                ok = False
                print(f"  OVERLAP  {a.name}/{b.name}: {gap:.1f} deg apart, "
                      f"tolerances need {need:.1f}")
    return ok


def cmd_check(cap: Capture, live=None, seconds: float | None = None,
              explain: bool = False) -> int:
    """Live detection, logged as transitions plus a summary.

    Two tests run through here and neither is answerable from a single
    overwriting status line.

    The distance walk needs to know where each card stops being seen, so every
    change of identity is timestamped and carries the area fraction. A card
    drops out either by crossing AREA_MIN_FRAC or by washing out below its
    saturation threshold, which are different failures with the same symptom.

    The empty-room test needs a count. Point the camera at the room with no
    card in it and the summary's detection share is the false-positive rate.
    That matters most for TRANSLATE: a false STOP costs nothing, a false
    TRANSLATE commands motion.
    """
    det = CardDetector.load(CONFIG)
    if live is not None:
        live.detector = det

    print("live detection")
    print("  walk each card 0.5 m -> 2.3 m, then hold up nothing for the")
    print("  empty-room count. Ctrl-C to stop.")
    print()
    print(f"  {'t':>6}  {'card':<10} {'cmd':<10} {'conf':>5} {'area':>6}")

    # When nothing is detected but a card is visibly in frame, the useful
    # question is which gate removed the pixels. Rate-limited so a genuinely
    # empty room does not fill the terminal.
    next_explain = 0.0

    frames = 0
    hits: dict[str, int] = {}
    conf_sum: dict[str, float] = {}
    area_min: dict[str, float] = {}
    area_max: dict[str, float] = {}
    last = "--"
    t0 = time.monotonic()
    deadline = None if seconds is None else t0 + seconds

    try:
        while deadline is None or time.monotonic() < deadline:
            f = cap.latest()
            if f is None:
                time.sleep(0.02)
                continue
            frames += 1
            d = det.detect(f.cb, f.cr)
            name = d.name if d.found else "--"
            if d.found:
                hits[name] = hits.get(name, 0) + 1
                conf_sum[name] = conf_sum.get(name, 0.0) + d.conf
                area_min[name] = min(area_min.get(name, 1.0), d.area_frac)
                area_max[name] = max(area_max.get(name, 0.0), d.area_frac)
            if name != last:
                t = time.monotonic() - t0
                if d.found:
                    print(f"  {t:6.1f}  {d.name:<10} {d.command:<10} "
                          f"{d.conf:5.2f} {d.area_frac:6.3f}")
                else:
                    print(f"  {t:6.1f}  {'--':<10} {'lost':<10}")
                last = name

            now = time.monotonic()
            if explain and not d.found and now >= next_explain:
                next_explain = now + 2.0
                print(f"    -- why nothing, at t={now - t0:.1f} "
                      f"(area gate {AREA_MIN_FRAC}..{AREA_MAX_FRAC}) --")
                print(f"    {'card':<10} {'satmin':>6} {'tol':>4} "
                      f"{'sat@hue':>8} {'sat ok':>7} {'hue ok':>7} "
                      f"{'both':>6} {'morph':>6} {'largest':>8} {'blobs':>6}")
                for e in det.explain(f.cb, f.cr):
                    print(f"    {e['name']:<10} {e['sat_min']:>6} "
                          f"{e['tol']:>4.0f} {e['sat_at_hue']:>8.1f} "
                          f"{e['sat_pass']:>6.1%} {e['hue_pass']:>6.1%} "
                          f"{e['both']:>5.1%} {e['after_morph']:>5.1%} "
                          f"{e['largest']:>8.3f} {e['n_contours']:>6}")
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass

    # Ctrl-C through a pipe kills `tee` first: SIGINT goes to the whole
    # foreground group, so by the time the summary is written the reader is
    # gone and every print raises. Fall back to a file the operator can read.
    try:
        return _summary(det, frames, hits, conf_sum, area_min, area_max, t0)
    except BrokenPipeError:
        import os
        import sys
        path = "/tmp/check_summary.txt"
        with open(path, "w") as fh:
            os.dup2(fh.fileno(), sys.stdout.fileno())
            _summary(det, frames, hits, conf_sum, area_min, area_max, t0)
        return 0


def _summary(det, frames, hits, conf_sum, area_min, area_max, t0) -> int:
    elapsed = time.monotonic() - t0
    print()
    print(f"  {frames} frames in {elapsed:.0f} s")
    print()
    print(f"  {'card':<10} {'frames':>7} {'share':>7} {'conf':>6} "
          f"{'area min':>9} {'area max':>9}")
    for spec in det.specs:
        n = hits.get(spec.name, 0)
        if n == 0:
            print(f"  {spec.name:<10} {0:>7} {'--':>7} {'--':>6} "
                  f"{'--':>9} {'--':>9}")
            continue
        print(f"  {spec.name:<10} {n:>7} {n / max(1, frames):>6.1%} "
              f"{conf_sum[spec.name] / n:>6.2f} "
              f"{area_min[spec.name]:>9.3f} {area_max[spec.name]:>9.3f}")
    seen = sum(hits.values())
    print()
    print(f"  detections on {seen / max(1, frames):.1%} of frames")
    print("  With no card in frame that share IS the false-positive rate;")
    print("  during a distance walk it is only how long you held cards up.")
    return 0


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--only", nargs="+", metavar="NAME", choices=list(CARD_COMMANDS),
                   help="recalibrate just these, merging into the existing file")
    p.add_argument("--check", action="store_true", help="live-test the saved config")
    p.add_argument("--explain", action="store_true",
                   help="with --check, print which gate rejected the pixels "
                        "whenever nothing is detected")
    p.add_argument("--seconds", type=float, default=None, metavar="S",
                   help="with --check, stop after S seconds instead of Ctrl-C")
    p.add_argument("--max-exposure", type=int, default=16000, metavar="US")
    p.add_argument("--port", type=int, default=8080, metavar="PORT",
                   help="debug stream port (default 8080)")
    p.add_argument("--saturation", type=float, default=None, metavar="X",
                   help="ISP chroma gain (1.0 = default). Lifts dim cards off "
                        "the saturation floor; amplifies chroma noise equally. "
                        "Part of the calibration: run --check at the same value.")
    p.add_argument("--no-stream", action="store_true",
                   help="skip the debug stream; calibrate blind")
    args = p.parse_args(argv)

    with Capture(Settings(max_exposure_us=args.max_exposure,
                          saturation=args.saturation)) as cap:
        live = None
        stream = None
        if not args.no_stream:
            live = LiveView(cap)
            stream = DebugStream(cap, port=args.port,
                                 annotate=live.annotate, status=live.status)
            # Without this the 320x240 buffer is never produced and the stream
            # serves nothing -- Capture asks before it pays for the copy.
            cap.set_want_main(stream.has_clients)
            stream.start()

        try:
            while cap.latest() is None:
                time.sleep(0.02)
            cap.lock_from_auto()
            print(cap.exposure_report())
            if stream is not None:
                print(f"watch it at  http://192.168.42.1:{args.port}/   "
                      f"(open this BEFORE holding cards up)")
            print()

            return _run(args, cap, live)
        finally:
            if stream is not None:
                stream.stop()


def _run(args, cap: Capture, live) -> int:
    """Calibrate or check, with the camera and stream already up."""
    if args.check:
        return cmd_check(cap, live, args.seconds, args.explain)

    existing: dict[str, CardSpec] = {}
    if args.only and CONFIG.exists():
        d = json.loads(CONFIG.read_text())["cards"]
        existing = {k: CardSpec(name=k, **v) for k, v in d.items()}

    names = args.only or list(CARD_COMMANDS)
    print("Cards must be MATTE and SATURATED. Two failure modes worth knowing:")
    print("  glossy stock -> specular highlights blow out to white, which is")
    print("     unsaturated, and punch holes through the middle of the mask;")
    print("  pastel stock -> chroma radius near the rejection floor, so the card")
    print("     drops out at exactly the distances you want to drive from.")
    print("A5 or larger: the area gate needs ~1.5 % of frame, about 11 cm at 1 m.\n")

    measured: dict = {}
    for name in names:
        existing[name], sat, fill = measure(cap, name, live)
        measured[name] = (sat, fill)

    specs = [existing[k] for k in CARD_COMMANDS if k in existing]
    print()
    dim_ok = check_detectable(specs, measured)
    sep_ok = check_separation(specs)
    if not (dim_ok and sep_ok):
        print()
        print("Not written.")
        if not dim_ok:
            print("  Too dim: light the cards directly, use more saturated")
            print("  stock, or raise chroma with --saturation (see --help).")
        if not sep_ok:
            print("  Overlapping hues: different card stock, or drop one command.")
        return 1

    CardDetector(specs).save(CONFIG, capture=cap.settings.as_dict())
    print(f"wrote {CONFIG}")
    print("\nRecalibrate whenever you relock 3A: the hues above are measured")
    print("through this AWB lock and are only valid alongside it.")
    print("Verify with:  python3 -m tools.calibrate_cards --check")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
