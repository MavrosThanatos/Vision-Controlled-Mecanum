"""The main loop -- cards to wheels.

    camera -> detect -> filter -> mapping -> RMP -> Pico

Sends exactly the same frames the keyboard console does; nothing below the
link knows a camera exists.

    python3 -m tools.gesture_drive                # drive
    python3 -m tools.gesture_drive --dry-run      # everything except the link
    python3 -m tools.gesture_drive --no-stream    # headless, no MJPEG

Start with --dry-run, on blocks. It runs the whole pipeline and prints the
velocity triple it would have sent, with no socket open.

Three safety properties, all inherited rather than added here:

  - The card is a dead-man's handle. No card means `(0, 0, 0)`, every tick, by
    construction in `filter.py`. This loop adds nothing to that and must not.
  - STOP bypasses the comfort filters, decided in `filter.py` on a 2-of-3
    vote, and is sent through `link.stop()`, which is acked and retried.
  - The watchdog is the real safety system. This loop re-asserts nothing on
    its own: `link.py` owns the 100 ms refresh on its own thread, so a camera
    stall cannot silently extend a command.

The camera settings come from cards.json, not from flags. The hues were
measured through one exposure, AWB and ISP saturation and are meaningless
under another, so there is no flag to override them here.
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from camera.capture import Capture, Settings  # noqa: E402
from camera.debug_stream import DebugStream, rss_mb  # noqa: E402
from cards.detect import CardDetector  # noqa: E402
from cards.filter import CardFilter, DEADZONE  # noqa: E402
from cards.mapping import Mapper, describe, GRID, PROPORTIONAL, GRID_SPLIT  # noqa: E402
from cards.overlay import draw_detection, draw_grid, label  # noqa: E402
from tcp_client.link import RmpLink  # noqa: E402

CONFIG = Path(__file__).resolve().parents[1] / "cards.json"

# The loop runs at camera rate; this only bounds how often we *print*.
LOG_S = 0.5

# A camera that has stopped delivering is not a reason to keep driving. This is a
# convenience on top of the Pico's watchdog, not a replacement: it makes the Pi
# stop asking first, so the robot halts under command rather than under
# timeout.
STALE_STOP_S = 0.500


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--dry-run", action="store_true",
                   help="run the pipeline, open no socket, send nothing")
    p.add_argument("--no-stream", action="store_true", help="skip the MJPEG stream")
    p.add_argument("--port", type=int, default=8080)
    p.add_argument("--max-speed", type=float, default=None,
                   help="fraction of full scale at full card deflection")
    p.add_argument("--max-turn", type=float, default=None)
    p.add_argument("--invert-forward", action="store_true",
                   help="card up means away from the operator instead of toward")
    p.add_argument("--steering", choices=(GRID, PROPORTIONAL), default=GRID,
                   help="grid: nine cells, each a fixed direction like a "
                        "button. proportional: speed follows how far off "
                        "centre the card is (default: grid)")
    p.add_argument("--grid-split", type=float, default=GRID_SPLIT,
                   help="half-width of the centre cell, 0..1 "
                        f"(default {GRID_SPLIT:.3f} = nine equal squares)")
    p.add_argument("--deadzone", type=float, default=None,
                   help="radius around frame centre that commands zero motion "
                        f"(default {DEADZONE})")
    args = p.parse_args(argv)

    if not CONFIG.exists():
        print(f"no {CONFIG.name}: run tools.calibrate_cards first", file=sys.stderr)
        return 2

    detector = CardDetector.load(CONFIG)
    stored = CardDetector.load_capture(CONFIG)
    if stored is None:
        print("cards.json has no capture block -- it predates the 3A pairing.",
              file=sys.stderr)
        print("Recalibrate, or the hues are being read under unknown 3A.",
              file=sys.stderr)
        return 2
    settings = Settings.from_dict(stored)

    kw = {}
    if args.max_speed is not None:
        kw["max_speed"] = args.max_speed
    if args.max_turn is not None:
        kw["max_turn"] = args.max_turn
    mapper = Mapper(invert_forward=args.invert_forward,
                    steering=args.steering, grid_split=args.grid_split, **kw)
    fkw = {}
    if args.deadzone is not None:
        fkw["deadzone"] = args.deadzone
    filt = CardFilter(**fkw)

    state = {"stable": None, "cmd": None}

    def annotate(img):
        st = state["stable"]
        f = cap.latest()
        if mapper.steering == GRID:
            draw_grid(img, mapper.grid_split, mapper.cell(st))
        if f is not None:
            draw_detection(img, detector.detect(f.cb, f.cr), f.cb.shape)
        if st is not None and state["cmd"] is not None:
            label(img, 6, 232, describe(state["cmd"]), (0, 255, 255), 0.45)

    def status():
        st = state["stable"]
        d = {"state": st.state if st else "-"}
        if link is not None:
            s = link.stat
            d["link"] = "up" if link.connected else "DOWN"
            if s is not None:
                d["pico"] = s.state_name
        return d

    cap = Capture(settings)
    link: RmpLink | None = None
    stream: DebugStream | None = None

    if not args.no_stream:
        stream = DebugStream(cap, port=args.port, annotate=annotate, status=status)
        cap.set_want_main(stream.has_clients)

    cap.start()
    if stream is not None:
        stream.start()
    if not args.dry_run:
        link = RmpLink()
        link.start()

    print(f"3A from cards.json: {cap.exposure_report()}")
    print("dry run -- nothing is sent" if args.dry_run else "live -- the robot can move")
    print("Ctrl-C to stop.\n")

    last_seq = -1
    last_log = 0.0
    was_stopped = False
    try:
        while True:
            frame = cap.latest()
            now = time.monotonic()

            # A stalled camera must not leave the last command standing.
            if frame is None or frame.age_s(now) > STALE_STOP_S:
                if link is not None and not was_stopped:
                    link.set_velocity(0, 0, 0)
                    was_stopped = True
                time.sleep(0.01)
                continue

            if frame.seq == last_seq:
                time.sleep(0.002)
                continue
            last_seq = frame.seq

            det = detector.detect(frame.cb, frame.cr)
            stable = filt.update(det, now)
            cmd = mapper.map(stable)
            state["stable"], state["cmd"] = stable, cmd

            if link is not None:
                if cmd.stop:
                    if not was_stopped:
                        link.stop()
                        was_stopped = True
                else:
                    was_stopped = False
                    # Edge events first: an ARM arriving in the same tick as a
                    # velocity should take effect before that velocity, or the
                    # first frame of motion is discarded by the Pico for being
                    # unarmed.
                    if cmd.arm:
                        link.arm()
                    if cmd.disarm:
                        link.disarm()
                    link.set_velocity(cmd.vx, cmd.vy, cmd.wz)

            if now - last_log >= LOG_S:
                last_log = now
                name = stable.name or "--"
                extra = ""
                if link is not None:
                    s = link.stat
                    extra = (f"  link {'up' if link.connected else 'DOWN'}"
                             f"  pico {s.state_name if s else '?'}")
                print(f"  {name:<10} {stable.state:<10} conf {stable.conf:4.2f}  "
                      f"{describe(cmd):<34} rss {rss_mb():5.1f}{extra}")
    except KeyboardInterrupt:
        print("\nstopping")
    finally:
        # Order matters. Stop the robot while the link is still up, and only
        # then tear anything down: closing the socket first would leave the
        # Pico to discover the silence via the watchdog, which works but takes
        # 250 ms and looks like a fault rather than an operator quitting.
        if link is not None:
            try:
                link.stop()
                link.disarm()
                time.sleep(0.1)
            finally:
                link.close()
        if stream is not None:
            stream.stop()
        cap.stop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
