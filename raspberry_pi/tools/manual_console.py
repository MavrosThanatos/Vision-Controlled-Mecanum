#!/usr/bin/env python3
"""manual_console.py -- drive the robot from the keyboard.

    python3 raspberry_pi/tools/manual_console.py
    python3 raspberry_pi/tools/manual_console.py --host 192.168.42.5

Occupies exactly the position the gesture pipeline does: it produces a
body-frame velocity triple and nothing else.

The test this tool is for: drive the robot, then kill the Pi mid-drive. The
robot must stop within 250 ms. Run it in two forms, because they prove
different things:

* ``kill -9`` on this process -- the kernel closes the socket, so the Pico sees
  a clean disconnect and brakes on that. This tests the transport path, not the
  watchdog.
* Cut the traffic without closing the socket -- yank the Pi's power, or
  ``sudo iptables -I OUTPUT -d 192.168.42.5 -j DROP``. Nothing tells the Pico
  anything; frames simply stop. This is the case the watchdog exists for.
  Expect the brake, three beeps, and ``EVT WATCHDOG``.

Clearing a FAULT
----------------
``SAFE`` and ``FAULT`` are not the same stop. A watchdog trip or a dropped
socket is recoverable and needs only ``1`` to re-arm. A flat battery or a
frame-error storm latches: the Pico refuses a bare ``ARM`` and NACKs it with
the fault code, so the sequence is ``0`` (DISARM) then ``1`` (ARM).

Keyboard input
--------------
A terminal cannot report that a key is held -- it gives a keypress and then,
after the OS repeat delay, a stream of repeats. So each motion key asserts its
command for HOLD_S and the command decays to zero if no further key arrives.
Holding the key refreshes it; letting go stops the robot after ~HOLD_S.
"""

from __future__ import annotations

import argparse
import os
import select
import shutil
import sys
import time

# Importable both as a module and as a loose script on the Pi.
if __package__ is None or __package__ == "":
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    from tcp_client.link import PICO_HOST, PICO_PORT, RmpLink
else:
    from ..tcp_client.link import PICO_HOST, PICO_PORT, RmpLink

HOLD_S = 0.40      # how long one keypress keeps asserting its command
STEP = 250         # speed granularity, milli-units
MAX_SPEED = 1000

HELP = """
  w / s      forward / back            a / d   strafe left / right
  q / e      rotate CCW / CW           z / c   diagonal fwd-left / fwd-right
  SPACE      STOP (brake)              k       STOP (coast)
  1          ARM                       0       DISARM
  + / -      speed up / down           b       beep
  [ / ]      STOPCM  -5 / +5 cm        { / }   CAUTCM -5 / +5 cm
  h          this help                 l       event log (last 6)
  Ctrl-C     quit (brakes on the way out)

On connect the Pico replays what happened while nobody was listening — watchdog
trips, the silence that caused the last one, and any latched FAULT. Those lines
are prefixed "(since boot)" and are history, not live events. Press `l` to read
them: the status line only ever shows the newest one.

Note: MIN_DUTY is 280, so there is no gentle end to the speed range. Below
about 300 the wheels are lifted onto 28 % duty anyway — the number changes the
mixer's ratios, not how slowly the robot can crawl.
"""

# key -> (vx, vy, wz) unit direction. +vx forward, +vy LEFT, +wz counter-clockwise.
KEYMAP = {
    "w": (1, 0, 0),
    "s": (-1, 0, 0),
    "a": (0, 1, 0),
    "d": (0, -1, 0),
    "q": (0, 0, 1),
    "e": (0, 0, -1),
    "z": (1, 1, 0),
    "c": (1, -1, 0),
}


def _raw_stdin():
    """Put the terminal in cbreak so keys arrive without Enter.

    POSIX only -- this runs on the Pi. On Windows there is no tty under most
    shells, so the script refuses rather than pretending.
    """
    import termios
    import tty

    fd = sys.stdin.fileno()
    saved = termios.tcgetattr(fd)
    tty.setcbreak(fd)
    return fd, saved


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--host", default=PICO_HOST)
    ap.add_argument("--port", type=int, default=PICO_PORT)
    args = ap.parse_args()

    if not sys.stdin.isatty():
        print("manual_console needs a real terminal (keys are read raw).")
        return 2

    events: list[str] = []

    def on_event(msg: str) -> None:
        events.append(f"{time.strftime('%H:%M:%S')} {msg}")
        del events[:-6]

    link = RmpLink(host=args.host, port=args.port, on_event=on_event)
    link.start()

    speed = 500
    held_until = 0.0
    # What we have ASKED the Pico for, not a readback -- CFG is unacked and the
    # Pico has no way to report the pair back. The [stat] line's `thr=` is the
    # authority; if these disagree, a CFG was refused.
    stop_cm = 40
    caution_cm = 60
    direction = (0, 0, 0)
    last_sent: tuple[int, int, int] | None = None

    print(HELP)
    try:
        fd, saved = _raw_stdin()
    except Exception as exc:  # noqa: BLE001 — any tty failure is fatal here
        print(f"cannot set raw mode: {exc}")
        return 2

    try:
        while True:
            now = time.monotonic()

            if select.select([sys.stdin], [], [], 0.02)[0]:
                key = sys.stdin.read(1)

                if key in KEYMAP:
                    direction = KEYMAP[key]
                    held_until = now + HOLD_S
                elif key == " ":
                    link.stop(mode=0)
                    direction, held_until = (0, 0, 0), 0.0
                elif key == "k":
                    link.stop(mode=1)
                    direction, held_until = (0, 0, 0), 0.0
                elif key == "1":
                    link.arm()
                elif key == "0":
                    link.disarm()
                    direction, held_until = (0, 0, 0), 0.0
                elif key in "+=":
                    speed = min(MAX_SPEED, speed + STEP)
                elif key in "-_":
                    speed = max(STEP, speed - STEP)
                elif key in "[]":
                    # Walk the tier-1 clamp threshold live, which is why
                    # CFG,STOPCM exists: finding the right number by reflashing
                    # costs a session per value.
                    #
                    # Tracked locally because CFG is not acked, so this counter
                    # is what we asked for, not necessarily what is in force.
                    # The [stat] line prints the real pair as `thr=`.
                    stop_cm = min(150, stop_cm + 5) if key == "]" else max(20, stop_cm - 5)
                    link.set_stop_cm(stop_cm)
                elif key in "{}":
                    caution_cm = (min(250, caution_cm + 5) if key == "}"
                                  else max(30, caution_cm - 5))
                    link.set_caution_cm(caution_cm)
                elif key == "b":
                    link.beep(120)
                elif key == "h":
                    print(HELP)
                elif key == "l":
                    # The status line shows only the newest event, which is
                    # useless at connect, where three retained reports arrive
                    # at once and overwrite each other. This is how to read
                    # what the Pico did while untethered.
                    sys.stdout.write("\r\033[2K")
                    if events:
                        for line in events:
                            print(line)
                    else:
                        print("(no events)")
                elif key == "\x03":  # Ctrl-C in cbreak mode is a byte, not a signal
                    raise KeyboardInterrupt

            if now >= held_until:
                direction = (0, 0, 0)

            want = tuple(c * speed for c in direction)
            # Only on change: the link's own 100 ms refresh keeps the watchdog
            # fed, so re-sending from here would double the packet rate.
            if want != last_sent:
                link.set_velocity(*want)
                last_sent = want

            _draw(link, speed, want, events)
    except KeyboardInterrupt:
        pass
    finally:
        import termios

        termios.tcsetattr(fd, termios.TCSADRAIN, saved)
        print("\nstopping…")
        link.close()
    return 0


_last_draw = 0.0


def _terminal_width() -> int:
    try:
        return shutil.get_terminal_size().columns
    except Exception:
        return 80


def _fit(fields: list[tuple[str, int]]) -> str:
    """Join *fields* into one row, dropping the least important until it fits.

    Each entry is (text, drop_order); 0 is never dropped. Order of the list is
    display order, which is deliberately not the same as drop order -- `lcr`
    reads best next to the command it clamps, but it is the last thing worth
    losing."""
    width = _terminal_width()
    keep = list(fields)
    while True:
        line = "  ".join(text for text, _ in keep)
        if len(line) < width or len(keep) == 1:
            return _clip(line)
        victim = max(range(len(keep)), key=lambda i: keep[i][1])
        if keep[victim][1] == 0:
            return _clip(line)
        keep.pop(victim)


def _clip(line: str) -> str:
    """Trim to one terminal row.

    The status line is redrawn in place after a carriage return, which only
    returns to the start of the CURRENT row. A line wider than the terminal
    wraps; the carriage return then lands on the wrapped fragment instead of
    the beginning, and every redraw leaves the previous one behind, filling
    the screen with truncated copies within a second.

    Clipping here rather than shortening the text is what stops the next
    field added from reintroducing it."""
    width = _terminal_width()
    # One column short: writing into the final cell makes some terminals wrap
    # anyway, which is the failure being avoided.
    return line if len(line) < width else line[: max(0, width - 1)]


def _draw(link: RmpLink, speed: int, want: tuple[int, ...], events: list[str]) -> None:
    global _last_draw
    now = time.monotonic()
    if now - _last_draw < 0.1:
        return
    _last_draw = now

    stat = link.stat
    if stat is None:
        state, wheels, age = "—", "—", "—"
    else:
        state = stat.state_name
        wheels = " ".join(f"{w:>5}" for w in stat.wheels)
        age = f"{(now - stat.received) * 1000:4.0f}ms"

    # Sonar, as the Pi actually sees it. Shows clearance(), not the raw fields, so
    # what appears here is exactly what tier 2 would be allowed to act on:
    # "--" is unknown -- stale, never measured, or no echo -- and is
    # deliberately indistinguishable between those, because all three mean "do
    # not move on this". While scan=CLEAR the sides read "--" by design.
    sect = link.sect
    if sect is None:
        sonar = "off" if link.has_scanner is False else "—"
    else:
        cells = []
        for sector in ("l", "c", "r"):
            cm = sect.clearance(sector)
            cells.append("  --" if cm is None else f"{cm:>4}")
        sonar = "/".join(cells)

    link_state = "up" if link.connected else "DOWN"

    # Fields in display order, each with the order it gets sacrificed in when the
    # terminal is too narrow. 0 never drops.
    #
    # Dropping by priority rather than clipping: plain clipping cures the
    # wrap-flood but silently amputates whatever sits on the right, which on a
    # 72-column window is the entire sonar readout.
    fields = [
        (f"[{link_state}] {state:<12}", 0),
        (f"cmd=({want[0]:>5},{want[1]:>5},{want[2]:>5})", 4),
        (f"lcr {sonar}", 1),
        (wheels if stat is None else f"w {wheels}", 3),
        (f"stat {age}", 5),
        (f"spd={speed:>4}", 6),
    ]
    line = _fit(fields)
    sys.stdout.write("\r\033[2K")
    sys.stdout.write(_clip(line))
    if events:
        sys.stdout.write("\n\033[2K" + _clip(events[-1]) + "\033[A")
    sys.stdout.flush()


if __name__ == "__main__":
    raise SystemExit(main())
