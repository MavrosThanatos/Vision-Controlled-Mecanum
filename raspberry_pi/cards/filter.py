"""Temporal filtering between detection and command.

Sits between `detect.py`, which answers "what is in this frame", and
`mapping.py`, which answers "what should the robot do". Those are different
questions: a detector right 98 % of the time is wrong once every 1.5 seconds
at 32 fps, and each of those frames would otherwise be a motion command.

What the constants are sized against, measured on this robot:

  - One frame in ~2800 read ARM while a red card was held.
  - Detection at the far end of the range flickers, because the card sits on
    the area gate and crosses it with hand tremor.
  - Confidence is not uniform across cards. STOP averaged 0.94 and DISARM
    0.12-0.55, so one global gate treats a dim card like an absent one.

STOP is exempt from dwell and cooldown. It votes 2-of-3 and takes effect
immediately; everything else waits out the comfort filters.

A card is a dead-man's handle. NO_CARD is not a neutral state that keeps the
last command. It is a command, and it is zero.
"""

from __future__ import annotations

import math
import time
from collections import deque
from dataclasses import dataclass

from cards.commands import CARD_COMMANDS

# Five of the last seven frames must agree. At ~32 fps that is a 220 ms window
# and ~155 ms of added latency -- the dominant term in the gesture-to-wheels
# budget, and the first constant to shrink if the robot feels sluggish.
VOTE_N = 5
VOTE_M = 7

# STOP's own window, deliberately much shorter.
STOP_VOTE_N = 2
STOP_VOTE_M = 3

CONF_MIN = 0.55
DWELL_S = 0.200
COOLDOWN_S = 0.150

# A centroid within this radius of frame centre reads as "centred" rather than as
# a small deliberate offset. Hand tremor at 2 m is a few percent of frame.
# Tunable per run with gesture_drive's --deadzone.
DEADZONE = 0.20

NO_CARD = "NO_CARD"
CANDIDATE = "CANDIDATE"
CONFIRMED = "CONFIRMED"
HELD = "HELD"
UNCERTAIN = "UNCERTAIN"


@dataclass
class Stable:
    """The filter's answer for one frame.

    `edge` is true only on the frame a command first becomes active, which is
    what ARM and DISARM need: they are events, not states. Re-sending ARM at
    20 Hz would paper over a disarm.
    """

    name: str | None
    command: str | None
    state: str
    cx: float
    cy: float
    conf: float
    edge: bool = False

    # The centroid before `apply_deadzone` touched it. Grid steering needs it:
    # the deadzone rescales [dz, 1] onto [0, 1], sliding every cell boundary
    # inward by a different amount and making the centre square the largest of
    # the nine. Proportional steering reads cx/cy; grid steering reads these.
    rx: float = 0.0
    ry: float = 0.0

    @property
    def active(self) -> bool:
        return self.command is not None


def apply_deadzone(cx: float, cy: float, dz: float = DEADZONE) -> tuple[float, float]:
    """Zero small offsets, and rescale the rest so the edge is not a step.

    A bare threshold makes the robot jump from stationary to `dz` of full speed
    the instant the hand crosses it. Rescaling [dz, 1] onto [0, 1] keeps the
    control continuous, which matters here because MIN_DUTY is 280 and the
    robot already has no gentle end to its speed range.

    Radial rather than per-axis, so a diagonal hold is not penalised twice.
    """
    r = math.hypot(cx, cy)
    if r <= dz:
        return 0.0, 0.0
    if r >= 1.0:
        return cx / r, cy / r
    scale = (r - dz) / (1.0 - dz) / r
    return cx * scale, cy * scale


class CardFilter:
    """Detections in, one stable command out. One instance per run; not
    thread-safe."""

    def __init__(
        self,
        conf_min: float = CONF_MIN,
        dwell_s: float = DWELL_S,
        cooldown_s: float = COOLDOWN_S,
        deadzone: float = DEADZONE,
    ):
        self.conf_min = conf_min
        self.dwell_s = dwell_s
        self.cooldown_s = cooldown_s
        self.deadzone = deadzone

        self._votes: deque = deque(maxlen=VOTE_M)
        self._state = NO_CARD
        self._name: str | None = None
        self._since = 0.0
        # Far in the past, not 0.0. The cooldown compares against this, and a
        # zero would make the first card of a run look like a mode flap away
        # from a transition that never happened.
        self._last_change = float("-inf")
        self._cx = 0.0
        self._cy = 0.0

    @property
    def state(self) -> str:
        return self._state

    # -- vote counting -----------------------------------------------------

    def _winner(self, need: int, window: int):
        """(label, decided). `decided` false means no label has the votes."""
        counts: dict = {}
        for v in list(self._votes)[-window:]:
            counts[v] = counts.get(v, 0) + 1
        for label, n in counts.items():
            if n >= need:
                return label, True
        return None, False

    # -- the filter --------------------------------------------------------

    def update(self, det, now: float | None = None) -> Stable:
        now = time.monotonic() if now is None else now

        # A detection below the confidence gate is not "no card": "no card"
        # means stop, "unsure" means keep doing what you were doing until the
        # vote resolves.
        if det is not None and det.found:
            vote = det.name if det.conf >= self.conf_min else UNCERTAIN
            self._cx, self._cy = det.cx, det.cy
            conf = det.conf
        else:
            vote = None
            conf = 0.0
        self._votes.append(vote)

        # STOP first, and outside every other rule.
        stop_label, decided = self._winner(STOP_VOTE_N, STOP_VOTE_M)
        if decided and stop_label == "STOP":
            edge = self._name != "STOP"
            if edge:
                self._last_change = now
                self._since = now
            self._state = HELD
            self._name = "STOP"
            return Stable("STOP", "stop", HELD, 0.0, 0.0, conf, edge)

        label, decided = self._winner(VOTE_N, VOTE_M)

        if not decided:
            # No majority. Hold the previous command rather than flapping to
            # zero: the usual cause is a card crossing the area gate at range.
            self._state = CANDIDATE if self._name else NO_CARD
            return self._emit(conf)

        if label == UNCERTAIN:
            self._state = UNCERTAIN
            return self._emit(conf)

        if label is None:
            # A confirmed absence: the dead-man's handle has been released.
            # Exempt from dwell for the same reason STOP is -- waiting 200 ms
            # to notice the card was lowered would keep the robot moving after
            # the authority for that motion had gone.
            if self._name is not None:
                self._name = None
                self._last_change = now
            self._state = NO_CARD
            self._cx = self._cy = 0.0
            return Stable(None, None, NO_CARD, 0.0, 0.0, conf, False)

        if label == self._name:
            if self._state != HELD and now - self._since >= self.dwell_s:
                self._state = HELD
            return self._emit(conf)

        # A different card has the votes. Cooldown gates the switch, but only
        # between two cards: picking one up from nothing is not a flap.
        if self._name is not None and now - self._last_change < self.cooldown_s:
            return self._emit(conf)

        self._name = label
        self._since = now
        self._last_change = now
        self._state = CONFIRMED
        return self._emit(conf, edge=True)

    def _emit(self, conf: float, edge: bool = False) -> Stable:
        if self._name is None:
            return Stable(None, None, self._state, 0.0, 0.0, conf, False)
        cx, cy = apply_deadzone(self._cx, self._cy, self.deadzone)
        return Stable(self._name, CARD_COMMANDS.get(self._name), self._state,
                      cx, cy, conf, edge, rx=self._cx, ry=self._cy)
