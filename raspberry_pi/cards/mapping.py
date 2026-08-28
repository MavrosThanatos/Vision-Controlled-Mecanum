"""Card + position -> body-frame velocity.

Turns "green card, held high and to your right" into `(vx, vy, wz)`. It is the
last place in the system that knows about cards, and the first that knows about
velocity.

Output is a body-frame triple, normalised -1..+1, with +vx forward, +vy left,
+wz counter-clockwise. Only the Pico turns that into wheel speeds.

The geometry the signs depend on: the operator stands BEHIND the robot. The
camera points backwards, at the operator; the robot's forward is away from
both. So the two face the same direction, and the operator's right is the
robot's right.

That gives one flip, not two:

  * The image is mirrored, because the camera looks at the operator. A card
    held to the operator's right lands on the LEFT of the picture, so `cx < 0`.
  * The body frame is not mirrored, because the robot is not facing the
    operator. Operator-right is robot-right, which is `-vy`.

Both are negative, so they cancel: `vy` carries the same sign as `cx`, and so
does `wz`. `detect.py` flips `cy` at source, so the vertical axis has its one
flip there and none here.

Card identity selects the mode; card position is the analogue input.

    green   -> translate.  card high -> +vx, card to your right -> -vy
    blue    -> rotate.     card to your right -> nose turns that way
    red     -> STOP, bypassing every filter
    yellow  -> ARM,    edge-triggered
    violet  -> DISARM, edge-triggered
    nothing -> (0, 0, 0)

Vertical is the one arbitrary choice: depth has no natural up/down sense.
Default is card-up = forward = toward the operator, the direction the tier-1
sonar clamp protects. `invert_forward` flips it.

MIN_DUTY is 280, so every nonzero command is lifted onto [280, 1000] and there
is no gentle end to the speed range. A `max_speed` below ~0.3 does not produce
a slow robot, it produces one that jumps to 28 % duty the moment the deadzone
is cleared.
"""

from __future__ import annotations

from dataclasses import dataclass

# Milli-units on the wire (rule 14: no floats in RMP).
SCALE = 1000

# Fraction of full scale a fully-deflected card commands. 0.5 at MIN_DUTY 280
# leaves the usable band [0.28, 0.5] rather than [0.28, 1.0].
DEFAULT_MAX_SPEED = 0.5

# Rotation gets its own scale. The mixer already applies k = 0.4 to wz, and a
# full-scale spin measured ~310 deg/s on this chassis -- fast enough to lose the
# operator out of frame inside half a second.
DEFAULT_MAX_TURN = 0.45

# Grid steering: the frame is cut into nine equal cells and the cell the card sits
# in names one of eight directions, or the centre, which is stop. The boundary
# is at 1/3 of half-frame each way.
GRID_SPLIT = 1.0 / 3.0

PROPORTIONAL = "proportional"
GRID = "grid"


@dataclass
class Command:
    """One tick of intent, in the units the link wants.

    `arm` / `disarm` are edge events rather than levels: the filter reports the
    frame a card becomes active, and re-asserting ARM at 20 Hz would waste the
    link and mask a DISARM that arrived between refreshes.
    """

    vx: int = 0
    vy: int = 0
    wz: int = 0
    stop: bool = False
    arm: bool = False
    disarm: bool = False

    @property
    def moving(self) -> bool:
        return bool(self.vx or self.vy or self.wz)


def _clamp_milli(value: float) -> int:
    return max(-SCALE, min(SCALE, int(round(value * SCALE))))


class Mapper:
    """Pose selects mode, position steers.

    One pose per direction is not built: with five coloured cards there is no
    multi-class problem to compare against, and a card per direction would
    delete the diagonals that are the reason for mecanum wheels.
    """

    def __init__(
        self,
        max_speed: float = DEFAULT_MAX_SPEED,
        max_turn: float = DEFAULT_MAX_TURN,
        invert_forward: bool = False,
        steering: str = GRID,
        grid_split: float = GRID_SPLIT,
    ):
        if steering not in (PROPORTIONAL, GRID):
            raise ValueError(f"steering must be {PROPORTIONAL!r} or {GRID!r}")
        self.max_speed = max_speed
        self.max_turn = max_turn
        self.invert_forward = invert_forward
        self.steering = steering
        self.grid_split = grid_split

    def cell(self, stable) -> tuple[int, int]:
        """Which of the nine cells the card is in, as (col, row) in -1/0/+1.

        Frame coordinates, not operator coordinates: col +1 is the right of the
        *image*, row +1 is the top. The mirror flip happens in `map`, once.

        Public because the overlay highlights the live cell, and it must
        highlight the cell the mapper acted on rather than recompute the
        thresholds and drift away from them.
        """
        if stable is None or stable.command is None:
            return 0, 0
        t = self.grid_split
        x, y = stable.rx, stable.ry
        col = 1 if x > t else (-1 if x < -t else 0)
        row = 1 if y > t else (-1 if y < -t else 0)
        return col, row

    def map(self, stable) -> Command:
        """`stable` is a `filter.Stable`. Returns the command for this tick."""
        if stable is None or stable.command is None:
            # The dead-man's handle. Not a fallback -- the defined behaviour.
            return Command()

        cmd = stable.command

        if cmd == "stop":
            return Command(stop=True)

        if cmd == "arm":
            return Command(arm=stable.edge)

        if cmd == "disarm":
            return Command(disarm=stable.edge)

        # Both remaining modes read the same position; only the axes differ.
        # No negation on lateral: see the module docstring. The image mirror
        # and the body frame agree in sign, so `cx` passes through untouched.
        col = row = 0
        if self.steering == GRID:
            col, row = self.cell(stable)
            # Eight directions at one speed, like a d-pad. A diagonal is
            # normalised to unit length rather than left at sqrt(2), so every
            # cell commands the same speed and only the heading changes. The
            # Pico would scale an over-unit pair down anyway, but after the
            # mixer, which would make diagonals slower than straights.
            mag = (col * col + row * row) ** 0.5
            lateral = col / mag if mag else 0.0
            vertical = row / mag if mag else 0.0
        else:
            lateral = stable.cx
            vertical = stable.cy

        forward = -vertical if self.invert_forward else vertical

        if cmd == "translate":
            return Command(
                vx=_clamp_milli(forward * self.max_speed),
                vy=_clamp_milli(lateral * self.max_speed),
            )

        if cmd == "rotate":
            # Rotation ignores the vertical axis entirely: a card held high while
            # rotating is an accident of how people hold things, not a request
            # to drive forward as well.
            #
            # In grid mode that means reading the column alone. The translate
            # `lateral` is normalised across both axes, so reusing it would let
            # a card's vertical position silently change the turn rate.
            turn = float(col) if self.steering == GRID else lateral
            return Command(wz=_clamp_milli(turn * self.max_turn))

        # An unmapped card name. Zero rather than raise: this runs inside a
        # control loop, and the safe reading of "I do not know what that means"
        # is to stop.
        return Command()


def describe(cmd: Command) -> str:
    """One-line rendering for logs and the debug overlay."""
    if cmd.stop:
        return "STOP"
    parts = []
    if cmd.arm:
        parts.append("ARM")
    if cmd.disarm:
        parts.append("DISARM")
    if cmd.moving:
        parts.append(f"vx {cmd.vx:+5d} vy {cmd.vy:+5d} wz {cmd.wz:+5d}")
    return "  ".join(parts) if parts else "idle"
