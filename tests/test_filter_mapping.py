"""The temporal filter and the card-to-velocity mapping, on a laptop.

These two modules are pure logic and they carry the safety rules: the
dead-man's handle, STOP bypassing the comfort filters, and the sign convention
that decides which way the robot goes when the operator leans right. None of
that should first be exercised on hardware.

Time is injected rather than slept, so dwell and cooldown are tested at their
real boundaries.
"""

import sys
from dataclasses import dataclass
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "raspberry_pi"))

from cards.filter import (  # noqa: E402
    CardFilter, apply_deadzone, DEADZONE, CONFIRMED, HELD, NO_CARD, UNCERTAIN,
)
from cards.mapping import Mapper, GRID, PROPORTIONAL  # noqa: E402

FAILURES = []


def check(label, got, want):
    if got != want:
        FAILURES.append(f"{label}: got {got!r}, want {want!r}")
        print(f"  FAIL  {label}: got {got!r}, want {want!r}")
    else:
        print(f"  ok    {label}")


def close(label, got, want, tol=1e-6):
    if abs(got - want) > tol:
        FAILURES.append(f"{label}: got {got!r}, want ~{want!r}")
        print(f"  FAIL  {label}: got {got!r}, want ~{want!r}")
    else:
        print(f"  ok    {label}")


@dataclass
class FakeDet:
    """Stands in for cards.detect.Detection without importing cv2."""
    name: str | None = None
    conf: float = 0.9
    cx: float = 0.0
    cy: float = 0.0
    area_frac: float = 0.1

    @property
    def found(self):
        return self.name is not None


def feed(filt, det, n, t0=0.0, dt=0.03):
    """n frames of the same detection. Returns the last Stable."""
    out = None
    for i in range(n):
        out = filt.update(det, now=t0 + i * dt)
    return out


# -- the vote ---------------------------------------------------------------

def test_vote_needs_five_of_seven():
    f = CardFilter()
    green = FakeDet("TRANSLATE", cx=0.5, cy=0.5)
    for i in range(4):
        s = f.update(green, now=i * 0.03)
    check("4 frames is not yet a command", s.command, None)
    s = f.update(green, now=4 * 0.03)
    check("5th frame confirms", s.command, "translate")
    check("and reports CONFIRMED", s.state, CONFIRMED)


def test_single_frame_error_is_rejected():
    """The measured failure: one frame read ARM while red was held."""
    f = CardFilter()
    red = FakeDet("STOP")
    feed(f, red, 7)
    s = f.update(FakeDet("ARM"), now=1.0)
    check("one stray ARM does not become arm", s.command, "stop")


def test_low_confidence_is_uncertain_not_absent():
    f = CardFilter()
    feed(f, FakeDet("ROTATE", conf=0.9, cx=0.4), 7)
    s = feed(f, FakeDet("ROTATE", conf=0.30, cx=0.4), 7, t0=1.0)
    check("dim card holds its command", s.command, "rotate")
    check("but is reported UNCERTAIN", s.state, UNCERTAIN)


# -- the dead-man's handle --------------------------------------------------

def test_no_card_is_a_command_not_a_gap():
    f = CardFilter()
    feed(f, FakeDet("TRANSLATE", cx=0.6, cy=0.6), 7)
    s = feed(f, FakeDet(None), 7, t0=1.0)
    check("empty frames release the handle", s.command, None)
    check("state is NO_CARD", s.state, NO_CARD)
    m = Mapper()
    cmd = m.map(s)
    check("and the mapper emits zero", (cmd.vx, cmd.vy, cmd.wz), (0, 0, 0))


def test_release_is_not_delayed_by_dwell():
    """Lowering the card must not wait out a comfort filter."""
    f = CardFilter()
    feed(f, FakeDet("TRANSLATE", cx=0.6), 7)
    s = feed(f, FakeDet(None), 5, t0=1.0, dt=0.005)  # 25 ms, well under dwell
    check("released inside the dwell window", s.command, None)


# -- STOP -------------------------------------------------------------------

def test_stop_needs_only_two_of_three():
    f = CardFilter()
    red = FakeDet("STOP")
    f.update(red, now=0.0)
    s = f.update(red, now=0.03)
    check("STOP after 2 frames", s.command, "stop")


def test_stop_ignores_cooldown():
    """A safety command must not wait for a mode change to settle."""
    f = CardFilter()
    feed(f, FakeDet("TRANSLATE", cx=0.5), 7, t0=0.0)
    # Immediately after a transition, inside the 150 ms cooldown.
    f.update(FakeDet("STOP"), now=0.20)
    s = f.update(FakeDet("STOP"), now=0.21)
    check("STOP lands inside the cooldown", s.command, "stop")


def test_stop_zeroes_position():
    f = CardFilter()
    s = feed(f, FakeDet("STOP", cx=0.9, cy=0.9), 3)
    check("STOP carries no velocity", (s.cx, s.cy), (0.0, 0.0))


# -- dwell and cooldown -----------------------------------------------------

def test_dwell_promotes_to_held():
    f = CardFilter()
    s = feed(f, FakeDet("ROTATE", cx=0.4), 7, dt=0.01)   # 70 ms < 200 ms dwell
    check("still CONFIRMED before dwell", s.state, CONFIRMED)
    s = feed(f, FakeDet("ROTATE", cx=0.4), 10, t0=0.30, dt=0.01)
    check("HELD after dwell", s.state, HELD)


def test_cooldown_blocks_immediate_mode_flap():
    f = CardFilter()
    feed(f, FakeDet("TRANSLATE", cx=0.5), 7, t0=0.0, dt=0.01)  # confirms at 0.06
    s = feed(f, FakeDet("ROTATE", cx=0.5), 7, t0=0.07, dt=0.01)
    check("switch inside cooldown is refused", s.command, "translate")
    s = feed(f, FakeDet("ROTATE", cx=0.5), 7, t0=0.50, dt=0.01)
    check("switch after cooldown is allowed", s.command, "rotate")


# -- deadzone ---------------------------------------------------------------

def test_deadzone():
    # Derived from DEADZONE, not hardcoded: the radius is an operator comfort
    # setting and is expected to move, but the shape of the curve either side
    # of it is the contract and is not.
    dz = DEADZONE
    check("inside the deadzone is zero", apply_deadzone(dz * 0.8, 0.0), (0.0, 0.0))
    check("on the edge is zero", apply_deadzone(dz, 0.0), (0.0, 0.0))
    x, y = apply_deadzone(dz + 1e-5, 0.0)
    close("just outside is near zero, not a step", x, 0.0, tol=1e-3)
    x, y = apply_deadzone(1.0, 0.0)
    close("full deflection is full scale", x, 1.0)
    x, y = apply_deadzone((1.0 + dz) / 2.0, 0.0)
    close("midpoint maps to half", x, 0.5, tol=0.01)
    x, y = apply_deadzone(0.0, -(dz + (1.0 - dz) / 2.0))
    close("radial, not per-axis: works on cy too", y, -0.5, tol=0.01)


# -- mapping signs ----------------------------------------------------------

def _at(command, cx, cy, name="CARD"):
    """A Stable at one position, with raw and rescaled centroids agreed.

    Grid steering reads rx/ry and proportional reads cx/cy, so a fixture that
    set only one pair would test one mode and silently feed the other a card
    parked at dead centre -- the value that means "do nothing", so the
    assertion would not fail, it would evaporate.
    """
    from cards.filter import Stable
    return Stable(name, command, HELD, cx=cx, cy=cy, conf=0.9, rx=cx, ry=cy)


def test_signs_follow_the_card_in_your_view():
    """The rule: the robot follows the card, in the operator's own view.

    Two facts, and they cancel. The camera looks BACK at the operator, so the
    image is mirrored and a card held to the operator's right has cx < 0. But
    the operator stands BEHIND the robot facing the same way, so the body
    frame is not mirrored: operator-right is robot-right, which is -vy. Same
    sign both times, so vy follows cx directly.

    Checked in both steering modes. The geometry is a property of where the
    camera points, so one mode getting it right and the other getting it
    wrong would be worse than both being wrong.
    """
    for mode in (PROPORTIONAL, GRID):
        m = Mapper(max_speed=1.0, max_turn=1.0, steering=mode)

        # Card to the operator's right -> image-left -> cx < 0.
        cmd = m.map(_at("translate", -0.8, 0.0))
        check(f"[{mode}] card to operator right -> -vy (robot right, = yours)",
              cmd.vy < 0, True)

        cmd = m.map(_at("translate", 0.8, 0.0))
        check(f"[{mode}] card to operator left -> +vy", cmd.vy > 0, True)

        cmd = m.map(_at("translate", 0.0, 0.8))
        check(f"[{mode}] card up -> +vx forward", cmd.vx > 0, True)

        cmd = m.map(_at("rotate", -0.8, 0.0))
        check(f"[{mode}] card to operator right -> -wz (nose turns right)",
              cmd.wz < 0, True)
        check(f"[{mode}] rotate emits no translation", (cmd.vx, cmd.vy), (0, 0))

        check(f"[{mode}] rotate ignores height",
              m.map(_at("rotate", -0.8, 0.9)).vx, 0)


def test_invert_forward():
    for mode in (PROPORTIONAL, GRID):
        m = Mapper(invert_forward=True, steering=mode)
        check(f"[{mode}] inverted, card up is reverse",
              m.map(_at("translate", 0.0, 0.8)).vx < 0, True)


# -- grid steering ----------------------------------------------------------

def test_grid_cells():
    m = Mapper(max_speed=1.0, max_turn=1.0, steering=GRID)
    check("centre cell is stationary", m.map(_at("translate", 0.0, 0.0)).moving,
          False)
    check("centre cell reaches the corners of its square",
          m.map(_at("translate", 0.32, -0.32)).moving, False)
    check("just outside the centre square commands full speed",
          m.map(_at("translate", 0.34, 0.0)).vy, 1000)
    check("the cell index is frame coords, +col is image right",
          m.cell(_at("translate", 0.9, -0.9)), (1, -1))


def test_grid_is_a_button_not_a_slider():
    """Anywhere in a cell gives the same command. That is the point: it is a
    d-pad, so a hand drifting inside one cell must not change the speed."""
    m = Mapper(max_speed=1.0, steering=GRID)
    near = m.map(_at("translate", 0.35, 0.0))
    far = m.map(_at("translate", 1.0, 0.0))
    check("near and far edge of one cell agree", (near.vx, near.vy),
          (far.vx, far.vy))


def test_grid_diagonals_are_the_same_speed_as_straights():
    """Normalised to unit length, so only the heading changes between cells.
    Left at sqrt(2) the Pico would scale it back after the mixer, making a
    diagonal slower than a straight."""
    m = Mapper(max_speed=1.0, steering=GRID)
    straight = m.map(_at("translate", 0.0, 0.9))
    diag = m.map(_at("translate", 0.9, 0.9))
    close("straight is full scale", straight.vx, 1000, tol=1)
    close("diagonal has the same magnitude",
          (diag.vx ** 2 + diag.vy ** 2) ** 0.5, 1000, tol=2)
    # Card up and to the operator's LEFT (image right): forward, and to the
    # operator's left, which is the robot's left, which is +vy.
    check("and it really is a diagonal", (diag.vx > 0, diag.vy > 0), (True, True))


def test_grid_rotate_reads_the_column_only():
    """A corner cell must spin at the same rate as the cell below it, or
    vertical position is secretly a turn-rate control."""
    m = Mapper(max_turn=1.0, steering=GRID)
    check("corner and side spin alike",
          m.map(_at("rotate", 0.9, 0.9)).wz, m.map(_at("rotate", 0.9, 0.0)).wz)
    check("centre column does not spin", m.map(_at("rotate", 0.0, 0.9)).wz, 0)


def test_grid_ignores_the_deadzone_rescale():
    """Grid reads the raw centroid. Reading cx/cy would let the deadzone
    rescale drag every boundary inward, and the centre cell would swallow
    the neighbours it is supposed to sit between."""
    from cards.filter import Stable
    m = Mapper(max_speed=1.0, steering=GRID, grid_split=1.0 / 3.0)
    # Raw 0.5 is well outside the centre square; rescaled through a 0.2
    # deadzone it lands at 0.375, still outside -- but through a 0.45 one it
    # would land at 0.09 and read as centre.
    s = Stable("CARD", "translate", HELD, cx=0.09, cy=0.0, conf=0.9, rx=0.5, ry=0.0)
    check("the raw position decides the cell", m.map(s).moving, True)


def test_scaling_and_bounds():
    for mode in (PROPORTIONAL, GRID):
        m = Mapper(max_speed=0.5, steering=mode)
        check(f"[{mode}] max_speed 0.5 gives 500 milli-units",
              m.map(_at("translate", 0.0, 1.0)).vx, 500)

    # Only proportional can overrun: grid emits a unit vector by construction,
    # so an out-of-range centroid is already just "the top row".
    m = Mapper(max_speed=0.5, steering=PROPORTIONAL)
    check("output is clamped to the wire range",
          m.map(_at("translate", 0.0, 5.0)).vx, 1000)
    m = Mapper(max_speed=0.5, steering=GRID)
    check("grid cannot overrun in the first place",
          m.map(_at("translate", 0.0, 5.0)).vx, 500)


def test_arm_disarm_are_edges():
    from cards.filter import Stable
    m = Mapper()
    on = Stable("ARM", "arm", CONFIRMED, 0.0, 0.0, 0.9, edge=True)
    held = Stable("ARM", "arm", HELD, 0.0, 0.0, 0.9, edge=False)
    check("ARM fires on the edge", m.map(on).arm, True)
    check("ARM does not repeat while held", m.map(held).arm, False)


def test_unknown_card_stops():
    from cards.filter import Stable
    weird = Stable("SOMETHING", "teleport", HELD, cx=0.9, cy=0.9, conf=0.9)
    cmd = Mapper().map(weird)
    check("an unmapped command is zero, not an exception",
          (cmd.vx, cmd.vy, cmd.wz, cmd.stop), (0, 0, 0, False))


def main():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        print(f"\n{t.__name__}")
        t()
    print()
    if FAILURES:
        print(f"{len(FAILURES)} FAILED")
        for f in FAILURES:
            print("  " + f)
        return 1
    print(f"all {len(tests)} groups pass")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
