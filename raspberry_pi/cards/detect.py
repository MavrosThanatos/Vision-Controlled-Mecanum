"""Coloured-card detection.

A colour threshold feeding a lookup table. Capture, locate, temporal filtering
and mapping sit either side of it and know nothing about how it works.

The chroma plane is already a hue/saturation space: (Cb-128, Cr-128) is a polar
plane about neutral, where angle is hue and radius is saturation. There is no
colour conversion here and there should never be one. It runs on the 80x60
chroma planes rather than the 160x120 luma, so it touches 4800 pixels instead
of 19200.

Saturation is the background rejector. Nothing in a room is accidentally
card-saturated, so the radius gate removes static background for free and no
background subtractor is needed.

Hue assignment is a safety decision: a red jumper read as STOP is fail-safe, a
green one read as "translate forward" is not. See CARD_COMMANDS, which records
the one assignment that runs against that rule.

The nominal geometry of the BT.601 primaries on this plane:

    MAGENTA  +51.8    RED  +108.7    YELLOW  +170.9
    GREEN   -128.2   CYAN   -71.3    BLUE      -9.1

Sorted, the chosen set GREEN/BLUE/VIOLET/RED/YELLOW leaves gaps of
119.1 / 60.9 / 56.9 / 62.2 / 60.9 deg, so the worst case is 56.9 deg against a
tolerance budget of 2 x 22 = 44. The primaries are not evenly spaced, so the
number of hues in use matters less than which ones.

Blue costs luma rather than separation: the blue primary sits at Y ~ 29 against
yellow's Y ~ 226, so a blue card returns few photons and a noisy Y makes a
noisy chroma estimate. Judge it on the measured chroma radius and the far
detection limit.

VIOLET is measured, not assumed. A true violet ink sits near +20 to +30, which
is only ~30-40 deg from blue at -9.1 and therefore inside the 44 deg budget.
If the measured violet and blue hues are closer than about 50 deg apart they
are one bucket and cannot both be used. Prefer a magenta-leaning violet.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path

import cv2
import numpy as np

# The chroma planes are half-resolution in each axis (lores is 160x120).
CHROMA_SIZE = (80, 60)
CHROMA_PIXELS = CHROMA_SIZE[0] * CHROMA_SIZE[1]

# The contour gate, as a fraction of the chroma plane. Below the floor is noise or
# a card too far away to steer with; above the ceiling is something filling the
# frame, which is not a held card.
#
# The floor is measured against the surviving mask, not the card's footprint.
# At 1.5 m: footprint ~3.6 %, `sat ok` 2.1 %, surviving contour 1.3 % -- about
# 40 % is lost to edge blur and to MORPH_OPEN, which removes a one-pixel ring
# from a card only ~11x16 pixels at that distance.
AREA_MIN_FRAC = 0.008
# The ceiling is measured too: a blue card at ~0.5 m covers 0.353 of the chroma
# plane, and 0.5 m is inside the intended operating range. The failure this
# gate prevents is a wall or a jumper filling the view, well above 0.50.
AREA_MAX_FRAC = 0.50

# Minimum chroma radius to be considered a card at all. Skin sits around 20-35
# from neutral, printed card stock well above 60. Calibration overrides this
# per card; this is the floor no card may go below.
SAT_FLOOR = 40

# How far off a bucket's centre hue a pixel may sit and still count.
DEFAULT_TOL_DEG = 22.0

# Command per card. One table rather than something spread across the calibration
# file and the command logic.
# Re-exported from cards.commands, which owns it. Kept importable from
# here because every existing caller reaches for detect.CARD_COMMANDS.
from cards.commands import CARD_COMMANDS  # noqa: E402,F401


@dataclass
class CardSpec:
    """One calibrated card. Angles in degrees on the (Cb-128, Cr-128) plane."""

    name: str
    hue_deg: float
    tol_deg: float = DEFAULT_TOL_DEG
    sat_min: int = SAT_FLOOR

    def as_dict(self) -> dict:
        return {"hue_deg": self.hue_deg, "tol_deg": self.tol_deg, "sat_min": self.sat_min}


@dataclass
class Detection:
    """What the detector saw this frame.

    `cx`/`cy` are normalised -1..+1 in *frame* coordinates with +x right and +y
    up. They are computed from the chroma plane and scaled, so the caller
    never has to know the detector ran at half resolution.

    `conf` is angular tightness, not blob size: a real card clusters hard
    around one hue, while a reddish jumper that passes the radius gate is
    spread out. Sizing has its own gate, and folding it in would let a large
    vague blob outscore a small crisp one.
    """

    name: str | None
    command: str | None
    conf: float
    cx: float
    cy: float
    area_frac: float
    contour: np.ndarray | None = None

    @property
    def found(self) -> bool:
        return self.name is not None


def _angdiff(a: np.ndarray, centre: float) -> np.ndarray:
    """Absolute angular distance in degrees, wrapping correctly at +/-180."""
    d = np.abs(a - centre)
    return np.minimum(d, 360.0 - d)


class CardDetector:
    def __init__(self, specs: list[CardSpec] | None = None):
        self.specs = specs or []
        self._open_k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
        self._close_k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))

    # -- config ------------------------------------------------------------

    @staticmethod
    def load(path: str | Path) -> "CardDetector":
        d = json.loads(Path(path).read_text())
        return CardDetector([
            CardSpec(name=k, **v) for k, v in d["cards"].items()
        ])

    def save(self, path: str | Path, capture: dict | None = None) -> None:
        """Write the config, and with it the 3A state it was measured through.

        The hues only mean anything under the exposure, AWB and ISP saturation
        that produced them. Storing the capture settings in the same file makes
        the pairing mechanical: the main loop reads its camera configuration
        from here rather than from whatever flags were typed.

        A plain dict rather than a Settings, so detection keeps no dependency
        on the camera package.
        """
        doc: dict = {"cards": {s.name: s.as_dict() for s in self.specs}}
        if capture is not None:
            doc["capture"] = capture
        Path(path).write_text(json.dumps(doc, indent=2) + "\n")

    @staticmethod
    def load_capture(path: str | Path) -> dict | None:
        """The capture settings stored beside the cards, if any."""
        return json.loads(Path(path).read_text()).get("capture")

    # -- detection ---------------------------------------------------------

    @staticmethod
    def polar(cb: np.ndarray, cr: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Chroma planes -> (hue degrees, saturation radius).

        int16 rather than uint8 before subtracting 128: the whole point is that
        these values go negative, and uint8 would wrap them to ~250 instead,
        which silently rotates half the colour wheel onto the other half.
        """
        du = cb.astype(np.int16) - 128
        dv = cr.astype(np.int16) - 128
        hue = np.degrees(np.arctan2(dv, du)).astype(np.float32)
        sat = np.hypot(du, dv).astype(np.float32)
        return hue, sat

    def explain(self, cb: np.ndarray, cr: np.ndarray) -> list[dict]:
        """Per-card pixel counts at each gate, for when nothing is detected.

        "I can see the card on the stream and the detector reports nothing" has
        four causes needing opposite fixes: the saturation gate is too high,
        the hue tolerance is too tight, morphology is eating a fragmented
        mask, or the surviving contour misses the area window. detect() returns
        a Detection or nothing, so this walks the same gates and counts what
        each one removes.

        Diagnostic only. Nothing in the control path may call it: it allocates
        several masks per card per frame.
        """
        hue, sat = self.polar(cb, cr)
        h, w = sat.shape
        total = float(h * w)
        out = []
        for spec in self.specs:
            floor = max(spec.sat_min, SAT_FLOOR)
            sat_ok = sat >= floor
            hue_ok = _angdiff(hue, spec.hue_deg) <= spec.tol_deg
            both = (sat_ok & hue_ok).astype(np.uint8)
            opened = cv2.morphologyEx(both, cv2.MORPH_OPEN, self._open_k)
            closed = cv2.morphologyEx(opened, cv2.MORPH_CLOSE, self._close_k)
            contours, _ = cv2.findContours(closed, cv2.RETR_EXTERNAL,
                                           cv2.CHAIN_APPROX_SIMPLE)
            largest = (max((cv2.contourArea(c) for c in contours), default=0.0)
                       / total)
            # Median saturation over the pixels the HUE gate accepted: if the
            # card is there but dim, this is the number that says so, and it
            # is directly comparable with sat_min.
            sel = hue_ok & (sat > 0)
            sat_here = float(np.median(sat[sel])) if sel.any() else 0.0
            out.append({
                "name": spec.name,
                "sat_min": floor,
                "tol": spec.tol_deg,
                "sat_pass": float(sat_ok.mean()),
                "hue_pass": float(hue_ok.mean()),
                "both": float(both.mean()),
                "after_morph": float(closed.mean()),
                "largest": largest,
                "n_contours": len(contours),
                "sat_at_hue": sat_here,
            })
        return out

    def detect(self, cb: np.ndarray, cr: np.ndarray) -> Detection:
        """Best card in this frame, or an empty Detection."""
        hue, sat = self.polar(cb, cr)
        h, w = sat.shape
        best: Detection | None = None

        for spec in self.specs:
            mask = ((sat >= max(spec.sat_min, SAT_FLOOR)) &
                    (_angdiff(hue, spec.hue_deg) <= spec.tol_deg)).astype(np.uint8)
            if not mask.any():
                continue
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self._open_k)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self._close_k)

            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if not contours:
                continue
            c = max(contours, key=cv2.contourArea)
            area_frac = cv2.contourArea(c) / float(h * w)
            if not (AREA_MIN_FRAC <= area_frac <= AREA_MAX_FRAC):
                continue

            m = cv2.moments(c)
            if m["m00"] <= 0:
                continue

            # Angular tightness over the blob's own pixels, not the whole mask.
            blob = np.zeros_like(mask)
            cv2.drawContours(blob, [c], -1, 1, thickness=cv2.FILLED)
            sel = blob.astype(bool)
            spread = float(_angdiff(hue[sel], spec.hue_deg).mean())
            conf = max(0.0, 1.0 - spread / spec.tol_deg)

            px, py = m["m10"] / m["m00"], m["m01"] / m["m00"]
            det = Detection(
                name=spec.name,
                command=CARD_COMMANDS.get(spec.name),
                conf=conf,
                cx=(px / w) * 2.0 - 1.0,
                # Image rows run downward and +y is up. Flipping here keeps every
                # consumer in one convention.
                cy=1.0 - (py / h) * 2.0,
                area_frac=area_frac,
                contour=c,
            )
            if best is None or det.conf > best.conf:
                best = det

        return best or Detection(None, None, 0.0, 0.0, 0.0, 0.0)


def sample_patch(cb: np.ndarray, cr: np.ndarray, frac: float = 0.15,
                 sat_floor: float = SAT_FLOOR) -> tuple[float, float, float, float]:
    """Median hue, median saturation, hue spread and *fill* over a centre patch.

    `fill` is the fraction of sampled pixels whose chroma radius clears
    `sat_floor` -- in practice, how much of the box the card actually covers.
    A low `fill` means "come closer"; a low `sat` at high `fill` is the one
    that means pastel. Without it, a card too small to fill the sample box
    reports a huge hue spread and looks like bad card stock.

    Used by the calibration tool: hold a card in the middle of frame and this
    reports what the camera actually thinks its colour is. Printed inks, the
    lighting and the locked AWB all move it, so a table of textbook YCbCr
    primaries would be fiction.

    Median rather than mean throughout: one specular highlight is desaturated
    and lands far away on the hue circle, and a mean would walk toward it.
    """
    h, w = cb.shape
    y0, y1 = int(h * (0.5 - frac / 2)), int(h * (0.5 + frac / 2))
    x0, x1 = int(w * (0.5 - frac / 2)), int(w * (0.5 + frac / 2))
    hue, sat = CardDetector.polar(cb[y0:y1, x0:x1], cr[y0:y1, x0:x1])

    # Circular median: rotate so the coarse mean sits at 0, take the median of the
    # offsets, rotate back. A plain median of angles is wrong across the +/-180
    # seam, and red lands very near it.
    ang = np.radians(hue.ravel())
    coarse = math.degrees(math.atan2(np.sin(ang).mean(), np.cos(ang).mean()))
    off = _angdiff(hue.ravel(), coarse)
    signed = np.where(((hue.ravel() - coarse + 540) % 360) - 180 >= 0, off, -off)
    med = coarse + float(np.median(signed))
    med = (med + 180.0) % 360.0 - 180.0
    fill = float((sat >= sat_floor).mean())
    return med, float(np.median(sat)), float(np.percentile(np.abs(signed), 90)), fill


def sample_hue(cb: np.ndarray, cr: np.ndarray, frac: float = 0.15) -> tuple[float, float, float]:
    """`sample_patch` without the fill fraction. Kept for callers that predate it."""
    hue, sat, spread, _ = sample_patch(cb, cr, frac)
    return hue, sat, spread
