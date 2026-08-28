"""Drawing the detector's own view onto the debug stream.

Separate from `detect.py` because detection must not depend on cv2's drawing
calls. `DebugStream` calls `annotate(img)` on the 320x240 BGR main buffer;
everything here draws in place on that.

All detector geometry is in chroma coordinates (80x60) and the canvas is
320x240, so every contour and centroid is scaled by 4 on the way out. That
conversion lives here, once.
"""

from __future__ import annotations

import math

import cv2
import numpy as np

# Colour-blind-safe: the overlay must not rely on the same hue channel the
# detector is measuring, or a failure to detect red and a red box drawn around
# it become hard to tell apart.
OK = (0, 255, 0)
DIM = (160, 160, 160)
WARN = (0, 200, 255)


def hue_to_bgr(hue_deg: float, sat: float, luma: int = 150) -> tuple[int, int, int]:
    """A swatch of what the detector believes it is looking at.

    Inverts `CardDetector.polar` at a fixed luma: it shows the hue and saturation
    that were measured, not the brightness, which is already visible.
    """
    cb = int(np.clip(128 + sat * math.cos(math.radians(hue_deg)), 0, 255))
    cr = int(np.clip(128 + sat * math.sin(math.radians(hue_deg)), 0, 255))
    # OpenCV's channel order here is YCrCb, not YCbCr. Getting this backwards
    # produces a swatch that is wrong in a plausible-looking way.
    px = np.uint8([[[luma, cr, cb]]])
    b, g, r = cv2.cvtColor(px, cv2.COLOR_YCrCb2BGR)[0][0]
    return int(b), int(g), int(r)


def _swatch(img, x: int, y: int, bgr, size: int = 18) -> None:
    cv2.rectangle(img, (x, y), (x + size, y + size), bgr, -1)
    cv2.rectangle(img, (x, y), (x + size, y + size), (255, 255, 255), 1)


def _label(img, x: int, y: int, text: str, colour=OK, scale: float = 0.45) -> None:
    cv2.putText(img, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale,
                (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(img, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale,
                colour, 1, cv2.LINE_AA)


def label(img, x: int, y: int, text: str, colour=OK, scale: float = 0.45) -> None:
    """Public name for the outlined-text helper, for callers outside this
    module that want to add a line of their own to the overlay."""
    _label(img, x, y, text, colour, scale)


def draw_centre_patch(img, frac: float, hue: float, sat: float, fill: float,
                      sat_floor: float, fill_min: float, label: str = "") -> None:
    """The region `sample_patch` averages, plus what it currently reads there.

    Drawn during calibration so "hold the card centred" stops being a guess.
    The box is the actual sampled region, not an approximation of it.

    `fill` is reported before saturation and drives the box colour: an
    unfilled box makes every other number on this overlay meaningless, and the
    operator fixes it by moving closer.
    """
    h, w = img.shape[:2]
    x0, x1 = int(w * (0.5 - frac / 2)), int(w * (0.5 + frac / 2))
    y0, y1 = int(h * (0.5 - frac / 2)), int(h * (0.5 + frac / 2))

    if fill < fill_min:
        colour, note = WARN, "  COME CLOSER"
    elif sat < sat_floor:
        colour, note = WARN, "  LOW SAT"
    else:
        colour, note = OK, ""
    cv2.rectangle(img, (x0, y0), (x1, y1), colour, 2)

    _swatch(img, x0, y1 + 6, hue_to_bgr(hue, sat))
    _label(img, x0 + 24, y1 + 20,
           f"hue {hue:+6.1f}  sat {sat:4.0f}  fill {fill:3.0%}{note}", colour)
    if label:
        _label(img, x0, y0 - 8, label, OK)


def draw_detection(img, det, chroma_shape: tuple[int, int]) -> None:
    """Contour, centroid and identity of whatever the detector picked.

    `chroma_shape` is (rows, cols) of the plane the detection was computed on, so
    the scale factor is derived rather than hardcoded.
    """
    h, w = img.shape[:2]
    ch, cw = chroma_shape
    sx, sy = w / float(cw), h / float(ch)

    if det is None or not det.found:
        _label(img, 6, h - 8, "no card", DIM)
        return

    if det.contour is not None:
        c = det.contour.astype(np.float32).copy()
        c[:, :, 0] *= sx
        c[:, :, 1] *= sy
        cv2.drawContours(img, [c.astype(np.int32)], -1, OK, 2)

    # cx/cy are normalised -1..+1 with +y UP; the canvas has +y down.
    px = int((det.cx + 1.0) * 0.5 * w)
    py = int((1.0 - det.cy) * 0.5 * h)
    cv2.drawMarker(img, (px, py), OK, cv2.MARKER_CROSS, 14, 2)

    _label(img, 6, h - 26, f"{det.name}  ->  {det.command}", OK, 0.5)
    _label(img, 6, h - 8,
           f"conf {det.conf:.2f}  area {det.area_frac:.3f}  "
           f"pos ({det.cx:+.2f},{det.cy:+.2f})", OK)


def draw_grid(img, split: float, cell: tuple[int, int] | None = None) -> None:
    """The nine steering cells, with the live one filled.

    `cell` is (col, row) in -1/0/+1 as `Mapper.cell` returns it: image
    coordinates, so col +1 is the right of the picture and row +1 is the top.
    The canvas has +y down, hence the flip on the row only.

    Drawn under the detection so the contour and centroid stay readable on top.
    The centre cell is outlined rather than filled when idle, so "the card is
    here and nothing is happening" is instantly recognisable.
    """
    h, w = img.shape[:2]
    xs = [int((1.0 - split) * 0.5 * w), int((1.0 + split) * 0.5 * w)]
    ys = [int((1.0 - split) * 0.5 * h), int((1.0 + split) * 0.5 * h)]

    if cell is not None:
        col, row = cell
        x0 = 0 if col < 0 else (xs[0] if col == 0 else xs[1])
        x1 = xs[0] if col < 0 else (xs[1] if col == 0 else w)
        # row +1 is the top of the frame, which is the SMALL y on the canvas.
        y0 = 0 if row > 0 else (ys[0] if row == 0 else ys[1])
        y1 = ys[0] if row > 0 else (ys[1] if row == 0 else h)
        if col == 0 and row == 0:
            cv2.rectangle(img, (x0, y0), (x1, y1), DIM, 2)
        else:
            shade = img[y0:y1, x0:x1]
            if shade.size:
                cv2.addWeighted(shade, 0.65,
                                np.full_like(shade, 60), 0.35, 0, shade)

    for x in xs:
        cv2.line(img, (x, 0), (x, h), DIM, 1)
    for y in ys:
        cv2.line(img, (0, y), (w, y), DIM, 1)
