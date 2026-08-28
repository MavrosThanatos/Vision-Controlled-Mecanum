"""split_yuv420 against a synthetic padded buffer -- no camera required.

The chroma planes of a YUV420 buffer carry their own stride (stride/2), and
slicing the whole buffer as full-width rows is correct only when stride == w.
Scrambled chroma still has a plausible shape and a plausible median, so nothing
raises and the numbers merely look like bad card stock.

The padded case is the one that matters; the unpadded case is here so a future
"simplification" back to the old form fails loudly rather than passing.
"""

import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "raspberry_pi"))

from camera.capture import split_yuv420  # noqa: E402


def build(w, h, stride, ypat, cbpat, crpat):
    """A planar YUV420 buffer with per-plane padding filled with poison."""
    cstride = stride // 2
    buf = np.full(stride * h + 2 * cstride * (h // 2), 0xEE, dtype=np.uint8)
    for r in range(h):
        buf[r * stride:r * stride + w] = ypat[r]
    off = stride * h
    for r in range(h // 2):
        buf[off + r * cstride: off + r * cstride + w // 2] = cbpat[r]
    off += cstride * (h // 2)
    for r in range(h // 2):
        buf[off + r * cstride: off + r * cstride + w // 2] = crpat[r]
    return buf


def check(w, h, stride):
    # Kept under 0xEE so the padding poison can never collide with real data.
    ypat = [(r * 3 + 1) % 200 for r in range(h)]
    cbpat = [(r * 7 + 11) % 200 for r in range(h // 2)]
    crpat = [(r * 5 + 3) % 200 for r in range(h // 2)]
    y, cb, cr = split_yuv420(build(w, h, stride, ypat, cbpat, crpat), (w, h), stride)

    assert y.shape == (h, w), f"y shape {y.shape}"
    assert cb.shape == (h // 2, w // 2), f"cb shape {cb.shape}"
    assert cr.shape == (h // 2, w // 2), f"cr shape {cr.shape}"

    for r in range(h):
        assert (y[r] == ypat[r]).all(), f"luma row {r} wrong at stride {stride}"
    for r in range(h // 2):
        assert (cb[r] == cbpat[r]).all(), f"cb row {r} wrong at stride {stride}"
        assert (cr[r] == crpat[r]).all(), f"cr row {r} wrong at stride {stride}"

    # 0xEE is the padding poison. Any of it in a plane means a slice ran into
    # the gap, which is precisely the failure this test exists to catch.
    for name, plane in (("y", y), ("cb", cb), ("cr", cr)):
        assert not (plane == 0xEE).any(), f"{name} contains padding at stride {stride}"


def main():
    cases = [
        (160, 120, 192),  # the real one: ISP pads 160 to a 64-byte boundary
        (160, 120, 160),  # unpadded, the case the old code happened to handle
        (320, 240, 384),
        (80, 60, 128),    # heavily padded
    ]
    for w, h, stride in cases:
        check(w, h, stride)
        print(f"  ok  {w}x{h} stride {stride}")
    print(f"\n{len(cases)} cases pass")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
