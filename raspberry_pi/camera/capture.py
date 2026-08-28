"""Picamera2 capture.

Dual stream. `lores` 160x120 YUV420 is what the detector reads; `main` 320x240
is for the debug MJPEG stream and nothing else. Detection runs on the Y/U/V
planes as delivered -- no colour conversion, no resize, no copy beyond the one
that lets us hand the buffer back.

The sensor modes available on this OV5647:

    640x480    62.50 fps   crop (16,0)/2560x1920     ~99 % FOV
    1296x972   46.34 fps   crop (0,0)/2592x1944      full FOV     <-- pinned
    1920x1080  32.81 fps   crop (348,434)/1928x1080  ~74 % wide, letterboxed
    2592x1944  15.63 fps   crop (0,0)/2592x1944      full FOV, too slow

RAW_SIZE is pinned deliberately. At a 320x240 main, libcamera is free to choose
the sensor mode, and 1080p throws away a quarter of the horizontal field of
view. That does not present as "the FOV changed", it presents as "gestures stop
working when the operator steps aside". 640x480 is a legitimate fallback if
memory gets tight; 1080p never is.

The frame-age watchdog here is not the Pico's watchdog. This one notices a
wedged camera and restarts it, so the caller learns the camera died in 500 ms
instead of blocking forever and can send its own STOP while it still has a
link. Only the Pico's 250 ms watchdog is a guarantee.

Capture runs on its own thread and publishes the newest frame, so a caller that
stalls for 300 ms falls behind rather than dragging the camera's timing down.
Latest-wins, no queue: a stale frame is worthless to a control loop.
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass
from typing import Callable

import numpy as np

# Module constants rather than arguments because every downstream stage is
# calibrated against these numbers, and a caller that changed the lores size
# would invalidate that calibration without any error being raised.
LORES_SIZE = (160, 120)
MAIN_SIZE = (320, 240)
RAW_SIZE = (1296, 972)

# 5: no frame for this long means the camera is wedged.
STALL_S = 0.500

# How long to let 3A settle before a lock_from_auto() reading is trustworthy.
# AE converges in well under a second; AWB is the slow one.
SETTLE_S = 2.0


@dataclass(frozen=True)
class Frame:
    """One captured frame.

    `seq` and `mono` exist so a consumer can distinguish "no new frame yet"
    from "a new frame that happens to look identical to the last one".
    """

    seq: int
    mono: float
    y: np.ndarray            # (120, 160) uint8, luma
    cb: np.ndarray           # (60, 80) uint8 — the YUV420 U plane
    cr: np.ndarray           # (60, 80) uint8 — the YUV420 V plane
    main: np.ndarray | None  # (240, 320, 3) uint8 BGR, or None if unwanted

    def age_s(self, now: float | None = None) -> float:
        return (time.monotonic() if now is None else now) - self.mono


def split_yuv420(buf: np.ndarray, size: tuple[int, int], stride: int) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Split a flat planar YUV420 buffer into Y, Cb, Cr.

    Each plane carries its own stride and they are not the same. Luma is `h`
    rows of `stride` bytes; each chroma plane is `h/2` rows of `stride/2`
    bytes. The padding is per row of each plane, so the planes have to be
    sliced separately -- treating the buffer as one array of full-width rows
    only works in the special case `stride == w`.

    At 160x120 the ISP pads the lores stride to 192, so each 192-byte row of
    the chroma region holds one 96-byte Cb row plus two thirds of the next.
    Cropping to 160 and reshaping produces chroma planes that are
    structurally plausible and numerically meaningless -- every card reads the
    same hue at a saturation near zero, which looks like pastel card stock
    rather than a layout bug. Luma is unaffected, so the debug stream looks
    perfect throughout.

    U is Cb and V is Cr. Swapped planes still produce a plausible-looking
    mask, just of the wrong thing, hence named fields on Frame rather than a
    positional tuple.
    """
    w, h = size
    cstride = stride // 2
    cplane = cstride * (h // 2)
    y = buf[:stride * h].reshape(h, stride)[:, :w]
    off = stride * h
    cb = buf[off:off + cplane].reshape(h // 2, cstride)[:, :w // 2]
    off += cplane
    cr = buf[off:off + cplane].reshape(h // 2, cstride)[:, :w // 2]
    return y, cb, cr


@dataclass
class Settings:
    """Fixed 3A. `None` means leave libcamera's auto algorithm in charge.

    The hue threshold is fixed, so auto white balance is not a neutral default
    here: it is a slow drift underneath the one constant the detector trusts.
    The operator walking into frame is enough to move it.

    Exposure is capped rather than maximised: OV5647 is rolling shutter, and
    an AE left to itself indoors will pick an exposure long enough to smear a
    moving card. Prefer gain and accept the noise -- morphology removes
    speckle, and nothing removes motion blur.
    """

    exposure_us: int | None = None
    analogue_gain: float | None = None
    colour_gains: tuple[float, float] | None = None
    max_exposure_us: int = 16000  # ~1/60 s

    # ISP chroma gain. `None` leaves the tuning file's default (1.0).
    #
    # This is the one lever that lifts a card off the saturation floor without
    # relighting the room or reprinting the card. Chroma amplitude in YCbCr
    # scales with luma, so a dark card sits close to neutral however pure its
    # ink is.
    #
    # Raising exposure does not fix that: AE targets a brightness, so a longer
    # exposure buys a lower gain and the mean luma barely moves. Saturation
    # multiplies the distance from neutral directly.
    #
    # It amplifies chroma noise by the same factor, and it is part of the
    # calibration exactly like the AWB lock: a cards.json measured at 1.8 is
    # wrong at 1.0.
    saturation: float | None = None

    def controls(self) -> dict:
        c: dict = {}
        if self.exposure_us is not None:
            c["AeEnable"] = False
            c["ExposureTime"] = min(self.exposure_us, self.max_exposure_us)
            if self.analogue_gain is not None:
                c["AnalogueGain"] = self.analogue_gain
        else:
            c["AeEnable"] = True
            # Bound the auto path by frame duration, which is the only thing that
            # actually constrains AE -- exposure cannot exceed the frame it
            # lives in. Both limits equal, so the cap is a cap and not a range
            # AE can wander inside.
            #
            # Setting this before AE settles makes it solve for gain under our
            # exposure ceiling and hand back a jointly consistent pair.
            # Clamping the exposure afterwards instead keeps the gain AE chose
            # for a longer exposure, which is simply underexposed by the ratio.
            c["FrameDurationLimits"] = (self.max_exposure_us, self.max_exposure_us)
        if self.colour_gains is not None:
            c["AwbEnable"] = False
            c["ColourGains"] = tuple(self.colour_gains)
        else:
            c["AwbEnable"] = True
        if self.saturation is not None:
            c["Saturation"] = float(self.saturation)
        return c

    def as_dict(self) -> dict:
        return {
            "exposure_us": self.exposure_us,
            "analogue_gain": self.analogue_gain,
            "colour_gains": list(self.colour_gains) if self.colour_gains else None,
            "max_exposure_us": self.max_exposure_us,
            "saturation": self.saturation,
        }

    @staticmethod
    def from_dict(d: dict) -> "Settings":
        g = d.get("colour_gains")
        return Settings(
            exposure_us=d.get("exposure_us"),
            analogue_gain=d.get("analogue_gain"),
            colour_gains=tuple(g) if g else None,
            max_exposure_us=d.get("max_exposure_us", 16000),
            saturation=d.get("saturation"),
        )


class Capture:
    """Owns the camera and a thread that keeps the newest frame available."""

    def __init__(
        self,
        settings: Settings | None = None,
        want_main: Callable[[], bool] | None = None,
    ):
        self.settings = settings or Settings()
        # Called per frame to decide whether the 320x240 debug buffer is worth
        # producing. Default: never. At 20 fps that copy is ~6 MB/s of memcpy
        # for a stream nobody is watching.
        self._want_main = want_main or (lambda: False)

        self._picam = None
        self._stride = LORES_SIZE[0]
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._frame: Frame | None = None
        self._seq = 0
        self._restarts = 0
        self._errors = 0
        self._fps = 0.0
        self.gain_max = 8.0        # replaced from camera_controls at lock time
        self.underexposed = False  # AE pinned against that ceiling

    def set_want_main(self, predicate: Callable[[], bool]) -> None:
        """Rebind the "is anyone watching?" test. Exists so the debug stream can
        be attached after construction without reaching into a private."""
        self._want_main = predicate

    # -- lifecycle ---------------------------------------------------------

    def _open(self):
        from picamera2 import Picamera2

        picam = Picamera2()
        cfg = picam.create_video_configuration(
            main={"size": MAIN_SIZE, "format": "XRGB8888"},
            lores={"size": LORES_SIZE, "format": "YUV420"},
            raw={"size": RAW_SIZE},
            buffer_count=4,  # more than this costs RSS for nothing
            controls=self.settings.controls(),
        )
        picam.configure(cfg)
        picam.start()
        # A lores stream is padded to the ISP's stride, which is not necessarily
        # the width we asked for. Trusting the width yields a picture that
        # shears progressively down the frame.
        self._stride = picam.stream_configuration("lores")["stride"]
        # Printed because a wrong stride does not raise -- it silently returns
        # chroma that looks like an image and means nothing. See split_yuv420.
        print(f"[camera] lores stride {self._stride} for width {LORES_SIZE[0]}"
              f"{' (padded)' if self._stride != LORES_SIZE[0] else ''}")
        return picam

    def start(self) -> None:
        if self._thread is not None:
            return
        self._picam = self._open()
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="capture", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        self._close()

    def _close(self) -> None:
        if self._picam is not None:
            try:
                self._picam.stop()
                self._picam.close()
            except Exception:
                pass
            self._picam = None

    def __enter__(self) -> "Capture":
        self.start()
        return self

    def __exit__(self, *exc) -> None:
        self.stop()

    # -- capture loop ------------------------------------------------------

    def _run(self) -> None:
        last = time.monotonic()
        while not self._stop.is_set():
            if self._picam is None:
                self._restart()
                continue
            try:
                req = self._picam.capture_request()
            except Exception:
                self._errors += 1
                self._restart()
                continue

            try:
                flat = np.frombuffer(req.make_buffer("lores"), dtype=np.uint8)
                y, cb, cr = split_yuv420(flat, LORES_SIZE, self._stride)
                y, cb, cr = y.copy(), cb.copy(), cr.copy()
                main = req.make_array("main")[:, :, :3].copy() if self._want_main() else None
            except Exception:
                self._errors += 1
                main = None
                y = None
            finally:
                # Release before doing anything slow. Holding a request starves a
                # 4-deep pool in ~200 ms and the camera stalls, which the
                # watchdog would then "fix" by restarting a working camera.
                req.release()

            if y is None:
                continue

            now = time.monotonic()
            self._seq += 1
            frame = Frame(seq=self._seq, mono=now, y=y, cb=cb, cr=cr, main=main)
            with self._lock:
                self._frame = frame
                dt = now - last
                if dt > 0:
                    inst = 1.0 / dt
                    self._fps = 0.9 * self._fps + 0.1 * inst if self._fps else inst
            last = now

    def _restart(self) -> None:
        self._restarts += 1
        self._close()
        # Back off. A camera that failed to open will fail again immediately, and
        # a hot loop on it would starve the control loop of CPU at exactly the
        # moment the operator needs the robot to respond to a STOP.
        if self._stop.wait(0.25):
            return
        try:
            self._picam = self._open()
        except Exception:
            self._picam = None

    # -- readers -----------------------------------------------------------

    def latest(self) -> Frame | None:
        with self._lock:
            return self._frame

    def age_s(self) -> float:
        """Seconds since the last frame. Large and finite if none ever arrived."""
        with self._lock:
            f = self._frame
        return 1e9 if f is None else f.age_s()

    def stalled(self) -> bool:
        return self.age_s() > STALL_S

    def stats(self) -> dict:
        # Snapshot under the lock, then compute. Calling age_s() from inside the
        # `with` deadlocks: self._lock is a plain Lock, so the second acquire
        # on the same thread never returns, and it presents as a camera that
        # never delivers a frame.
        with self._lock:
            frame = self._frame
            fps = self._fps
            seq = self._seq
            restarts = self._restarts
            errors = self._errors
        return {
            "fps": round(fps, 1),
            "seq": seq,
            "age_ms": int(frame.age_s() * 1000) if frame is not None else -1,
            "restarts": restarts,
            "errors": errors,
        }

    # -- 3A calibration ----------------------------------------------------

    def lock_from_auto(self, settle_s: float = SETTLE_S) -> Settings:
        """Let auto 3A settle under our exposure ceiling, then freeze its answer.

        Point the camera at the scene you will operate in, call this, write the
        result to config. Auto is good at finding the right exposure once; it
        is bad at holding still.

        Order matters: the ceiling is applied first so AE solves for gain
        underneath it. Reading AE's unconstrained answer and clamping the
        exposure afterwards keeps a gain chosen for a longer exposure and
        underexposes by the ratio.

        Sets `underexposed` when AE ends up pinned against the exposure
        ceiling, which is the honest reading of "the room is too dark for this
        exposure cap".
        """
        # Ceiling first, auto still in charge, then let it converge.
        self._picam.set_controls(Settings(
            max_exposure_us=self.settings.max_exposure_us,
            saturation=self.settings.saturation,
        ).controls())
        deadline = time.monotonic() + settle_s
        while time.monotonic() < deadline:
            time.sleep(0.05)

        md = self._picam.capture_metadata()
        self.settings = Settings(
            exposure_us=int(md.get("ExposureTime", 8000)),
            analogue_gain=float(md.get("AnalogueGain", 1.0)),
            colour_gains=tuple(md.get("ColourGains", (1.0, 1.0))),
            max_exposure_us=self.settings.max_exposure_us,
            # Survives the lock: it is an ISP setting, not something AE chose, and
            # dropping it here would silently desaturate everything after
            # calibration while every printed number still looked right.
            saturation=self.settings.saturation,
        )

        try:
            self.gain_max = float(self._picam.camera_controls["AnalogueGain"][1])
        except Exception:
            self.gain_max = 8.0

        # Underexposure is read off the exposure, not the gain. The sensor
        # advertises a 63.9x gain ceiling, but the OV5647 tuning file's AGC
        # stops at 8.00, so a `gain >= 0.95 * gain_max` test can never fire.
        # What AE does when it runs out of light is push the exposure up
        # against our ceiling and stay there.
        asked = self.settings.max_exposure_us
        self.underexposed = (self.settings.exposure_us or 0) >= 0.98 * asked

        self._picam.set_controls(self.settings.controls())
        return self.settings

    def exposure_report(self) -> str:
        """One line describing what is actually in force, not what was asked."""
        s = self.settings
        if s.exposure_us is None:
            return "3A: auto"
        applied = min(s.exposure_us, s.max_exposure_us)
        line = (f"3A locked: {applied} us ({1e6 / applied:.0f} fps ceiling), "
                f"gain {s.analogue_gain:.2f}/{getattr(self, 'gain_max', 8.0):.1f}")
        if s.saturation is not None:
            line += f", saturation {s.saturation:.2f}"
        if getattr(self, "underexposed", False):
            line += "  <-- EXPOSURE PINNED: AE wanted longer than this cap allows"
        return line
