"""MJPEG debug stream.

The Pi runs headless, so there is no screen to draw a debug window on. This is
the replacement: MJPEG over HTTP, watched from a laptop browser over the
robot's own AP, so the detector can be watched while the robot is driving.

It is a debug tool and must never become load-bearing. Two properties keep it
that way:

  - Encoding happens only while a client is connected. `Capture` asks
    `has_clients()` before it produces the 320x240 buffer, so with nobody
    watching the cost is one boolean per frame.
  - Every handler failure is swallowed. A browser tab closing mid-write raises
    a broken pipe on this thread, and a debug viewer disconnecting must never
    disturb a control loop.

Frames are dropped, never queued. A viewer on a slow link sees a lower frame
rate rather than a growing backlog, and cannot apply back-pressure to the
capture thread.
"""

from __future__ import annotations

import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Callable

import cv2

BOUNDARY = "rmpframe"
JPEG_QUALITY = 70

# Cap the stream rate independently of capture. The detector wants every frame; a
# human watching a browser does not, and JPEG encoding is the most expensive
# thing this module does.
STREAM_FPS = 12.0


def rss_mb() -> float:
    """Resident set size of this process, MB. Shown on the debug page because
    the memory budget on a 1 GB board is the constraint this pipeline is built
    around."""
    try:
        with open("/proc/self/status", "r") as fh:
            for line in fh:
                if line.startswith("VmRSS:"):
                    return int(line.split()[1]) / 1024.0
    except OSError:
        pass
    return -1.0


class DebugStream:
    """Serves the latest annotated frame as MJPEG at `/stream.mjpg`.

    `annotate` is the hook the later stages plug into: it receives the BGR debug
    image and may draw on it in place (contour, state, command, the mapped
    velocity triple). `status` returns a dict rendered as a text overlay and on
    the index page.
    """

    def __init__(
        self,
        capture,
        port: int = 8080,
        annotate: Callable[["object"], None] | None = None,
        status: Callable[[], dict] | None = None,
    ):
        self._capture = capture
        self._port = port
        self._annotate = annotate
        self._status = status or (lambda: {})
        self._clients = 0
        self._lock = threading.Lock()
        self._server: ThreadingHTTPServer | None = None
        self._thread: threading.Thread | None = None

    # -- what Capture asks ------------------------------------------------

    def has_clients(self) -> bool:
        with self._lock:
            return self._clients > 0

    def _enter(self) -> None:
        with self._lock:
            self._clients += 1

    def _leave(self) -> None:
        with self._lock:
            self._clients = max(0, self._clients - 1)

    # -- lifecycle ---------------------------------------------------------

    def start(self) -> None:
        if self._thread is not None:
            return
        stream = self

        class Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def log_message(self, *a):  # silence; this runs under a control loop
                pass

            def do_GET(self):
                if self.path.startswith("/stream.mjpg"):
                    stream._serve_mjpeg(self)
                elif self.path.startswith("/status.json"):
                    stream._serve_status(self)
                else:
                    stream._serve_index(self)

        # ThreadingHTTPServer is already ThreadingMixIn + HTTPServer. Mixing it
        # in a second time is an unsatisfiable MRO and fails at class-creation
        # time.
        class Server(ThreadingHTTPServer):
            daemon_threads = True
            allow_reuse_address = True

        self._server = Server(("0.0.0.0", self._port), Handler)
        self._thread = threading.Thread(
            target=self._server.serve_forever, name="debug-stream", daemon=True
        )
        self._thread.start()

    def stop(self) -> None:
        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()
            self._server = None
        self._thread = None

    def __enter__(self) -> "DebugStream":
        self.start()
        return self

    def __exit__(self, *exc) -> None:
        self.stop()

    # -- handlers ----------------------------------------------------------

    def _overlay_text(self) -> list[str]:
        st = dict(self._capture.stats())
        st["rss_mb"] = round(rss_mb(), 1)
        st.update(self._status())
        return [f"{k} {v}" for k, v in st.items()]

    def _render(self):
        """Newest frame as an annotated BGR image, or None if there isn't one."""
        frame = self._capture.latest()
        if frame is None or frame.main is None:
            return None
        img = frame.main
        if self._annotate is not None:
            try:
                self._annotate(img)
            except Exception:
                # A broken overlay must not take the stream down with it: the
                # stream is how you would diagnose the broken overlay.
                pass
        y = 14
        for line in self._overlay_text():
            cv2.putText(img, line, (4, y), cv2.FONT_HERSHEY_SIMPLEX, 0.35,
                        (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(img, line, (4, y), cv2.FONT_HERSHEY_SIMPLEX, 0.35,
                        (0, 255, 0), 1, cv2.LINE_AA)
            y += 13
        return img

    def _serve_mjpeg(self, h: BaseHTTPRequestHandler) -> None:
        self._enter()
        try:
            h.send_response(200)
            h.send_header("Age", "0")
            h.send_header("Cache-Control", "no-cache, private")
            h.send_header("Pragma", "no-cache")
            h.send_header("Content-Type", f"multipart/x-mixed-replace; boundary={BOUNDARY}")
            h.end_headers()

            period = 1.0 / STREAM_FPS
            last_seq = -1
            while True:
                frame = self._capture.latest()
                if frame is None or frame.seq == last_seq:
                    # Nothing new. Wait rather than re-encoding the same picture;
                    # this loop shares a CPU with the detector.
                    time.sleep(0.01)
                    continue
                last_seq = frame.seq
                img = self._render()
                if img is None:
                    time.sleep(0.01)
                    continue
                ok, jpg = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), JPEG_QUALITY])
                if not ok:
                    continue
                buf = jpg.tobytes()
                h.wfile.write(f"--{BOUNDARY}\r\n".encode())
                h.send_header("Content-Type", "image/jpeg")
                h.send_header("Content-Length", str(len(buf)))
                h.end_headers()
                h.wfile.write(buf)
                h.wfile.write(b"\r\n")
                time.sleep(period)
        except Exception:
            # Client went away. Expected, not an error.
            pass
        finally:
            self._leave()

    def _serve_status(self, h: BaseHTTPRequestHandler) -> None:
        import json

        body = json.dumps(self._overlay_text()).encode()
        try:
            h.send_response(200)
            h.send_header("Content-Type", "application/json")
            h.send_header("Content-Length", str(len(body)))
            h.end_headers()
            h.wfile.write(body)
        except Exception:
            pass

    def _serve_index(self, h: BaseHTTPRequestHandler) -> None:
        body = (
            b"<!doctype html><meta name=viewport content='width=device-width'>"
            b"<title>picocar debug</title>"
            b"<style>body{background:#111;color:#ddd;font:14px system-ui;margin:0;padding:12px}"
            b"img{width:100%;max-width:960px;image-rendering:pixelated;border:1px solid #333}</style>"
            b"<h3>picocar &mdash; camera debug</h3>"
            b"<img src='/stream.mjpg'>"
        )
        try:
            h.send_response(200)
            h.send_header("Content-Type", "text/html; charset=utf-8")
            h.send_header("Content-Length", str(len(body)))
            h.end_headers()
            h.wfile.write(body)
        except Exception:
            pass
