"""RMP link -- the Pi's side of the socket.

The Pico is the server and the Pi is the client, so this module owns
connecting, reconnecting, the sequence counter and re-asserting the current
command every 100 ms.

That refresh is not an optimisation. Because this module re-sends, "no message"
means "you have 250 ms to live", and every way this process can fail -- crash,
freeze, SIGKILL, power loss, Wi-Fi drop -- reduces to the same thing at the
Pico.

The refresh runs on its own thread. Driven from the caller's loop, a caller
that blocked for 300 ms would trip the watchdog while being perfectly healthy.

Everything here is stdlib: this runs on a 1 GB Pi under a control loop.
"""

from __future__ import annotations

import errno
import socket
import struct
import threading
import time
from dataclasses import dataclass, field
from typing import Callable

from .frame import Err, Frame, Parser, encode

# The Pico holds a static address on the Pi's own AP, so this is a constant rather
# than something to discover. On a fallback SSID it has a DHCP address instead
# and must be passed explicitly.
PICO_HOST = "192.168.42.5"
PICO_PORT = 8899

# MV is re-asserted this often even when unchanged: the Pico's watchdog is
# 250 ms, so silence means "brake", not "hold what you had". STOP is retried
# until it is acked, because it is the one frame that must not be lost.
MV_REFRESH_S = 0.100
STOP_RETRY_S = 0.020
STOP_RETRIES = 3
RECONNECT_MIN_S = 0.250
RECONNECT_MAX_S = 2.000
RECONNECT_FACTOR = 1.5
CONNECT_TIMEOUT_S = 2.0

# Drop the link if no STAT arrives for this long. STAT is 5 Hz, so this is five
# missed frames -- loose enough to survive a hiccup, tight enough that a
# dead-but-unclosed connection is noticed in about a second rather than the
# minutes TCP would take. Deliberately not tied to the watchdog: this timer
# decides when to reconnect, never whether the robot moves.
STAT_STALE_S = 1.0

# ------------------------------------------------------------------------ SECT

# The Pico's two sentinels, which do not mean the same thing.
#
#   NO_ECHO   the ping went out and nothing came back. NOT "far": pointed at an
#             open room this hardware reads identically to an unplugged sensor.
#             Never treat it as clearance.
#   AGE_NEVER this sector has not been measured at all since boot. Distinct from
#             a large age, which at least says the reading was once real.
NO_ECHO = -1
AGE_NEVER = -1

# HELLO's caps bitmask. Mirrors CAP_SECT in rmp_session.cpp across an MCU boundary
# with no shared header. If a second bit is ever added, add it to
# tests/rmp_vectors.json at the same time: a silently diverging bitmask would
# disable avoidance rather than fail loudly.
CAP_SECT = 1 << 0

# Past this, a sector is unknown -- not clear. While the scanner holds CLEAR the
# head parks at centre and the sides age past this on purpose, so this threshold
# fires constantly by design and is not a fault.
SECTOR_MAX_AGE_MS = 800

# Age on the wire was measured on the Pico when the frame was built. By the time a
# decision is taken here, flight time and however long this process sat between
# polls have been added. Sect.age_ms() adds that back.


@dataclass
class Sect:
    """One decoded SECT frame — the entire input to tier 2 avoidance.

    Read sectors through :meth:`clearance`, not off the attributes. The raw
    fields carry sentinels that are dangerous to compare numerically: a NO_ECHO
    of -1 is smaller than every real distance, so a naive ``max(l, r)`` picks
    the sector that saw nothing at all as the freest way out.
    """

    left_cm: int
    centre_cm: int
    right_cm: int
    left_age_ms: int
    centre_age_ms: int
    right_age_ms: int
    servo_us: int          # microseconds, not degrees. Higher us = LEFT
    received: float = field(default_factory=time.monotonic)

    _ORDER = ("l", "c", "r")

    def _index(self, sector: str) -> int:
        try:
            return self._ORDER.index(sector)
        except ValueError:
            raise KeyError(f"sector must be one of {self._ORDER}, got {sector!r}")

    def raw_cm(self, sector: str) -> int:
        return (self.left_cm, self.centre_cm, self.right_cm)[self._index(sector)]

    def age_ms(self, sector: str) -> int | None:
        """Age as of *now*, including flight and polling delay. None if the
        sector has never been measured."""
        wire = (self.left_age_ms, self.centre_age_ms, self.right_age_ms)[
            self._index(sector)
        ]
        if wire == AGE_NEVER:
            return None
        return int(wire + (time.monotonic() - self.received) * 1000.0)

    def clearance(self, sector: str) -> int | None:
        """Distance in cm, or **None meaning unknown** — never-measured, stale,
        or no echo. Unknown is not clear, and this is the only accessor that
        collapses those three into one answer a caller can safely act on."""
        age = self.age_ms(sector)
        if age is None or age > SECTOR_MAX_AGE_MS:
            return None
        cm = self.raw_cm(sector)
        return None if cm == NO_ECHO else cm

    @property
    def usable(self) -> dict[str, int]:
        """Only the sectors that survive :meth:`clearance`. Both sides missing is
        the dead-end case, not a reason to guess."""
        out = {}
        for sector in self._ORDER:
            cm = self.clearance(sector)
            if cm is not None:
                out[sector] = cm
        return out



@dataclass
class Stat:
    """One decoded STAT frame. Wheel order is LF, LR, RF, RR."""

    state: int
    vbat_mv: int          # 0 means UNKNOWN — the divider is unmeasured, not flat
    wheels: tuple[int, int, int, int]
    up_ms: int
    received: float = field(default_factory=time.monotonic)

    STATE_NAMES = ("SAFE", "ARMED_IDLE", "ARMED_MOVING", "FAULT")

    @property
    def state_name(self) -> str:
        try:
            return self.STATE_NAMES[self.state]
        except IndexError:
            return f"?{self.state}"


class RmpLink:
    """Connection to the Pico, with an automatic 100 ms command refresh.

    Thread-safe. All public methods may be called from any thread; the worker
    owns the socket and everything else goes through ``_lock``.
    """

    def __init__(
        self,
        host: str = PICO_HOST,
        port: int = PICO_PORT,
        on_event: Callable[[str], None] | None = None,
    ) -> None:
        self.host = host
        self.port = port
        self._on_event = on_event or (lambda msg: None)

        self._lock = threading.Lock()
        self._sock: socket.socket | None = None
        self._parser = Parser()
        self._seq = 0

        # The command being re-asserted. Held here rather than "last thing sent"
        # so that a reconnect resumes from intent, not from a stale packet.
        self._vx = 0
        self._vy = 0
        self._wz = 0
        self._armed_wanted = False

        self._pending_stop: tuple[int, int, int, float] | None = None  # seq,mode,tries,next
        self._stat: Stat | None = None
        self._sect: Sect | None = None
        # From HELLO's caps field. None until HELLO lands -- "not known yet",
        # a third state from "has a scanner" and "has none".
        self._caps: int | None = None
        self._connected = False
        self._connect_attempts = 0
        self._sent = 0
        self._dropped = 0

        self._stop_flag = threading.Event()
        self._thread = threading.Thread(target=self._run, name="rmp-link", daemon=True)

    # ---------------------------------------------------------------- lifecycle

    def start(self) -> None:
        self._thread.start()

    def close(self) -> None:
        """Stop cleanly. Sends a brake STOP first, then does not care whether it
        arrives, because the watchdog covers the case where it does not."""
        try:
            self.stop(mode=0)
            time.sleep(0.05)
        except Exception:
            pass
        self._stop_flag.set()
        self._thread.join(timeout=1.0)
        with self._lock:
            self._close_socket("shutdown")

    @property
    def connected(self) -> bool:
        with self._lock:
            return self._connected

    @property
    def stat(self) -> Stat | None:
        with self._lock:
            return self._stat

    @property
    def sect(self) -> Sect | None:
        """Last SECT frame, or None if none has arrived on this connection.

        None is not "all clear" — it is "no sonar data", which for tier 2 means
        the same thing as a stale sector: do not move on it."""
        with self._lock:
            return self._sect

    @property
    def has_scanner(self) -> bool | None:
        """Whether this firmware advertised a live scanner in HELLO. None until
        HELLO arrives.

        The caps bit exists because without it "SECT has not come yet" and "SECT
        is never coming" look identical from here, and they want opposite
        behaviour: wait, versus run with avoidance disabled and say so."""
        with self._lock:
            return None if self._caps is None else bool(self._caps & CAP_SECT)

    @property
    def counters(self) -> dict[str, int]:
        with self._lock:
            return {
                "sent": self._sent,
                "dropped": self._dropped,
                "connects": self._connect_attempts,
            }

    # ----------------------------------------------------------------- commands

    def arm(self) -> None:
        with self._lock:
            self._armed_wanted = True
            self._vx = self._vy = self._wz = 0
        self._send_now("ARM")

    def disarm(self) -> None:
        with self._lock:
            self._armed_wanted = False
            self._vx = self._vy = self._wz = 0
        self._send_now("DISARM")

    def set_velocity(self, vx: int, vy: int, wz: int) -> None:
        """Set the body-frame command: +vx forward, +vy left, +wz CCW, each
        -1000..+1000. Takes effect on the next refresh at the latest, and is
        sent immediately as well so a keypress feels instant."""
        vx, vy, wz = (_clamp(vx), _clamp(vy), _clamp(wz))
        with self._lock:
            self._vx, self._vy, self._wz = vx, vy, wz
        self._send_now("MV", vx, vy, wz)

    def stop(self, mode: int = 0) -> None:
        """Emergency stop. mode 0 = brake, 1 = coast.

        Retried up to 3x at 20 ms until acked -- the one frame worth retrying,
        because its loss is not covered by simply sending the next update.
        """
        with self._lock:
            self._armed_wanted = False
            self._vx = self._vy = self._wz = 0
            seq = self._next_seq()
            self._pending_stop = (seq, mode, 0, time.monotonic())
        self._send_frame(encode(seq, "STOP", mode))

    def beep(self, ms: int) -> None:
        self._send_now("BEEP", int(ms))

    def cfg(self, key: str, value: int) -> None:
        self._send_now("CFG", key, int(value))

    def set_stop_cm(self, cm: int) -> None:
        """Tier-1 clamp threshold. Forward motion dies below this.

        Fire-and-forget: CFG is not acked, so acceptance shows up as a *missing*
        NACK rather than as a confirmation. The Pico refuses any pair that
        leaves no CAUTION band, so raising both thresholds means sending
        CAUTCM first."""
        self.cfg("STOPCM", cm)

    def set_caution_cm(self, cm: int) -> None:
        """Where the scan schedule starts sweeping the sides.

        Lowering both thresholds is the mirror of the note in
        :meth:`set_stop_cm`: send STOPCM first."""
        self.cfg("CAUTCM", cm)

    def ping(self) -> None:
        self._send_now("PING")

    # ------------------------------------------------------------------ sending

    def _next_seq(self) -> int:
        """Caller must hold the lock."""
        seq = self._seq
        self._seq = (self._seq + 1) % 10000
        return seq

    def _send_now(self, verb: str, *args: object) -> None:
        with self._lock:
            seq = self._next_seq()
        self._send_frame(encode(seq, verb, *args))

    def _send_frame(self, text: str) -> None:
        with self._lock:
            sock = self._sock
            if sock is None:
                return
            try:
                sock.sendall(text.encode("ascii"))
                self._sent += 1
            except OSError as exc:
                self._close_socket(f"send failed: {exc}")

    # ------------------------------------------------------------------- worker

    def _run(self) -> None:
        next_refresh = time.monotonic()
        while not self._stop_flag.is_set():
            if not self.connected:
                self._connect()
                if not self.connected:
                    continue  # _connect() already slept out the backoff
                next_refresh = time.monotonic()

            self._pump_rx()
            self._check_liveness()
            self._retry_stop()

            now = time.monotonic()
            if now >= next_refresh:
                # Absolute deadline, not now + period: a slow iteration must not
                # push the next refresh out and compound into a watchdog trip.
                next_refresh += MV_REFRESH_S
                if next_refresh < now:
                    next_refresh = now + MV_REFRESH_S
                self._refresh()

            time.sleep(0.005)

    def _refresh(self) -> None:
        """Re-assert every 100 ms, unchanged or not.

        PING when disarmed rather than MV,0,0,0: an MV would be NACKed as
        not-armed on every refresh, filling the console with rejections that
        mean nothing. Both feed the watchdog identically.
        """
        with self._lock:
            armed = self._armed_wanted
            v = (self._vx, self._vy, self._wz)
        if armed:
            self._send_now("MV", *v)
        else:
            self._send_now("PING")

    def _check_liveness(self) -> None:
        """Treat a silent Pico as a dead link, even with no socket error.
        TCP will not tell us the peer is unreachable for minutes, and in the case
        we care about it never tells us at all: a blackhole route kills the
        connection in both directions while this side goes on reporting
        ``[up]`` against a STAT tens of seconds old, so every ARM the operator
        presses lands in a socket that leads nowhere.

        STAT arrives at 5 Hz, so its absence is already the proof. This is the
        same argument the Pico's watchdog makes, pointed the other way.

        Safety does not depend on it -- the Pico stops itself regardless. What
        it buys is recovery: the link comes back without a human noticing.
        """
        with self._lock:
            if not self._connected or self._stat is None:
                # No STAT yet on a fresh connection is normal; HELLO arrives
                # first and the 5 Hz stream starts a moment later.
                return
            silent = time.monotonic() - self._stat.received
            if silent < STAT_STALE_S:
                return
            self._close_socket(f"no STAT for {silent:.1f}s")

    def _retry_stop(self) -> None:
        with self._lock:
            pending = self._pending_stop
            if pending is None:
                return
            seq, mode, tries, due = pending
            if time.monotonic() < due + STOP_RETRY_S:
                return
            if tries + 1 >= STOP_RETRIES:
                self._pending_stop = None
                unacked = True
            else:
                self._pending_stop = (seq, mode, tries + 1, time.monotonic())
                unacked = False
        if unacked:
            self._on_event(f"STOP seq={seq} unacked after {STOP_RETRIES} tries")
            return
        self._send_frame(encode(seq, "STOP", mode))

    # ---------------------------------------------------------------- transport

    def _connect(self) -> None:
        backoff = min(
            RECONNECT_MAX_S,
            RECONNECT_MIN_S * (RECONNECT_FACTOR ** min(self._connect_attempts, 8)),
        )
        self._connect_attempts += 1
        try:
            sock = socket.create_connection(
                (self.host, self.port), timeout=CONNECT_TIMEOUT_S
            )
        except OSError as exc:
            self._on_event(f"connect {self.host}:{self.port} failed: {exc}")
            self._stop_flag.wait(backoff)
            return

        # Without this, Nagle coalesces our 20 Hz writes and injects up to 40 ms
        # of jitter, directly inside the 250 ms watchdog margin.
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        sock.settimeout(0.0)

        with self._lock:
            self._sock = sock
            self._connected = True
            self._connect_attempts = 0
            self._parser.reset()
            # A fresh ARM is required after every reconnect. The Pico enforces
            # this; mirroring it here stops us spraying MV frames that will
            # only ever be NACKed.
            self._armed_wanted = False
            self._vx = self._vy = self._wz = 0
            self._stat = None
            self._sect = None
            self._caps = None
        self._on_event(f"connected to {self.host}:{self.port}")

    def _close_socket(self, why: str) -> None:
        """Caller must hold the lock."""
        if self._sock is not None:
            try:
                # Abortive close: RST now, and DISCARD anything still queued.
                #
                # A plain close() keeps the send buffer and goes on
                # retransmitting it in the background, so a link that heals
                # after an outage flushes minutes-old operator intent into a
                # robot that has stopped being asked for it.
                #
                # SO_LINGER with a zero timeout is what makes "dead" mean dead.
                self._sock.setsockopt(
                    socket.SOL_SOCKET, socket.SO_LINGER,
                    struct.pack("ii", 1, 0),
                )
            except OSError:
                pass
            try:
                self._sock.close()
            except OSError:
                pass
        self._sock = None
        # Sonar readings do not outlive the link that carried them: when the link
        # is declared dead, nothing from it may be delivered. A sector held
        # across a reconnect would be presented with an age measured against a
        # clock on the far side of an outage.
        self._sect = None
        self._caps = None
        if self._connected:
            self._connected = False
            self._on_event(f"disconnected: {why}")

    def _pump_rx(self) -> None:
        with self._lock:
            sock = self._sock
        if sock is None:
            return
        try:
            data = sock.recv(4096)
        except BlockingIOError:
            return
        except OSError as exc:
            if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                return
            with self._lock:
                self._close_socket(str(exc))
            return

        if not data:
            with self._lock:
                self._close_socket("peer closed")
            return

        for frame, err in self._parser.feed(data):
            if err is not None:
                with self._lock:
                    self._dropped += 1
                self._on_event(f"dropped inbound frame: {err.name}")
            else:
                self._handle(frame)

    def _handle(self, f: Frame) -> None:
        if f.verb == "STAT":
            a = f.ints
            with self._lock:
                self._stat = Stat(
                    state=a[0],
                    vbat_mv=a[1],
                    wheels=(a[2], a[3], a[4], a[5]),
                    up_ms=a[6],
                )
        elif f.verb == "ACK":
            with self._lock:
                if self._pending_stop and self._pending_stop[0] == f.argi(0):
                    self._pending_stop = None
        elif f.verb == "NACK":
            seq, code = f.ints
            name = Err(code).name if code in Err._value2member_map_ else str(code)
            self._on_event(f"NACK seq={seq} {name}")
        elif f.verb == "EVT":
            code, detail = f.ints
            name = Err(code).name if code in Err._value2member_map_ else str(code)

            # Retained diagnostics are history, not news. Phrased differently so a
            # replayed trip from ten minutes ago cannot be misread as one that
            # just happened.
            if code == Err.RPT_WDOG_COUNT:
                self._on_event(f"(since boot) {detail} watchdog trip(s)")
            elif code == Err.RPT_WDOG_MS:
                self._on_event(f"(since boot) last trip after {detail} ms of silence")
            elif code == Err.RPT_LAST_FAULT:
                why = Err(detail).name if detail in Err._value2member_map_ else str(detail)
                self._on_event(f"(since boot) last FAULT was {why}")
            else:
                self._on_event(f"EVT {name} detail={detail}")

            if code in (Err.WATCHDOG, Err.BATTERY, Err.ERROR_STORM):
                # The Pico has already braked. Our idea of being armed is now
                # wrong, and quietly resuming would lurch the robot back into
                # motion without the operator asking.
                #
                # BATTERY and ERROR_STORM latch FAULT on the Pico, so a bare
                # ARM will be refused and clearing them needs DISARM first.
                # Dropping `_armed_wanted` is what makes the operator's next
                # ARM land on a SAFE robot.
                with self._lock:
                    self._armed_wanted = False
                    self._vx = self._vy = self._wz = 0
        elif f.verb == "SECT":
            a = f.ints
            with self._lock:
                self._sect = Sect(
                    left_cm=a[0],
                    centre_cm=a[1],
                    right_cm=a[2],
                    left_age_ms=a[3],
                    centre_age_ms=a[4],
                    right_age_ms=a[5],
                    servo_us=a[6],
                )
        elif f.verb == "HELLO":
            # fwver,proto,caps. Tolerate a short or non-numeric HELLO rather than
            # dropping the connection: an older firmware that predates the caps
            # field is a thing to report, not a link fault.
            with self._lock:
                try:
                    self._caps = int(f.args[2])
                except (IndexError, ValueError):
                    self._caps = 0
            self._on_event(f"HELLO {','.join(f.args)}")


def _clamp(v: int, lo: int = -1000, hi: int = 1000) -> int:
    return max(lo, min(hi, int(v)))
