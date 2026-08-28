#!/usr/bin/env python3
"""Tests for the Pi-side RMP link.

    python tests/test_link.py

These run against a fake Pico -- a plain socket server in this file that speaks
RMP back. What that can prove is that the Pi keeps its side of the protocol:
the 100 ms re-assert, STOP retried until acked, and a reconnect starting
disarmed.

What it cannot prove is that the robot stops when this process dies -- nothing
on this side can, because the guarantee does not live here. That is the
hardware kill test.
"""

from __future__ import annotations

import os
import socket
import sys
import threading
import time

sys.path.insert(
    0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "raspberry_pi")
)

from tcp_client.frame import Parser, encode  # noqa: E402
from tcp_client.link import CAP_SECT, RmpLink, Sect  # noqa: E402


class FakePico:
    """Minimal RMP server: records everything received, replies when asked."""

    def __init__(self) -> None:
        self.sock = socket.socket()
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.listen(1)
        self.port = self.sock.getsockname()[1]

        self.frames: list = []
        self.ack_stop = True
        self.conn: socket.socket | None = None
        self._seq = 0
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._t = threading.Thread(target=self._run, daemon=True)
        self._t.start()

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                self.sock.settimeout(0.2)
                conn, _ = self.sock.accept()
            except (socket.timeout, OSError):
                continue
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            with self._lock:
                self.conn = conn
            parser = Parser()
            conn.settimeout(0.1)
            while not self._stop.is_set():
                try:
                    data = conn.recv(4096)
                except socket.timeout:
                    continue
                except OSError:
                    break
                if not data:
                    break
                for frame, err in parser.feed(data):
                    if err is not None:
                        continue
                    with self._lock:
                        self.frames.append(frame)
                    if frame.verb == "STOP" and self.ack_stop:
                        self.send("ACK", frame.seq)
            conn.close()
            with self._lock:
                self.conn = None

    def send(self, verb: str, *args: object) -> None:
        with self._lock:
            conn = self.conn
            seq = self._seq
            self._seq = (self._seq + 1) % 10000
        if conn is None:
            return
        try:
            conn.sendall(encode(seq, verb, *args).encode("ascii"))
        except OSError:
            pass

    def verbs(self) -> list[str]:
        with self._lock:
            return [f.verb for f in self.frames]

    def clear(self) -> None:
        with self._lock:
            self.frames.clear()

    def drop_client(self) -> None:
        with self._lock:
            conn = self.conn
        if conn is not None:
            conn.close()

    def close(self) -> None:
        self._stop.set()
        self.drop_client()
        self.sock.close()
        self._t.join(timeout=1.0)


FAILURES: list[str] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    print(f"  {'ok  ' if ok else 'FAIL'} {name}{'  — ' + detail if detail else ''}")
    if not ok:
        FAILURES.append(name)


def wait_for(pred, timeout: float = 2.0, interval: float = 0.01) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if pred():
            return True
        time.sleep(interval)
    return False


def test_refresh_and_arming(pico: FakePico) -> None:
    print("refresh cadence and the ARM gate")
    link = RmpLink(host="127.0.0.1", port=pico.port)
    link.start()
    try:
        assert wait_for(lambda: link.connected), "never connected"

        # Disarmed: PING, not MV. An MV would be NACKed on every refresh.
        pico.clear()
        time.sleep(0.5)
        v = pico.verbs()
        check("disarmed refresh sends PING", v.count("PING") >= 3 and "MV" not in v,
              f"{len(v)} frames: {sorted(set(v))}")
        check("refresh runs at ~10 Hz", 3 <= v.count("PING") <= 8,
              f"{v.count('PING')} PINGs in 500 ms")

        link.arm()
        pico.clear()
        time.sleep(0.5)
        v = pico.verbs()
        check("armed refresh sends MV", v.count("MV") >= 3, f"{v.count('MV')} MVs")

        # The command is re-asserted unchanged — rule 10. Nothing here changed
        # the velocity, so every MV must carry the same triple.
        with pico._lock:
            mvs = [f.ints for f in pico.frames if f.verb == "MV"]
        check("MV re-asserted unchanged", all(m == [0, 0, 0] for m in mvs), str(mvs[:3]))

        link.set_velocity(400, 0, 0)
        assert wait_for(lambda: any(
            f.verb == "MV" and f.ints == [400, 0, 0] for f in pico.frames))
        check("set_velocity reaches the wire", True)
    finally:
        link.close()


def test_stop_retry(pico: FakePico) -> None:
    print("STOP retransmission")

    pico.ack_stop = True
    link = RmpLink(host="127.0.0.1", port=pico.port)
    link.start()
    try:
        assert wait_for(lambda: link.connected)
        pico.clear()
        link.stop(mode=0)
        time.sleep(0.2)
        stops = [f for f in pico.frames if f.verb == "STOP"]
        check("acked STOP is sent once", len(stops) == 1, f"{len(stops)} sent")
    finally:
        link.close()

    pico.ack_stop = False
    events: list[str] = []
    link = RmpLink(host="127.0.0.1", port=pico.port, on_event=events.append)
    link.start()
    try:
        assert wait_for(lambda: link.connected)
        pico.clear()
        link.stop(mode=0)
        time.sleep(0.3)
        stops = [f for f in pico.frames if f.verb == "STOP"]
        check("unacked STOP is retried 3x total", len(stops) == 3, f"{len(stops)} sent")
        check("all retries carry the same seq",
              len({f.seq for f in stops}) == 1, str([f.seq for f in stops]))
        check("giving up is reported",
              any("unacked" in e for e in events), str(events[-2:]))
    finally:
        link.close()
        pico.ack_stop = True


def test_watchdog_event_disarms(pico: FakePico) -> None:
    print("EVT WATCHDOG drops us back to disarmed")
    link = RmpLink(host="127.0.0.1", port=pico.port)
    link.start()
    try:
        assert wait_for(lambda: link.connected)
        link.arm()
        link.set_velocity(600, 0, 0)
        assert wait_for(lambda: any(f.verb == "MV" for f in pico.frames))

        pico.send("EVT", 6, 400)  # code 6 = watchdog expired
        time.sleep(0.3)
        pico.clear()
        time.sleep(0.3)
        v = pico.verbs()
        check("stops sending MV after a watchdog EVT", "MV" not in v, str(sorted(set(v))))
        check("falls back to PING", "PING" in v)
    finally:
        link.close()


def test_latching_faults_disarm(pico: FakePico) -> None:
    print("EVT BATTERY / ERROR_STORM also disarm")
    # These two latch FAULT on the Pico, so unlike a watchdog trip a bare ARM is
    # refused. The Pi must stop asserting MV, or the operator's DISARM+ARM
    # would be racing our re-assert thread.
    for code, name in ((7, "BATTERY"), (8, "ERROR_STORM")):
        link = RmpLink(host="127.0.0.1", port=pico.port)
        link.start()
        try:
            assert wait_for(lambda: link.connected)
            link.arm()
            link.set_velocity(600, 0, 0)
            assert wait_for(lambda: any(f.verb == "MV" for f in pico.frames))

            pico.send("EVT", code, 6100)
            time.sleep(0.3)
            pico.clear()
            time.sleep(0.3)
            v = pico.verbs()
            check(f"EVT {name} stops MV", "MV" not in v, str(sorted(set(v))))
        finally:
            link.close()
            pico.clear()


def test_stale_stat_forces_reconnect(pico: FakePico) -> None:
    print("a silent Pico is a dead link, even with no socket error")
    # The case this exists for: a blackhole route kills the connection in both
    # directions and neither side sees an error, so the console reports "[up]"
    # against a STAT tens of seconds old.
    events: list[str] = []
    link = RmpLink(host="127.0.0.1", port=pico.port, on_event=events.append)
    link.start()
    try:
        assert wait_for(lambda: link.connected)

        # One STAT, then silence. Without it _stat is None and the check
        # correctly abstains — a fresh connection has not heard STAT yet.
        pico.send("STAT", 1, 0, 0, 0, 0, 0, 1234)
        assert wait_for(lambda: link.stat is not None)

        check("stays up while STAT is fresh", link.connected)

        assert wait_for(
            lambda: any("no STAT for" in e for e in events), timeout=4.0
        ), f"never noticed the silence: {events}"
        check("drops the link when STAT goes stale",
              any("no STAT for" in e for e in events), str(events[-2:]))
        check("reconnects on its own",
              wait_for(lambda: sum("connected to" in e for e in events) >= 2,
                       timeout=6.0), str(events[-2:]))
    finally:
        link.close()


def test_reconnect_starts_disarmed(pico: FakePico) -> None:
    print("reconnect requires a fresh ARM")
    # Counted through events rather than by watching `connected` go False: over
    # loopback the reconnect can complete inside a single poll interval, so
    # sampling the flag is a race. The event log is not.
    events: list[str] = []
    link = RmpLink(host="127.0.0.1", port=pico.port, on_event=events.append)
    link.start()
    try:
        assert wait_for(lambda: link.connected)
        link.arm()
        link.set_velocity(500, 0, 0)
        assert wait_for(lambda: any(f.verb == "MV" for f in pico.frames))

        pico.drop_client()
        assert wait_for(
            lambda: sum("connected to" in e for e in events) >= 2, timeout=6.0
        ), f"never reconnected: {events}"
        check("noticed the drop", any("disconnected" in e for e in events), str(events))

        pico.clear()
        time.sleep(0.4)
        v = pico.verbs()
        check("no MV until re-armed", "MV" not in v, str(sorted(set(v))))
        check("link is alive again", "PING" in v)
    finally:
        link.close()


def test_sect_decode(pico: FakePico) -> None:
    print("SECT decoding and the unknown-is-not-clear rule")
    link = RmpLink(host="127.0.0.1", port=pico.port)
    link.start()
    try:
        assert wait_for(lambda: link.connected), "never connected"

        # l=80 fresh, c=40 fresh, r=NO_ECHO fresh.
        pico.send("SECT", 80, 40, -1, 10, 20, 30, 1500)
        check("SECT arrives", wait_for(lambda: link.sect is not None))
        sect = link.sect
        assert sect is not None
        check("left decoded", sect.clearance("l") == 80, str(sect.clearance("l")))
        check("centre decoded", sect.clearance("c") == 40, str(sect.clearance("c")))
        check("servo is microseconds", sect.servo_us == 1500, str(sect.servo_us))

        # The trap this accessor exists for. NO_ECHO is -1, numerically smaller
        # than every real distance, so a caller comparing raw fields would
        # pick the sector that saw NOTHING as the freest way out.
        check("NO_ECHO is unknown, not far", sect.clearance("r") is None,
              str(sect.clearance("r")))
        check("NO_ECHO is excluded from usable", "r" not in sect.usable,
              str(sect.usable))

        # A stale sector is unknown too — this is the normal CLEAR-mode case,
        # where the head parks at centre and the sides age out on purpose.
        pico.send("SECT", 80, 40, 120, 5000, 20, 900, 1500)
        check("stale sides rejected",
              wait_for(lambda: link.sect is not None
                       and link.sect.clearance("l") is None
                       and link.sect.clearance("r") is None))
        check("fresh centre survives with stale sides",
              link.sect.clearance("c") == 40, str(link.sect.clearance("c")))

        # AGE_NEVER must not read as the freshest thing in the frame. Age 0 on
        # the wire means "measured this millisecond"; -1 means "never
        # measured".
        pico.send("SECT", 80, 40, 120, -1, 0, 30, 1500)
        check("never-measured is unknown",
              wait_for(lambda: link.sect is not None
                       and link.sect.age_ms("l") is None
                       and link.sect.clearance("l") is None))
        check("age 0 is fresh, not never", link.sect.clearance("c") == 40,
              str(link.sect.clearance("c")))

        # Wire age is measured on the Pico at build time; sitting here adds to it.
        # A sector 790 ms old on arrival must age out shortly afterwards.
        pico.send("SECT", 700, 40, 700, 790, 0, 790, 1500)
        check("near-limit sector starts usable",
              wait_for(lambda: link.sect is not None
                       and link.sect.clearance("l") == 700))
        time.sleep(0.15)
        check("local elapsed time ages it out", link.sect.clearance("l") is None,
              str(link.sect.age_ms("l")))
    finally:
        link.close()


def test_hello_caps(pico: FakePico) -> None:
    print("HELLO caps tells the Pi whether SECT is coming at all")
    link = RmpLink(host="127.0.0.1", port=pico.port)
    link.start()
    try:
        assert wait_for(lambda: link.connected), "never connected"
        check("caps unknown before HELLO", link.has_scanner is None,
              str(link.has_scanner))

        pico.send("HELLO", "with-scanner", 1, CAP_SECT)
        check("scanner advertised", wait_for(lambda: link.has_scanner is True))
    finally:
        link.close()

    link = RmpLink(host="127.0.0.1", port=pico.port)
    link.start()
    try:
        assert wait_for(lambda: link.connected), "never connected"
        pico.send("HELLO", "no-scanner", 1, 0)
        check("no scanner reported as False",
              wait_for(lambda: link.has_scanner is False))
        # False and None must stay distinct: one says "run without avoidance",
        # the other says "wait, HELLO has not landed".
        check("False is not None", link.has_scanner is not None)
    finally:
        link.close()


def test_sect_does_not_outlive_the_link(pico: FakePico) -> None:
    print("sonar readings do not survive a reconnect")
    events: list[str] = []
    link = RmpLink(host="127.0.0.1", port=pico.port, on_event=events.append)
    link.start()
    try:
        assert wait_for(lambda: link.connected), "never connected"
        pico.send("SECT", 80, 40, 120, 10, 20, 30, 1500)
        check("SECT held while up", wait_for(lambda: link.sect is not None))

        # Assert on the EVENT, not on `link.connected` going False. Reconnect
        # backoff starts at 250 ms and the fake Pico re-accepts immediately, so
        # the disconnected state can come and go between two 10 ms polls. The
        # event log is durable.
        pico.drop_client()
        check("noticed the drop",
              wait_for(lambda: any("disconnected" in e for e in events), timeout=3.0),
              str(events))
        # A sector carried across an outage would be presented with an age
        # measured against a clock on the far side of it.
        # Holds whether or not the link has already re-established itself:
        # _close_socket clears them on the way down and _connect clears them
        # again on the way up, so there is no window where a stale sector is
        # visible.
        check("SECT cleared on disconnect", link.sect is None, str(link.sect))
        check("caps cleared on disconnect", link.has_scanner is None,
              str(link.has_scanner))
    finally:
        link.close()


def test_threshold_cfg(pico: FakePico) -> None:
    print("CFG,STOPCM / CFG,CAUTCM reach the wire")
    link = RmpLink(host="127.0.0.1", port=pico.port)
    link.start()
    try:
        assert wait_for(lambda: link.connected), "never connected"
        pico.clear()
        link.set_caution_cm(90)
        link.set_stop_cm(70)
        check("both CFGs sent", wait_for(lambda: pico.verbs().count("CFG") >= 2),
              str(pico.verbs()))

        cfgs = [f for f in pico.frames if f.verb == "CFG"]
        keys = [f.args[0] for f in cfgs]
        check("keys are STOPCM/CAUTCM", keys == ["CAUTCM", "STOPCM"], str(keys))
        # Order matters: raising both thresholds must send CAUTCM first, because
        # the intermediate pair (70, 60) leaves no CAUTION band and the Pico
        # refuses it. Validation itself lives on the firmware and is checked
        # by rmp_selftest on-device.
        check("values carried", [f.argi(1) for f in cfgs] == [90, 70],
              str([f.argi(1) for f in cfgs]))
    finally:
        link.close()


def main() -> int:
    pico = FakePico()
    try:
        test_refresh_and_arming(pico)
        test_stop_retry(pico)
        test_watchdog_event_disarms(pico)
        test_latching_faults_disarm(pico)
        test_stale_stat_forces_reconnect(pico)
        test_reconnect_starts_disarmed(pico)
        test_sect_decode(pico)
        test_hello_caps(pico)
        test_sect_does_not_outlive_the_link(pico)
        test_threshold_cfg(pico)
    finally:
        pico.close()

    print()
    if FAILURES:
        print(f"{len(FAILURES)} FAILED: {', '.join(FAILURES)}")
        return 1
    print("all link tests passed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
