#!/usr/bin/env python3
"""Bench test for the PID tuner link (no GUI).

  tune_cli.py PORT list                 all parameters
  tune_cli.py PORT get NAME
  tune_cli.py PORT set NAME VALUE       e.g. set RATE_ROLL_D 0.000045
  tune_cli.py PORT reset                all parameters to defaults (disarmed)
  tune_cli.py PORT level                level calibration (disarmed, still, level)
  tune_cli.py PORT watch [HZ]           heartbeat + sample rate/loss, Ctrl-C to stop
  tune_cli.py PORT export               parameters as C #defines

PORT is a serial port - the ARIES's own USB (/dev/ttyUSB0, 115200 baud, max
100 Hz) or the ESP32 in pass-through mode (250000 baud; detected automatically)
- or 'udp' for the ESP32 Wi-Fi bridge.
"""

import sys
import time

import tune_proto as tp


class Board:
    def __init__(self, target):
        self.link = tp.open_link(target)
        self.parser = tp.Parser()

    def poll(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            data = self.link.recv()
            if data:
                yield from self.parser.feed(data)

    def wait_heartbeat(self, timeout=3.0):
        # UDP: the ESP32 address is learnt from its first datagram.
        for m in self.poll(timeout):
            if isinstance(m, tp.Heartbeat):
                return m
        sys.exit("no heartbeat from the board (wiring, baud 250000, firmware?)")

    def request(self, frame, want, timeout=1.0, tries=3):
        """Send and wait for messages; retries because UDP may drop."""
        for _ in range(tries):
            self.link.send(frame)
            got = [m for m in self.poll(timeout) if want(m)]
            if got:
                return got
        return []

    def params(self):
        self.link.send(tp.cmd_param_list())
        found = {}
        count = None
        for m in self.poll(3.0):
            if isinstance(m, tp.Param):
                found[m.id] = m
                count = m.count
                if len(found) == count:
                    break
        # fill gaps one by one
        for pid in range(count or 0):
            if pid not in found:
                r = self.request(tp.cmd_param_get(pid), lambda m, i=pid: isinstance(m, tp.Param) and m.id == i)
                if r:
                    found[pid] = r[0]
        if not found or len(found) != count:
            sys.exit(f"parameter list incomplete ({len(found)}/{count})")
        return [found[i] for i in sorted(found)]

    def by_name(self, name):
        for p in self.params():
            if p.name.upper() == name.upper():
                return p
        sys.exit(f"no parameter {name}")


def show(p):
    mark = "" if p.armed_ok else "  (disarmed only)"
    dflt = "" if p.raw == p.raw_default else f"   default {p.fmt(p.raw_default)}"
    print(f"{p.id:3} {p.name:16} {p.fmt():>12}   [{p.fmt(p.raw_min)} .. {p.fmt(p.raw_max)}]{dflt}{mark}")


def main(argv):
    if len(argv) < 3:
        sys.exit(__doc__)
    b = Board(argv[1])
    cmd = argv[2]
    hb = b.wait_heartbeat()
    print(f"board: {hb.state}, proto {hb.proto}, {hb.param_count} params, up {hb.uptime_ms / 1000:.0f} s")

    if cmd == "list":
        for p in b.params():
            show(p)

    elif cmd == "get":
        show(b.by_name(argv[3]))

    elif cmd == "set":
        p = b.by_name(argv[3])
        raw = p.to_raw(float(argv[4]))
        got = b.request(tp.cmd_param_set(p.id, raw),
                        lambda m: (isinstance(m, tp.Ack) and m.cmd == tp.PARAM_SET) or
                                  (isinstance(m, tp.Param) and m.id == p.id))
        acks = [m for m in got if isinstance(m, tp.Ack)]
        vals = [m for m in got if isinstance(m, tp.Param)]
        if acks and not acks[0].ok:
            print(f"refused: {acks[0].reason()}")
        if vals:
            show(vals[-1])
            if vals[-1].raw != raw:
                print(f"note: asked {p.fmt(raw)}, board uses {vals[-1].fmt()} (clamped or refused)")
        if not got:
            sys.exit("no reply")

    elif cmd == "reset":
        got = b.request(tp.cmd_param_reset(), lambda m: isinstance(m, tp.Ack) and m.cmd == tp.PARAM_RESET)
        print(got[0].reason() if got else "no reply")

    elif cmd == "level":
        got = b.request(tp.cmd_level_cal(), lambda m: isinstance(m, tp.Ack) and m.cmd == tp.LEVEL_CAL)
        if not got or not got[0].ok:
            sys.exit(f"refused: {tp.LEVEL_STATUS.get(got[0].status, '?') if got else 'no reply'}")
        print("calibrating, keep still...")
        res = [m for m in b.poll(3.0) if isinstance(m, (tp.Ack, tp.Param))]
        done = [m for m in res if isinstance(m, tp.Ack) and m.cmd == tp.LEVEL_CAL and m.id == 1]
        print("result:", tp.LEVEL_STATUS.get(done[0].status, "?") if done else "no result")
        for m in res:
            if isinstance(m, tp.Param):
                show(m)

    elif cmd == "export":
        for p in b.params():
            print(f"/* {p.name:16} */ {p.fmt()}")

    elif cmd == "watch":
        hz = int(argv[3]) if len(argv) > 3 else 100
        b.request(tp.cmd_stream(hz), lambda m: isinstance(m, tp.Ack) and m.cmd == tp.STREAM)
        last_ping = 0.0
        n = lost = 0
        prev = None
        t0 = time.monotonic()
        try:
            while True:
                if time.monotonic() - last_ping > 1.0:
                    b.link.send(tp.cmd_ping())          # keeps the stream alive
                    last_ping = time.monotonic()
                for m in b.poll(0.05):
                    if isinstance(m, tp.Sample):
                        if prev is not None:
                            step = (m.count - prev) & 0xFFFFFFFF
                            lost += max(0, step // (500 // hz) - 1)
                        prev = m.count
                        n += 1
                        last = m
                    elif isinstance(m, tp.Heartbeat):
                        dt = time.monotonic() - t0
                        rate = n / dt if dt > 0 else 0
                        s = f"{m.state:9} {'ARMED' if m.armed else 'safe '} " \
                            f"samples {rate:6.1f}/s lost {lost:5} drop(board) {m.tx_dropped:5} " \
                            f"badcrc pc/board {b.parser.bad_crc}/{m.rx_bad} " \
                            f"tick max {m.tick_us_max:5} us late max {m.late_us_max:5} us"
                        if n:
                            s += f" | roll sp {last.rate_sp[0]:7.1f} gyro {last.gyro[0]:7.1f} dps"
                        print(s)
        except KeyboardInterrupt:
            b.link.send(tp.cmd_stream(0))

    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    main(sys.argv)
