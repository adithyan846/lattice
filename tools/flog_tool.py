#!/usr/bin/env python3
"""Read the ARIES's on-board flight logs over its USB cable (format: app/src/flog.h).

  flog_tool.py check                    is the flash layout what the logger expects? (read-only)
  flog_tool.py list                     logs on the board and free time
  flog_tool.py download [-o DIR]        every log: .csv, _events.csv and the raw .flog
  flog_tool.py download --log 3         one log
  flog_tool.py decode FILE.flog ...     raw file -> CSV again, no board needed
  flog_tool.py erase                    erase ALL logs (asks first; the board refuses while armed)

Options: --port /dev/ttyUSB0            Close the tuner app and picocom first.
Refuses to talk to an armed board.  Only `erase` changes anything on it.
"""

import argparse
import csv
import os
import struct
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "tuner"))
import tune_proto as tp  # noqa: E402

FLASH_SIZE = 0x200000
FW_HEADER, FW_START = 0x040000, 0x040080
LOG_START, LOG_END = 0x080000, 0x1FE000
SECTOR, PAGE, HEADER, RECORD = 4096, 256, 16, 40
MAGIC = 0x314C
RATE_HZ = 50
FLOG_ERASE = 0x92
READ_MAX = 48           # tune_link.h, FLASH_READ
WINDOW = 3              # requests on the way at once; the board queues 160 bytes of replies

COLUMNS = ["time_s", "mode", "airborne", "alt_hold", "rc_link", "baro_ok", "imu_ok",
           "gyro_x_dps", "gyro_y_dps", "gyro_z_dps", "accel_x_mg", "accel_y_mg", "accel_z_mg",
           "roll_deg", "pitch_deg", "heading_deg",
           "stick_roll_us", "stick_pitch_us", "stick_throttle_us", "stick_yaw_us",
           "motor1_us", "motor2_us", "motor3_us", "motor4_us",
           "altitude_m", "battery_v", "events"]


# ---------------------------------------------------------------- decoding

def page_header(page):
    """(log number, page number, time ms, altitude cm), or None if not a good header."""
    magic, log, number, ms, alt, crc = struct.unpack_from("<HHHIiH", page)
    if magic != MAGIC or crc != tp.crc16(page[:14]):
        return None
    return log, number, ms, alt


def decode_sample(rec, page_ms, page_alt):
    mode, dt, *v = struct.unpack_from("<BH3h3h2hH", rec, 1)
    p = rec[22:34]
    us = []
    for i in range(0, 12, 3):
        us += [p[i] | (p[i + 1] & 15) << 8, p[i + 1] >> 4 | p[i + 2] << 4]
    alt, battery = struct.unpack_from("<hH", rec, 34)
    ms = page_ms + dt
    state = mode & 7
    row = [f"{ms / 1000:.3f}", tp.STATES[state] if state < len(tp.STATES) else state]
    row += [mode >> b & 1 for b in range(3, 8)]
    row += [f"{x / 10:.1f}" for x in v[0:3]] + v[3:6] + [f"{x / 100:.2f}" for x in v[6:8]]
    row += ["" if v[8] == 0xFFFF else f"{v[8] / 100:.2f}"] + us
    row += [f"{(page_alt + alt) / 100:.2f}", "" if battery == 0xFFFF else f"{battery / 1000:.3f}"]
    return ms, row


def decode_log(data):
    """Raw pages of one log -> (samples [(ms, row)], events, damaged records and pages)."""
    samples, events, damaged = [], [], 0
    for off in range(0, len(data) - PAGE + 1, PAGE):
        page = data[off:off + PAGE]
        if page == b"\xff" * PAGE:
            continue
        head = page_header(page)
        if head is None:
            damaged += 1
            continue
        for r in range(HEADER, PAGE, RECORD):
            rec = page[r:r + RECORD]
            if rec == b"\xff" * RECORD:
                continue
            kind = rec[0]
            if struct.unpack_from("<H", rec, 38)[0] != tp.crc16(rec[:38]) or kind not in (0x53, 0x45):
                damaged += 1
            elif kind == 0x53:
                samples.append(decode_sample(rec, head[2], head[3]))
            else:
                for i in range(min(rec[1], 3)):
                    ms, code, sev, aux, value = struct.unpack_from("<IBBHi", rec, 2 + 12 * i)
                    events.append(tp.Event(ms, 0, sev, code, aux, value))
    return samples, events, damaged


def event_text(e):
    detail = e.detail()
    return f"{e.title}: {detail}" if detail else e.title


def write_csv(base, data):
    """base.csv (an event stands in the first sample at or after it) and base_events.csv."""
    samples, events, damaged = decode_log(data)
    pending = sorted(events, key=lambda e: e.time_ms)
    with open(base + ".csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(COLUMNS)
        for n, (ms, row) in enumerate(samples):
            last = n == len(samples) - 1
            now = [e for e in pending if e.time_ms <= ms or last]
            pending = pending[len(now):]
            w.writerow(row + ["; ".join(map(event_text, now))])
    with open(base + "_events.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["time_s", "severity", "event", "detail", "code", "aux", "value"])
        for e in events:
            w.writerow([f"{e.time_ms / 1000:.3f}", e.level, e.title, e.detail(), e.code, e.aux, e.value])
    return samples, events, damaged


# ---------------------------------------------------------------- the board

class Board:
    def __init__(self, link):
        self.link = link
        self.buf = bytearray()

    def frames(self):
        """Frames that arrived: [(type, payload)]."""
        ser = getattr(self.link, "ser", None)       # do not wait for a full buffer
        self.buf += ser.read(max(1, ser.in_waiting)) if ser else self.link.recv()
        out = []
        while True:
            i = self.buf.find(tp.SYNC)
            if i < 0:
                del self.buf[:-1]
                return out
            del self.buf[:i]
            if len(self.buf) < 6 or len(self.buf) < 6 + self.buf[3]:
                if len(self.buf) >= 4 and self.buf[3] > tp.MAX_PAYLOAD:
                    del self.buf[:2]
                    continue
                return out
            n = self.buf[3]
            body = bytes(self.buf[2:4 + n])
            if n > tp.MAX_PAYLOAD or struct.unpack_from("<H", self.buf, 4 + n)[0] != tp.crc16(body):
                del self.buf[:2]
                continue
            del self.buf[:6 + n]
            out.append((body[0], body[2:]))

    def ask(self, frame, want, tries=4, timeout=0.5):
        """Send until a frame arrives for which want(type, payload) is true."""
        for _ in range(tries):
            self.link.send(frame)
            end = time.monotonic() + timeout
            while time.monotonic() < end:
                for t, p in self.frames():
                    if want(t, p):
                        return p
        return None

    def require_disarmed(self):
        p = self.ask(tp.cmd_ping(), lambda t, p: t == tp.HEARTBEAT)
        if p is None:
            sys.exit("no heartbeat from the board")
        if p[2] & 1:
            sys.exit("the board is ARMED: disarm it first")

    def flash_id(self):
        p = self.ask(tp.encode(tp.FLASH_INFO), lambda t, p: t == tp.FLASH_INFO_R and len(p) >= 8)
        if p is None:
            sys.exit("the board does not answer flash questions")
        return p[1:4], struct.unpack_from("<I", p, 4)[0]

    def read_many(self, wanted, progress=None):
        """wanted: [(address, length <= 48)] -> {address: bytes}.  Lost replies are asked again."""
        todo, flying, got = list(reversed(wanted)), {}, {}
        sizes, tries = dict(wanted), {}
        while todo or flying:
            now = time.monotonic()
            for a in [a for a, t in flying.items() if now - t > 0.3]:
                del flying[a]
                todo.append((a, sizes[a]))
            while todo and len(flying) < WINDOW:
                a, n = todo.pop()
                tries[a] = tries.get(a, 0) + 1
                if tries[a] > 20:
                    raise IOError(f"no answer for flash address 0x{a:06X}")
                self.link.send(tp.encode(tp.FLASH_READ, struct.pack("<IB", a, n)))
                flying[a] = now
            for t, p in self.frames():
                if t == tp.HEARTBEAT and len(p) > 2 and p[2] & 1:
                    raise IOError("the board was armed: stopped")
                if t != tp.FLASH_DATA or len(p) < 6:
                    continue
                a, ret, n = struct.unpack_from("<IbB", p)
                if a in flying and ret == 0 and n == sizes[a] and len(p) == 6 + n:
                    # Answers come in order: requests sent before this one were lost.
                    for lost in list(flying)[:list(flying).index(a)]:
                        del flying[lost]
                        todo.append((lost, sizes[lost]))
                    del flying[a]
                    got[a] = p[6:]
                    if progress:
                        progress(len(got), len(wanted))
        return got

    def read(self, start, length, progress=None):
        wanted = [(a, min(READ_MAX, start + length - a)) for a in range(start, start + length, READ_MAX)]
        got = self.read_many(wanted, progress)
        return b"".join(got[a] for a, _ in wanted)

    def logs(self):
        """([(log number, first address, end address)], free bytes, sectors that are not logs)."""
        sectors = range(LOG_START, LOG_END, SECTOR)
        heads = self.read_many([(a, HEADER) for a in sectors])
        logs, foreign, end = [], 0, LOG_START
        for a in sectors:
            if heads[a] == b"\xff" * HEADER:
                continue
            end = a + SECTOR
            h = page_header(heads[a])
            if h is None:
                foreign += 1
            elif h[1] == 0 or not logs or logs[-1][0] != h[0]:
                logs.append([h[0], a, end])
            else:
                logs[-1][2] = end
        return logs, LOG_END - end, foreign


def show_progress(done, total):
    if done % 64 == 0 or done == total:
        print(f"\r  {100 * done // total:3d} %", end="" if done < total else "\n", flush=True)


def minutes(size):
    return size / PAGE * 6 / RATE_HZ / 60


# ---------------------------------------------------------------- commands

def cmd_check(board, args):
    ident, size = board.flash_id()
    ok = ident == b"\x1f\x86\x01" and size == FLASH_SIZE
    print(f"flash chip ID {ident.hex(' ')}, {size // 1024} KB: "
          + ("AT25SF161, 2 MB, ok" if ok else "NOT the expected chip"))

    (length,) = struct.unpack("<I", board.read(FW_HEADER, 4))
    if 0 < length <= LOG_START - FW_START:
        print(f"firmware 0x{FW_START:06X}-0x{FW_START + length - 1:06X} ({length} bytes): below the log area, ok")
    else:
        ok = False
        print(f"upload header at 0x{FW_HEADER:06X} says {length} bytes: NOT understood")
    if args.bin:
        with open(args.bin, "rb") as f:
            image = f.read()
        print("  comparing it with", args.bin)
        same = board.read(FW_START, len(image), show_progress) == image
        ok = ok and same
        print("  the same, byte for byte" if same else "  DIFFERENT (another build on the board?)")

    logs, free, foreign = board.logs()
    print(f"log area 0x{LOG_START:06X}-0x{LOG_END - 1:06X}: {len(logs)} logs, "
          f"{foreign} sectors with other data, {free // SECTOR} sectors free after them")
    if foreign:
        ok = False
        print("  other data is there: find out what it is before you erase it")
    print("RESULT:", "as expected" if ok else "NOT as expected - do not use the logger yet")
    return 0 if ok else 1


def cmd_list(board, args):
    logs, free, foreign = board.logs()
    for number, start, end in logs:
        print(f"  log {number}: up to {minutes(end - start) * 60:.0f} s, {(end - start) // 1024} KB")
    if foreign:
        print(f"  {foreign} sectors that are not logs")
    print(f"free: {minutes(free):.1f} of {minutes(LOG_END - LOG_START):.1f} minutes")
    return 0


def cmd_download(board, args):
    logs, _, _ = board.logs()
    if args.log is not None:
        logs = [x for x in logs if x[0] == args.log]
    if not logs:
        print("no such log" if args.log is not None else "no logs on the board")
        return 1
    folder = args.out or time.strftime("flog_%Y%m%d_%H%M%S")
    os.makedirs(folder, exist_ok=True)
    for number, start, end in logs:
        base = os.path.join(folder, f"log{number:03d}")
        if os.path.exists(base + ".flog"):
            sys.exit(f"{base}.flog exists already: choose another folder with -o")
        print(f"log {number}, {(end - start) // 1024} KB")
        data = board.read(start, end - start, show_progress)
        with open(base + ".flog", "wb") as f:
            f.write(data)
        report(base, data)
    return 0


def report(base, data):
    samples, events, damaged = write_csv(base, data)
    seconds = (samples[-1][0] - samples[0][0]) / 1000 if samples else 0
    print(f"  {base}.csv: {len(samples)} samples, {seconds:.1f} s, {len(events)} events"
          + (f", {damaged} damaged records left out" if damaged else ""))


def cmd_erase(board, args):
    logs, free, _ = board.logs()
    if free == LOG_END - LOG_START:
        print("nothing to erase")
        return 0
    print(f"This erases ALL {len(logs)} logs on the board. Download them first.")
    if input("Type ERASE to go on: ").strip() != "ERASE":
        print("nothing erased")
        return 1
    p = board.ask(tp.encode(FLOG_ERASE), lambda t, p: t == tp.ACK and p[0] == FLOG_ERASE, tries=1, timeout=2)
    if p is None:
        sys.exit("no answer: this firmware has no erase command (see notes/agents/NOTE_flog.md)")
    if p[1] != 0:
        sys.exit("refused: " + tp.ACK_STATUS.get(p[1], f"status {p[1]}"))
    print("erasing, about 40 s: keep the board powered and disarmed")
    end = time.monotonic() + 180
    while time.monotonic() < end:
        time.sleep(2)
        # One short read: each waits for the sector being erased.  The first
        # sector is erased last.
        if board.read(LOG_START, HEADER) != b"\xff" * HEADER:
            continue
        logs, free, foreign = board.logs()
        if free == LOG_END - LOG_START:
            print("done")
            return 0
    print("NOT finished. Was it armed or recording? Try again.")
    return 1


def main(argv=None, link=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="/dev/ttyUSB0")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("check").add_argument("--bin", help="also compare the firmware with this file")
    sub.add_parser("list")
    d = sub.add_parser("download")
    d.add_argument("-o", "--out")
    d.add_argument("--log", type=int)
    sub.add_parser("decode").add_argument("files", nargs="+")
    sub.add_parser("erase")
    args = ap.parse_args(argv)

    if args.cmd == "decode":
        for name in args.files:
            with open(name, "rb") as f:
                report(os.path.splitext(name)[0], f.read())
        return 0

    board = Board(link or tp.open_serial_auto(args.port))
    try:
        board.require_disarmed()
        return {"check": cmd_check, "list": cmd_list, "download": cmd_download, "erase": cmd_erase}[args.cmd](board, args)
    except IOError as e:
        print("\nerror:", e)
        return 1
    finally:
        board.link.close()


if __name__ == "__main__":
    sys.exit(main())
