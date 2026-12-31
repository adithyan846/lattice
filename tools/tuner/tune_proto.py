"""Lattice PID tuner link: frame encoding/decoding (see app/src/tune_link.h).

Shared by tune_cli.py and the tuner app.  Transports:
  - serial: the ARIES's own USB port (UART0, 115200 baud, max 100 Hz), or the
    ESP32 in USB pass-through mode / a USB-TTL adapter on UART2 (250000 baud).
    The speed is detected by pinging the board.
  - UDP: the ESP32 Wi-Fi bridge.
"""

import json
import os
import socket
import struct
import time
import urllib.error
import urllib.request
from dataclasses import dataclass, field

SYNC = b"\xA5\x5A"
MAX_PAYLOAD = 64
ESP_NAME = "lattice-drone.local"   # the ESP32 on your Wi-Fi / phone hotspot (mDNS)
ESP_AP_IP = "192.168.4.1"          # the ESP32's own network "Lattice-Drone" (fallback)
ESP_IP = os.environ.get("LATTICE_ESP_IP", "")   # set to force one address
ESP_UDP_PORT = 14561
ESP_HTTP_PORT = int(os.environ.get("LATTICE_ESP_HTTP_PORT", "80"))
APP_UDP_PORT = 14560
LOGINFO = 0x40         # written into log files by the ESP32 logger
LOGINFO_KINDS = {1: "session start", 2: "flight start", 3: "flight end", 4: "ESP32 restarted",
                 5: "oldest log deleted (storage low)", 6: "log storage full"}
BAUD = 250000          # UART2 (ESP32 bridge)
USB_BAUD = 115200      # ARIES USB (UART0), shared with the console
USB_MAX_HZ = 100

HEARTBEAT, SAMPLE, EVENT, TEXT, PARAM, ACK = 0x01, 0x02, 0x03, 0x04, 0x10, 0x11
PROTO_VERSION = 3
PING, PARAM_LIST, PARAM_GET, PARAM_SET, STREAM, PARAM_RESET = 0x81, 0x82, 0x83, 0x84, 0x85, 0x86
LEVEL_CAL = 0x87
PARAM_SAVE, PARAM_LOAD, PARAM_ERASE, STORE_GET, EVENTS_GET = 0x88, 0x89, 0x8A, 0x8B, 0x8C
FLASH_INFO, FLASH_READ = 0x90, 0x91
STORE_STATUS, FLASH_INFO_R, FLASH_DATA = 0x22, 0x20, 0x21

STATES = ["BOOT", "CALIBRATING", "DISARMED", "ARMED", "FAILSAFE", "NOT_SAFE", "STARTING"]
STARTUP_STEPS = {1: "ESC outputs", 2: "IMU", 3: "Barometer", 4: "Receiver", 5: "Stick test",
                 6: "Motor test (optional)", 7: "finished"}
SELFTEST_ITEMS = {1: "ESC outputs", 2: "IMU", 3: "Barometer", 4: "Receiver", 5: "Stick test", 6: "Motor test"}
SELFTEST_RESULT = {0: "skipped", 1: "PASS", 2: "WARN", 3: "FAIL"}
ACK_STATUS = {0: "ok", 1: "unknown param", 2: "disarm first",
              3: "armed: raise at most 2x, not from 0",
              4: "board is NOT SAFE (self-test failed), flight control not running",
              9: "nothing saved on the board yet",
              10: "board flash write/verify failed",
              11: "board is still running its start-up checks - wait for them to finish",
              0xFF: "bad value"}
LEVEL_STATUS = {0: "done", 2: "disarm first", 4: ACK_STATUS[4],
                5: "the drone moved - keep it still", 6: "tilted more than 10° - not a level surface",
                7: "IMU not ready", 8: "stopped: the drone was armed",
                12: "roll/pitch estimate not settled - keep still 10 s, then try again",
                13: "accelerometer not near 1 g - keep still; if it stays, check the IMU"}
SELFTEST_FAILS = [(0x01, "ESC"), (0x02, "IMU"), (0x04, "Barometer"), (0x08, "Receiver")]
PARAM_F_ARMED_OK = 0x01


def crc16(data: bytes) -> int:
    """CRC-16/CCITT-FALSE."""
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def encode(ftype: int, payload: bytes = b"") -> bytes:
    body = bytes([ftype, len(payload)]) + payload
    return SYNC + body + struct.pack("<H", crc16(body))


# ---------------------------------------------------------------- commands

def cmd_ping():                    return encode(PING)
def cmd_param_list():              return encode(PARAM_LIST)
def cmd_param_get(pid):            return encode(PARAM_GET, struct.pack("<H", pid))
def cmd_param_set(pid, value):     return encode(PARAM_SET, struct.pack("<Hi", pid, value))
def cmd_stream(hz):                return encode(STREAM, struct.pack("<H", hz))
def cmd_param_reset():             return encode(PARAM_RESET)
def cmd_level_cal():               return encode(LEVEL_CAL)
def cmd_param_save():              return encode(PARAM_SAVE)
def cmd_param_load():              return encode(PARAM_LOAD)
def cmd_param_erase():             return encode(PARAM_ERASE)
def cmd_store_get():               return encode(STORE_GET)
def cmd_events_get(from_seq=1):    return encode(EVENTS_GET, struct.pack("<H", from_seq))


# ---------------------------------------------------------------- messages

@dataclass
class Heartbeat:
    proto: int
    state: str
    armed: bool
    imu_ok: bool
    rc_link: bool
    baro_ok: bool
    uptime_ms: int
    stream_hz: int
    param_count: int
    tick_us_max: int
    late_us_max: int
    tx_dropped: int
    rx_bad: int
    fails: tuple = ()        # self-test items that FAILed (NOT_SAFE)
    events_latest: int = 0   # newest event sequence number on the board
    airborne: bool = False   # armed and I-term released (past takeoff throttle)
    leveling: bool = False   # level calibration running
    startup_step: int = 0    # self-test check running (STARTUP_STEPS), 7 = finished
    alt_hold: bool = False   # altitude hold engaged

    @property
    def not_safe(self):
        return self.state == "NOT_SAFE"

    @property
    def starting(self):
        return self.state == "STARTING"

    @property
    def step_text(self):
        return STARTUP_STEPS.get(self.startup_step, "starting")


@dataclass
class Text:
    """A console line (or part of one) from the board's start-up checks."""
    text: str
    redraw: bool             # ended with a bare CR: the next line replaces it
    cont: bool = False       # the line goes on in the next TEXT frame


class TextLines:
    """Joins TEXT parts into whole lines.  feed() returns (line, redraw) once a
    line is complete, else None."""

    def __init__(self):
        self.part = ""

    def feed(self, t):
        self.part += t.text
        if t.cont:
            return None
        line, self.part = self.part, ""
        return line, t.redraw


@dataclass
class Sample:
    count: int
    time_us: int
    rate_sp: tuple      # dps (roll, pitch, yaw)
    gyro: tuple         # dps
    p: tuple            # fraction of full mixer command
    i: tuple
    d: tuple
    out: tuple
    roll: float         # deg
    pitch: float
    throttle: float     # 0..1
    motor_us: tuple


@dataclass
class Param:
    id: int
    count: int
    raw: int
    raw_min: int
    raw_max: int
    raw_default: int
    decimals: int
    flags: int
    name: str

    def scale(self):
        return 10 ** self.decimals

    @property
    def value(self):
        return self.raw / self.scale()

    @property
    def armed_ok(self):
        return bool(self.flags & PARAM_F_ARMED_OK)

    def fmt(self, raw=None):
        raw = self.raw if raw is None else raw
        return f"{raw / self.scale():.{self.decimals}f}"

    def to_raw(self, value: float) -> int:
        return int(round(value * self.scale()))


SEVERITY = ["info", "notice", "warning", "error", "CRITICAL"]
ARM_REASON = {1: "not ready (calibrating or failsafe)", 2: "throttle not at zero",
              3: "tilted more than 25°, put it on level ground", 4: "IMU not ready",
              5: "ESC not ready", 6: "other",
              7: "barometer not working: fix it, then arm switch OFF and ON",
              8: "roll/pitch estimate over 3° from the accelerometer - keep still 10 s, then try again",
              9: "accelerometer not near 1 g - keep still; if it stays, check the IMU",
              10: "gyro calibration failed - keep still and restart",
              11: "battery critical - fit a full pack"}
BATTERY_STATE = {0: "UNKNOWN - no voltage reading", 1: "ok", 2: "LOW - land soon", 3: "CRITICAL - land now"}
STATE_NAMES = {i: n for i, n in enumerate(STATES)}
LEVEL_RESULT = {0: "done", 5: "failed: the drone moved", 6: "failed: tilted more than 10°",
                8: "stopped: armed", 12: f"refused: {LEVEL_STATUS[12]}", 13: f"refused: {LEVEL_STATUS[13]}"}
FS_DESCENT = {0: "started, using the barometer", 1: "started without barometer: slow throttle ramp",
              2: "barometer lost: slow throttle ramp", 3: "signal back: pilot has roll, pitch and yaw",
              4: "pilot has the throttle again", 5: "touchdown: disarmed", 6: "TIME LIMIT: disarmed",
              7: "TILTED more than 60°: disarmed", 8: "arm switch off: disarmed"}


def _fails(mask):
    return ", ".join(n for b, n in SELFTEST_FAILS if mask & b) or "-"


# code -> (title, function(aux, value) -> detail text).  Keep in step with
# app/src/events.h.
def _rc_cause(v):
    """Events 5 and 6: the sign of the value says why the receiver link was lost."""
    return "no data" if v > 0 else "receiver reported no signal"


EVENT_TEXT = {
    1:  ("Board started", lambda a, v: "no saved parameters (firmware defaults)" if v < 0
         else f"{v} saved parameters loaded from the board's flash"),
    2:  ("Self-test FAILED", lambda a, v: f"failed: {_fails(a)} - flight control not started"),
    3:  ("State", lambda a, v: STATE_NAMES.get(a, str(a)) + (" - compass off while armed" if v == 1 else "")),
    4:  ("Arming refused", lambda a, v: ARM_REASON.get(a, str(a))),
    5:  ("Receiver signal LOST", lambda a, v:
         {0: "disarmed", 2: "in flight: descending"}.get(a, "while ARMED: motors stopped (disarmed)") + (
         f" - {_rc_cause(v)}, last good data {abs(v)} ms earlier" if v else "")),
    6:  ("Receiver signal back", lambda a, v: "" if v == 0 else
         f"after {abs(v)} ms ({_rc_cause(v)}), loss number {a} since power-up"),
    7:  ("IMU read error", lambda a, v: f"driver code {v}"),
    8:  ("IMU LOST - failsafe", lambda a, v: "motors stopped"),
    9:  ("IMU recovered", lambda a, v: ""),
    10: ("Barometer not working", lambda a, v: f"driver code {v}"),
    11: ("ESC write failed", lambda a, v: "disarm command could not be written"),
    12: ("Control loop overrun", lambda a, v: f"tick {v} us, started {a} us late (budget 2000 us)"),
    13: ("Takeoff", lambda a, v: f"I-term on at {v / 10:.0f}% throttle"),
    14: ("Landed / throttle down", lambda a, v: "I-term held"),
    15: ("Motor SATURATION", lambda a, v: f"{v} ms with motors at their limit - not enough authority"),
    16: ("Parameter changed", lambda a, v: f"#{a} = {v} (raw)"),
    17: ("Parameters saved", lambda a, v: f"save #{v} in the board's flash"),
    18: ("Parameters loaded", lambda a, v: f"{v} loaded" + (f", {a} unknown names skipped" if a else "")),
    19: ("Saved parameters erased", lambda a, v: "firmware defaults at next boot"),
    20: ("Parameters reset", lambda a, v: "back to firmware defaults (not saved)"),
    21: ("Level calibration", lambda a, v: LEVEL_RESULT.get(a, str(a))),
    22: ("Link dropped samples", lambda a, v: f"{v} samples did not fit the link"),
    23: ("Gyro calibrated", lambda a, v: "noisy - bias left at zero, keep it still at power-on" if a else "ok"),
    24: ("Parameter save FAILED", lambda a, v: f"flash error {v}"),
    25: ("Start-up check", lambda a, v: f"{SELFTEST_ITEMS.get(a, f'#{a}')}: {SELFTEST_RESULT.get(v, v)}"),
    28: ("MOTOR GUARD", lambda a, v: f"the board hung for {v} ms: motors cut and disarmed - "
         "arm switch off, then on, to arm again"),
    26: ("Altitude hold", lambda a, v: {0: f"engaged at {v} cm", 1: "disengaged",
                                          2: f"aborted: barometer failed (was {v} cm)"}.get(a, f"aux {a}")),
    29: ("Battery", lambda a, v: BATTERY_STATE.get(a, str(a)) + (f" ({v / 1000:.1f} V)" if v > 0 else "")),
    27: ("Signal-loss descent", lambda a, v: f"{FS_DESCENT.get(a, f'aux {a}')} (at {v} cm)"),
}


@dataclass
class Event:
    time_ms: int            # board uptime
    seq: int
    severity: int           # 0 info .. 4 critical
    code: int
    aux: int
    value: int

    @property
    def level(self):
        return SEVERITY[self.severity] if self.severity < len(SEVERITY) else str(self.severity)

    @property
    def title(self):
        return EVENT_TEXT.get(self.code, (f"Event {self.code}", None))[0]

    def detail(self, params_by_id=None):
        if self.code == 16 and params_by_id and self.aux in params_by_id:
            p = params_by_id[self.aux]
            return f"{p.name} = {p.fmt(self.value)}"
        fn = EVENT_TEXT.get(self.code, (None, None))[1]
        try:
            return fn(self.aux, self.value) if fn else f"aux {self.aux} value {self.value}"
        except Exception:
            return f"aux {self.aux} value {self.value}"

    def text(self, params_by_id=None):
        d = self.detail(params_by_id)
        return f"{self.title}" + (f": {d}" if d else "")


@dataclass
class StoreStatus:
    saved: bool          # a good parameter record is in the board's flash
    seq: int             # how many times it was saved
    slot: int
    loaded: int          # values applied by the last load
    skipped: int         # saved names this firmware does not know
    last_error: int


@dataclass
class Ack:
    cmd: int
    status: int
    id: int

    @property
    def ok(self):
        return self.status == 0

    def reason(self):
        return ACK_STATUS.get(self.status, f"status {self.status}")


def decode(ftype: int, p: bytes):
    if ftype == HEARTBEAT and len(p) >= 20:
        (proto, state, flags, fails, up, hz, pc, tick, late, drop, bad) = struct.unpack_from("<BBBBIHHHHHH", p)
        ev = struct.unpack_from("<H", p, 20)[0] if len(p) >= 22 else 0
        step = p[22] if len(p) >= 23 else 0
        return Heartbeat(proto, STATES[state] if state < len(STATES) else str(state),
                         bool(flags & 1), bool(flags & 2), bool(flags & 4), bool(flags & 8),
                         up, hz, pc, tick, late, drop, bad,
                         tuple(name for bit, name in SELFTEST_FAILS if fails & bit), ev,
                         bool(flags & 0x10), bool(flags & 0x20), step,
                         bool(flags & 0x40))
    if ftype == SAMPLE and len(p) >= 58:
        v = struct.unpack_from("<II18hhhH4H", p)
        a = v[2:20]
        return Sample(v[0], v[1],
                      tuple(x / 10 for x in a[0:3]), tuple(x / 10 for x in a[3:6]),
                      tuple(x / 1e4 for x in a[6:9]), tuple(x / 1e4 for x in a[9:12]),
                      tuple(x / 1e4 for x in a[12:15]), tuple(x / 1e4 for x in a[15:18]),
                      v[20] / 100, v[21] / 100, v[22] / 1e4, tuple(v[23:27]))
    if ftype == PARAM and len(p) >= 38:
        pid, cnt, val, mn, mx, df, dec, fl = struct.unpack_from("<HHiiiiBB", p)
        name = p[22:38].split(b"\0", 1)[0].decode("ascii", "replace")
        return Param(pid, cnt, val, mn, mx, df, dec, fl, name)
    if ftype == EVENT and len(p) >= 14:
        return Event(*struct.unpack_from("<IHBBHi", p))
    if ftype == TEXT and len(p) >= 1:
        return Text(p[1:].decode("ascii", "replace"), bool(p[0] & 1), bool(p[0] & 2))
    if ftype == STORE_STATUS and len(p) >= 12:
        saved, seq, slot, loaded, skipped, err = struct.unpack_from("<BIBHHh", p)
        return StoreStatus(bool(saved), seq, slot, loaded, skipped, err)
    if ftype == ACK and len(p) >= 4:
        return Ack(*struct.unpack_from("<BBH", p))
    return None


class Parser:
    """Feed bytes, get decoded messages.  Counts frames with a bad CRC."""

    def __init__(self):
        self.buf = bytearray()
        self.bad_crc = 0

    def feed(self, data: bytes):
        self.buf += data
        out = []
        while True:
            i = self.buf.find(SYNC)
            if i < 0:
                del self.buf[:-1]          # keep a trailing 0xA5
                return out
            del self.buf[:i]
            if len(self.buf) < 4:
                return out
            n = self.buf[3]
            if n > MAX_PAYLOAD:
                del self.buf[:2]
                continue
            if len(self.buf) < 6 + n:
                return out
            body = bytes(self.buf[2:4 + n])
            (crc,) = struct.unpack_from("<H", self.buf, 4 + n)
            if crc != crc16(body):
                self.bad_crc += 1
                del self.buf[:2]
                continue
            del self.buf[:6 + n]
            msg = decode(body[0], body[2:])
            if msg is not None:
                out.append(msg)


# ---------------------------------------------------------------- transports

class SerialLink:
    def __init__(self, port, baud=BAUD):
        import serial
        self.baud = baud
        self.ser = serial.Serial(port, baud, timeout=0.02)

    def send(self, data: bytes):
        self.ser.write(data)

    def recv(self) -> bytes:
        return self.ser.read(4096)

    def close(self):
        self.ser.close()


class UdpLink:
    """ESP32 bridge: board bytes arrive as UDP datagrams on `port`; replies go
    back to whoever sent the last datagram (the ESP32)."""

    def __init__(self, port=14560, esp_addr=None):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("0.0.0.0", port))
        self.sock.settimeout(0.02)
        self.peer = esp_addr

    def send(self, data: bytes):
        if self.peer:
            self.sock.sendto(data, self.peer)

    def recv(self) -> bytes:
        try:
            data, addr = self.sock.recvfrom(2048)
            self.peer = addr
            return data
        except socket.timeout:
            return b""

    def close(self):
        self.sock.close()


def open_serial_auto(port, timeout=1.2):
    """Open `port` at whichever speed a Lattice board answers a PING on: the
    ARIES's own USB (115200) first, then the ESP32 pass-through (250000)."""
    for baud in (USB_BAUD, BAUD):
        link = SerialLink(port, baud)
        parser = Parser()
        link.send(cmd_ping())
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            for m in parser.feed(link.recv()):
                if isinstance(m, (Ack, Heartbeat)):
                    return link
        link.close()
    raise IOError(f"no Lattice board answered on {port} (tried {USB_BAUD} and {BAUD} baud).\n"
                  "Is the new firmware flashed, and is no other program (Lattice GCS,\n"
                  "picocom, make monitor) using the port?")


_esp_found = {"ip": None, "t": 0.0}


def _resolve(name, timeout):
    """Name -> IPv4 address, giving up after `timeout` s (mDNS can hang)."""
    import threading
    out = []
    def run():
        try:
            out.append(socket.gethostbyname(name))
        except OSError:
            pass
    t = threading.Thread(target=run, daemon=True)
    t.start(); t.join(timeout)
    return out[0] if out else None


def forget_esp():
    _esp_found["ip"] = None


def find_esp(force=False):
    """Address of the drone's ESP32: LATTICE_ESP_IP if set, else
    lattice-drone.local (ESP32 on your Wi-Fi), else 192.168.4.1 (its own
    network).  Each candidate must answer /api/status.  Cached for 60 s."""
    if ESP_IP:
        return ESP_IP
    if not force and _esp_found["ip"] and time.monotonic() - _esp_found["t"] < 60:
        return _esp_found["ip"]
    tried = []
    for ip in (_resolve(ESP_NAME, 3.0), ESP_AP_IP):
        if not ip or ip in tried:
            continue
        tried.append(ip)
        try:
            with urllib.request.urlopen(f"http://{ip}:{ESP_HTTP_PORT}/api/status", timeout=1.5) as r:
                if b"esp_version" in r.read():
                    _esp_found.update(ip=ip, t=time.monotonic())
                    return ip
        except OSError:
            pass
    _esp_found["ip"] = None
    raise IOError("The drone's ESP32 was not found.\n"
                  f"  - Is the drone powered (ESP32 LED on)?\n"
                  f"  - Is this laptop on the same Wi-Fi as the ESP32 (your hotspot), or on\n"
                  f"    the drone's own network 'Lattice-Drone' (password lattice123)?\n"
                  f"  - Tried: {ESP_NAME}" + (f" -> {', '.join(tried)}" if tried else " (name not found)")
                  + f", {ESP_AP_IP}")


def open_link(target: str):
    """'esp' for the ESP32's Wi-Fi network, 'udp:PORT' to just listen, else a
    serial port path (speed detected)."""
    if target == "esp":
        return UdpLink(APP_UDP_PORT, (find_esp(force=True), ESP_UDP_PORT))
    if target.startswith("udp"):
        port = int(target.split(":", 1)[1]) if ":" in target else APP_UDP_PORT
        return UdpLink(port)
    return open_serial_auto(target)


# ---------------------------------------------------------------- ESP32 logs

class EspClient:
    """The ESP32 logger's web interface (tools/tuner/lattice_esp32)."""

    CHUNK = 32768

    def __init__(self, host=None, port=None, timeout=3.0):
        self.host = host                 # None: find the ESP32 (find_esp)
        self.port = port or ESP_HTTP_PORT
        self.timeout = timeout

    @property
    def base(self):
        return f"http://{self.host or find_esp()}:{self.port}"

    def _get(self, path, method="GET"):
        req = urllib.request.Request(self.base + path, method=method)
        try:
            with urllib.request.urlopen(req, timeout=self.timeout) as r:
                return r.read(), dict(r.headers)
        except OSError:
            if not self.host:
                forget_esp()             # look again next time (hotspot gave it a new address?)
            raise

    def status(self):
        return json.loads(self._get("/api/status")[0])

    def logs(self):
        """[{'name': '00012.ltl', 'size': 1234, 'current': bool}, ...] newest first"""
        items = json.loads(self._get("/api/logs")[0])
        return sorted(items, key=lambda x: x["name"], reverse=True)

    def download(self, name, dest, resume=True, progress=None, stop=None):
        """Copy a log to `dest` in chunks, continuing a partial copy whose first
        bytes match.  Returns the final size."""
        have = os.path.getsize(dest) if (resume and os.path.exists(dest)) else 0
        if have >= 32:
            head, _ = self._get(f"/api/log?name={name}&off=0&len=32")
            with open(dest, "rb") as f:
                if f.read(32) != head:
                    have = 0                     # a different session: start again
        mode = "ab" if have else "wb"
        with open(dest, mode) as f:
            off = have
            while True:
                if stop and stop():
                    break
                data, hdr = self._get(f"/api/log?name={name}&off={off}&len={self.CHUNK}")
                if not data:
                    break
                f.write(data)
                off += len(data)
                total = int(hdr.get("X-File-Size", off))
                if progress:
                    progress(off, total)
                if off >= total:
                    break
        return off

    def delete(self, name):
        self._get(f"/api/log?name={name}", method="DELETE")


class FlightLog:
    """A .ltl log (ESP32 logger now, an SD card on the ARIES later): the
    tuner frame stream after a 32-byte 'LTLOG001' header."""

    # sample columns (same order as the app's live buffer)
    COLS = ["t", "sp_r", "sp_p", "sp_y", "g_r", "g_p", "g_y", "p_r", "p_p", "p_y",
            "i_r", "i_p", "i_y", "d_r", "d_p", "d_y", "o_r", "o_p", "o_y",
            "roll", "pitch", "thr", "m1", "m2", "m3", "m4", "count"]

    def __init__(self, path):
        import numpy as np
        self.path = path
        raw = open(path, "rb").read()
        if raw[:8] != b"LTLOG001":
            raise ValueError("not a Lattice log (missing LTLOG001 header)")
        self.version, self.session, self.esp_start_ms, self.flags = struct.unpack_from("<IIII", raw, 8)
        rows, hbs, events, infos, texts = [], [], {}, [], []
        last_t = 0.0
        joiner = TextLines()
        self.params = {}
        self.bad = 0
        wrap = 0
        prev_t = None
        i, body = 32, raw
        while i + 6 <= len(body):
            if body[i] != 0xA5 or body[i + 1] != 0x5A:
                i += 1
                self.bad += 1
                continue
            t, n = body[i + 2], body[i + 3]
            if n > MAX_PAYLOAD or i + 6 + n > len(body):
                i += 1
                self.bad += 1
                continue
            frame = body[i + 2:i + 4 + n]
            if struct.unpack_from("<H", body, i + 4 + n)[0] != crc16(frame):
                i += 1
                self.bad += 1
                continue
            p = body[i + 4:i + 4 + n]
            i += 6 + n
            if t == LOGINFO and n >= 9:
                infos.append(struct.unpack_from("<IBI", p))
                continue
            m = decode(t, p)
            if isinstance(m, Sample):
                tus = m.time_us
                if prev_t is not None and tus + 1_000_000_000 < prev_t:
                    wrap += 1 << 32
                prev_t = tus
                rows.append([(tus + wrap) / 1e6, *m.rate_sp, *m.gyro, *m.p, *m.i, *m.d, *m.out,
                             m.roll, m.pitch, m.throttle, *m.motor_us, m.count])
            elif isinstance(m, Heartbeat):
                hbs.append((m.uptime_ms / 1000.0, m))
                last_t = m.uptime_ms / 1000.0
            elif isinstance(m, Text):
                done = joiner.feed(m)
                if done is None:
                    continue
                if texts and texts[-1][2]:          # the previous line was redrawn by this one
                    texts[-1] = (last_t, done[0], done[1])
                else:
                    texts.append((last_t, done[0], done[1]))
            elif isinstance(m, Event):
                events[(m.seq, m.time_ms)] = m
            elif isinstance(m, Param):
                self.params[m.id] = m
        self.samples = np.array(rows, dtype=float) if rows else np.zeros((0, len(self.COLS)))
        if len(self.samples):
            self.samples = self.samples[np.argsort(self.samples[:, 0], kind="stable")]
        self.heartbeats = hbs
        self.events = sorted(events.values(), key=lambda e: e.time_ms)
        self.infos = infos
        self.texts = [(t, s) for t, s, _ in texts]   # (board s, line): the start-up checks
        self.flights = self._flights()

    def col(self, name):
        return self.samples[:, self.COLS.index(name)]

    def _flights(self):
        """[(t_arm, t_disarm), ...] in board seconds, from the heartbeats."""
        out, start = [], None
        for t, hb in self.heartbeats:
            if hb.armed and start is None:
                start = t
            elif not hb.armed and start is not None:
                out.append((start, t))
                start = None
        if start is not None and self.heartbeats:
            out.append((start, self.heartbeats[-1][0]))
        return out

    def duration(self):
        ts = [t for t, _ in self.heartbeats]
        return (max(ts) - min(ts)) if ts else 0.0
