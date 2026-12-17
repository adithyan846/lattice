"""Lattice PID tuner link: frame encoding/decoding (see app/src/tune_link.h).

Shared by tune_cli.py and the tuner app.  Transports:
  - serial: the ARIES's own USB port (UART0, 115200 baud, max 100 Hz), or the
    ESP32 in USB pass-through mode / a USB-TTL adapter on UART2 (250000 baud).
    The speed is detected by pinging the board.
  - UDP: the ESP32 Wi-Fi bridge.
"""

import socket
import struct
import time
from dataclasses import dataclass, field

SYNC = b"\xA5\x5A"
MAX_PAYLOAD = 64
BAUD = 250000          # UART2 (ESP32 bridge)
USB_BAUD = 115200      # ARIES USB (UART0), shared with the console
USB_MAX_HZ = 100

HEARTBEAT, SAMPLE, PARAM, ACK = 0x01, 0x02, 0x10, 0x11
PING, PARAM_LIST, PARAM_GET, PARAM_SET, STREAM, PARAM_RESET = 0x81, 0x82, 0x83, 0x84, 0x85, 0x86
LEVEL_CAL = 0x87

STATES = ["BOOT", "CALIBRATING", "DISARMED", "ARMED", "FAILSAFE", "NOT_SAFE"]
ACK_STATUS = {0: "ok", 1: "unknown param", 2: "disarm first",
              3: "armed: raise at most 2x, not from 0",
              4: "board is NOT SAFE (self-test failed), flight control not running",
              0xFF: "bad value"}
LEVEL_STATUS = {0: "done", 2: "disarm first", 4: ACK_STATUS[4],
                5: "the drone moved - keep it still", 6: "tilted more than 10° - not a level surface",
                7: "IMU not ready", 8: "stopped: the drone was armed"}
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
    airborne: bool = False   # armed and I-term released (past takeoff throttle)
    leveling: bool = False   # level calibration running

    @property
    def not_safe(self):
        return self.state == "NOT_SAFE"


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
        return Heartbeat(proto, STATES[state] if state < len(STATES) else str(state),
                         bool(flags & 1), bool(flags & 2), bool(flags & 4), bool(flags & 8),
                         up, hz, pc, tick, late, drop, bad,
                         tuple(name for bit, name in SELFTEST_FAILS if fails & bit),
                         bool(flags & 0x10), bool(flags & 0x20))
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


def open_link(target: str):
    """'udp' / 'udp:PORT' for the Wi-Fi bridge, else a serial port path."""
    if target.startswith("udp"):
        port = int(target.split(":", 1)[1]) if ":" in target else 14560
        return UdpLink(port)
    return open_serial_auto(target)
