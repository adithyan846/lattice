#!/usr/bin/env python3
"""
lattice_gcs.py - simple ground station for the Lattice flight controller.

Talks to app/src/gcs_link.c over the board's USB serial port (UART0).
Shows: FC connected / heartbeat, flight state, pre-flight checks (ESC, IMU,
barometer, receiver), attitude horizon, raw IMU, barometer, live RC sticks,
calibrates the receiver (which stick is on which channel, ends, centre,
direction; saved in the board's flash), and lets you spin ONE motor at a time for a PROPS-OFF test.

Install as an app (Ubuntu):  sh tools/gcs_app/install.sh   -> "Lattice GCS" in the app menu
Or run directly:             python3 tools/lattice_gcs.py [/dev/ttyUSB0]
Close minicom first: only one program can use the serial port.
"""
import json
import math
import os
import queue
import re
import sys
import threading
import time
import tkinter as tk
from tkinter import ttk

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print("pyserial missing: pip install pyserial")
    sys.exit(1)

BAUD = 115200
HB_TIMEOUT_S = 2.0
MOTOR_REFRESH_S = 0.5          # board stops a motor after 2 s without a refresh
GREEN, RED, AMBER, GREY = "#2e9e44", "#c62828", "#e0a000", "#9e9e9e"
CONFIG = os.path.join(os.path.expanduser("~"), ".config", "lattice-gcs.json")
ARIES_USB_IDS = {(0x10C4, 0xEA60)}     # Silicon Labs CP2102N on the ARIES v3 board

LINE_RE = re.compile(r"^\$(.*)\*([0-9A-Fa-f]{2})$")
FRAGMENT_RE = re.compile(r"^\$?[A-Za-z0-9,\-]*\*[0-9A-Fa-f]{2}$")

# Motor layout as the mixer expects it (control/mixer.c, Quad-X, seen from above)
MOTORS = [  # number, name, x, y (canvas), spin
    (1, "rear-right", 1, 1, "CW"),
    (2, "front-right", 1, -1, "CCW"),
    (3, "rear-left", -1, 1, "CCW"),
    (4, "front-left", -1, -1, "CW"),
]


def parse_line(text):
    """'$TYPE,a,b*CS' -> ['TYPE','a','b'] if the checksum is right, else None."""
    m = LINE_RE.match(text)
    if not m:
        return None
    body, cs = m.group(1), int(m.group(2), 16)
    x = 0
    for ch in body:
        x ^= ord(ch)
    return body.split(",") if x == cs else None


def load_config():
    try:
        with open(CONFIG) as f:
            return json.load(f)
    except Exception:
        return {}


def save_config(cfg):
    try:
        os.makedirs(os.path.dirname(CONFIG), exist_ok=True)
        with open(CONFIG, "w") as f:
            json.dump(cfg, f)
    except Exception:
        pass


class Link:
    """Serial port in a background thread; lines arrive on a queue."""

    def __init__(self):
        self.ser = None
        self.q = queue.Queue()
        self.thread = None
        self.running = False

    def open(self, port):
        self.ser = serial.Serial(port, BAUD, timeout=0.05)
        self.running = True
        self.thread = threading.Thread(target=self._reader, daemon=True)
        self.thread.start()
        self.send("HELLO")

    def close(self):
        self.running = False
        if self.ser:
            try:
                self.send("STOP")
                self.ser.close()
            except Exception:
                pass
        self.ser = None

    def send(self, cmd):
        if self.ser:
            try:
                self.ser.write((cmd + "\r\n").encode())
            except Exception as e:
                self.q.put(("err", str(e)))

    def _reader(self):
        buf = b""
        while self.running:
            try:
                buf += self.ser.read(1024)
            except Exception as e:
                self.q.put(("err", str(e)))
                break
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                text = raw.decode(errors="replace").strip()
                if not text:
                    continue
                fields = parse_line(text) if text.startswith("$") else None
                if fields:
                    self.q.put(("msg", fields))
                elif not FRAGMENT_RE.match(text):     # skip half lines caught mid-stream
                    self.q.put(("text", text))


def receiver_fault(before, now):
    """Why there is no receiver link, from two $RCD lines (bytes, frames,
    failsafe frames, bad checksums) -> (short text, what to check)."""
    d = [n - b for b, n in zip(before, now)]
    if min(d) < 0:                              # the board was reset in between
        return "no signal", ""
    if d[0] == 0:
        return "nothing arrives", ("no data at all on the receiver wire: transmitter on? receiver LED solid "
                                   "(bound)? receiver powered? signal wire on the SERVO i-BUS pin and common GND?")
    if d[2] > 0:
        return "no transmitter", "the receiver works but hears no transmitter: switch it on, or bind again"
    return "not i-BUS data", ("data arrives but it is not i-BUS: set the transmitter's receiver output to "
                              "i-BUS and use the receiver's SERVO port, not SENS")


class RcCalibrator:
    """Works out the receiver calibration from raw channels 1-4.  No window, no
    serial port: feed() it samples, read `text`/`hint`/`ready`, call next()."""

    # Same limits as app/src/rc_cal.h; the board checks them again.
    MIN, MID, MAX, HALF_SPAN = (800, 1300), (1300, 1700), (1700, 2200), 200
    MOVED, OTHERS, STEADY, WINDOW = 300, 150, 15, 10     # us, us, us, samples (10 per second)
    STICKS = [("THROTTLE", "Push THROTTLE fully UP and hold it there"),
              ("ROLL", "Throttle back DOWN.  Push ROLL fully RIGHT and hold it there"),
              ("PITCH", "Push PITCH fully FORWARD (up, away from you) and hold it there"),
              ("YAW", "Push YAW fully RIGHT and hold it there")]
    ORDER = ["ROLL", "PITCH", "THROTTLE", "YAW"]

    def __init__(self):
        self.step = "rest"                      # rest, 0..3 (STICKS), range, centre, done
        self.samples = []
        self.rest = None
        self.found = {}                         # stick -> (channel index, sign)
        self.lo = self.hi = self.result = None
        self.ready, self.hint = False, ""

    @property
    def text(self):
        if self.step in range(4):
            return self.STICKS[self.step][1]
        return {"rest": "Let go of the sticks, THROTTLE fully DOWN.  Then press Next",
                "range": "Move BOTH sticks slowly round their whole edge, all corners, a few times.  Then press Next",
                "centre": "Let go of the sticks, THROTTLE fully DOWN.  Then press Next",
                "done": "Measured.  Check the values, then press Save to board"}[self.step]

    @property
    def number(self):
        return {"rest": 1, "range": 6, "centre": 7, "done": 8}.get(self.step) or self.step + 2

    def signal_lost(self):
        self.samples, self.ready, self.hint = [], False, "no receiver signal"

    def _goto(self, step):
        self.step, self.samples, self.ready, self.hint = step, [], False, ""

    def _average(self):
        """Mean of the last second if all four channels kept still, else None."""
        if len(self.samples) < self.WINDOW:
            return None
        cols = list(zip(*self.samples))
        if any(max(c) - min(c) > self.STEADY for c in cols):
            return None
        return [round(sum(c) / len(c)) for c in cols]

    def feed(self, chans):
        self.samples = (self.samples + [list(chans[:4])])[-self.WINDOW:]
        if self.step in ("rest", "centre"):
            self.ready = self._average() is not None
            self.hint = "steady" if self.ready else "keep the sticks still..."
        elif self.step in range(4):
            self._feed_stick()
        elif self.step == "range":
            self._feed_range(chans)

    def _feed_stick(self):
        name = self.STICKS[self.step][0]
        now = self.samples[-1]
        taken = [ch for ch, _ in self.found.values()]
        moved = [i for i in range(4) if abs(now[i] - self.rest[i]) >= self.MOVED]
        others = [i for i in range(4) if i not in moved and abs(now[i] - self.rest[i]) >= self.OTHERS]
        if not moved:
            self.hint = "waiting for the stick"
        elif len(moved) > 1 or others:
            self.hint = "more than one channel moves: only this stick, the others at rest"
        elif moved[0] in taken:
            self.hint = f"channel {moved[0] + 1} belongs to another stick already"
        else:
            self.hint = f"channel {moved[0] + 1}, hold it..."
            avg = self._average()
            if avg is not None:
                ch = moved[0]
                self.found[name] = (ch, 1 if avg[ch] > self.rest[ch] else -1)
                if self.step < 3:
                    self._goto(self.step + 1)
                else:
                    self._goto("range")
                    self.lo, self.hi = [9999] * 4, [0] * 4

    def _feed_range(self, chans):
        self.lo = [min(a, b) for a, b in zip(self.lo, chans)]
        self.hi = [max(a, b) for a, b in zip(self.hi, chans)]
        missing = []
        for name in self.ORDER:
            ch = self.found[name][0]
            if self.lo[ch] > self.MIN[1] or self.hi[ch] < self.MAX[0]:
                missing.append(name.lower())
        self.ready = not missing
        self.hint = ("not at both ends yet: " + ", ".join(missing)) if missing else \
            "all ends reached; go round once more, then press Next"

    def next(self):
        if not self.ready:
            return
        if self.step == "rest":
            self.rest = self._average()
            self._goto(0)
        elif self.step == "range":
            self._goto("centre")
        elif self.step == "centre":
            self._finish(self._average())

    def _finish(self, rest):
        result, wrong = {}, ""
        for name in self.ORDER:
            ch, sign = self.found[name]
            lo, hi = self.lo[ch], self.hi[ch]
            mid = 1500 if name == "THROTTLE" else rest[ch]
            if not (self.MIN[0] <= lo <= self.MIN[1] and self.MAX[0] <= hi <= self.MAX[1]):
                wrong = wrong or f"{name.lower()} ends at {lo} and {hi}: check the end points in the transmitter"
            elif name != "THROTTLE" and not (self.MID[0] <= mid <= self.MID[1] and
                                             mid - lo >= self.HALF_SPAN and hi - mid >= self.HALF_SPAN):
                wrong = wrong or f"{name.lower()} rests at {mid}: centre its trim on the transmitter"
            result[name] = (ch + 1, lo, mid, hi, 0 if sign > 0 else 1)
        ch, sign = self.found["THROTTLE"]
        bottom = self.lo[ch] if sign > 0 else self.hi[ch]
        if not wrong and abs(rest[ch] - bottom) > 30:
            self.hint, self.samples, self.ready = "throttle is not fully DOWN", [], False
            return
        self._goto("done")
        self.result, self.ready, self.hint = result, not wrong, wrong

    def commands(self):
        return ["RCCAL SET %s %d %d %d %d %d" % ((n,) + self.result[n]) for n in self.ORDER] + ["RCCAL SAVE"]


class RcCalDialog:
    """The calibration window.  Sends one command at a time and waits for its
    answer: the board's serial buffer is small."""

    KEEP_S, REPLY_S = 1.0, 3.0
    STEPS = 8

    def __init__(self, app):
        self.app = app
        self.cal = RcCalibrator()
        self.queue = []                         # commands not answered yet, first one sent
        self.sent_at = 0.0
        self.last_keep = time.time()
        self.state = "starting"                 # starting, measuring, saving, closed

        w = self.win = tk.Toplevel(app.root)
        w.title("Calibrate receiver")
        w.minsize(620, 430)                     # no fixed size: it grows with the screen's font size
        w.transient(app.root)
        w.protocol("WM_DELETE_WINDOW", self.close)
        self.warn_lbl = tk.Label(w, text="PROPS OFF", fg=RED, font=("Helvetica", 10, "bold"))
        self.warn_lbl.pack(anchor="w", padx=10, pady=(10, 4))
        self.step_lbl = ttk.Label(w, text="")
        self.step_lbl.pack(anchor="w", padx=10)
        self.text_lbl = ttk.Label(w, text="Asking the board...", font=("Helvetica", 14, "bold"), wraplength=590)
        self.text_lbl.pack(anchor="w", padx=10, pady=8)
        self.hint_lbl = ttk.Label(w, text="", font=("Helvetica", 11), wraplength=590)
        self.hint_lbl.pack(anchor="w", padx=10)
        grid = ttk.Frame(w)
        grid.pack(fill="x", padx=10, pady=8)
        self.bars = []
        for i in range(4):
            ttk.Label(grid, text=f"Channel {i + 1}", width=10).grid(row=i, column=0, pady=2)
            cv = tk.Canvas(grid, width=300, height=16, bg="#eeeeee", highlightthickness=0)
            cv.grid(row=i, column=1)
            v = ttk.Label(grid, text="-", width=28, font=("Courier", 10))
            v.grid(row=i, column=2, padx=8)
            self.bars.append((cv, v))
        self.table = ttk.Label(w, text="", font=("Courier", 10), justify="left")
        self.table.pack(anchor="w", padx=10)
        btn = ttk.Frame(w)
        btn.pack(side="bottom", fill="x", padx=10, pady=10)
        ttk.Button(btn, text="Close", command=self.close).pack(side="right")
        self.next_btn = ttk.Button(btn, text="Next", command=self._next, state="disabled")
        self.next_btn.pack(side="right", padx=6)
        ttk.Button(btn, text="Start again", command=self._restart).pack(side="left")
        w.grab_set()
        self._send(["RCCAL START"])

    # ---- commands
    def _send(self, cmds):
        self.queue = list(cmds)
        self.sent_at = time.time()
        self.app.link.send(self.queue[0])

    def on_reply(self, ok, words):
        """$ACK/$NAK,RCCAL,...   words = the fields after RCCAL."""
        what = words[0] if words else ""
        if ok and what == "KEEP":
            return
        if not ok:
            why = " ".join(words)
            if why.startswith("unknown"):
                why = "the firmware on the board has no receiver calibration yet: flash the new one"
            self._stop("The board refused: " + why)
            return
        if not self.queue or what != self.queue[0].split()[1]:
            return
        done = self.queue.pop(0).split()[1]
        if self.queue:
            self.sent_at = time.time()
            self.app.link.send(self.queue[0])
        elif done == "START":
            self.state = "measuring"
            self.warn_lbl.config(text="PROPS OFF.  While measuring, the board ignores the sticks and cannot arm.")
            self._show()
        elif done == "SAVE":
            self.app.link.send("RCCAL GET")
            self._stop("Saved in the board's flash.", "Now move each stick and watch the bars in the main window: "
                       "right, forward and up must all go to the RIGHT.  If the state is NOT SAFE, press RESET "
                       "on the board so the self-test runs again.")

    def _stop(self, text, hint=""):
        self.state, self.queue = "stopped", []
        self.warn_lbl.config(text="PROPS OFF.  The sticks and the arm switch work again.")
        self.step_lbl.config(text="")
        self.text_lbl.config(text=text)
        self.hint_lbl.config(text=hint)
        self.next_btn.config(state="disabled")

    def _restart(self):
        self.cal = RcCalibrator()
        self.state = "starting"
        self.table.config(text="")
        self._send(["RCCAL START"])

    def _next(self):
        if self.state != "measuring" or not self.cal.ready:
            return
        if self.cal.step == "done":
            self.state = "saving"
            self._send(self.cal.commands())
            self.text_lbl.config(text="Saving...")
            self.next_btn.config(state="disabled")
        else:
            self.cal.next()
            self._show()

    def close(self):
        if self.state != "closed":
            self.state = "closed"
            self.app.link.send("RCCAL CANCEL")
            self.app.rc_dialog = None
            self.win.destroy()

    # ---- called by the app
    def on_rc(self, link, chans):
        if self.state != "measuring":
            return
        if link:
            self.cal.feed(chans[:4])
        else:
            self.cal.signal_lost()
        self._show(chans[:4])

    def tick(self, alive):
        now = time.time()
        if self.state in ("stopped", "closed"):
            return
        if not alive:
            self._stop("No heartbeat from the board.", "Nothing was changed.  Press Start again when it is back.")
        elif self.queue and now - self.sent_at > self.REPLY_S:
            self._stop("No answer from the board.", "Press Start again.")
        elif self.state == "measuring" and now - self.last_keep > self.KEEP_S:
            self.last_keep = now
            self.app.link.send("RCCAL KEEP")

    def _show(self, chans=None):
        c = self.cal
        self.step_lbl.config(text=f"Step {c.number} of {self.STEPS}")
        self.text_lbl.config(text=c.text)
        self.hint_lbl.config(text=c.hint)
        self.next_btn.config(text="Save to board" if c.step == "done" else "Next",
                             state="normal" if c.ready else "disabled")
        names = {ch: n.lower() for n, (ch, _) in c.found.items()}
        for i, us in enumerate(chans or []):
            cv, v = self.bars[i]
            cv.delete("all")
            cv.create_rectangle(0, 0, 300 * min(max((us - 800) / 1400, 0), 1), 16, fill="#1976d2", outline="")
            text = f"{us:4d} {names.get(i, '')}"
            if c.lo and c.hi[i]:
                text = f"{us:4d} [{c.lo[i]}..{c.hi[i]}] {names.get(i, '')}"
            v.config(text=text)
        if c.step == "done":
            rows = ["stick     channel   min  centre   max"]
            for n in c.ORDER:
                ch, lo, mid, hi, rev = c.result[n]
                centre = "-" if n == "THROTTLE" else str(mid)
                rows.append(f"{n.lower():9s} {ch:^7d}  {lo:4d}   {centre:>4s}  {hi:4d}  {'reversed' if rev else ''}")
            self.table.config(text="\n".join(rows))


class App:
    def __init__(self, root, port=None):
        self.root = root
        self.link = Link()
        self.last_hb = 0.0
        self.connected = False
        self.test_motor = 0          # motor the board reports spinning
        self.want_motor = 0          # motor we are asking for (0 = none)
        self.last_motor_send = 0.0
        self.roll = self.pitch = 0.0
        self.rc_dialog = None
        self.rc_link = False
        self.rcd = None              # last $RCD counters
        self.rc_why = "no signal"    # why there is no receiver link

        root.title("Lattice GCS - ARIES v3")
        root.geometry("1100x720")
        self._build()
        if port:
            self.port_var.set(port)
        self._tick()

    # ------------------------------------------------------------------ UI
    def _build(self):
        top = ttk.Frame(self.root, padding=6)
        top.pack(fill="x")
        ttk.Label(top, text="Port:").pack(side="left")
        self.port_var = tk.StringVar()
        self.port_box = ttk.Combobox(top, textvariable=self.port_var, width=22)
        self.port_box.pack(side="left", padx=4)
        ttk.Button(top, text="Refresh", command=self._refresh_ports).pack(side="left")
        self.conn_btn = ttk.Button(top, text="Connect", command=self._toggle)
        self.conn_btn.pack(side="left", padx=6)
        self.status_lbl = tk.Label(top, text="  DISCONNECTED  ", bg=GREY, fg="white",
                                   font=("Helvetica", 13, "bold"))
        self.status_lbl.pack(side="left", padx=10)
        self.state_lbl = ttk.Label(top, text="state: -", font=("Helvetica", 12, "bold"))
        self.state_lbl.pack(side="left", padx=10)
        self.uptime_lbl = ttk.Label(top, text="uptime: -")
        self.uptime_lbl.pack(side="left")
        self._refresh_ports()

        body = ttk.Frame(self.root, padding=6)
        body.pack(fill="both", expand=True)

        # --- column 1: checks + sensors
        c1 = ttk.Frame(body)
        c1.pack(side="left", fill="y", padx=4)
        chk = ttk.LabelFrame(c1, text="Pre-flight checks", padding=6)
        chk.pack(fill="x")
        self.checks = {}
        for key, name in [("hb", "FC connected"), ("esc", "ESC outputs"), ("imu", "IMU"),
                          ("level", "IMU level/still"), ("baro", "Barometer"),
                          ("gps", "GPS"), ("compass", "Compass"),
                          ("rc", "Receiver link"), ("arm", "Arm switch OFF")]:
            row = ttk.Frame(chk)
            row.pack(fill="x", pady=1)
            dot = tk.Label(row, text="  ", bg=GREY, width=2)
            dot.pack(side="left")
            lbl = ttk.Label(row, text=name, width=17)
            lbl.pack(side="left", padx=4)
            val = ttk.Label(row, text="-", width=16)
            val.pack(side="left")
            self.checks[key] = (dot, val)

        sen = ttk.LabelFrame(c1, text="Sensors", padding=6)
        sen.pack(fill="x", pady=6)
        self.sens = {}
        for key, name in [("roll", "Roll (deg)"), ("pitch", "Pitch (deg)"),
                          ("gyro", "Gyro (dps)"), ("acc", "Accel (mg)"),
                          ("press", "Pressure (Pa)"), ("temp", "Temp (C)"),
                          ("alt", "Baro alt (cm)"),
                          ("gpsfix", "GPS fix / sats"), ("lat", "Latitude"),
                          ("lon", "Longitude"), ("galt", "GPS alt (m)"),
                          ("hacc", "GPS accuracy (m)"), ("gspd", "GPS speed (m/s)"),
                          ("hdg", "Heading (deg)"), ("mag", "Mag field (mG)")]:
            row = ttk.Frame(sen)
            row.pack(fill="x")
            ttk.Label(row, text=name, width=14).pack(side="left")
            v = ttk.Label(row, text="-", width=22, font=("Courier", 10))
            v.pack(side="left")
            self.sens[key] = v

        # --- column 2: horizon + RC
        c2 = ttk.Frame(body)
        c2.pack(side="left", fill="y", padx=4)
        hz = ttk.LabelFrame(c2, text="Attitude", padding=6)
        hz.pack()
        self.hcan = tk.Canvas(hz, width=240, height=240, bg="black", highlightthickness=0)
        self.hcan.pack()

        rc = ttk.LabelFrame(c2, text="Receiver (live)", padding=6)
        rc.pack(fill="x", pady=6)
        self.rc_bars = []
        for name in ["Roll", "Pitch", "Throttle", "Yaw", "AUX1 arm", "AUX2"]:
            row = ttk.Frame(rc)
            row.pack(fill="x", pady=1)
            ttk.Label(row, text=name, width=9).pack(side="left")
            cv = tk.Canvas(row, width=170, height=14, bg="#eeeeee", highlightthickness=0)
            cv.pack(side="left")
            v = ttk.Label(row, text="-", width=6, font=("Courier", 10))
            v.pack(side="left")
            self.rc_bars.append((cv, v))
        ttk.Button(rc, text="Calibrate receiver...", command=self._calibrate_rc).pack(fill="x", pady=(6, 0))

        # --- column 3: motors
        c3 = ttk.LabelFrame(body, text="Motor test  (PROPS OFF!)", padding=6)
        c3.pack(side="left", fill="both", expand=True, padx=4)
        self.props_off = tk.BooleanVar(value=False)
        tk.Checkbutton(c3, text="I have removed ALL propellers", variable=self.props_off,
                       fg=RED, font=("Helvetica", 11, "bold"),
                       command=self._props_changed).pack(anchor="w")
        srow = ttk.Frame(c3)
        srow.pack(fill="x", pady=4)
        ttk.Label(srow, text="Test pulse (us):").pack(side="left")
        self.us_var = tk.IntVar(value=1100)
        tk.Scale(srow, from_=1000, to=1300, orient="horizontal", variable=self.us_var,
                 resolution=10, length=200).pack(side="left")
        self.mcan = tk.Canvas(c3, width=320, height=300, bg="white", highlightthickness=0)
        self.mcan.pack(pady=4)
        self.mcan.bind("<Button-1>", self._motor_click)
        ttk.Label(c3, text="Click a motor to spin it, click again to stop.").pack()
        tk.Button(c3, text="STOP ALL MOTORS", bg=RED, fg="white",
                  font=("Helvetica", 14, "bold"), command=self._stop_all).pack(fill="x", pady=8)
        self.mot_lbl = ttk.Label(c3, text="ESC outputs: -", font=("Courier", 10))
        self.mot_lbl.pack()

        # --- log
        logf = ttk.LabelFrame(self.root, text="Messages from the board", padding=4)
        logf.pack(fill="both", padx=6, pady=4)
        self.log = tk.Text(logf, height=7, font=("Courier", 9))
        self.log.pack(fill="both")
        self._draw_horizon()
        self._draw_motors()

    def _refresh_ports(self):
        found = serial.tools.list_ports.comports()
        ports = [p.device for p in found]
        aries = [p.device for p in found if (p.vid, p.pid) in ARIES_USB_IDS]
        self.port_box["values"] = ports
        if not self.port_var.get():
            last = load_config().get("port")
            if aries:
                self.port_var.set(aries[0])          # ARIES board's USB chip
            elif last in ports:
                self.port_var.set(last)
            elif ports:
                self.port_var.set(ports[0])

    def _log(self, text):
        self.log.insert("end", text + "\n")
        if int(self.log.index("end-1c").split(".")[0]) > 300:
            self.log.delete("1.0", "50.0")
        self.log.see("end")

    def _set_check(self, key, ok, text):
        dot, val = self.checks[key]
        dot.config(bg={True: GREEN, False: RED, None: AMBER}.get(ok, GREY))
        val.config(text=text)

    # ------------------------------------------------------------ connection
    def _toggle(self):
        if self.connected:
            self.link.close()
            self.connected = False
            self.conn_btn.config(text="Connect")
            self._log("disconnected")
            return
        port = self.port_var.get().strip()
        try:
            self.link.open(port)
        except Exception as e:
            self._log(f"cannot open {port}: {e}")
            if "ermission" in str(e):
                self._log("  -> your user may not use serial ports yet: run the installer "
                          "(it adds you to the 'dialout' group), then log out and in again.")
            if "busy" in str(e).lower():
                self._log("  -> another program has the port: close minicom.")
            return
        save_config({"port": port})
        self.connected = True
        self.conn_btn.config(text="Disconnect")
        self._log(f"opened {port}, waiting for heartbeat...")

    # --------------------------------------------------------------- receiver
    def _calibrate_rc(self):
        if not self.connected:
            self._log("connect to the board first")
        elif self.want_motor:
            self._log("stop the motor test first")
        elif self.rc_dialog is None:
            self.rc_dialog = RcCalDialog(self)

    # ----------------------------------------------------------------- motors
    def _props_changed(self):
        if not self.props_off.get():
            self._stop_all()

    def _motor_click(self, ev):
        for n, _, x, y, _ in MOTORS:
            cx, cy = 160 + x * 90, 150 + y * 90
            if (ev.x - cx) ** 2 + (ev.y - cy) ** 2 < 35 ** 2:
                if self.want_motor == n:
                    self._stop_all()
                    return
                if not self.props_off.get():
                    self._log("tick 'I have removed ALL propellers' first")
                    return
                if not self.connected:
                    self._log("not connected")
                    return
                self.want_motor = n
                self.link.send(f"MOTOR {n} {self.us_var.get()}")
                self.last_motor_send = time.time()
                self._log(f"> MOTOR {n} {self.us_var.get()}")
                return

    def _stop_all(self):
        self.want_motor = 0
        self.link.send("STOP")

    # ---------------------------------------------------------------- drawing
    def _draw_horizon(self):
        c, w, h = self.hcan, 240, 240
        c.delete("all")
        r = math.radians(self.roll)
        px = self.pitch * 3.0                       # 3 px per degree
        cx, cy = w / 2, h / 2 + px
        dx, dy = math.cos(r), math.sin(r)
        big = 400
        # ground: everything "below" the horizon line, rotated by roll
        p1 = (cx - dx * big, cy + dy * big)
        p2 = (cx + dx * big, cy - dy * big)
        p3 = (p2[0] - dy * big, p2[1] - dx * big)
        p4 = (p1[0] - dy * big, p1[1] - dx * big)
        c.create_rectangle(0, 0, w, h, fill="#4a90d9", outline="")
        c.create_polygon(p1, p2, (p2[0] + dy * big, p2[1] + dx * big),
                         (p1[0] + dy * big, p1[1] + dx * big), fill="#8b5a2b", outline="")
        c.create_line(p1, p2, fill="white", width=2)
        c.create_line(w / 2 - 50, h / 2, w / 2 - 15, h / 2, fill="yellow", width=4)
        c.create_line(w / 2 + 15, h / 2, w / 2 + 50, h / 2, fill="yellow", width=4)
        c.create_oval(w / 2 - 4, h / 2 - 4, w / 2 + 4, h / 2 + 4, fill="yellow", outline="")
        c.create_text(8, 10, anchor="w", fill="white",
                      text=f"roll {self.roll:+.1f}   pitch {self.pitch:+.1f}")

    def _draw_motors(self):
        c = self.mcan
        c.delete("all")
        c.create_line(70, 60, 250, 240, width=6, fill="#555")
        c.create_line(250, 60, 70, 240, width=6, fill="#555")
        c.create_text(160, 14, text="FRONT", font=("Helvetica", 11, "bold"))
        c.create_polygon(150, 32, 170, 32, 160, 22, fill="#555")
        for n, name, x, y, spin in MOTORS:
            cx, cy = 160 + x * 90, 150 + y * 90
            active = (self.test_motor == n)
            asked = (self.want_motor == n)
            fill = GREEN if active else (AMBER if asked else "#dddddd")
            c.create_oval(cx - 32, cy - 32, cx + 32, cy + 32, fill=fill, outline="#333", width=2)
            c.create_text(cx, cy - 8, text=f"M{n}", font=("Helvetica", 14, "bold"))
            c.create_text(cx, cy + 10, text=spin, font=("Helvetica", 9))
            c.create_text(cx, cy + 44, text=name, font=("Helvetica", 9))

    def _set_rc_bar(self, i, us):
        cv, v = self.rc_bars[i]
        cv.delete("all")
        frac = min(max((us - 1000) / 1000.0, 0.0), 1.0)
        cv.create_rectangle(0, 0, 170 * frac, 14, fill="#1976d2", outline="")
        cv.create_line(85, 0, 85, 14, fill="#555")
        v.config(text=str(us))

    # ------------------------------------------------------------- messages
    def _handle(self, f):
        kind = f[0]
        try:
            if kind == "HB":
                self.last_hb = time.time()
                if f[1] == "NOT_SAFE":
                    self.state_lbl.config(text="state: NOT SAFE - pre-flight check failed",
                                          foreground=RED)
                else:
                    self.state_lbl.config(text=f"state: {f[1]}", foreground="black")
                self.uptime_lbl.config(text=f"uptime: {f[2]} s")
            elif kind == "SYS":
                esc, imu, name, baro, rc = int(f[1]), int(f[2]), f[3], int(f[4]), int(f[5])
                self._set_check("esc", bool(esc), "ready" if esc else "FAULT")
                self._set_check("imu", bool(imu), name if imu else "not found")
                self._set_check("baro", bool(baro), "ok" if baro else "not found")
                self._set_check("rc", bool(rc), "link ok" if rc else self.rc_why)
                if rc:
                    self.rc_why = "no signal"
                if len(f) > 6 and not int(f[6]):
                    self._set_check("gps", False, "no data")
                    self.sens["gpsfix"].config(text="no data")
                if len(f) > 7:
                    comp = int(f[7])
                    self._set_check("compass", {0: False, 2: None}.get(comp, True),
                                    {0: "not found", 2: "compass off while armed"}.get(comp, "ok"))
                    if comp != 1:
                        self.sens["hdg"].config(text="-")
                        self.sens["mag"].config(text="-")
            elif kind == "ATT":
                v = [int(x) for x in f[1:9]]
                self.roll, self.pitch = v[0] / 100.0, v[1] / 100.0
                gx, gy, gz = (x / 10.0 for x in v[2:5])
                ax, ay, az = v[5:8]
                self.sens["roll"].config(text=f"{self.roll:+7.2f}")
                self.sens["pitch"].config(text=f"{self.pitch:+7.2f}")
                self.sens["gyro"].config(text=f"{gx:+6.1f} {gy:+6.1f} {gz:+6.1f}")
                self.sens["acc"].config(text=f"{ax:+5d} {ay:+5d} {az:+5d}")
                g = math.sqrt(ax * ax + ay * ay + az * az)
                still = max(abs(gx), abs(gy), abs(gz)) < 5.0
                level = abs(self.roll) < 5 and abs(self.pitch) < 5
                ok = (0.9 < g / 1000 < 1.1) and still and level
                self._set_check("level", ok if (still or level) else False,
                                f"{g/1000:.2f} g, {'still' if still else 'MOVING'}")
                self._draw_horizon()
            elif kind == "BAR":
                p, t, a = int(f[1]), int(f[2]), int(f[3])
                self.sens["press"].config(text=str(p))
                self.sens["temp"].config(text=f"{t/100:.1f}")
                self.sens["alt"].config(text=str(a))
            elif kind == "GPS":
                fix, fix_ok, sats = int(f[1]), int(f[2]), int(f[3])
                lat, lon = int(f[4]) / 1e7, int(f[5]) / 1e7
                alt, hacc, spd = int(f[6]) / 1000.0, int(f[7]) / 1000.0, int(f[8]) / 1000.0
                names = {0: "no fix", 1: "DR", 2: "2D", 3: "3D", 4: "3D+DR", 5: "time"}
                good = fix >= 3 and fix_ok
                self._set_check("gps", good if fix >= 2 else None,
                                f"{names.get(fix, '?')}, {sats} sats")
                self.sens["gpsfix"].config(text=f"{names.get(fix, '?')} / {sats}")
                if fix >= 2:
                    self.sens["lat"].config(text=f"{lat:+.7f}")
                    self.sens["lon"].config(text=f"{lon:+.7f}")
                    self.sens["galt"].config(text=f"{alt:.1f}")
                    self.sens["hacc"].config(text=f"{hacc:.1f}")
                    self.sens["gspd"].config(text=f"{spd:.2f}")
                else:
                    for k in ("lat", "lon", "galt", "hacc", "gspd"):
                        self.sens[k].config(text="-")
            elif kind == "MAG":
                hdg = int(f[1]) / 100.0
                mx, my, mz = int(f[2]), int(f[3]), int(f[4])
                self._set_check("compass", True, "reading")
                self.sens["hdg"].config(text=f"{hdg:6.2f}")
                self.sens["mag"].config(text=f"{mx:+5d} {my:+5d} {mz:+5d}")
            elif kind == "RC":
                link = int(f[1])
                chans = [int(x) for x in f[2:8]]
                # newer firmware adds the calibrated sticks: show what the board uses
                shown = [int(x) for x in f[8:12]] + chans[4:] if len(f) >= 12 else chans
                for i, us in enumerate(shown):
                    self._set_rc_bar(i, us)
                if self.rc_dialog:
                    self.rc_dialog.on_rc(link, chans)
                arm_on = link and chans[4] > 1500
                self._set_check("arm", not arm_on if link else None,
                                ("ON - turn it off" if arm_on else "off") if link else "no receiver")
                self.rc_link = bool(link)
            elif kind == "RCD":
                now = [int(x) for x in f[1:5]]
                if self.rcd and not self.rc_link:
                    why, check = receiver_fault(self.rcd, now)
                    if why != self.rc_why and check:
                        self._log("RECEIVER: " + check)
                    self.rc_why = why
                self.rcd = now
            elif kind == "RCCAL":
                self._log("calibration " + f[1].lower() + ": channel %s, %s / %s / %s%s" %
                          (f[2], f[3], f[4], f[5], ", reversed" if f[6] == "1" else ""))
            elif kind == "MOT":
                us = [int(x) for x in f[1:5]]
                self.test_motor = int(f[5])
                self.mot_lbl.config(text="ESC outputs: " + "  ".join(
                    f"M{i+1}={u}" for i, u in enumerate(us)))
                self._draw_motors()
            elif kind in ("ACK", "NAK"):
                if f[1] == "RCCAL":
                    if self.rc_dialog:
                        self.rc_dialog.on_reply(kind == "ACK", f[2:])
                    if kind == "ACK" and f[2] in ("KEEP", "SET"):
                        return
                if kind == "NAK" and f[1] == "MOTOR":
                    self.want_motor = 0
                if not (kind == "ACK" and f[1] == "MOTOR"):
                    self._log(("OK  " if kind == "ACK" else "NO  ") + " ".join(f[1:]))
        except (IndexError, ValueError):
            pass

    def _tick(self):
        try:
            while True:
                kind, data = self.link.q.get_nowait()
                if kind == "msg":
                    self._handle(data)
                elif kind == "text":
                    self._log(data)
                else:
                    self._log("serial error: " + data)
        except queue.Empty:
            pass

        alive = self.connected and (time.time() - self.last_hb) < HB_TIMEOUT_S
        if not self.connected:
            self.status_lbl.config(text="  DISCONNECTED  ", bg=GREY)
        elif alive:
            self.status_lbl.config(text="  FC CONNECTED  ", bg=GREEN)
        else:
            self.status_lbl.config(text="  NO HEARTBEAT  ", bg=RED)
        self._set_check("hb", alive if self.connected else None,
                        "heartbeat ok" if alive else ("no heartbeat" if self.connected else "-"))

        # keep a requested motor alive (board stops it after 2 s otherwise)
        if self.want_motor and alive and time.time() - self.last_motor_send > MOTOR_REFRESH_S:
            self.link.send(f"MOTOR {self.want_motor} {self.us_var.get()}")
            self.last_motor_send = time.time()
        if self.want_motor and not alive:
            self.want_motor = 0
        if self.rc_dialog:
            self.rc_dialog.tick(alive)

        self.root.after(50, self._tick)


def main():
    root = tk.Tk()
    app = App(root, sys.argv[1] if len(sys.argv) > 1 else None)
    if len(sys.argv) > 1:
        root.after(300, app._toggle)
    root.protocol("WM_DELETE_WINDOW", lambda: (app.link.close(), root.destroy()))
    root.mainloop()


if __name__ == "__main__":
    main()
