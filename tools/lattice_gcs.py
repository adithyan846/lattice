#!/usr/bin/env python3
"""
lattice_gcs.py - simple ground station for the Lattice flight controller.

Talks to app/src/gcs_link.c over the board's USB serial port (UART0).
Shows: FC connected / heartbeat, flight state, pre-flight checks (ESC, IMU,
barometer, receiver), attitude horizon, raw IMU, barometer, live RC sticks,
and lets you spin ONE motor at a time for a PROPS-OFF test.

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
                self._set_check("rc", bool(rc), "link ok" if rc else "no signal")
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
                for i, us in enumerate(chans):
                    self._set_rc_bar(i, us)
                arm_on = link and chans[4] > 1500
                self._set_check("arm", not arm_on if link else None,
                                ("ON - turn it off" if arm_on else "off") if link else "no receiver")
            elif kind == "MOT":
                us = [int(x) for x in f[1:5]]
                self.test_motor = int(f[5])
                self.mot_lbl.config(text="ESC outputs: " + "  ".join(
                    f"M{i+1}={u}" for i, u in enumerate(us)))
                self._draw_motors()
            elif kind in ("ACK", "NAK"):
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
