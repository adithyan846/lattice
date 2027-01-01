#!/usr/bin/env python3
"""Lattice PID Tuner - ground station for the ARIES v3 flight controller.

    python3 tools/tuner/lattice_tuner.py

Connects to the flight controller's link (app/src/tune_link.h) through
  - Wi-Fi: the ESP32 on the drone joins your Wi-Fi/phone hotspot (found as
    lattice-drone.local), or makes its own network "Lattice-Drone", or
  - USB:   the ARIES board's own USB port (no extra hardware, up to 100 Hz).

Tabs: Live & Tune (plots + parameters), Events (what the board reported),
Flight logs (recorded by the ESP32: download, view, automatic health check).
Parameters change in the board's RAM at once; "Save to board" stores them in
the board's flash so they survive a power cycle.
"""

import csv
import json
import os
import queue
import sys
import threading
import time

import numpy as np
import pyqtgraph as pg
from pyqtgraph.Qt import QtCore, QtGui, QtWidgets

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tune_proto as tp  # noqa: E402
import gs_panels  # noqa: E402

APP_NAME = "Lattice PID Tuner"
LOOP_HZ = 500
STREAM_RATES = [50, 100, 125, 250]
DEFAULT_RATE = 100
ESP_ITEM = f"Wi-Fi: drone's ESP32 ({tp.ESP_IP or tp.ESP_NAME})"
ESP_RATE = 100                          # the ESP32 sets its own stream rate

WINDOWS_S = [5, 10, 20, 30]
CAP = 250 * 60                          # 60 s at the highest stream rate

AXES = ["Roll", "Pitch", "Yaw"]
# sample buffer columns
C_T = 0
C_SP, C_GY, C_P, C_I, C_D, C_OUT = 1, 4, 7, 10, 13, 16
C_ROLL, C_PITCH, C_THR, C_MOT = 19, 20, 21, 22
NCOL = 26

PING_PERIOD_S = 1.0
HB_TIMEOUT_S = 2.0
SET_RETRY_S = 0.6
SET_TRIES = 3

# Parameter -> orchestrator.c #define, for "Export as C".  Roll and pitch
# share ORCH_RATE_* in the firmware.
EXPORT_MAP = [
    ("RATE_ROLL_P", "ORCH_RATE_KP", "PID_GAIN"),
    ("RATE_ROLL_I", "ORCH_RATE_KI", "PID_GAIN"),
    ("RATE_ROLL_D", "ORCH_RATE_KD", "PID_GAIN"),
    ("RATE_ROLL_IMAX", "ORCH_RATE_I_LIMIT", "F16"),
    ("RATE_ROLL_OMAX", "ORCH_RATE_OUT_LIMIT", "F16"),
    ("RATE_ROLL_DLPF", "ORCH_RATE_D_CUTOFF_HZ", "F16"),
    ("RATE_YAW_P", "ORCH_YAW_KP", "PID_GAIN"),
    ("RATE_YAW_I", "ORCH_YAW_KI", "PID_GAIN"),
    ("RATE_YAW_D", "ORCH_YAW_KD", "PID_GAIN"),
    ("RATE_YAW_IMAX", "ORCH_YAW_I_LIMIT", "F16"),
    ("RATE_YAW_OMAX", "ORCH_YAW_OUT_LIMIT", "F16"),
    ("RATE_YAW_DLPF", "ORCH_YAW_D_CUTOFF_HZ", "F16"),
    ("ANGLE_P", "ORCH_ANGLE_KP", "F16"),
    ("ANGLE_MAXRATE", "ORCH_ANGLE_MAX_RATE_DPS", "F16"),
    ("GYRO_LPF_HZ", "ORCH_GYRO_LPF_HZ", "F16"),
    ("ITERM_TAKEOFF", "ORCH_ITERM_TAKEOFF_THR", "F16"),
    ("ACC_TRIM_ROLL", "ORCH_ACC_TRIM_ROLL_DEG", "F16"),
    ("ACC_TRIM_PITCH", "ORCH_ACC_TRIM_PITCH_DEG", "F16"),
]

# Okabe-Ito colours: distinguishable with colour blindness, readable on black
COL_SP = (240, 228, 66)        # yellow
COL_GY = (86, 180, 233)        # sky blue
COL_P = (230, 159, 0)          # orange
COL_I = (0, 158, 115)          # green
COL_D = (204, 121, 167)        # pink
COL_OUT = (220, 220, 220)      # light grey
COL_MOT = [(230, 159, 0), (86, 180, 233), (0, 158, 115), (204, 121, 167)]


# =============================================================================
# Link reader thread
# =============================================================================

class LinkThread:
    """Reads the link in the background; decoded messages go to a queue."""

    def __init__(self, link):
        self.link = link
        self.q = queue.Queue()
        self.parser = tp.Parser()
        self._stop = threading.Event()
        self._t = threading.Thread(target=self._run, daemon=True)
        self._t.start()

    def _run(self):
        while not self._stop.is_set():
            try:
                data = self.link.recv()
            except Exception as e:            # unplugged, port gone
                if not self._stop.is_set():
                    self.q.put(("error", str(e)))
                return
            if data:
                for m in self.parser.feed(data):
                    self.q.put(m)

    def send(self, frame):
        try:
            self.link.send(frame)
        except Exception as e:
            self.q.put(("error", str(e)))

    def close(self):
        self._stop.set()
        self._t.join(0.5)
        try:
            self.link.close()
        except Exception:
            pass


# =============================================================================
# Parameter table
# =============================================================================

class ValueSpin(QtWidgets.QDoubleSpinBox):
    """Spin box that ignores the mouse wheel (no accidental gain changes while
    scrolling the table) and sends on Enter."""

    enter = QtCore.Signal()

    def __init__(self):
        super().__init__()
        self.setFocusPolicy(QtCore.Qt.FocusPolicy.StrongFocus)
        self.setKeyboardTracking(False)
        self.setButtonSymbols(QtWidgets.QAbstractSpinBox.ButtonSymbols.NoButtons)
        self.setAlignment(QtCore.Qt.AlignmentFlag.AlignRight)

    def wheelEvent(self, e):
        e.ignore()

    def keyPressEvent(self, e):
        if e.key() in (QtCore.Qt.Key.Key_Return, QtCore.Qt.Key.Key_Enter):
            self.interpretText()
            self.enter.emit()
            return
        super().keyPressEvent(e)


class ParamPanel(QtWidgets.QWidget):
    send_requested = QtCore.Signal(list)        # [(id, raw), ...]
    reset_requested = QtCore.Signal()

    COLS = ["Parameter", "New value", "On board", "Default"]

    def __init__(self):
        super().__init__()
        self.params = {}            # id -> tp.Param (board value)
        self.spins = {}             # id -> ValueSpin
        self.armed = False

        self.table = QtWidgets.QTableWidget(0, len(self.COLS))
        self.table.setHorizontalHeaderLabels(self.COLS)
        self.table.verticalHeader().setVisible(False)
        self.table.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectionBehavior.SelectRows)
        self.table.setSelectionMode(QtWidgets.QAbstractItemView.SelectionMode.SingleSelection)
        self.table.setEditTriggers(QtWidgets.QAbstractItemView.EditTrigger.NoEditTriggers)
        hh = self.table.horizontalHeader()
        hh.setSectionResizeMode(0, QtWidgets.QHeaderView.ResizeMode.ResizeToContents)
        for c in (1, 2, 3):
            hh.setSectionResizeMode(c, QtWidgets.QHeaderView.ResizeMode.Stretch)

        self.btn_dn = QtWidgets.QPushButton("−10%")
        self.btn_up = QtWidgets.QPushButton("+10%")
        self.btn_dn.setToolTip("Lower the selected parameter by 10% (then Send)")
        self.btn_up.setToolTip("Raise the selected parameter by 10% (then Send)")
        self.btn_dn.clicked.connect(lambda: self._nudge(0.9))
        self.btn_up.clicked.connect(lambda: self._nudge(1.1))

        self.btn_send = QtWidgets.QPushButton("Send changes")
        self.btn_send.setToolTip("Send every changed value to the board (Ctrl+Enter).\n"
                                 "Enter in a value box sends just that one.")
        self.btn_send.clicked.connect(self.send_all)
        self.btn_undo = QtWidgets.QPushButton("Discard")
        self.btn_undo.setToolTip("Put the boxes back to the values on the board")
        self.btn_undo.clicked.connect(self.discard)
        self.btn_reset = QtWidgets.QPushButton("Reset board to defaults…")
        self.btn_reset.clicked.connect(self._confirm_reset)

        QtGui.QShortcut(QtGui.QKeySequence("Ctrl+Return"), self, self.send_all)

        self.note = QtWidgets.QLabel()
        self.note.setWordWrap(True)

        row1 = QtWidgets.QHBoxLayout()
        row1.addWidget(self.btn_dn)
        row1.addWidget(self.btn_up)
        row1.addStretch(1)
        row1.addWidget(self.btn_undo)
        row1.addWidget(self.btn_send)

        lay = QtWidgets.QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.addWidget(self.table, 1)
        lay.addLayout(row1)
        lay.addWidget(self.btn_reset)
        lay.addWidget(self.note)
        self._refresh_buttons()

    # ---- board -> panel

    def clear(self):
        self.params.clear()
        self.spins.clear()
        self.table.setRowCount(0)
        self._refresh_buttons()

    def complete(self):
        return bool(self.params) and len(self.params) == next(iter(self.params.values())).count

    def missing_ids(self):
        if not self.params:
            return []
        n = next(iter(self.params.values())).count
        return [i for i in range(n) if i not in self.params]

    def update_param(self, p: tp.Param):
        old = self.params.get(p.id)
        if self.table.rowCount() < p.count:
            self.table.setRowCount(p.count)

        spin = self.spins.get(p.id)
        if spin is None:
            spin = ValueSpin()
            spin.setDecimals(p.decimals)
            spin.setRange(p.raw_min / p.scale(), p.raw_max / p.scale())
            spin.setSingleStep(max(1, (p.raw_max - p.raw_min) // 1000) / p.scale())
            spin.valueChanged.connect(self._refresh_buttons)
            spin.enter.connect(lambda i=p.id: self.send_one(i))
            self.spins[p.id] = spin
            self.table.setCellWidget(p.id, 1, spin)

            name = QtWidgets.QTableWidgetItem(p.name)
            tip = f"range {p.fmt(p.raw_min)} .. {p.fmt(p.raw_max)}"
            if not p.armed_ok:
                tip += "\nchanges only while DISARMED"
            name.setToolTip(tip)
            self.table.setItem(p.id, 0, name)
            for c in (2, 3):
                it = QtWidgets.QTableWidgetItem()
                it.setTextAlignment(QtCore.Qt.AlignmentFlag.AlignRight | QtCore.Qt.AlignmentFlag.AlignVCenter)
                self.table.setItem(p.id, c, it)

        # Follow the board unless the user has typed a different value.
        was_pending = old is not None and self._raw(p.id) != old.raw
        self.params[p.id] = p
        if old is None or not was_pending or self._raw(p.id) == p.raw:
            spin.blockSignals(True)
            spin.setValue(p.value)
            spin.blockSignals(False)

        self.table.item(p.id, 2).setText(p.fmt())
        self.table.item(p.id, 3).setText(p.fmt(p.raw_default))
        self.table.item(p.id, 3).setForeground(
            QtGui.QBrush(QtGui.QColor(140, 140, 140) if p.raw == p.raw_default else QtGui.QColor(230, 159, 0)))
        self._apply_lock(p.id)
        self._refresh_buttons()

    def accept_board_value(self, pid):
        """After a SET reply: the board's value wins (also when refused)."""
        p = self.params.get(pid)
        spin = self.spins.get(pid)
        if p and spin:
            spin.blockSignals(True)
            spin.setValue(p.value)
            spin.blockSignals(False)
            self._refresh_buttons()

    def set_armed(self, armed):
        if armed == self.armed:
            return
        self.armed = armed
        for pid in self.spins:
            self._apply_lock(pid)
        self._refresh_buttons()

    # ---- profiles

    def values_by_name(self):
        return {p.name: p.fmt() for p in self.params.values()}

    def load_values(self, values: dict):
        """Put profile values into the boxes (pending).  Returns unknown names."""
        names = {p.name: pid for pid, p in self.params.items()}
        unknown = []
        for name, val in values.items():
            pid = names.get(name)
            if pid is None:
                unknown.append(name)
                continue
            self.spins[pid].setValue(float(val))
        return unknown

    # ---- panel -> board

    def pending(self):
        return [(pid, self._raw(pid)) for pid, p in sorted(self.params.items())
                if self._raw(pid) != p.raw and self.spins[pid].isEnabled()]

    def send_all(self):
        items = self.pending()
        if items:
            self.send_requested.emit(items)

    def send_one(self, pid):
        p = self.params.get(pid)
        if p and self._raw(pid) != p.raw:
            self.send_requested.emit([(pid, self._raw(pid))])

    def discard(self):
        for pid in self.params:
            self.accept_board_value(pid)

    # ---- internals

    def _raw(self, pid):
        p = self.params[pid]
        return int(round(self.spins[pid].value() * p.scale()))

    def _apply_lock(self, pid):
        p = self.params.get(pid)
        if p is None:
            return
        locked = self.armed and not p.armed_ok
        self.spins[pid].setEnabled(not locked)
        item = self.table.item(pid, 0)
        if locked:
            item.setForeground(QtGui.QBrush(QtGui.QColor(128, 128, 128)))
        else:
            item.setData(QtCore.Qt.ItemDataRole.ForegroundRole, None)   # theme colour
        f = item.font()
        f.setItalic(locked)
        item.setFont(f)

    def _nudge(self, factor):
        rows = self.table.selectionModel().selectedRows()
        if not rows:
            return
        pid = rows[0].row()
        spin = self.spins.get(pid)
        if spin and spin.isEnabled():
            spin.setValue(spin.value() * factor)

    def _confirm_reset(self):
        r = QtWidgets.QMessageBox.question(
            self, "Reset to defaults",
            "Set every parameter on the board back to the firmware defaults?\n"
            "(Only works while disarmed.)")
        if r == QtWidgets.QMessageBox.StandardButton.Yes:
            self.reset_requested.emit()

    def _refresh_buttons(self):
        pend = {pid for pid, _ in self.pending()} if self.params else set()
        for pid in self.spins:
            changed = pid in pend
            self.spins[pid].setStyleSheet("background:#5a4a00; color:white;" if changed else "")
        n = len(pend)
        self.btn_send.setText(f"Send changes ({n})" if n else "Send changes")
        self.btn_send.setEnabled(n > 0)
        self.btn_undo.setEnabled(n > 0)
        self.btn_reset.setEnabled(bool(self.params) and not self.armed)
        has = bool(self.params)
        self.btn_dn.setEnabled(has)
        self.btn_up.setEnabled(has)
        if self.armed:
            self.note.setText("ARMED: grey parameters are locked. Gains may be lowered "
                              "freely but raised at most 2x per change.")
        else:
            self.note.setText("Changed values are highlighted. Enter sends one, "
                              "Ctrl+Enter sends all.")


# =============================================================================
# Main window
# =============================================================================

class MainWindow(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle(APP_NAME)
        self.resize(1400, 860)
        self.settings = QtCore.QSettings("Lattice", "PIDTuner")

        self.link = None
        self.target = None
        self.connect_time = 0.0
        self._reset_session()

        self.buf = np.zeros((CAP, NCOL))
        self.n = 0
        self.paused = False

        self.csv_file = None
        self.csv_writer = None
        self.csv_event = ""

        self._build_ui()

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(33)                    # ~30 fps

    # ------------------------------------------------------------------ UI

    def _build_ui(self):
        # --- connection bar
        self.port_box = QtWidgets.QComboBox()
        self.port_box.setMinimumWidth(300)
        self.btn_rescan = QtWidgets.QPushButton("↻")
        self.btn_rescan.setToolTip("Look for serial ports again")
        self.btn_rescan.setFixedWidth(32)
        self.btn_rescan.clicked.connect(self._fill_ports)
        self.btn_connect = QtWidgets.QPushButton("Connect")
        self.btn_connect.clicked.connect(self._toggle_connect)

        self.rate_box = QtWidgets.QComboBox()
        for r in STREAM_RATES:
            self.rate_box.addItem(f"{r} Hz", r)
        self.rate_box.setCurrentIndex(STREAM_RATES.index(int(self.settings.value("rate", DEFAULT_RATE))))
        self.rate_box.setToolTip("Samples per second from the board (control loop runs at 500 Hz)")
        self.rate_box.currentIndexChanged.connect(self._rate_changed)

        self.lbl_link = QtWidgets.QLabel("Not connected")
        self.lbl_state = QtWidgets.QLabel("")
        self.lbl_state.setMinimumWidth(110)
        self.lbl_state.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)

        bar = QtWidgets.QHBoxLayout()
        bar.addWidget(QtWidgets.QLabel("Link"))
        bar.addWidget(self.port_box)
        bar.addWidget(self.btn_rescan)
        bar.addWidget(self.btn_connect)
        bar.addSpacing(16)
        bar.addWidget(QtWidgets.QLabel("Stream"))
        bar.addWidget(self.rate_box)
        bar.addSpacing(16)
        bar.addWidget(self.lbl_state)
        bar.addWidget(self.lbl_link, 1)
        btn_help = QtWidgets.QPushButton("Help")
        btn_help.setToolTip("How to use this app (opens the guide)")
        btn_help.clicked.connect(lambda: QtGui.QDesktopServices.openUrl(QtCore.QUrl.fromLocalFile(
            os.path.join(os.path.dirname(os.path.abspath(__file__)), "README.md"))))
        bar.addWidget(btn_help)

        # --- plot controls
        self.axis_group = QtWidgets.QButtonGroup(self)
        axis_row = QtWidgets.QHBoxLayout()
        for i, name in enumerate(AXES):
            rb = QtWidgets.QRadioButton(name)
            if i == 0:
                rb.setChecked(True)
            self.axis_group.addButton(rb, i)
            axis_row.addWidget(rb)
        self.axis_group.idToggled.connect(lambda *_: self._redraw(force=True))

        self.win_box = QtWidgets.QComboBox()
        for w in WINDOWS_S:
            self.win_box.addItem(f"{w} s", w)
        self.win_box.setCurrentIndex(1)
        self.win_box.currentIndexChanged.connect(lambda *_: self._redraw(force=True))

        self.btn_pause = QtWidgets.QPushButton("Pause")
        self.btn_pause.setCheckable(True)
        self.btn_pause.setToolTip("Freeze the plots to zoom and look (data keeps recording)")
        self.btn_pause.toggled.connect(self._pause)
        self.btn_rec = QtWidgets.QPushButton("Record CSV")
        self.btn_rec.setCheckable(True)
        self.btn_rec.toggled.connect(self._record)

        axis_row.addSpacing(16)
        axis_row.addWidget(QtWidgets.QLabel("Window"))
        axis_row.addWidget(self.win_box)
        axis_row.addStretch(1)
        axis_row.addWidget(self.btn_pause)
        axis_row.addWidget(self.btn_rec)

        # --- plots
        pg.setConfigOptions(antialias=False)
        self.glw = pg.GraphicsLayoutWidget()
        self.p_rate = self.glw.addPlot(row=0, col=0)
        self.p_pid = self.glw.addPlot(row=1, col=0)
        self.p_mot = self.glw.addPlot(row=2, col=0)
        self.p_rate.setTitle("Rate: setpoint vs gyro (deg/s)")
        self.p_pid.setTitle("PID terms (fraction of full motor command)")
        self.p_mot.setTitle("Motors (µs)")
        for p in (self.p_rate, self.p_pid, self.p_mot):
            p.showGrid(x=True, y=True, alpha=0.25)
            p.addLegend(offset=(8, 4), labelTextSize="9pt")
            p.setClipToView(True)
        self.p_pid.setXLink(self.p_rate)
        self.p_mot.setXLink(self.p_rate)
        self.p_mot.setLabel("bottom", "time (s, 0 = now)")

        def pen(c, w=1.5, dash=False):
            return pg.mkPen(color=c, width=w,
                            style=QtCore.Qt.PenStyle.DashLine if dash else QtCore.Qt.PenStyle.SolidLine)

        self.c_sp = self.p_rate.plot(pen=pen(COL_SP, 2), name="setpoint")
        self.c_gy = self.p_rate.plot(pen=pen(COL_GY, 1.5), name="gyro")
        self.c_p = self.p_pid.plot(pen=pen(COL_P), name="P")
        self.c_i = self.p_pid.plot(pen=pen(COL_I), name="I")
        self.c_d = self.p_pid.plot(pen=pen(COL_D), name="D")
        self.c_out = self.p_pid.plot(pen=pen(COL_OUT, 1.5, dash=True), name="output")
        self.c_mot = [self.p_mot.plot(pen=pen(COL_MOT[m]), name=f"M{m + 1}") for m in range(4)]

        plots = QtWidgets.QWidget()
        pl = QtWidgets.QVBoxLayout(plots)
        pl.setContentsMargins(0, 0, 0, 0)
        pl.addLayout(axis_row)
        pl.addWidget(self.glw, 1)

        # --- parameters + profiles
        self.params = ParamPanel()
        self.params.send_requested.connect(self._send_params)
        self.params.reset_requested.connect(self._reset_defaults)

        self.btn_save = QtWidgets.QPushButton("Save profile…")
        self.btn_load = QtWidgets.QPushButton("Load profile…")
        self.btn_export = QtWidgets.QPushButton("Export as C…")
        self.btn_save.clicked.connect(self._save_profile)
        self.btn_load.clicked.connect(self._load_profile)
        self.btn_export.clicked.connect(self._export_c)
        self.btn_level = QtWidgets.QPushButton("Level calibration…")
        self.btn_level.setToolTip("Measure the level trim: drone disarmed, still, on a level surface.\n"
                                  "Same as the stick command: throttle down + yaw left + pitch back, 2 s.")
        self.btn_level.clicked.connect(self._level_cal)
        self.chk_auto = QtWidgets.QCheckBox("Send profile on connect")
        self.chk_auto.setToolTip("The board forgets tuned values when powered off.\n"
                                 "With this on, the last loaded/saved profile is sent\n"
                                 "every time the board connects or restarts.")
        self.chk_auto.setChecked(self.settings.value("auto_profile", "false") == "true")
        self.chk_auto.toggled.connect(lambda v: self.settings.setValue("auto_profile", "true" if v else "false"))
        self.lbl_profile = QtWidgets.QLabel()
        self._show_profile_name()

        prof = QtWidgets.QGridLayout()
        prof.addWidget(self.btn_save, 0, 0)
        prof.addWidget(self.btn_load, 0, 1)
        prof.addWidget(self.btn_export, 0, 2)
        prof.addWidget(self.chk_auto, 1, 0, 1, 2)
        prof.addWidget(self.btn_level, 1, 2)
        prof.addWidget(self.lbl_profile, 2, 0, 1, 3)

        # board flash: save / load / erase
        self.lbl_store = QtWidgets.QLabel("Board flash: —")
        self.btn_bsave = QtWidgets.QPushButton("Save to board")
        self.btn_bsave.setToolTip("Store the values in use in the board's flash: kept after power-off")
        self.btn_bload = QtWidgets.QPushButton("Load from board")
        self.btn_bload.setToolTip("Go back to the values saved in the board's flash")
        self.btn_berase = QtWidgets.QPushButton("Erase saved…")
        self.btn_berase.setToolTip("Forget the saved values: firmware defaults from the next power-on")
        self.btn_bsave.clicked.connect(self._store_save)
        self.btn_bload.clicked.connect(self._store_load)
        self.btn_berase.clicked.connect(self._store_erase)
        self.store = None
        bm = QtWidgets.QGroupBox("Board memory")
        bml = QtWidgets.QGridLayout(bm)
        bml.addWidget(self.lbl_store, 0, 0, 1, 3)
        bml.addWidget(self.btn_bsave, 1, 0)
        bml.addWidget(self.btn_bload, 1, 1)
        bml.addWidget(self.btn_berase, 1, 2)
        lp = QtWidgets.QGroupBox("Laptop profiles")
        lp.setLayout(prof)

        right = QtWidgets.QWidget()
        rl = QtWidgets.QVBoxLayout(right)
        rl.setContentsMargins(6, 0, 0, 0)
        title = QtWidgets.QLabel("<b>Parameters</b> — changes act at once; <b>Save to board</b> keeps them")
        title.setWordWrap(True)
        rl.addWidget(title)
        rl.addWidget(self.params, 1)
        rl.addWidget(bm)
        rl.addWidget(lp)

        split = QtWidgets.QSplitter()
        split.addWidget(plots)
        split.addWidget(right)
        split.setStretchFactor(0, 3)
        split.setStretchFactor(1, 2)
        split.setSizes([880, 520])

        self.events = gs_panels.EventsPanel()
        self.logs = gs_panels.LogsPanel(self.settings)
        self.tabs = QtWidgets.QTabWidget()
        self.tabs.addTab(split, "Live && Tune")
        self.tabs.addTab(self.events, "Events")
        self.tabs.addTab(self.logs, "Flight logs")
        self.tabs.currentChanged.connect(self._tab_changed)

        central = QtWidgets.QWidget()
        cl = QtWidgets.QVBoxLayout(central)
        cl.addLayout(bar)
        cl.addWidget(self.tabs, 1)
        self.setCentralWidget(central)

        self.status = self.statusBar()
        self._fill_ports()
        self._set_profile_buttons()

    def _fill_ports(self):
        current = self.port_box.currentText()
        self.port_box.clear()
        self.port_box.addItem(ESP_ITEM, "esp")
        try:
            import serial.tools.list_ports
            ports = sorted(serial.tools.list_ports.comports(), key=lambda p: p.device)
        except Exception:
            ports = []
        for p in ports:
            label = p.device + (f"  ({p.description})" if p.description and p.description != "n/a" else "")
            self.port_box.addItem(label, p.device)
        last = self.settings.value("target", "")
        for i in range(self.port_box.count()):
            if self.port_box.itemData(i) == last or self.port_box.itemText(i) == current:
                self.port_box.setCurrentIndex(i)
                break

    # ------------------------------------------------------------- session

    def _reset_session(self):
        self.last_hb = None
        self.last_text = ""
        self.last_hb_time = 0.0
        self.last_ping = 0.0
        self.last_stream_req = 0.0
        self.list_requested = 0.0
        self.profile_sent = False
        self.inflight = {}              # id -> [raw, sent_time, tries]
        self.prev_count = None
        self.lost = 0
        self.t_raw_prev = None
        self.t_wrap = 0
        self.rate_times = []
        self._refused_shown = {}         # id -> refusal already shown

    def _toggle_connect(self):
        if self.link:
            self._disconnect("Disconnected")
            return
        target = self.port_box.currentData()
        self.lbl_link.setText(f"Connecting to {target}…")
        QtWidgets.QApplication.setOverrideCursor(QtCore.Qt.CursorShape.WaitCursor)
        QtWidgets.QApplication.processEvents()
        try:
            link = tp.open_link(target)
        except Exception as e:
            QtWidgets.QApplication.restoreOverrideCursor()
            self.lbl_link.setText("Not connected")
            QtWidgets.QMessageBox.warning(self, APP_NAME, f"Could not connect on {target}:\n\n{e}")
            return
        QtWidgets.QApplication.restoreOverrideCursor()
        if getattr(link, "baud", None) == tp.USB_BAUD and self._rate() > tp.USB_MAX_HZ:
            self.rate_box.setCurrentIndex(STREAM_RATES.index(tp.USB_MAX_HZ))
            self.status.showMessage(f"ARIES USB link: stream limited to {tp.USB_MAX_HZ} Hz", 8000)
        if target == "esp":                 # the ESP32 owns its stream rate (logging)
            self.rate_box.setCurrentIndex(STREAM_RATES.index(ESP_RATE))
            self.rate_box.setEnabled(False)
            self.rate_box.setToolTip("Over Wi-Fi the ESP32 sets the rate (100 Hz) because it also logs")
        self.settings.setValue("target", target)
        self.target = target
        self.link = LinkThread(link)
        self._reset_session()
        self.params.clear()
        self.n = 0
        self.btn_connect.setText("Disconnect")
        self.port_box.setEnabled(False)
        self.btn_rescan.setEnabled(False)
        self.lbl_link.setText("Board found, loading parameters…" if target != "esp"
                              else "Waiting for the drone over Wi-Fi…")
        self.connect_time = time.monotonic()
        self.events.clear()
        self._send(tp.cmd_ping())           # over Wi-Fi this also tells the ESP32 we are here
        self._send(tp.cmd_events_get(1))    # the board's recent history
        self._send(tp.cmd_store_get())
        self._set_profile_buttons()

    def _disconnect(self, why):
        if self.link:
            self.link.send(tp.cmd_stream(0))
            self.link.close()
        self.link = None
        self.btn_connect.setText("Connect")
        self.port_box.setEnabled(True)
        self.btn_rescan.setEnabled(True)
        self.rate_box.setEnabled(True)
        self.rate_box.setToolTip("Samples per second from the board (control loop runs at 500 Hz)")
        self.lbl_link.setText(why)
        self._set_state_label(None)
        self.params.set_armed(False)
        self._set_profile_buttons()

    def _send(self, frame):
        if self.link:
            self.link.send(frame)

    def _rate(self):
        return self.rate_box.currentData()

    def _rate_changed(self, *_):
        self.settings.setValue("rate", self._rate())
        self.last_stream_req = 0.0          # re-request on the next tick

    # ----------------------------------------------------------- main tick

    def _tick(self):
        now = time.monotonic()
        if self.link:
            got_samples = False
            try:
                while True:
                    m = self.link.q.get_nowait()
                    if isinstance(m, tp.Sample):
                        self._on_sample(m)
                        got_samples = True
                    elif isinstance(m, tp.Heartbeat):
                        self._on_heartbeat(m, now)
                    elif isinstance(m, tp.Param):
                        self._on_param(m)
                    elif isinstance(m, tp.Ack):
                        self._on_ack(m)
                    elif isinstance(m, tp.Event):
                        self._on_event(m)
                    elif isinstance(m, tp.StoreStatus):
                        self._on_store(m)
                    elif isinstance(m, tp.Text):
                        line = self.events.add_text(m)
                        if line and line.strip():
                            self.last_text = line.strip()
                    elif isinstance(m, tuple) and m[0] == "error":
                        self._disconnect(f"Link error: {m[1]}")
                        return
            except queue.Empty:
                pass

            if now - self.last_ping > PING_PERIOD_S:
                self._send(tp.cmd_ping())   # keeps the stream alive on the board
                self.last_ping = now

            if self.last_hb is not None:
                self._keep_session(now)
                if now - self.last_hb_time > HB_TIMEOUT_S:
                    self.lbl_link.setText("No data from the board — check power, ESP32 and Wi-Fi")
                    self._set_state_label(None)
            elif now - self.connect_time > 4.0:
                self.lbl_link.setText(
                    "No answer yet. The ESP32 answers but the flight controller does not: "
                    "check the ARIES is powered and its wires to the ESP32."
                    if self.target == "esp" else
                    "No answer yet — is the board powered and running the latest firmware?")

            self._retry_sets(now)
            if got_samples:
                self._redraw()

    def _keep_session(self, now):
        hb = self.last_hb
        if hb.not_safe or hb.starting:
            return              # no flight control (yet): no parameters, no stream
        if hb.stream_hz != self._rate() and now - self.last_stream_req > 1.0:
            self._send(tp.cmd_stream(self._rate()))
            self.last_stream_req = now

        if not self.params.complete():
            if self.list_requested == 0.0:
                self._send(tp.cmd_param_list())
                self.list_requested = now
            elif now - self.list_requested > 2.0:
                missing = self.params.missing_ids() or list(range(hb.param_count))
                for pid in missing[:8]:
                    self._send(tp.cmd_param_get(pid))
                self.list_requested = now - 1.0     # again in 1 s
        elif not self.profile_sent:
            self.profile_sent = True
            self._auto_profile()

    # --------------------------------------------------------- board input

    def _on_heartbeat(self, hb, now):
        if self.last_hb is not None and hb.uptime_ms + 1000 < self.last_hb.uptime_ms:
            # Board restarted: parameters are back to defaults.
            self.status.showMessage("Board restarted — parameters reloaded from the board", 8000)
            self._event("board restarted")
            self.params.clear()
            self.list_requested = 0.0
            self.profile_sent = False
            self.prev_count = None
            self.events.board_restarted()
            self._send(tp.cmd_events_get(1))
            self._send(tp.cmd_store_get())
        if self.last_hb is not None and self.last_hb.starting and not hb.starting:
            # Start-up checks finished: parameters and the board memory exist now.
            self.list_requested = 0.0
            self._send(tp.cmd_store_get())
            if not hb.not_safe:
                self.status.showMessage("Start-up checks finished — flight control running", 8000)
        if hb.proto != tp.PROTO_VERSION and self.last_hb is None:
            self.status.showMessage(f"Board firmware speaks protocol {hb.proto}, this app expects "
                                    f"{tp.PROTO_VERSION} — update the board (make flash) or the app", 0)
        self.last_hb = hb
        self.last_hb_time = now
        self.params.set_armed(hb.armed)
        self._set_state_label(hb)
        self._set_profile_buttons()

        if hb.starting:
            fails = f"   FAILED so far: {', '.join(hb.fails)}." if hb.fails else ""
            step = f"check {hb.startup_step}/6: {hb.step_text}" if 1 <= hb.startup_step <= 6 else hb.step_text
            self.lbl_link.setText(f"Board starting — {step}.{fails}   Board says: “{self.last_text}”"
                                  if self.last_text else f"Board starting — {step}.{fails}")
            self.lbl_link.setToolTip("The board runs its start-up checks before flight control starts.\n"
                                     "Follow every line in the Events tab → Board messages.")
            return

        if hb.not_safe:
            fails = ", ".join(hb.fails) or "unknown item"
            self.lbl_link.setText(
                f"Board self-test FAILED: {fails}.  Flight control is not running, so there is "
                f"nothing to tune.  Fix it, then press RESET on the board.")
            self.lbl_link.setToolTip(
                "Receiver: switch the transmitter on (and bound) before powering the board.\n"
                "Barometer alone does not block flight; ESC, IMU and Receiver do.\n"
                "The board's console prints the full PRE-FLIGHT SUMMARY.")
            return

        rate = len([t for t in self.rate_times if now - t <= 1.0])
        self.rate_times = [t for t in self.rate_times if now - t <= 1.0]
        where = "Wi-Fi (drone)" if self.target == "esp" else self.target
        self.lbl_link.setText(
            f"{where}   |   samples {rate}/s   lost {self.lost}   board drops {hb.tx_dropped}   "
            f"bad CRC {self.link.parser.bad_crc}/{hb.rx_bad}   |   loop: tick max {hb.tick_us_max} µs, "
            f"late max {hb.late_us_max} µs   |   up {hb.uptime_ms // 1000} s"
            + ("" if hb.imu_ok else "   |   IMU FAULT") + ("" if hb.rc_link else "   |   no RC link")
            + (("   |   I-term ON" if hb.airborne else "   |   I-term held (below takeoff throttle)")
               if hb.armed else "")
            + ("   |   LEVEL CALIBRATION…" if hb.leveling else ""))
        self.lbl_link.setToolTip(
            "tick max: longest control tick (must stay well under 2000 µs)\n"
            "late max: how late a tick started because of other work\n"
            "lost: samples missing on the laptop side (Wi-Fi/UART)\n"
            "board drops: samples the board could not queue (link too slow for the stream rate)")

    def _on_param(self, p):
        self.params.update_param(p)
        if p.id in self.inflight:
            want = self.inflight.pop(p.id)[0]
            self.params.accept_board_value(p.id)
            if p.raw == want:
                self.status.showMessage(f"{p.name} = {p.fmt()}", 5000)
                self._event(f"{p.name}={p.fmt()}")
            elif not self._refused_shown.get(p.id):
                self.status.showMessage(f"{p.name}: board uses {p.fmt()} (asked {p.fmt(want)}, clamped to range)", 8000)
            self._refused_shown.pop(p.id, None)

    def _on_ack(self, a):
        if a.cmd == tp.PARAM_SET and not a.ok:
            p = self.params.params.get(a.id)
            name = p.name if p else f"#{a.id}"
            self.status.showMessage(f"{name}: refused — {a.reason()}", 8000)
            self._refused_shown[a.id] = True
        elif a.cmd == tp.PARAM_RESET:
            if a.ok:
                self.status.showMessage("Board parameters reset to defaults", 6000)
                self._event("reset to defaults")
                self.params.clear()
                self.list_requested = 0.0
                self.profile_sent = True        # do not push the profile straight back
            else:
                self.status.showMessage(f"Reset refused — {a.reason()}", 8000)
        elif a.cmd == tp.LEVEL_CAL:
            if a.id == 0 and a.ok:
                self.status.showMessage("Level calibration running — keep the drone still…", 4000)
            elif a.id == 1 and a.ok:
                self.status.showMessage("Level calibration done — new trim arrives in ACC_TRIM_ROLL / "
                                        "ACC_TRIM_PITCH. Save profile to keep it.", 12000)
                self._event("level calibration done")
            else:
                self.status.showMessage(f"Level calibration failed: {tp.LEVEL_STATUS.get(a.status, a.reason())}", 12000)
        elif a.cmd == tp.PARAM_SAVE:
            if a.ok:
                self.status.showMessage("Saved in the board's flash — these values now survive a power cycle", 8000)
            else:
                QtWidgets.QMessageBox.warning(self, APP_NAME, f"Save to board failed: {a.reason()}")
        elif a.cmd == tp.PARAM_LOAD:
            if a.ok:
                self.status.showMessage("Loaded the saved values from the board's flash", 6000)
                self.params.clear()
                self.list_requested = 0.0
                self.profile_sent = True
            else:
                self.status.showMessage(f"Load from board: {a.reason()}", 8000)
        elif a.cmd == tp.PARAM_ERASE:
            if a.ok:
                self.status.showMessage("Saved values erased — the board uses firmware defaults at the next "
                                        "power-on (current values stay until then)", 10000)
            else:
                self.status.showMessage(f"Erase failed: {a.reason()}", 8000)
        elif a.cmd == tp.STREAM and not a.ok:
            if a.id > tp.USB_MAX_HZ:
                self.rate_box.setCurrentIndex(STREAM_RATES.index(tp.USB_MAX_HZ))
                self.status.showMessage(f"This link carries at most {tp.USB_MAX_HZ} Hz — switched to it", 8000)
            else:
                self.status.showMessage(f"Board refused stream rate {a.id} Hz", 6000)

    def _on_event(self, ev):
        if not self.events.add(ev, self.params.params):
            return
        self._event(f"EVENT {ev.text(self.params.params)}")
        if ev.severity >= 2 and time.monotonic() - self.connect_time > 2.0:   # not the history replay
            self.status.showMessage(f"{ev.level.upper()}: {ev.text(self.params.params)}", 15000)
            if ev.severity >= 4:
                QtWidgets.QApplication.beep()
        if ev.code in (21,) and ev.aux == 0:          # level calibration done: re-read the trims
            self.list_requested = 0.0
        n = self.tabs.indexOf(self.events)
        if ev.severity >= 3 and self.tabs.currentIndex() != n:
            self.tabs.setTabText(n, "Events (!)")

    def _on_store(self, st):
        self.store = st
        if st.saved:
            self.lbl_store.setText(f"Board flash: <b>values saved</b> (save #{st.seq})"
                                   + (f", {st.skipped} old names ignored" if st.skipped else ""))
        else:
            self.lbl_store.setText("Board flash: <b>nothing saved</b> — the board starts with firmware defaults")
        self._set_profile_buttons()

    def _store_save(self):
        r = QtWidgets.QMessageBox.question(
            self, "Save to board",
            "Store the values the board is using now in its flash memory?\n\n"
            "They are loaded automatically at every power-on. Only while disarmed; the "
            "board pauses for about half a second while writing.")
        if r == QtWidgets.QMessageBox.StandardButton.Yes:
            self._send(tp.cmd_param_save())

    def _store_load(self):
        self._send(tp.cmd_param_load())

    def _store_erase(self):
        r = QtWidgets.QMessageBox.question(
            self, "Erase saved values",
            "Erase the values saved in the board's flash?\n\nThe board keeps its current values until "
            "it is powered off, then starts with the firmware defaults.")
        if r == QtWidgets.QMessageBox.StandardButton.Yes:
            self._send(tp.cmd_param_erase())

    def _tab_changed(self, i):
        if self.tabs.widget(i) is self.events:
            self.tabs.setTabText(i, "Events")

    def _on_sample(self, s):
        # sample loss from the control-update counter
        div = LOOP_HZ // max(1, self._rate())
        if self.prev_count is not None:
            step = (s.count - self.prev_count) & 0xFFFFFFFF
            if 0 < step < 100000:
                self.lost += max(0, round(step / div) - 1)
        self.prev_count = s.count

        # board time in seconds, unwrapped (u32 µs wraps every 71 min)
        if self.t_raw_prev is not None and s.time_us < self.t_raw_prev - 1_000_000_000:
            self.t_wrap += 1 << 32
        self.t_raw_prev = s.time_us
        t = (s.time_us + self.t_wrap) / 1e6

        row = self.buf[self.n % CAP]
        row[C_T] = t
        row[C_SP:C_SP + 3] = s.rate_sp
        row[C_GY:C_GY + 3] = s.gyro
        row[C_P:C_P + 3] = s.p
        row[C_I:C_I + 3] = s.i
        row[C_D:C_D + 3] = s.d
        row[C_OUT:C_OUT + 3] = s.out
        row[C_ROLL] = s.roll
        row[C_PITCH] = s.pitch
        row[C_THR] = s.throttle
        row[C_MOT:C_MOT + 4] = s.motor_us
        self.n += 1
        self.rate_times.append(time.monotonic())

        if self.csv_writer:
            self.csv_writer.writerow([f"{t:.6f}", s.count, *s.rate_sp, *s.gyro, *s.p, *s.i, *s.d,
                                      *s.out, s.roll, s.pitch, s.throttle, *s.motor_us,
                                      "ARMED" if self.last_hb and self.last_hb.armed else "",
                                      self.csv_event])
            self.csv_event = ""

    # ------------------------------------------------------------- plotting

    def _redraw(self, force=False):
        if (self.paused and not force) or self.n == 0:
            return
        window = self.win_box.currentData()
        rate = max(1, self._rate())
        k = min(self.n, CAP, int(window * rate * 1.2) + 2)
        idx = np.arange(self.n - k, self.n) % CAP
        d = self.buf[idx]
        x = d[:, C_T] - d[-1, C_T]
        keep = x >= -window
        x, d = x[keep], d[keep]

        a = self.axis_group.checkedId()
        self.c_sp.setData(x, d[:, C_SP + a])
        self.c_gy.setData(x, d[:, C_GY + a])
        self.c_p.setData(x, d[:, C_P + a])
        self.c_i.setData(x, d[:, C_I + a])
        self.c_d.setData(x, d[:, C_D + a])
        self.c_out.setData(x, d[:, C_OUT + a])
        for m in range(4):
            self.c_mot[m].setData(x, d[:, C_MOT + m])
        if not self.paused:
            self.p_rate.setXRange(-window, 0, padding=0)
        self.p_rate.setTitle(f"{AXES[a]} rate: setpoint vs gyro (deg/s)")

    def _pause(self, on):
        self.paused = on
        self.btn_pause.setText("Resume" if on else "Pause")
        if not on:
            for p in (self.p_rate, self.p_pid, self.p_mot):
                p.enableAutoRange(axis="y")
            self._redraw(force=True)

    # ------------------------------------------------------------- params

    def _send_params(self, items):
        if not self.link or self.last_hb is None:
            self.status.showMessage("Not connected to the board", 4000)
            return
        now = time.monotonic()
        for pid, raw in items:
            self.inflight[pid] = [raw, now, 1]
            self._refused_shown.pop(pid, None)
            self._send(tp.cmd_param_set(pid, raw))

    def _retry_sets(self, now):
        for pid, (raw, sent, tries) in list(self.inflight.items()):
            if now - sent < SET_RETRY_S:
                continue
            if tries >= SET_TRIES:
                del self.inflight[pid]
                p = self.params.params.get(pid)
                self.status.showMessage(f"{p.name if p else pid}: no reply from the board", 8000)
                continue
            self.inflight[pid] = [raw, now, tries + 1]
            self._send(tp.cmd_param_set(pid, raw))

    def _level_cal(self):
        r = QtWidgets.QMessageBox.question(
            self, "Level calibration",
            "Put the drone on a LEVEL surface (check with a spirit level or a phone\n"
            "level app), disarmed, and do not touch it for 2 seconds.\n\n"
            "The measured trim goes into ACC_TRIM_ROLL / ACC_TRIM_PITCH (board RAM).\n"
            "Save the profile afterwards to keep it.\n\nStart now?")
        if r == QtWidgets.QMessageBox.StandardButton.Yes:
            self._send(tp.cmd_level_cal())

    def _reset_defaults(self):
        self._send(tp.cmd_param_reset())

    # ------------------------------------------------------------ profiles

    def _profile_path(self):
        return self.settings.value("profile", "")

    def _show_profile_name(self):
        path = self._profile_path()
        self.lbl_profile.setText(f"Profile: {os.path.basename(path)}" if path else "Profile: none")
        self.lbl_profile.setToolTip(path)

    def _set_profile_buttons(self):
        have = self.params.complete() if hasattr(self, "params") else False
        for b in (self.btn_save, self.btn_export):
            b.setEnabled(have)
        self.btn_load.setEnabled(have)
        hb = getattr(self, "last_hb", None)
        ok = bool(have and hb is not None and not hb.armed and not hb.not_safe)
        self.btn_level.setEnabled(ok and not hb.leveling)
        self.btn_bsave.setEnabled(ok)
        self.btn_bload.setEnabled(ok and getattr(self, "store", None) is not None and self.store.saved)
        self.btn_berase.setEnabled(ok and getattr(self, "store", None) is not None and self.store.saved)

    def _save_profile(self):
        start = self._profile_path() or os.path.expanduser("~/lattice_tuning/profile.json")
        os.makedirs(os.path.dirname(start), exist_ok=True)
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Save profile", start, "Profile (*.json)")
        if not path:
            return
        if not path.endswith(".json"):
            path += ".json"
        data = {"lattice_tuner_profile": 1, "saved": time.strftime("%Y-%m-%d %H:%M:%S"),
                "params": self.params.values_by_name()}
        with open(path, "w") as f:
            json.dump(data, f, indent=2)
        self.settings.setValue("profile", path)
        self._show_profile_name()
        self.status.showMessage(f"Saved {path} (values on the board)", 6000)

    def _read_profile(self, path):
        with open(path) as f:
            data = json.load(f)
        if "params" not in data:
            raise ValueError("not a Lattice tuner profile")
        # A profile is a set of gains.  The receiver calibration (RC_*) belongs to
        # the transmitter: an old profile must never bring an old one back.
        return {k: v for k, v in data["params"].items() if not k.startswith("RC_")}

    def _load_profile(self):
        start = self._profile_path() or os.path.expanduser("~/lattice_tuning")
        path, _ = QtWidgets.QFileDialog.getOpenFileName(self, "Load profile", start, "Profile (*.json)")
        if not path:
            return
        try:
            values = self._read_profile(path)
        except Exception as e:
            QtWidgets.QMessageBox.warning(self, APP_NAME, f"Could not read {path}:\n{e}")
            return
        unknown = self.params.load_values(values)
        self.settings.setValue("profile", path)
        self._show_profile_name()
        msg = f"Loaded {os.path.basename(path)} into the boxes — check, then Send changes"
        if unknown:
            msg += f" (unknown: {', '.join(unknown)})"
        self.status.showMessage(msg, 10000)

    def _auto_profile(self):
        self._set_profile_buttons()
        path = self._profile_path()
        if not (self.chk_auto.isChecked() and path):
            return
        try:
            values = self._read_profile(path)
        except Exception as e:
            self.status.showMessage(f"Profile not sent: {e}", 8000)
            return
        self.params.load_values(values)
        items = self.params.pending()
        if items:
            self._send_params(items)
            self.status.showMessage(f"Sent {len(items)} value(s) from {os.path.basename(path)}", 8000)
            self._event(f"profile {os.path.basename(path)} sent")

    def _export_c(self):
        by_name = {p.name: p for p in self.params.params.values()}
        lines = ["/* Lattice PID Tuner export " + time.strftime("%Y-%m-%d %H:%M") + "",
                 " * Paste over the matching #defines in app/src/orchestrator.c */"]
        for name, macro, kind in EXPORT_MAP:
            p = by_name.get(name)
            if p:
                lines.append(f"#define {macro:<27} {kind}({p.fmt()})")
        diffs = []
        for suffix in ("P", "I", "D", "IMAX", "OMAX", "DLPF"):
            r, q = by_name.get(f"RATE_ROLL_{suffix}"), by_name.get(f"RATE_PITCH_{suffix}")
            if r and q and r.raw != q.raw:
                diffs.append(f"RATE_PITCH_{suffix} = {q.fmt()} (roll {r.fmt()})")
        if diffs:
            lines.append("")
            lines.append("/* NOTE: the firmware uses ORCH_RATE_* for both roll and pitch, so the")
            lines.append(" * ROLL values are exported above.  Pitch differs:")
            for d in diffs:
                lines.append(f" *   {d}")
            lines.append(" * Keep both by giving pitch its own #defines in orchestrator.c. */")
        text = "\n".join(lines) + "\n"

        dlg = QtWidgets.QDialog(self)
        dlg.setWindowTitle("Export as C")
        dlg.resize(680, 460)
        edit = QtWidgets.QPlainTextEdit(text)
        edit.setReadOnly(True)
        edit.setFont(QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.SystemFont.FixedFont))
        copy = QtWidgets.QPushButton("Copy")
        copy.clicked.connect(lambda: (QtWidgets.QApplication.clipboard().setText(text),
                                      copy.setText("Copied")))
        close = QtWidgets.QPushButton("Close")
        close.clicked.connect(dlg.accept)
        row = QtWidgets.QHBoxLayout()
        row.addStretch(1)
        row.addWidget(copy)
        row.addWidget(close)
        lay = QtWidgets.QVBoxLayout(dlg)
        lay.addWidget(edit)
        lay.addLayout(row)
        dlg.exec()

    # ------------------------------------------------------------ recording

    def _record(self, on):
        if on:
            folder = os.path.expanduser("~/lattice_tuning/logs")
            os.makedirs(folder, exist_ok=True)
            path = os.path.join(folder, time.strftime("tune_%Y%m%d_%H%M%S.csv"))
            self.csv_file = open(path, "w", newline="")
            self.csv_writer = csv.writer(self.csv_file)
            head = ["t_s", "count"]
            for g in ("sp", "gyro", "p", "i", "d", "out"):
                head += [f"{g}_{a}" for a in ("roll", "pitch", "yaw")]
            head += ["roll_deg", "pitch_deg", "throttle", "m1_us", "m2_us", "m3_us", "m4_us", "armed", "event"]
            self.csv_writer.writerow(head)
            self.csv_event = "start; " + "; ".join(f"{k}={v}" for k, v in self.params.values_by_name().items())
            self.btn_rec.setText("Stop recording")
            self.status.showMessage(f"Recording to {path}", 6000)
        else:
            if self.csv_file:
                path = self.csv_file.name
                self.csv_file.close()
                self.status.showMessage(f"Saved {path}", 8000)
            self.csv_file = None
            self.csv_writer = None
            self.btn_rec.setText("Record CSV")

    def _event(self, text):
        if self.csv_writer:
            self.csv_event = (self.csv_event + "; " if self.csv_event else "") + text

    # ---------------------------------------------------------------- misc

    def _set_state_label(self, hb):
        if hb is None:
            self.lbl_state.setText("")
            self.lbl_state.setStyleSheet("")
            return
        if hb.starting:
            text, bg = "STARTING", "#b06000"
        elif hb.not_safe:
            text, bg = "NOT SAFE", "#c0392b"
        elif hb.armed:
            text, bg = "ARMED", "#c0392b"
        elif hb.state == "DISARMED":
            text, bg = "DISARMED", "#2e7d32"
        else:
            text, bg = hb.state, "#8a6d00"
        self.lbl_state.setText(text)
        self.lbl_state.setStyleSheet(f"background:{bg}; color:white; font-weight:bold; padding:3px 8px;"
                                     "border-radius:3px;")

    def closeEvent(self, e):
        if self.btn_rec.isChecked():
            self.btn_rec.setChecked(False)
        if self.link:
            self._disconnect("closing")
        super().closeEvent(e)


def apply_dark_theme(app):
    app.setStyle("Fusion")
    pal = QtGui.QPalette()                      # dark, to match the plots
    C = QtGui.QPalette.ColorRole
    pal.setColor(C.Window, QtGui.QColor(37, 37, 38))
    pal.setColor(C.WindowText, QtGui.QColor(230, 230, 230))
    pal.setColor(C.Base, QtGui.QColor(25, 25, 26))
    pal.setColor(C.AlternateBase, QtGui.QColor(45, 45, 46))
    pal.setColor(C.Text, QtGui.QColor(230, 230, 230))
    pal.setColor(C.Button, QtGui.QColor(55, 55, 58))
    pal.setColor(C.ButtonText, QtGui.QColor(230, 230, 230))
    pal.setColor(C.Highlight, QtGui.QColor(0, 114, 178))
    pal.setColor(C.HighlightedText, QtGui.QColor(255, 255, 255))
    pal.setColor(C.ToolTipBase, QtGui.QColor(50, 50, 52))
    pal.setColor(C.ToolTipText, QtGui.QColor(230, 230, 230))
    pal.setColor(QtGui.QPalette.ColorGroup.Disabled, C.Text, QtGui.QColor(120, 120, 120))
    pal.setColor(QtGui.QPalette.ColorGroup.Disabled, C.ButtonText, QtGui.QColor(120, 120, 120))
    app.setPalette(pal)


def main():
    app = QtWidgets.QApplication(sys.argv)
    app.setApplicationName(APP_NAME)
    apply_dark_theme(app)

    w = MainWindow()
    w.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
