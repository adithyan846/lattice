"""Ground-station panels for the Lattice PID Tuner: Events and Flight logs.

EventsPanel  - everything the flight controller reported (live + history).
LogsPanel    - logs recorded by the ESP32 on the drone: list, download
               (automatic if wanted, resumable), delete, and a viewer with a
               timeline, event markers and an automatic health report.
"""

import csv
import os
import queue
import threading
import time

import numpy as np
import pyqtgraph as pg
from pyqtgraph.Qt import QtCore, QtGui, QtWidgets

import flight_health as fh
import tune_proto as tp

FLIGHTS_DIR = os.path.expanduser("~/lattice_tuning/flights")

SEV_COLOR = {0: (170, 170, 170), 1: (86, 180, 233), 2: (240, 228, 66), 3: (230, 120, 60), 4: (240, 70, 70)}
LEVEL_COLOR = {fh.BAD: "#f05050", fh.WARN: "#f0e442", fh.INFO: "#56b4e9", fh.OK: "#5cc05c"}
COL_SP, COL_GY = (240, 228, 66), (86, 180, 233)
COL_P, COL_I, COL_D, COL_OUT = (230, 159, 0), (0, 158, 115), (204, 121, 167), (220, 220, 220)
COL_MOT = [(230, 159, 0), (86, 180, 233), (0, 158, 115), (204, 121, 167)]
MOTOR_LABEL = ["M1 rear-right", "M2 front-right", "M3 rear-left", "M4 front-left"]


def _fmt_time(sec):
    sec = int(sec)
    return f"{sec // 3600}:{sec % 3600 // 60:02d}:{sec % 60:02d}" if sec >= 3600 else f"{sec // 60}:{sec % 60:02d}"


def _fmt_size(n):
    return f"{n / 1024 / 1024:.1f} MB" if n >= 1024 * 1024 else f"{n / 1024:.0f} KB"


def _item(text, align_right=False, color=None):
    it = QtWidgets.QTableWidgetItem(text)
    it.setFlags(it.flags() & ~QtCore.Qt.ItemFlag.ItemIsEditable)
    if align_right:
        it.setTextAlignment(QtCore.Qt.AlignmentFlag.AlignRight | QtCore.Qt.AlignmentFlag.AlignVCenter)
    if color:
        it.setForeground(QtGui.QBrush(QtGui.QColor(*color)))
    return it


def _table(headers):
    t = QtWidgets.QTableWidget(0, len(headers))
    t.setHorizontalHeaderLabels(headers)
    t.verticalHeader().setVisible(False)
    t.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectionBehavior.SelectRows)
    t.setEditTriggers(QtWidgets.QAbstractItemView.EditTrigger.NoEditTriggers)
    t.horizontalHeader().setStretchLastSection(True)
    return t


# =============================================================================
# Events
# =============================================================================

class EventsPanel(QtWidgets.QWidget):
    """Board events: live as they happen, plus the board's recent history."""

    def __init__(self):
        super().__init__()
        self.seen = set()
        self.rows = []
        self.table = _table(["Board time", "Level", "Event", "Details"])
        hh = self.table.horizontalHeader()
        for c in (0, 1, 2):
            hh.setSectionResizeMode(c, QtWidgets.QHeaderView.ResizeMode.ResizeToContents)
        self.summary = QtWidgets.QLabel("No events yet.")
        btn_clear = QtWidgets.QPushButton("Clear list")
        btn_clear.clicked.connect(self.clear)
        btn_csv = QtWidgets.QPushButton("Save as CSV…")
        btn_csv.clicked.connect(self._save_csv)
        top = QtWidgets.QHBoxLayout()
        top.addWidget(self.summary, 1)
        top.addWidget(btn_clear)
        top.addWidget(btn_csv)
        help_ = QtWidgets.QLabel("Everything the flight controller reports: arming, failsafes, sensor faults, "
                                 "loop overruns, motor saturation, parameter changes. Errors also show in the "
                                 "status bar. The board keeps its last 32 events, so this list fills in when you "
                                 "connect.")
        help_.setWordWrap(True)
        help_.setStyleSheet("color:#999")
        # Board messages: the start-up checks' console, line by line.
        self.lines = []
        self._last_redraw = False
        self._joiner = tp.TextLines()
        self.console = QtWidgets.QPlainTextEdit()
        self.console.setReadOnly(True)
        self.console.setFont(QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.SystemFont.FixedFont))
        self.console.setPlaceholderText("The board's start-up checks appear here as they run "
                                        "(from power-on, over Wi-Fi or USB).")
        lbl_console = QtWidgets.QLabel("<b>Board messages</b> — start-up checks, live")
        box = QtWidgets.QWidget()
        bl = QtWidgets.QVBoxLayout(box)
        bl.setContentsMargins(0, 0, 0, 0)
        bl.addWidget(lbl_console)
        bl.addWidget(self.console, 1)
        evbox = QtWidgets.QWidget()
        el = QtWidgets.QVBoxLayout(evbox)
        el.setContentsMargins(0, 0, 0, 0)
        el.addLayout(top)
        el.addWidget(self.table, 1)
        split = QtWidgets.QSplitter(QtCore.Qt.Orientation.Vertical)
        split.addWidget(evbox)
        split.addWidget(box)
        split.setSizes([400, 300])

        lay = QtWidgets.QVBoxLayout(self)
        lay.addWidget(help_)
        lay.addWidget(split, 1)

    def clear(self):
        self.seen.clear()
        self.rows.clear()
        self.table.setRowCount(0)
        self.summary.setText("No events yet.")

    def add_text(self, t):
        """A TEXT frame (tp.Text).  Returns the whole line once complete.  A
        line after a redraw-line replaces it."""
        done = self._joiner.feed(t)
        if done is None:
            return None
        text, redraw = done
        if self._last_redraw and self.lines:
            self.lines[-1] = text
            self.console.setPlainText("\n".join(self.lines))
        else:
            self.lines.append(text)
            if len(self.lines) > 2000:
                self.lines = self.lines[-1500:]
                self.console.setPlainText("\n".join(self.lines))
            else:
                self.console.appendPlainText(text)
        self._last_redraw = redraw
        sb = self.console.verticalScrollBar()
        sb.setValue(sb.maximum())
        return text

    def board_restarted(self):
        if self.lines:
            self._joiner = tp.TextLines()
            self.add_text(tp.Text("----- board restarted -----", False))

    def add(self, ev, params_by_id=None):
        key = (ev.seq, ev.time_ms)
        if key in self.seen:
            return False
        self.seen.add(key)
        detail = ev.detail(params_by_id)
        self.rows.append((ev.time_ms, ev.level, ev.title, detail))
        r = self.table.rowCount()
        self.table.insertRow(r)
        col = SEV_COLOR.get(ev.severity, (220, 220, 220))
        self.table.setItem(r, 0, _item(_fmt_time(ev.time_ms / 1000), True))
        self.table.setItem(r, 1, _item(ev.level, color=col))
        self.table.setItem(r, 2, _item(ev.title, color=col))
        self.table.setItem(r, 3, _item(detail))
        self.table.scrollToBottom()
        n_bad = sum(1 for row in self.rows if row[1] in ("error", "CRITICAL"))
        n_warn = sum(1 for row in self.rows if row[1] == "warning")
        self.summary.setText(f"{len(self.rows)} events — {n_bad} errors, {n_warn} warnings")
        return True

    def _save_csv(self):
        os.makedirs(os.path.expanduser("~/lattice_tuning"), exist_ok=True)
        path, _ = QtWidgets.QFileDialog.getSaveFileName(
            self, "Save events", os.path.expanduser(time.strftime("~/lattice_tuning/events_%Y%m%d_%H%M%S.csv")),
            "CSV (*.csv)")
        if path:
            with open(path, "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["board_time_s", "level", "event", "details"])
                for t, lvl, title, det in self.rows:
                    w.writerow([f"{t / 1000:.3f}", lvl, title, det])


# =============================================================================
# Background HTTP worker for the ESP32
# =============================================================================

class EspWorker:
    """Runs ESP32 web requests off the GUI thread; results come back on a queue."""

    def __init__(self):
        self.jobs = queue.Queue()
        self.results = queue.Queue()
        self.client = tp.EspClient()
        self.busy = False
        threading.Thread(target=self._run, daemon=True).start()

    def submit(self, kind, **kw):
        self.jobs.put((kind, kw))

    def _run(self):
        while True:
            kind, kw = self.jobs.get()
            self.busy = True
            try:
                if kind == "refresh":
                    self.results.put(("refresh", self.client.status(), self.client.logs()))
                elif kind == "download":
                    for name, dest in kw["items"]:
                        def prog(done, total, n=name):
                            self.results.put(("progress", n, done, total))
                        size = self.client.download(name, dest, progress=prog)
                        self.results.put(("downloaded", name, dest, size))
                    self.results.put(("refresh", self.client.status(), self.client.logs()))
                elif kind == "delete":
                    for name in kw["names"]:
                        self.client.delete(name)
                    self.results.put(("deleted", kw["names"]))
                    self.results.put(("refresh", self.client.status(), self.client.logs()))
            except Exception as e:
                self.results.put(("error", kind, str(e)))
            finally:
                self.busy = self.jobs.qsize() > 0


# =============================================================================
# Flight logs
# =============================================================================

class LogsPanel(QtWidgets.QWidget):
    def __init__(self, settings):
        super().__init__()
        self.settings = settings
        self.worker = EspWorker()
        self.remote = []                 # [{'name','size','current'}]
        self.reachable = False
        self.last_refresh = 0.0
        self.log = None
        os.makedirs(FLIGHTS_DIR, exist_ok=True)

        # ---- drone (ESP32) side
        self.lbl_esp = QtWidgets.QLabel("Looking for the drone's ESP32…")
        self.lbl_esp.setWordWrap(True)
        self.remote_table = _table(["Log on the drone", "Size", "On this laptop"])
        self.remote_table.horizontalHeader().setSectionResizeMode(0, QtWidgets.QHeaderView.ResizeMode.ResizeToContents)
        self.btn_refresh = QtWidgets.QPushButton("Refresh")
        self.btn_refresh.clicked.connect(self.refresh)
        self.btn_download = QtWidgets.QPushButton("Download new")
        self.btn_download.setToolTip("Copy every log that is new or has grown since the last download")
        self.btn_download.clicked.connect(self.download_new)
        self.btn_delete = QtWidgets.QPushButton("Delete from drone…")
        self.btn_delete.setToolTip("Free space on the ESP32 (only logs already on this laptop)")
        self.btn_delete.clicked.connect(self.delete_selected)
        self.chk_auto = QtWidgets.QCheckBox("Download automatically")
        self.chk_auto.setToolTip("While the laptop is on the drone's Wi-Fi, copy new logs every 10 s")
        self.chk_auto.setChecked(settings.value("auto_download", "true") == "true")
        self.chk_auto.toggled.connect(lambda v: settings.setValue("auto_download", "true" if v else "false"))
        self.progress = QtWidgets.QProgressBar()
        self.progress.setMaximumHeight(14)
        self.progress.setTextVisible(False)
        self.progress.hide()

        rb = QtWidgets.QHBoxLayout()
        rb.addWidget(self.btn_refresh)
        rb.addWidget(self.btn_download)
        rb.addWidget(self.btn_delete)
        g1 = QtWidgets.QGroupBox("On the drone (ESP32)")
        l1 = QtWidgets.QVBoxLayout(g1)
        l1.addWidget(self.lbl_esp)
        l1.addWidget(self.remote_table, 1)
        l1.addLayout(rb)
        l1.addWidget(self.chk_auto)
        l1.addWidget(self.progress)

        # ---- laptop side
        self.local_table = _table(["Log on this laptop", "Size", "Downloaded"])
        self.local_table.horizontalHeader().setSectionResizeMode(0, QtWidgets.QHeaderView.ResizeMode.ResizeToContents)
        self.local_table.cellDoubleClicked.connect(lambda r, c: self.open_selected())
        btn_open = QtWidgets.QPushButton("Open")
        btn_open.clicked.connect(self.open_selected)
        btn_file = QtWidgets.QPushButton("Open file…")
        btn_file.clicked.connect(self.open_file)
        btn_folder = QtWidgets.QPushButton("Show folder")
        btn_folder.clicked.connect(lambda: QtGui.QDesktopServices.openUrl(QtCore.QUrl.fromLocalFile(FLIGHTS_DIR)))
        lb = QtWidgets.QHBoxLayout()
        lb.addWidget(btn_open)
        lb.addWidget(btn_file)
        lb.addWidget(btn_folder)
        g2 = QtWidgets.QGroupBox(f"On this laptop ({FLIGHTS_DIR.replace(os.path.expanduser('~'), '~')})")
        l2 = QtWidgets.QVBoxLayout(g2)
        l2.addWidget(self.local_table, 1)
        l2.addLayout(lb)

        left = QtWidgets.QWidget()
        ll = QtWidgets.QVBoxLayout(left)
        ll.setContentsMargins(0, 0, 0, 0)
        ll.addWidget(g1, 1)
        ll.addWidget(g2, 1)

        # ---- viewer
        self.lbl_title = QtWidgets.QLabel("<b>No log open</b> — double-click a log on the left.")
        self.flight_box = QtWidgets.QComboBox()
        self.flight_box.currentIndexChanged.connect(self._zoom_flight)
        self.axis_group = QtWidgets.QButtonGroup(self)
        top = QtWidgets.QHBoxLayout()
        top.addWidget(self.lbl_title, 1)
        top.addWidget(QtWidgets.QLabel("Show"))
        top.addWidget(self.flight_box)
        for i, name in enumerate(("Roll", "Pitch", "Yaw")):
            r = QtWidgets.QRadioButton(name)
            r.setChecked(i == 0)
            self.axis_group.addButton(r, i)
            top.addWidget(r)
        self.axis_group.idToggled.connect(lambda *_: self._plot())

        self.glw = pg.GraphicsLayoutWidget()
        self.p_rate = self.glw.addPlot(row=0, col=0, title="Rate: setpoint vs gyro (deg/s)")
        self.p_pid = self.glw.addPlot(row=1, col=0, title="PID terms")
        self.p_mot = self.glw.addPlot(row=2, col=0, title="Motors (µs)")
        self.p_att = self.glw.addPlot(row=3, col=0, title="Attitude (deg) and throttle (%)")
        self.plots = (self.p_rate, self.p_pid, self.p_mot, self.p_att)
        for p in self.plots:
            p.showGrid(x=True, y=True, alpha=0.25)
            p.addLegend(offset=(8, 4), labelTextSize="8pt")
            if p is not self.p_rate:
                p.setXLink(self.p_rate)
        self.p_att.setLabel("bottom", "board time (min:s)")

        self.report = QtWidgets.QTextBrowser()
        self.ev_list = QtWidgets.QListWidget()
        self.ev_list.itemDoubleClicked.connect(self._jump_event)
        self.param_view = QtWidgets.QPlainTextEdit()
        self.param_view.setReadOnly(True)
        self.param_view.setFont(QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.SystemFont.FixedFont))
        info_tabs = QtWidgets.QTabWidget()
        info_tabs.addTab(self.report, "Health check")
        info_tabs.addTab(self.ev_list, "Events")
        info_tabs.addTab(self.param_view, "Parameters")
        self.startup_view = QtWidgets.QPlainTextEdit()
        self.startup_view.setReadOnly(True)
        self.startup_view.setFont(QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.SystemFont.FixedFont))
        info_tabs.addTab(self.startup_view, "Start-up")

        vsplit = QtWidgets.QSplitter(QtCore.Qt.Orientation.Vertical)
        vsplit.addWidget(self.glw)
        vsplit.addWidget(info_tabs)
        vsplit.setSizes([560, 240])
        viewer = QtWidgets.QWidget()
        vl = QtWidgets.QVBoxLayout(viewer)
        vl.setContentsMargins(0, 0, 0, 0)
        vl.addLayout(top)
        vl.addWidget(vsplit, 1)

        split = QtWidgets.QSplitter()
        split.addWidget(left)
        split.addWidget(viewer)
        split.setSizes([400, 1000])
        lay = QtWidgets.QVBoxLayout(self)
        lay.addWidget(split)

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._poll)
        self.timer.start(200)
        self._fill_local()
        self.refresh()

    # ---------------------------------------------------------------- ESP32
    def refresh(self):
        if not self.worker.busy:
            self.worker.busy = True
            self.last_refresh = time.monotonic()
            self.worker.submit("refresh")

    def _local_name(self, remote_name):
        return os.path.join(FLIGHTS_DIR, "session_" + remote_name)

    def _wanted(self):
        out = []
        for r in self.remote:
            dest = self._local_name(r["name"])
            have = os.path.getsize(dest) if os.path.exists(dest) else -1
            if have < r["size"]:
                out.append((r["name"], dest))
        return out

    def download_new(self):
        items = self._wanted()
        if items and not self.worker.busy:
            self.worker.busy = True
            self.worker.submit("download", items=items)

    def delete_selected(self):
        names = []
        for idx in self.remote_table.selectionModel().selectedRows():
            r = self.remote[idx.row()]
            dest = self._local_name(r["name"])
            if r["current"]:
                continue
            if not os.path.exists(dest) or os.path.getsize(dest) < r["size"]:
                QtWidgets.QMessageBox.warning(self, "Delete", f"{r['name']} is not fully on this laptop yet — "
                                                              "download it first.")
                return
            names.append(r["name"])
        if not names:
            QtWidgets.QMessageBox.information(self, "Delete", "Select logs that are already downloaded. "
                                                              "The log being recorded cannot be deleted.")
            return
        if QtWidgets.QMessageBox.question(self, "Delete from drone",
                                          f"Delete {len(names)} log(s) from the ESP32? "
                                          "Your laptop copies stay.") == QtWidgets.QMessageBox.StandardButton.Yes:
            self.worker.busy = True
            self.worker.submit("delete", names=names)

    def _poll(self):
        try:
            while True:
                res = self.worker.results.get_nowait()
                kind = res[0]
                if kind == "refresh":
                    self._show_remote(res[1], res[2])
                elif kind == "progress":
                    self.progress.show()
                    self.progress.setMaximum(max(1, res[3]))
                    self.progress.setValue(res[2])
                elif kind == "downloaded":
                    self.progress.hide()
                    self._fill_local()
                elif kind == "deleted":
                    pass
                elif kind == "error":
                    self.reachable = False
                    self.progress.hide()
                    self.lbl_esp.setText(
                        "<span style='color:#f0a040'>Drone not reachable.</span> Power the drone and keep this "
                        "laptop on the same Wi-Fi as the ESP32 (your hotspot). If the hotspot was off when the "
                        "drone powered up, join the drone's own network <b>Lattice-Drone</b> (password "
                        "<b>lattice123</b>) instead."
                        f"<br><span style='color:#888'>({res[1]}: {res[2][:80]})</span>")
                    self.remote = []
                    self.remote_table.setRowCount(0)
        except queue.Empty:
            pass
        now = time.monotonic()
        period = 10.0 if self.reachable else 5.0
        if now - self.last_refresh > period and not self.worker.busy and self.isVisible() or \
                (self.chk_auto.isChecked() and now - self.last_refresh > period and not self.worker.busy):
            self.refresh()

    def _show_remote(self, st, logs):
        self.reachable = True
        b, lg = st.get("board", {}), st.get("log", {})
        free, total = lg.get("fs_free", 0), max(1, lg.get("fs_total", 1))
        board = (f"flight controller <b>{b.get('state', '?')}</b>" if b.get("connected")
                 else "<span style='color:#f05050'>no data from the flight controller</span>")
        self.lbl_esp.setText(
            f"<span style='color:#5cc05c'>Drone reachable</span> — {board}. "
            f"{'<b>Recording a flight.</b> ' if lg.get('recording') else ''}"
            f"Storage {_fmt_size(free)} free of {_fmt_size(total)}"
            f"{' — <b>FULL</b>' if lg.get('full') else ''}.")
        self.remote = logs
        self.remote_table.setRowCount(len(logs))
        for k, r in enumerate(logs):
            dest = self._local_name(r["name"])
            have = os.path.getsize(dest) if os.path.exists(dest) else -1
            state = ("yes" if have >= r["size"] else "partly" if have > 0 else "no") + \
                    (" (recording now)" if r["current"] else "")
            self.remote_table.setItem(k, 0, _item(r["name"]))
            self.remote_table.setItem(k, 1, _item(_fmt_size(r["size"]), True))
            self.remote_table.setItem(k, 2, _item(state, color=(92, 192, 92) if have >= r["size"] else None))
        if self.chk_auto.isChecked() and self._wanted() and not self.worker.busy:
            self.download_new()

    # ---------------------------------------------------------------- laptop
    def _fill_local(self):
        files = sorted((f for f in os.listdir(FLIGHTS_DIR) if f.endswith(".ltl")), reverse=True)
        self.local_files = files
        self.local_table.setRowCount(len(files))
        for k, f in enumerate(files):
            p = os.path.join(FLIGHTS_DIR, f)
            self.local_table.setItem(k, 0, _item(f))
            self.local_table.setItem(k, 1, _item(_fmt_size(os.path.getsize(p)), True))
            self.local_table.setItem(k, 2, _item(time.strftime("%Y-%m-%d %H:%M", time.localtime(os.path.getmtime(p)))))

    def open_selected(self):
        rows = self.local_table.selectionModel().selectedRows()
        if rows:
            self.open_path(os.path.join(FLIGHTS_DIR, self.local_files[rows[0].row()]))

    def open_file(self):
        path, _ = QtWidgets.QFileDialog.getOpenFileName(self, "Open flight log", FLIGHTS_DIR, "Lattice logs (*.ltl)")
        if path:
            self.open_path(path)

    def open_path(self, path):
        try:
            QtWidgets.QApplication.setOverrideCursor(QtCore.Qt.CursorShape.WaitCursor)
            self.log = tp.FlightLog(path)
        except Exception as e:
            QtWidgets.QApplication.restoreOverrideCursor()
            QtWidgets.QMessageBox.warning(self, "Open log", f"Could not read {path}:\n{e}")
            return
        QtWidgets.QApplication.restoreOverrideCursor()
        L = self.log
        self.lbl_title.setText(f"<b>{os.path.basename(path)}</b> — {_fmt_time(L.duration())} long, "
                               f"{len(L.flights)} flight(s), {len(L.events)} events"
                               + (f", {L.bad} damaged bytes skipped" if L.bad else ""))
        self.flight_box.blockSignals(True)
        self.flight_box.clear()
        self.flight_box.addItem("Whole log", None)
        for k, (a, b) in enumerate(L.flights):
            self.flight_box.addItem(f"Flight {k + 1} ({_fmt_time(b - a)})", (a, b))
        self.flight_box.setCurrentIndex(1 if L.flights else 0)
        self.flight_box.blockSignals(False)
        self._report()
        self._plot()
        self._zoom_flight()

    def _report(self):
        L = self.log
        rows = []
        for f in fh.analyze(L):
            col = LEVEL_COLOR.get(f.level, "#ccc")
            when = f" <span style='color:#888'>(at {_fmt_time(f.t)})</span>" if f.t is not None else ""
            rows.append(f"<p><b style='color:{col}'>{f.level.upper()}</b> &nbsp;<b>{f.title}</b>{when}<br>"
                        f"<span style='color:#bbb'>{f.detail}</span></p>")
        self.report.setHtml("".join(rows) or "<p>Nothing to report.</p>")
        self.ev_list.clear()
        byid = L.params
        for e in L.events:
            it = QtWidgets.QListWidgetItem(f"{_fmt_time(e.time_ms / 1000)}  [{e.level}]  {e.text(byid)}")
            it.setForeground(QtGui.QBrush(QtGui.QColor(*SEV_COLOR.get(e.severity, (220, 220, 220)))))
            it.setData(QtCore.Qt.ItemDataRole.UserRole, e.time_ms / 1000)
            self.ev_list.addItem(it)
        for info in L.infos:
            kind = tp.LOGINFO_KINDS.get(info[1], str(info[1]))
            self.ev_list.addItem(QtWidgets.QListWidgetItem(f"(logger) {kind}"))
        if L.params:
            lines = [f"{p.name:16} {p.fmt():>12}" + ("" if p.raw == p.raw_default else f"   (default {p.fmt(p.raw_default)})")
                     for p in sorted(L.params.values(), key=lambda p: p.id)]
            self.param_view.setPlainText("Parameters at the start of this log:\n\n" + "\n".join(lines))
        else:
            self.param_view.setPlainText("No parameter list in this log.")
        if L.texts:
            self.startup_view.setPlainText("\n".join(f"[{_fmt_time(t)}] {line}" for t, line in L.texts))
        else:
            self.startup_view.setPlainText("No start-up messages in this log (the log began after the board "
                                           "had started, or the board firmware is older than protocol 3).")

    def _plot(self):
        L = self.log
        for p in self.plots:
            p.clear()
            if p.legend is not None:
                p.legend.clear()
        if L is None or len(L.samples) == 0:
            if L is not None:
                self.p_rate.setTitle("No fast samples in this log (the drone was not armed)")
            return
        a = self.axis_group.checkedId()
        ax = "rpy"[a]
        t = L.col("t")

        def pen(c, w=1.4, dash=False):
            return pg.mkPen(color=c, width=w,
                            style=QtCore.Qt.PenStyle.DashLine if dash else QtCore.Qt.PenStyle.SolidLine)

        # NaN between non-contiguous chunks so lines do not join across gaps
        gap = np.r_[False, np.diff(t) > 0.5]
        def g(y):
            y = y.astype(float).copy()
            y[gap] = np.nan
            return y

        name = ("Roll", "Pitch", "Yaw")[a]
        self.p_rate.setTitle(f"{name} rate: setpoint vs gyro (deg/s)")
        self.p_rate.plot(t, g(L.col("sp_" + ax)), pen=pen(COL_SP, 2), name="setpoint", connect="finite")
        self.p_rate.plot(t, g(L.col("g_" + ax)), pen=pen(COL_GY), name="gyro", connect="finite")
        for key, col, nm in (("p_", COL_P, "P"), ("i_", COL_I, "I"), ("d_", COL_D, "D")):
            self.p_pid.plot(t, g(L.col(key + ax)), pen=pen(col), name=nm, connect="finite")
        self.p_pid.plot(t, g(L.col("o_" + ax)), pen=pen(COL_OUT, 1.4, True), name="output", connect="finite")
        for m in range(4):
            self.p_mot.plot(t, g(L.col(f"m{m + 1}")), pen=pen(COL_MOT[m]), name=MOTOR_LABEL[m], connect="finite")
        self.p_att.plot(t, g(L.col("roll")), pen=pen(COL_GY), name="roll", connect="finite")
        self.p_att.plot(t, g(L.col("pitch")), pen=pen(COL_D), name="pitch", connect="finite")
        self.p_att.plot(t, g(L.col("thr") * 100), pen=pen(COL_SP, 1.2, True), name="throttle %", connect="finite")
        # event markers (warnings and worse are labelled)
        for e in L.events:
            col = SEV_COLOR.get(e.severity, (200, 200, 200))
            for p in self.plots:
                line = pg.InfiniteLine(pos=e.time_ms / 1000, angle=90, pen=pg.mkPen(col, width=1,
                                       style=QtCore.Qt.PenStyle.DotLine))
                p.addItem(line)
            if e.severity >= 2:
                lab = pg.TextItem(e.title, color=col, anchor=(0, 0))
                lab.setPos(e.time_ms / 1000, 0)
                self.p_rate.addItem(lab)
        for a_, b_ in L.flights:
            region = pg.LinearRegionItem(values=(a_, b_), movable=False,
                                         brush=pg.mkBrush(255, 255, 255, 12), pen=pg.mkPen(None))
            self.p_mot.addItem(region)
        for p in self.plots:                          # min:s on every time axis
            p.getAxis("bottom").tickStrings = lambda values, scale, spacing: [_fmt_time(v) for v in values]

    def _zoom_flight(self, *_):
        if self.log is None or len(self.log.samples) == 0:
            return
        span = self.flight_box.currentData()
        t = self.log.col("t")
        a, b = span if span else (t[0], t[-1])
        self.p_rate.setXRange(a - 1, b + 1, padding=0)
        for p in self.plots:
            p.enableAutoRange(axis="y")

    def _jump_event(self, item):
        t = item.data(QtCore.Qt.ItemDataRole.UserRole)
        if t is not None:
            self.p_rate.setXRange(t - 5, t + 5, padding=0)
