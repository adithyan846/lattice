"""The PID Tuner window starts without a screen and handles a board session:
start-up (STARTING + console lines) -> DISARMED with samples, params, events.
No board or network: messages go straight into the window's link queue."""
import os
import queue

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
QtWidgets = pytest.importorskip("PyQt6.QtWidgets")

import tune_proto as tp
import logsynth as ls


class FakeLink:
    """Same attributes the window uses on lattice_tuner.LinkThread."""
    def __init__(self):
        self.q = queue.Queue()
        self.parser = tp.Parser()
        self.sent = []

    def send(self, frame):
        self.sent.append(frame)

    def close(self):
        pass


@pytest.fixture(scope="module")
def app():
    return QtWidgets.QApplication.instance() or QtWidgets.QApplication([])


def feed(win, frames):
    p = tp.Parser()
    for f in frames:
        for m in p.feed(f):
            win.link.q.put(m)
    win._tick()


def test_window_runs_a_session(app, tmp_path, monkeypatch):
    monkeypatch.setenv("HOME", str(tmp_path))        # settings / logs go to a temp home
    import lattice_tuner
    win = lattice_tuner.MainWindow()
    win.link = FakeLink()
    win._reset_session()

    feed(win, [ls.heartbeat(100, state=6, step=2),
               ls.text("[2/5] IMU - keep the drone FLAT and STILL"),
               ls.text("x" * 60, flags=2), ls.text("y" * 5)])
    assert win.lbl_state.text() == "STARTING"
    console = win.events.console.toPlainText()
    assert "IMU - keep the drone FLAT" in console
    assert "x" * 60 + "yyyyy" in console              # continued line joined

    frames = [ls.heartbeat(20000, state=2, step=7, events_latest=1),
              ls.event(19000, 1, 1, 3, 2, 0)]
    frames += [ls.sample(k, 20_000_000 + k * 10_000, gyro=(1.0, -1.0, 0), thr=0.0) for k in range(50)]
    feed(win, frames)
    assert win.lbl_state.text() == "DISARMED"
    assert any(f[2] in (tp.PING, tp.STREAM, tp.PARAM_LIST, tp.STORE_GET) for f in win.link.sent)
    win.link = None
    win.close()
