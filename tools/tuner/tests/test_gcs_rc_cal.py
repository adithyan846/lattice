"""Receiver calibration in Lattice GCS (tools/lattice_gcs.py), no board.

The pretend transmitter is the one in tests/host/test_rc_cal.c: throttle on
channel 1, roll on channel 3, pitch reversed, ends and centres off.  The commands
checked here are the ones that test sends to the real firmware code.
"""
import json
import os
import random
import sys
import time

import pytest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))
gcs = pytest.importorskip("lattice_gcs")

REST = [1080, 1450, 1560, 1500]
BAD_TX = ["RCCAL SET ROLL 3 1050 1560 1950 0", "RCCAL SET PITCH 2 1000 1450 2000 1",
          "RCCAL SET THROTTLE 1 1080 1500 1900 0", "RCCAL SET YAW 4 1000 1500 2000 0", "RCCAL SAVE"]


def with_ch(ch, us):
    c = list(REST)
    c[ch - 1] = us
    return c


STICK_MOVES = [with_ch(1, 1900), with_ch(3, 1950), with_ch(2, 1000), with_ch(4, 2000)]
CORNERS = [[1080, 1000, 1050, 1000], [1900, 2000, 1950, 2000], [1080, 2000, 1950, 1000]]


def hold(feed, chans, n=12):
    for _ in range(n):
        feed(list(chans))


def walk(cal, feed, press):
    hold(feed, REST)
    press()
    for move in STICK_MOVES:
        hold(feed, move)
        hold(feed, REST, 3)
    assert cal().step == "range"
    for c in CORNERS:
        hold(feed, c, 3)
    press()
    hold(feed, REST)
    press()
    assert cal().step == "done"


def test_bad_transmitter_is_measured():
    cal = gcs.RcCalibrator()
    walk(lambda: cal, cal.feed, cal.next)
    assert cal.ready, cal.hint
    assert cal.commands() == BAD_TX


def test_noise_of_a_few_us_is_fine():
    random.seed(1)
    cal = gcs.RcCalibrator()
    walk(lambda: cal, lambda c: cal.feed([v + random.randint(-3, 3) for v in c]), cal.next)
    assert cal.ready
    assert abs(cal.result["ROLL"][2] - 1560) <= 2


def test_next_waits_for_still_sticks():
    cal = gcs.RcCalibrator()
    for i in range(12):
        cal.feed([1000 + 50 * (i % 2), 1500, 1500, 1500])
    assert not cal.ready
    cal.next()
    assert cal.step == "rest"


def test_two_sticks_at_once_are_not_accepted():
    cal = gcs.RcCalibrator()
    hold(cal.feed, REST)
    cal.next()
    hold(cal.feed, [1900, 1450, 1950, 1500])
    assert cal.step == 0 and "more than one" in cal.hint
    hold(cal.feed, [1900, 1450, 1760, 1500])        # the other one only halfway
    assert cal.step == 0
    hold(cal.feed, STICK_MOVES[0])
    hold(cal.feed, STICK_MOVES[0])                  # throttle still up: not roll
    assert cal.step == 1 and "already" in cal.hint


def test_range_needs_every_end():
    cal = gcs.RcCalibrator()
    hold(cal.feed, REST)
    cal.next()
    for move in STICK_MOVES:
        hold(cal.feed, move)
    hold(cal.feed, CORNERS[0])
    assert not cal.ready and "roll" in cal.hint


def test_throttle_must_be_down_at_the_end_and_bad_centre_is_refused():
    for last, ok in ((with_ch(1, 1400), None), (with_ch(3, 1750), False)):
        cal = gcs.RcCalibrator()
        hold(cal.feed, REST)
        cal.next()
        for move in STICK_MOVES:
            hold(cal.feed, move)
        for c in CORNERS:
            hold(cal.feed, c, 3)
        cal.next()
        hold(cal.feed, last)
        cal.next()
        if ok is None:
            assert cal.step == "centre" and "DOWN" in cal.hint
        else:
            assert cal.step == "done" and not cal.ready and "trim" in cal.hint


def test_signal_lost_restarts_the_second():
    cal = gcs.RcCalibrator()
    hold(cal.feed, REST)
    assert cal.ready
    cal.signal_lost()
    assert not cal.ready
    cal.feed(REST)
    assert not cal.ready


def test_receiver_fault():
    assert gcs.receiver_fault([5, 0, 0, 0], [5, 0, 0, 0])[0] == "nothing arrives"
    assert gcs.receiver_fault([0, 0, 0, 0], [900, 28, 28, 0])[0] == "no transmitter"
    assert gcs.receiver_fault([0, 0, 0, 0], [900, 0, 0, 3])[0] == "not i-BUS data"
    assert gcs.receiver_fault([900, 9, 0, 0], [3, 0, 0, 0])[0] == "no signal"


def test_profile_never_carries_the_calibration(tmp_path):
    pytest.importorskip("PyQt6")
    tuner = pytest.importorskip("lattice_tuner")
    p = tmp_path / "old.json"
    p.write_text(json.dumps({"params": {"ANGLE_P": "3.00", "RC_ROLL_REV": "1"}}))
    assert tuner.MainWindow._read_profile(None, str(p)) == {"ANGLE_P": "3.00"}


# ---- the window, with a pretend board --------------------------------------
@pytest.fixture
def app(monkeypatch):
    try:
        root = gcs.tk.Tk()
    except gcs.tk.TclError:
        pytest.skip("no display")
    root.withdraw()
    monkeypatch.setattr(gcs, "load_config", lambda: {})
    a = gcs.App(root)
    a.connected = True
    a.sent = []
    a.link.send = a.sent.append
    yield a
    root.destroy()


def rc(a, link=1):
    def feed(c):
        a._handle(["RC", str(link)] + [str(v) for v in c] + ["1000", "1000", "1500", "1500", "1000", "1500"])
    return feed


def test_window_measures_and_saves(app):
    app._calibrate_rc()
    d = app.rc_dialog
    assert app.sent == ["RCCAL START"]
    app._handle(["ACK", "RCCAL", "START"])
    walk(lambda: d.cal, rc(app), d._next)
    app.sent.clear()
    d._next()
    for cmd in BAD_TX:                              # one at a time, each after its answer
        assert app.sent == [cmd]
        app.sent.clear()
        app._handle(["ACK", "RCCAL", cmd.split()[1]])
    assert app.sent == ["RCCAL GET"]
    assert "Saved" in d.text_lbl.cget("text")
    d.close()
    assert app.rc_dialog is None and app.sent[-1] == "RCCAL CANCEL"


def test_window_says_why_not(app):
    app._calibrate_rc()
    app._handle(["NAK", "RCCAL", "unknown, try HELP"])
    assert "flash the new one" in app.rc_dialog.text_lbl.cget("text")
    app.rc_dialog._restart()
    app.rc_dialog.sent_at = time.time() - 10
    app.rc_dialog.tick(True)
    assert "No answer" in app.rc_dialog.text_lbl.cget("text")


def test_main_window_shows_calibrated_sticks_and_old_firmware_still_works(app):
    rc(app)(REST)
    assert app.rc_bars[2][1].cget("text") == "1000"     # throttle, not channel 3
    app._handle(["RC", "1", "1501", "1502", "1003", "1504", "1000", "1000"])
    assert app.rc_bars[2][1].cget("text") == "1003"


def test_main_window_names_the_receiver_fault(app):
    rc(app, link=0)([0, 0, 0, 0])
    app._handle(["RCD", "0", "0", "0", "0"])
    app._handle(["RCD", "0", "0", "0", "0"])
    app._handle(["SYS", "1", "1", "x", "0", "0"])
    assert app.checks["rc"][1].cget("text") == "nothing arrives"
    assert "receiver powered" in app.log.get("1.0", "end")
