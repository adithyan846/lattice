"""tune_proto: framing, CRC, decoding (protocol 3), text joining, flight logs,
ESP32 address selection."""
import struct

import pytest

import tune_proto as tp
import logsynth as ls


def test_crc16_ccitt_false_check_value():
    assert tp.crc16(b"123456789") == 0x29B1        # standard CRC-16/CCITT-FALSE check


def test_encode_layout():
    f = tp.encode(0x85, struct.pack("<H", 100))
    assert f[:2] == b"\xA5\x5A" and f[2] == 0x85 and f[3] == 2
    assert struct.unpack_from("<H", f, 6)[0] == tp.crc16(f[2:6])
    assert tp.cmd_param_set(21, 40) == tp.encode(tp.PARAM_SET, struct.pack("<Hi", 21, 40))


def test_parser_split_garbage_and_bad_crc():
    good = ls.heartbeat(1234, state=6, step=3)
    bad = bytearray(ls.heartbeat(1))
    bad[-1] ^= 0xFF
    stream = b"\x00\x13\xA5" + bytes(bad) + good + b"\xA5"
    p = tp.Parser()
    msgs = []
    for k in range(0, len(stream), 5):              # arrives in small pieces
        msgs += p.feed(stream[k:k + 5])
    assert len(msgs) == 1
    hb = msgs[0]
    assert hb.uptime_ms == 1234 and hb.starting and hb.startup_step == 3
    assert hb.step_text == tp.STARTUP_STEPS[3]
    assert p.bad_crc == 1


def test_heartbeat_v3_fields():
    hb = tp.decode(tp.HEARTBEAT, ls.heartbeat(5000, state=5, fails=0x0C, step=7)[4:-2])
    assert hb.proto == 3 and hb.state == "NOT_SAFE" and hb.not_safe
    assert hb.fails == ("Barometer", "Receiver")
    assert hb.imu_ok and hb.rc_link and not hb.armed
    # an older (protocol 2, 22-byte) heartbeat still decodes
    old = tp.decode(tp.HEARTBEAT, ls.heartbeat(1, step=0)[4:-3])
    assert old is not None and old.startup_step == 0
    # heartbeat bit6 reports altitude hold engaged
    hb = tp.decode(tp.HEARTBEAT, ls.heartbeat(6000, state=3, armed=True, alt_hold=True)[4:-2])
    assert hb.armed and hb.alt_hold and not hb.airborne


def test_althold_event_text():
    engaged = tp.decode(tp.EVENT, ls.event(1000, 1, 1, 26, 0, 5234)[4:-2])
    assert engaged.title == "Altitude hold"
    assert "engaged" in engaged.text() and "5234" in engaged.text()
    retracted = tp.decode(tp.EVENT, ls.event(1001, 2, 1, 26, 1, 5234)[4:-2])
    assert "disengaged" in retracted.text()
    aborted = tp.decode(tp.EVENT, ls.event(1002, 3, 2, 26, 2, 5234)[4:-2])
    assert "aborted" in aborted.text() and "barometer" in aborted.text().lower()


def test_arm_refused_event_text():
    def text(aux):
        return tp.decode(tp.EVENT, ls.event(1000, 1, 2, 4, aux, 0)[4:-2]).text()
    assert text(7).startswith("Arming refused") and "barometer" in text(7)
    assert all(tp.ARM_REASON[i] in text(i) for i in range(1, 8))    # every reason has words


def test_signal_loss_event_text():
    def text(code, aux, value=0):
        return tp.decode(tp.EVENT, ls.event(1000, 1, 2, code, aux, value)[4:-2]).text()
    assert "motors stopped" in text(5, 1)
    assert "descending" in text(5, 2) and "stopped" not in text(5, 2)
    assert "touchdown" in text(27, 5, 12) and "12 cm" in text(27, 5, 12)
    assert "no data, last good data 501 ms" in text(5, 2, 501)
    assert "receiver reported no signal, last good data 107 ms" in text(5, 2, -107)
    assert text(5, 2).endswith("descending") and text(6, 0).endswith("back")    # older logs
    assert "after 640 ms (no data), loss number 2 " in text(6, 2, 640)
    assert "after 210 ms (receiver reported no signal), loss number 1 " in text(6, 1, -210)
    assert all("aux" not in text(27, aux) for aux in range(9))    # every code has words


def test_sample_roundtrip():
    f = ls.sample(42, 123456, sp=(10.5, -3.0, 0), gyro=(9.8, -2.5, 1.0), p=(0.012, 0, 0),
                  d=(-0.0105, 0, 0), roll=-1.55, pitch=0.4, thr=0.52, motors=(1500, 1510, 1490, 1505))
    s = tp.decode(tp.SAMPLE, f[4:-2])
    assert s.count == 42 and s.time_us == 123456
    assert s.rate_sp[0] == pytest.approx(10.5) and s.gyro[1] == pytest.approx(-2.5)
    assert s.p[0] == pytest.approx(0.012) and s.d[0] == pytest.approx(-0.0105)
    assert s.roll == pytest.approx(-1.55) and s.throttle == pytest.approx(0.52)
    assert s.motor_us == (1500, 1510, 1490, 1505)


def test_event_and_text():
    e = tp.decode(tp.EVENT, ls.event(42140, 7, 2, 10, 0, -3)[4:-2])
    assert (e.time_ms, e.seq, e.code, e.value) == (42140, 7, 10, -3)
    assert "Barometer" in e.text()
    item = tp.decode(tp.EVENT, ls.event(1, 3, 3, 25, 2, 3)[4:-2])   # EV_SELFTEST_ITEM IMU FAIL
    assert "IMU" in item.text() and "FAIL" in item.text()
    t = tp.decode(tp.TEXT, ls.text("roll 1500", flags=1)[4:-2])
    assert t.text == "roll 1500" and t.redraw and not t.cont


def test_signal_loss_event_text():
    def text(code, aux=0, value=0):
        title, detail = tp.EVENT_TEXT[code]
        return f"{title}: {detail(aux, value)}"
    assert "motors stopped" in text(5, 1) and "no signal" not in text(5, 1)    # older logs
    assert "motors stopped" in text(5, 1, 501) and "no data, last good data 501 ms" in text(5, 1, 501)
    assert "receiver reported no signal, last good data 107 ms" in text(5, 0, -107)
    assert "after 640 ms (no data), loss number 2 " in text(6, 2, 640)
    assert "after 210 ms (receiver reported no signal), loss number 1 " in text(6, 1, -210)


def test_textlines_joins_continued_parts():
    j = tp.TextLines()
    assert j.feed(tp.Text("a" * 60, False, True)) is None
    assert j.feed(tp.Text("b" * 10, False, False)) == ("a" * 60 + "b" * 10, False)
    assert j.feed(tp.Text("c" * 60, False, True)) is None
    assert j.feed(tp.Text("", False, False)) == ("c" * 60, False)   # empty frame closes a 60-char line


def test_ack_reasons():
    a = tp.decode(tp.ACK, struct.pack("<BBH", tp.PARAM_SET, 11, 0))
    assert not a.ok and "start-up" in a.reason()
    assert tp.decode(tp.ACK, struct.pack("<BBH", tp.PING, 0, 0)).ok


def test_flightlog_parses_synthetic_log(tmp_path):
    frames = ls.flight(seconds=10)
    path = tmp_path / "00001.ltl"
    raw = bytearray(ls.log_bytes(frames))
    raw[200] ^= 0xFF                                # one damaged frame in the middle
    path.write_bytes(bytes(raw))
    log = tp.FlightLog(str(path))
    assert log.session == 7
    assert log.bad > 0                              # the damaged frame was skipped...
    assert len(log.samples) > 500                   # ...and the rest still read
    assert len(log.flights) == 1
    a, b = log.flights[0]
    assert 1.5 < a < 2.5 and 11.5 < b < 12.5
    assert [s for _, s in log.texts][:2] == ["Lattice PRE-FLIGHT CHECK", "  [PASS] IMU"]
    assert {e.seq for e in log.events} == {1, 2}
    assert (log.col("t")[1:] >= log.col("t")[:-1]).all()


def test_flightlog_rejects_other_files(tmp_path):
    p = tmp_path / "x.ltl"
    p.write_bytes(b"NOTALOG!" + b"\0" * 40)
    with pytest.raises(ValueError):
        tp.FlightLog(str(p))


def test_find_esp_env_override(monkeypatch):
    monkeypatch.setattr(tp, "ESP_IP", "10.1.2.3")
    assert tp.find_esp() == "10.1.2.3"


def test_find_esp_falls_back_and_explains(monkeypatch):
    monkeypatch.setattr(tp, "ESP_IP", "")
    monkeypatch.setattr(tp, "_resolve", lambda name, timeout: None)
    def no_net(*a, **k):
        raise OSError("unreachable")
    monkeypatch.setattr(tp.urllib.request, "urlopen", no_net)
    tp.forget_esp()
    with pytest.raises(IOError) as e:
        tp.find_esp(force=True)
    assert "Lattice-Drone" in str(e.value) and tp.ESP_AP_IP in str(e.value)


def test_armed_event_says_the_compass_is_off():
    detail = tp.EVENT_TEXT[3][1]
    armed = next(n for n, s in tp.STATE_NAMES.items() if s == "ARMED")
    assert "compass off while armed" in detail(armed, 1)
    assert "compass" not in detail(armed, 0)        # no compass fitted, or an older log


def test_motor_guard_event():
    title, detail = tp.EVENT_TEXT[28]
    assert "GUARD" in title and "650 ms" in detail(0, 650) and "off, then on" in detail(0, 650)
