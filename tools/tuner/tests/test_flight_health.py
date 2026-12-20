"""flight_health: finds planted problems in synthetic flights and stays quiet
on a clean one."""
import flight_health as fh
import tune_proto as tp
import logsynth as ls


def analyze(tmp_path, **kw):
    p = tmp_path / "f.ltl"
    p.write_bytes(ls.log_bytes(ls.flight(**kw)))
    return fh.analyze(tp.FlightLog(str(p)))


def levels(findings):
    return {f.level for f in findings}


def test_clean_flight_has_no_problems(tmp_path):
    f = analyze(tmp_path, seconds=20)
    assert not [x for x in f if x.level in (fh.WARN, fh.BAD)], [x.title for x in f]
    titles = " ".join(x.title for x in f)
    assert "Motors balanced" in titles and "No oscillation" in titles


def test_one_weak_motor_is_named(tmp_path):
    f = analyze(tmp_path, seconds=20, motor_bias=(0, 80, 0, 0))     # M2 front-right +80 us
    bad = [x for x in f if x.level in (fh.WARN, fh.BAD)]
    assert any("M2 front-right" in x.title and "harder" in x.title for x in bad)


def test_cg_imbalance_named_as_pattern(tmp_path):
    f = analyze(tmp_path, seconds=20, motor_bias=(60, 0, 60, 0))     # both rear motors
    assert any("rear" in x.title for x in f if x.level == fh.WARN)


def test_oscillation_frequency_found(tmp_path):
    f = analyze(tmp_path, seconds=20, osc_hz=7.0, osc_amp_dps=12.0)
    osc = [x for x in f if "oscillation" in x.title and x.level in (fh.WARN, fh.BAD)]
    assert osc and osc[0].title.startswith("Roll")
    assert "7.0 Hz" in osc[0].title


def test_selftest_failure_event_reported(tmp_path):
    ev = [ls.event(500, 3, 4, 2, 0x0C, 0)]                             # EV_SELFTEST_FAIL
    f = analyze(tmp_path, seconds=5, extra_events=ev)
    assert any(x.level in (fh.WARN, fh.BAD) for x in f)


def test_no_flight(tmp_path):
    p = tmp_path / "g.ltl"
    p.write_bytes(ls.log_bytes([ls.heartbeat(1000), ls.heartbeat(2000)]))
    f = fh.analyze(tp.FlightLog(str(p)))
    assert any("No flight" in x.title for x in f)
