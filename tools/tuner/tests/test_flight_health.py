"""flight_health: finds planted problems in synthetic flights and stays quiet
on a clean one."""
import pytest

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


def load(tmp_path, **kw):
    p = tmp_path / "gap.ltl"
    p.write_bytes(ls.log_bytes(ls.flight(**kw)))
    return tp.FlightLog(str(p))


@pytest.mark.parametrize("kind, cause", [("stream", fh.STREAM_STOPPED), ("link", fh.LINK_LOST),
                                         ("board", fh.BOARD_DROPPED)])
def test_known_gap_is_found_with_its_cause(tmp_path, kind, cause):
    log = load(tmp_path, seconds=20, gap=(kind, 10.0, 2.5))
    gaps = fh.find_gaps(log)
    assert len(gaps) == 1
    g = gaps[0]
    assert abs(g.t - 10.0) < 0.03 and abs(g.length - 2.5) < 0.03
    assert abs(g.missing - 124) <= 1 and g.cause == cause
    assert any("gap" in x.title and x.level == fh.WARN for x in fh.analyze(log))


def test_clean_log_has_no_gap(tmp_path):
    assert fh.find_gaps(load(tmp_path, seconds=20)) == []


def test_gap_limit_is_100_ms(tmp_path):
    assert fh.find_gaps(load(tmp_path, seconds=20, gap=("link", 10.0, 0.08))) == []
    assert len(fh.find_gaps(load(tmp_path, seconds=20, gap=("link", 10.0, 0.14)))) == 1


def test_pause_while_disarmed_is_not_a_gap(tmp_path):
    # disarmed from 7.0 s on
    assert fh.find_gaps(load(tmp_path, seconds=5, gap=("stream", 7.4, 1.2))) == []


def test_only_the_armed_part_counts(tmp_path):
    # the hole starts 1 s before arming (2.0 s) and ends 1 s after it
    gaps = fh.find_gaps(load(tmp_path, seconds=10, gap=("stream", 1.0, 2.0)))
    assert len(gaps) == 1 and abs(gaps[0].length - 1.0) < 0.05


def test_samples_missing_for_a_whole_flight(tmp_path):
    gaps = fh.find_gaps(load(tmp_path, seconds=5, gap=("stream", -1.0, 100.0)))
    assert len(gaps) == 1 and abs(gaps[0].length - 5.0) < 0.05


@pytest.mark.parametrize("start_s", [2 ** 32 / 1e6 - 8, 2 ** 32 / 1e6 + 30])
def test_clock_wrap_is_not_a_gap(tmp_path, start_s):
    assert fh.find_gaps(load(tmp_path, seconds=20, start_s=start_s)) == []
    gaps = fh.find_gaps(load(tmp_path, seconds=20, start_s=start_s, gap=("stream", 12.0, 2.0)))
    assert len(gaps) == 1 and abs(gaps[0].length - 2.0) < 0.05
