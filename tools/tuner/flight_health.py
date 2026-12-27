"""Automatic flight-health checks on a Lattice flight log (tune_proto.FlightLog).

Each check returns plain-language findings: what was seen, why it matters and
what to try.  Thresholds are deliberately simple and explained, so a finding
can be checked by eye in the log viewer.

Command line: python3 flight_health.py LOG.ltl   lists the gaps in a log.

Motor layout (Betaflight order, see app/src/orchestrator / mixer.c):
    M1 rear-right CW, M2 front-right CCW, M3 rear-left CCW, M4 front-left CW
"""

from dataclasses import dataclass

import numpy as np

OK, INFO, WARN, BAD = "ok", "info", "warning", "problem"

MOTOR_NAME = {1: "M1 rear-right", 2: "M2 front-right", 3: "M3 rear-left", 4: "M4 front-left"}
FLYING_THROTTLE = 0.25          # = ITERM_TAKEOFF default: above this the quad is flying
IDLE_US, MAX_US = 1050, 2000
GAP_S = 0.1                     # samples come every 20 ms; report holes longer than this
TICKS_PER_SAMPLE = 10           # control ticks (`count`) between logged samples, 500 Hz / 50 Hz
MICROS_WRAP_S = 2 ** 32 / 1e6   # the board's 32-bit microsecond clock starts again (71.6 min)

# why samples are missing
STREAM_STOPPED = "the flight controller stopped sending samples"
BOARD_DROPPED = "the flight controller dropped samples (its send queue was full)"
LINK_LOST = "samples were sent but did not reach the log"


@dataclass
class Finding:
    level: str                  # ok / info / warning / problem
    title: str
    detail: str
    t: float = None             # board time (s) to jump to, if any


@dataclass
class Gap:
    t: float                    # board time (s) of its start
    length: float               # seconds of ARMED time without samples
    missing: int                # samples missing in the whole hole, also its disarmed part (0: unknown)
    cause: str                  # STREAM_STOPPED / BOARD_DROPPED / LINK_LOST


def find_gaps(log, min_s=GAP_S):
    """Holes longer than min_s in the fast samples while armed.

    Pauses while disarmed are normal (the logger only keeps samples around a
    flight), so only the armed part of a hole counts."""
    out = []
    ts, counts = log.col("t"), log.col("count")
    for a, b in log.flights:
        # Sample time is a 32-bit us clock, `a` comes from the ms clock: take
        # each sample at the wrap nearest to this flight.
        t = a + (ts - a + MICROS_WRAP_S / 2) % MICROS_WRAP_S - MICROS_WRAP_S / 2
        order = np.argsort(t, kind="stable")
        t, c = t[order], counts[order]
        # the armed period's own ends count too: samples can be missing there
        edges = np.concatenate(([-np.inf], t, [np.inf]))
        for k in np.flatnonzero(np.diff(edges) > min_s):
            t0, t1 = max(edges[k], a), min(edges[k + 1], b)
            if t1 - t0 <= min_s:
                continue
            missing = 0
            if 0 < k < len(t):
                missing = max(0, round((c[k] - c[k - 1]) % 2 ** 32 / TICKS_PER_SAMPLE) - 1)
            out.append(Gap(float(t0), float(t1 - t0), missing, _gap_cause(log, t0, t1)))
    return out


def _gap_cause(log, t0, t1):
    if any(hb.stream_hz == 0 for t, hb in log.heartbeats if t0 <= t <= t1):
        return STREAM_STOPPED
    before = [hb.tx_dropped for t, hb in log.heartbeats if t <= t0]
    after = [hb.tx_dropped for t, hb in log.heartbeats if t >= t1]
    if before and after and after[0] != before[-1]:
        return BOARD_DROPPED
    return LINK_LOST


def check_gaps(log, fly):
    gaps = find_gaps(log)
    out = []
    for cause in (STREAM_STOPPED, BOARD_DROPPED, LINK_LOST):
        g = [x for x in gaps if x.cause == cause]
        if not g:
            continue
        worst = max(g, key=lambda x: x.length)
        out.append(Finding(WARN if worst.length >= 0.25 else INFO,
                           f"Log has {len(g)} gap{'s' if len(g) > 1 else ''} while armed, the longest {worst.length:.2f} s",
                           f"{sum(x.length for x in g):.1f} s without samples in total: {cause}. Only the log is "
                           "affected, not the flight, but the other checks cannot see these moments.", worst.t))
    return out


def _flying_mask(log):
    if len(log.samples) == 0:
        return np.zeros(0, bool)
    t = log.col("t")
    armed = np.zeros(len(t), bool)
    for a, b in log.flights:
        armed |= (t >= a) & (t <= b)
    return armed & (log.col("thr") >= FLYING_THROTTLE)


def _segments(mask, t, min_len_s=1.0):
    """Contiguous True runs of at least min_len_s."""
    out, start = [], None
    for k in range(len(mask)):
        if mask[k] and start is None:
            start = k
        elif not mask[k] and start is not None:
            if t[k - 1] - t[start] >= min_len_s:
                out.append((start, k))
            start = None
    if start is not None and t[-1] - t[start] >= min_len_s:
        out.append((start, len(mask)))
    return out


def check_events(log):
    out = []
    by_code = {}
    for e in log.events:
        by_code.setdefault(e.code, []).append(e)
    if 2 in by_code:
        out.append(Finding(BAD, "Self-test failed", by_code[2][-1].text(), by_code[2][-1].time_ms / 1000))
    lost_armed = [e for e in by_code.get(5, []) if e.aux]
    if lost_armed:
        out.append(Finding(BAD, f"Receiver signal lost IN FLIGHT ({len(lost_armed)}x)",
                           "The motors were stopped. Check receiver antennas (away from the ESP32 and carbon), "
                           "range, and that the transmitter battery is good.", lost_armed[0].time_ms / 1000))
    if 8 in by_code:
        out.append(Finding(BAD, "IMU lost (failsafe)", "The gyro/accelerometer stopped answering. Check the IMU "
                           "wiring and its SPI connector; vibration can loosen it.", by_code[8][0].time_ms / 1000))
    if 7 in by_code and 8 not in by_code:
        out.append(Finding(WARN, f"IMU read errors ({len(by_code[7])} runs)",
                           "Recovered by itself, but check the IMU wiring.", by_code[7][0].time_ms / 1000))
    if 12 in by_code:
        worst = max(by_code[12], key=lambda e: e.value)
        out.append(Finding(WARN, f"Control loop overran {len(by_code[12])}x",
                           f"Worst: {worst.text()}. Usually a parameter save or log download while disarmed "
                           "(harmless); in flight it means something blocks the loop.", worst.time_ms / 1000))
    if 15 in by_code:
        tot = sum(e.value for e in by_code[15])
        out.append(Finding(WARN, f"Motors saturated {len(by_code[15])}x ({tot} ms in total)",
                           "The motors could not give the correction asked for. Too much throttle with big "
                           "stick moves, or gains so high the outputs hit their limits.", by_code[15][0].time_ms / 1000))
    if 22 in by_code:
        tot = sum(e.value for e in by_code[22])
        out.append(Finding(INFO, f"Link dropped {tot} samples",
                           "Telemetry only - flight control is not affected. Lower the stream rate if it grows."))
    if 24 in by_code:
        out.append(Finding(BAD, "Parameter save failed", by_code[24][-1].text()))
    return out


def check_motor_balance(log, fly):
    if fly.sum() < 50:
        return []
    m = np.stack([log.col(f"m{k}") for k in range(1, 5)], axis=1)[fly]
    mean = m.mean(axis=0)
    dev = mean - mean.mean()                       # us
    # Mixer patterns: what the controller had to do on average
    roll = (mean[2] + mean[3]) / 2 - (mean[0] + mean[1]) / 2      # left - right
    pitch = (mean[1] + mean[3]) / 2 - (mean[0] + mean[2]) / 2     # front - rear
    yaw = (mean[1] + mean[2]) / 2 - (mean[0] + mean[3]) / 2       # CCW - CW
    out = []
    worst = int(np.argmax(np.abs(dev)))
    others = np.delete(mean, worst)
    vs_others = mean[worst] - others.mean()         # this motor vs the other three
    pct = round(abs(vs_others) / 10.0, 1)           # % of the 1000 us range (as shown)
    table = ", ".join(f"M{k + 1} {dev[k]:+.0f}" for k in range(4))
    single = np.ptp(others) < 0.5 * abs(vs_others)  # the other three agree
    if pct >= 3.0 and single:
        level = BAD if pct >= 6 else WARN
        out.append(Finding(level, f"{MOTOR_NAME[worst + 1]} works {'harder' if vs_others > 0 else 'less'} "
                                  f"than the other three ({vs_others:+.0f} us, {pct:.1f}%)",
                           f"Average difference from the mean while flying: {table} us. One motor alone "
                           "needing more command usually means that motor, its prop or its ESC is weak "
                           "(also check it for heat), or a bent/damaged prop there."))
    else:
        comps = [("roll", roll, "left side" if roll > 0 else "right side"),
                 ("pitch", pitch, "front" if pitch > 0 else "rear"),
                 ("yaw", yaw, "CCW motors (M2, M3)" if yaw > 0 else "CW motors (M1, M4)")]
        name, val, side = max(comps, key=lambda c: abs(c[1]))
        if abs(val) / 10.0 >= 3.0:
            why = {"roll": "the centre of gravity is off to that side, or the frame/arms are not level",
                   "pitch": "the centre of gravity is off to that end (move the battery), or the IMU is tilted",
                   "yaw": "motors are tilted on the arms, props are mixed up, or one direction's props are weaker"}[name]
            out.append(Finding(WARN, f"Motor imbalance: the {side} work harder ({abs(val):.0f} us)",
                               f"Average difference while flying: {table} us. Likely {why}."))
        else:
            out.append(Finding(OK, "Motors balanced", f"Average difference while flying: {table} us (all under 3%)."))
    return out


def check_saturation(log, fly):
    if fly.sum() < 50:
        return []
    m = np.stack([log.col(f"m{k}") for k in range(1, 5)], axis=1)[fly]
    at_top = (m >= MAX_US - 10).any(axis=1).mean() * 100
    at_idle = (m <= IDLE_US + 5).any(axis=1).mean() * 100
    if at_top > 2:
        return [Finding(WARN, f"Motors at full power {at_top:.0f}% of flight time",
                        "Not enough thrust headroom: heavy battery/payload, weak motors, or very aggressive flying.")]
    if at_idle > 5:
        return [Finding(INFO, f"A motor at idle {at_idle:.0f}% of flight time",
                        "Normal in fast descents; in a hover it means the corrections are fighting a big imbalance.")]
    return []


def check_oscillation(log, fly):
    out = []
    t = log.col("t")
    segs = _segments(fly, t, 2.0)
    if not segs:
        return out
    for axis, key, sp in (("Roll", "g_r", "sp_r"), ("Pitch", "g_p", "sp_p"), ("Yaw", "g_y", "sp_y")):
        best = None
        for a, b in segs:
            # what the stick does not explain: gyro minus setpoint, slow part removed
            g = _residual(log, key, sp, a, b)
            dt = np.median(np.diff(t[a:b]))
            if len(g) < 64 or dt <= 0:
                continue
            spec = np.abs(np.fft.rfft(g * np.hanning(len(g)))) * 2 / len(g) * 2
            f = np.fft.rfftfreq(len(g), dt)
            band = (f >= 3) & (f <= 0.45 / dt)
            if not band.any():
                continue
            k = np.argmax(np.where(band, spec, 0))
            floor = np.median(spec[band]) + 1e-9
            cand = (spec[k], f[k], spec[k] / floor, (t[a] + t[b - 1]) / 2)
            if best is None or cand[0] > best[0]:
                best = cand
        if best and best[0] >= 3.0 and best[2] >= 6.0:
            amp, freq, ratio, tm = best
            hint = ("lower P (and check D)" if freq >= 8 else
                    "lower I, or raise D a little" if freq < 4 else "lower P or D a little")
            out.append(Finding(WARN if amp < 10 else BAD,
                               f"{axis} oscillation at {freq:.1f} Hz ({amp:.1f} deg/s)",
                               f"A clear peak {ratio:.0f}x above the noise floor. Try: {hint}. "
                               "(Logs are 50 Hz, so only oscillations below 25 Hz are visible.)", tm))
    if not out:
        out.append(Finding(OK, "No oscillation found", "No clear peak in the gyro between 3 and 25 Hz."))
    return out


def _residual(log, key, sp, a, b):
    """Gyro minus setpoint over [a, b), with the slow (< ~3 Hz) part removed."""
    r = log.col(key)[a:b] - log.col(sp)[a:b]
    return r - np.convolve(r, np.ones(15) / 15, mode="same")


def check_noise(log, fly, skip_axes=()):
    if fly.sum() < 100:
        return []
    out = []
    t = log.col("t")
    for axis, key, sp in (("roll", "g_r", "sp_r"), ("pitch", "g_p", "sp_p")):
        if axis in skip_axes:
            continue                               # an oscillation there explains it
        parts = [_residual(log, key, sp, a, b)[8:-8] for a, b in _segments(fly, t, 2.0)]
        parts = [x for x in parts if len(x)]
        if not parts:
            continue
        hf = np.concatenate(parts)
        # robust spread: short transients (fast stick moves) do not count
        rms = float(1.4826 * np.median(np.abs(hf - np.median(hf))))
        if rms > 6:
            out.append(Finding(WARN, f"Vibration noise on {axis}: {rms:.1f} deg/s",
                               "Balance the props, tighten motors, soft-mount the flight controller; noise "
                               "makes the D term twitch and motors hot."))
    return out


def check_tracking(log, fly):
    out = []
    if fly.sum() < 100:
        return out
    for axis, sp, g in (("Roll", "sp_r", "g_r"), ("Pitch", "sp_p", "g_p")):
        s, y = log.col(sp)[fly], log.col(g)[fly]
        if np.std(s) < 10:                       # pilot barely moved this stick
            continue
        err = np.sqrt(np.mean((s - y) ** 2))
        rel = err / (np.std(s) + 1e-9)
        if rel > 0.6:
            out.append(Finding(WARN, f"{axis} follows the stick poorly ({rel * 100:.0f}% error)",
                               "The gyro lags or undershoots the setpoint: raise rate P (and I with it), "
                               "unless the oscillation check also complains."))
        else:
            out.append(Finding(OK, f"{axis} tracking {100 - rel * 100:.0f}% good",
                               f"RMS error {err:.0f} deg/s against {np.std(s):.0f} deg/s of stick movement."))
    return out


def check_iterm(log, fly):
    out = []
    if fly.sum() < 100:
        return out
    imax = 0.25
    for pid in log.params.values():
        if pid.name == "RATE_ROLL_IMAX":
            imax = pid.value
    for axis, key in (("roll", "i_r"), ("pitch", "i_p"), ("yaw", "i_y")):
        i = log.col(key)[fly]
        frac = (np.abs(i) > 0.8 * imax).mean() * 100
        if frac > 10:
            out.append(Finding(WARN, f"{axis.capitalize()} I-term near its limit {frac:.0f}% of the time",
                               "A steady push is needed to stay level: centre of gravity off, level trim wrong "
                               "(redo the level calibration), or a weak motor."))
    return out


def analyze(log):
    findings = []
    if not log.flights:
        findings.append(Finding(INFO, "No flight in this log",
                                "The drone was never armed while this log was recorded."))
    fly = _flying_mask(log)
    if log.flights and fly.sum() < 50:
        findings.append(Finding(INFO, "Armed, but hardly flown",
                                f"Less than 1 s above {FLYING_THROTTLE * 100:.0f}% throttle - flight checks skipped."))
    findings += check_events(log)
    osc_axes = set()
    for fn in (check_gaps, check_motor_balance, check_saturation, check_oscillation, check_noise, check_tracking, check_iterm):
        try:
            if fn is check_noise:
                res = fn(log, fly, osc_axes)
            else:
                res = fn(log, fly)
            if fn is check_oscillation:
                osc_axes = {f.title.split()[0].lower() for f in res if f.level in (WARN, BAD)}
            findings += res
        except Exception as e:                     # a check must never break the viewer
            findings.append(Finding(INFO, f"{fn.__name__} could not run", str(e)))
    order = {BAD: 0, WARN: 1, INFO: 2, OK: 3}
    return sorted(findings, key=lambda f: order.get(f.level, 9))


def main(argv):
    import tune_proto as tp
    if not argv:
        print("usage: python3 flight_health.py LOG.ltl [LOG.ltl ...]")
        return 2
    for path in argv:
        log = tp.FlightLog(path)
        gaps = find_gaps(log)
        armed = sum(b - a for a, b in log.flights)
        print(f"{path}: {len(log.flights)} flights, {armed:.0f} s armed, {len(gaps)} gaps over "
              f"{GAP_S * 1000:.0f} ms, {sum(g.length for g in gaps):.1f} s in total, "
              f"longest {max((g.length for g in gaps), default=0) * 1000:.0f} ms")
        for g in gaps:
            print(f"  at {g.t:9.2f} s  {g.length * 1000:6.0f} ms  {g.missing or '?':>4} samples  {g.cause}")
    return 0


if __name__ == "__main__":
    import sys
    sys.exit(main(sys.argv[1:]))
