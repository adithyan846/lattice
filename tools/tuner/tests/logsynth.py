"""Build synthetic tuner frames and .ltl flight logs for the tests.

The byte layouts are written out here from the firmware (app/src/tune_link.c)
rather than taken from tune_proto, so the tests catch a decoder that drifts
from the wire format.
"""
import struct

import numpy as np

import tune_proto as tp


def heartbeat(uptime_ms, state=2, armed=False, airborne=False, fails=0, step=7,
              stream_hz=50, events_latest=0, proto=3, tx_dropped=0):
    flags = (1 if armed else 0) | 2 | 4 | (0x10 if airborne else 0)
    p = struct.pack("<BBBBIHHHHHHH", proto, state, flags, fails, uptime_ms, stream_hz, 24,
                    350, 2, tx_dropped, 0, events_latest) + bytes([step])
    assert len(p) == 23
    return tp.encode(tp.HEARTBEAT, p)


def sample(count, time_us, sp=(0, 0, 0), gyro=(0, 0, 0), p=(0, 0, 0), i=(0, 0, 0),
           d=(0, 0, 0), out=(0, 0, 0), roll=0.0, pitch=0.0, thr=0.0, motors=(1000,) * 4):
    vals = [round(x * 10) for x in sp] + [round(x * 10) for x in gyro]
    for terms in (p, i, d, out):
        vals += [round(x * 1e4) for x in terms]
    payload = struct.pack("<II18hhhH4H", count, time_us, *vals, round(roll * 100),
                          round(pitch * 100), round(thr * 1e4), *motors)
    assert len(payload) == 58
    return tp.encode(tp.SAMPLE, payload)


def event(time_ms, seq, severity, code, aux=0, value=0):
    return tp.encode(tp.EVENT, struct.pack("<IHBBHi", time_ms, seq, severity, code, aux, value))


def text(s, flags=0):
    return tp.encode(tp.TEXT, bytes([flags]) + s.encode("ascii"))


def log_bytes(frames, session=7):
    head = b"LTLOG001" + struct.pack("<IIII", 1, session, 0, 0)
    head += b"\0" * (32 - len(head))
    return head + b"".join(frames)


def flight(seconds=20.0, rate_hz=50, hover_thr=0.52, motor_bias=(0, 0, 0, 0),
           osc_hz=None, osc_amp_dps=0.0, noise_dps=1.0, seed=1, extra_events=(),
           gap=None, start_s=0.0):
    """Frames of a short session: disarmed 2 s, armed + hover, disarmed 2 s.
    motor_bias adds us to M1..M4 while flying; osc_* adds a roll oscillation.
    gap=(kind, start, length) in seconds from the start of the log leaves out
    samples: "stream" the board stops streaming (heartbeats say 0 Hz), "link"
    everything is lost, "board" the board drops them and counts it.
    start_s is the board's uptime at the start of the log."""
    rng = np.random.default_rng(seed)
    frames = [text("Lattice PRE-FLIGHT CHECK"), text("  [PASS] IMU")]
    dt = 1.0 / rate_hz
    kind, g0, g_len = gap or ("", 0.0, 0.0)
    dropped = 0
    ms = lambda t: int((start_s + t) * 1000)
    t0, t_arm, t_dis, t_end = 0.0, 2.0, 2.0 + seconds, 4.0 + seconds
    frames.append(event(ms(t_arm), 1, 1, 3, 3, 0))           # state: ARMED
    n = int(t_end * rate_hz)
    for k in range(n):
        t = t0 + k * dt
        armed = t_arm <= t < t_dis
        fly = armed and t >= t_arm + 1.0
        thr = hover_thr if fly else 0.0
        g_r = rng.normal(0, noise_dps)
        if fly and osc_hz:
            g_r += osc_amp_dps * np.sin(2 * np.pi * osc_hz * t)
        g_p = rng.normal(0, noise_dps)
        base = 1000 + int(thr * 1000) if armed else 1000
        motors = tuple(min(2000, base + (motor_bias[m] if fly else 0)) for m in range(4))
        missing = g0 < t < g0 + g_len
        if k % (rate_hz // 5) == 0 and not (missing and kind == "link"):
            frames.append(heartbeat(ms(t), state=3 if armed else 2, armed=armed, airborne=fly,
                                    stream_hz=0 if missing and kind == "stream" else rate_hz,
                                    tx_dropped=dropped))
        if missing:
            dropped += kind == "board"
            continue
        frames.append(sample(k * 10, int((start_s + t) * 1e6) & 0xFFFFFFFF, gyro=(g_r, g_p, 0.0), thr=thr, motors=motors))
    frames.append(event(ms(t_dis), 2, 0, 3, 2, 0))           # state: DISARMED
    frames.extend(extra_events)
    frames.append(heartbeat(ms(t_end), tx_dropped=dropped))
    return frames
