"""Decode the board's MAVLink packets with pymavlink, an independent decoder.

`make test-host` builds build/host-tests/test_mavlink (the real firmware code on
fake hardware).  Here it writes its packets to a file, one "<case> <hex>" per
line, and every value is compared with what test_mavlink.c put in.
"""
import math
import os
import subprocess

import pytest

pytest.importorskip("pymavlink", reason="needs: pip install pymavlink")
from pymavlink.dialects.v20 import common as mav  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
GEN = os.environ.get("LATTICE_MAVLINK_GEN",
                     os.path.join(HERE, "../../build/host-tests/test_mavlink"))


@pytest.fixture(scope="module")
def cases(tmp_path_factory):
    path = tmp_path_factory.mktemp("mavlink") / "packets.txt"
    subprocess.run([GEN, str(path)], check=True, stdout=subprocess.DEVNULL)
    out = {}
    for line in path.read_text().splitlines():
        name, data = line.split()
        parser = mav.MAVLink(None)
        parser.robust_parsing = False       # a bad packet raises
        msgs = parser.parse_buffer(bytes.fromhex(data))
        assert msgs is not None and len(msgs) == 1, line
        assert data.startswith("fd"), "not MAVLink v2"
        out.setdefault(name, []).append(msgs[0])
    return out


def of(cases, name, mtype):
    found = [m for m in cases[name] if m.get_type() == mtype]
    assert found, f"no {mtype} in case {name}"
    return found


def test_only_the_five_messages(cases):
    kinds = {m.get_type() for c in cases.values() for m in c}
    assert kinds == {"HEARTBEAT", "SYS_STATUS", "ATTITUDE",
                     "GLOBAL_POSITION_INT", "STATUSTEXT"}
    assert {(m.get_srcSystem(), m.get_srcComponent())
            for c in cases.values() for m in c} == {(1, mav.MAV_COMP_ID_AUTOPILOT1)}


def test_sequence_has_no_gaps(cases):
    seq = [m.get_seq() for m in cases["disarmed"]]
    assert all((b - a) % 256 == 1 for a, b in zip(seq, seq[1:]))


@pytest.mark.parametrize("case, status, armed", [
    ("starting", mav.MAV_STATE_BOOT, False),
    ("disarmed", mav.MAV_STATE_STANDBY, False),
    ("armed", mav.MAV_STATE_ACTIVE, True),
    ("failsafe", mav.MAV_STATE_CRITICAL, False),
    ("notsafe", mav.MAV_STATE_CRITICAL, False),
])
def test_heartbeat(cases, case, status, armed):
    hb = of(cases, case, "HEARTBEAT")[-1]
    assert hb.type == mav.MAV_TYPE_QUADROTOR
    assert hb.autopilot == mav.MAV_AUTOPILOT_GENERIC
    assert hb.system_status == status
    assert bool(hb.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED) == armed
    assert not hb.base_mode & mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
    assert hb.custom_mode == 0


GYRO_ACCEL = mav.MAV_SYS_STATUS_SENSOR_3D_GYRO | mav.MAV_SYS_STATUS_SENSOR_3D_ACCEL
MAG = mav.MAV_SYS_STATUS_SENSOR_3D_MAG
BARO = mav.MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE
GPS = mav.MAV_SYS_STATUS_SENSOR_GPS
RC = mav.MAV_SYS_STATUS_SENSOR_RC_RECEIVER


def test_sys_status(cases):
    s = of(cases, "disarmed", "SYS_STATUS")[-1]
    assert s.onboard_control_sensors_present == GYRO_ACCEL | BARO | RC   # GPS off
    assert s.onboard_control_sensors_health == GYRO_ACCEL | RC           # fake: no baro
    assert s.load == 175                    # 350 us of 2000 us = 17.5 %
    assert s.voltage_battery == 0xFFFF and s.current_battery == -1 and s.battery_remaining == -1

    s = of(cases, "armed", "SYS_STATUS")[-1]
    assert s.onboard_control_sensors_health & MAG
    s = of(cases, "failsafe", "SYS_STATUS")[-1]
    assert not s.onboard_control_sensors_health & GYRO_ACCEL
    s = of(cases, "notsafe", "SYS_STATUS")[-1]              # IMU and receiver failed
    assert s.onboard_control_sensors_health == BARO


def test_attitude(cases):
    def close(rad, deg):
        # Q16.16 and float32 rounding only
        assert rad == pytest.approx(math.radians(deg), abs=1e-6, rel=1e-6)

    a = of(cases, "armed", "ATTITUDE")[-1]
    close(a.roll, 12.5)
    close(a.pitch, -30.25)
    close(a.yaw, -90.0)                     # heading 270
    close(a.rollspeed, 100.0)
    close(a.pitchspeed, -0.5)
    close(a.yawspeed, 360.0)
    assert of(cases, "nocompass", "ATTITUDE")[-1].yaw == 0.0

    t = [m.time_boot_ms for m in of(cases, "disarmed", "ATTITUDE")]
    assert t == sorted(t)


def test_global_position(cases):
    g = of(cases, "gps_ground", "GLOBAL_POSITION_INT")[-1]
    assert (g.lat, g.lon, g.alt) == (85241234, -769366123, 50000)
    assert g.relative_alt == 0
    assert g.hdg == 0xFFFF                  # compass off
    g = of(cases, "gps_air", "GLOBAL_POSITION_INT")[-1]
    assert (g.alt, g.relative_alt) == (62500, 12500)
    assert (g.vx, g.vy, g.vz) == (150, -250, 32767)         # cm/s, clamped
    assert g.hdg == 27000


def test_event_text(cases):
    got = [(m.severity, m.text) for m in of(cases, "events", "STATUSTEXT")]
    assert got == [
        (mav.MAV_SEVERITY_CRITICAL, "Receiver lost: disarmed"),
        (mav.MAV_SEVERITY_WARNING, "Loop overrun: tick -2147483648 us, late 65535 us"),
        (mav.MAV_SEVERITY_INFO, "Self-test receiver: FAIL"),
        (mav.MAV_SEVERITY_NOTICE, "Event 99: 7, -5"),
    ]


def test_every_event_code_has_words(cases):
    texts = [m.text for m in of(cases, "allcodes", "STATUSTEXT")]
    assert not [t for t in texts if t.startswith("Event ")]
    assert all(0 < len(t) <= 50 for t in texts)
