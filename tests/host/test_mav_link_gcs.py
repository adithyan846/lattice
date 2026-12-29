"""The two-way radio link against a ground station made with pymavlink.

The real firmware code (test_mav_link --serve) is the drone.  This file is the
ground station and the radio between them.  The radio loses, damages, cuts and
repeats packets, and two packets in the air at the same time destroy each other
(half-duplex).  Time is simulated, so minutes pass in a second.  Upload retries
follow the times in Mission Planner's source (700 ms x3, then 450 ms x10).

The rule that matters most: the stored mission is always exactly the old one or
exactly the new one, and "accepted" is only ever said about the new one.
"""
import math
import os
import random
import struct
import subprocess

import pytest

pytest.importorskip("pymavlink", reason="needs: pip install pymavlink")
from pymavlink import mavutil  # noqa: E402
from pymavlink.dialects.v20 import ardupilotmega as mav  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
DRONE = os.path.join(HERE, "../../build/host-tests/test_mav_link")
STEP = 10                       # ms
BYTES_PER_MS = 5.76             # 57600 baud
START, RTL, LAND, ABORT = "0", "1", "2", "3"
NAN = float("nan")


class Drone:
    def __init__(self):
        self.p = subprocess.Popen([DRONE, "--serve"], stdin=subprocess.PIPE,
                                  stdout=subprocess.PIPE, text=True, bufsize=1)

    def cmd(self, line):
        self.p.stdin.write(line + "\n")
        self.p.stdin.flush()
        answer = self.p.stdout.readline()
        assert answer, "the drone program stopped (sanitizer error?)"
        return answer.strip()

    def step(self, ms, data=b""):
        rev, out = self.cmd(f"t {ms} {data.hex() or '-'}").split()
        return int(rev), b"" if out == "-" else bytes.fromhex(out)

    def mission(self):
        head, *items = [w for w in self.cmd("mission").split(" ")][1:]
        return int(head), [tuple(map(int, i.split(","))) for i in items]

    def close(self):
        self.p.stdin.close()
        assert self.p.wait(10) == 0


class Air:
    """One packet flying: destroyed if another one overlaps it in time."""
    def __init__(self, start, data):
        self.start, self.end, self.data = start, start + len(data) / BYTES_PER_MS, data
        self.hit = False


class Station:
    def __init__(self, seed=0, bad=0.0, collide=True, sysid=255):
        self.drone = Drone()
        self.rng = random.Random(seed)
        self.bad, self.collide = bad, collide
        self.now = 0.0
        self.up, self.down = [], []             # packets in the air
        self.tx = mav.MAVLink(None, srcSystem=sysid, srcComponent=190)
        self.rx = mav.MAVLink(None)
        self.rx.robust_parsing = True
        self.raw = mav.MAVLink(None)            # sees everything the drone sends
        self.got, self.sent_by_drone = [], []
        self.rev, self.on_change, self.flushes = 0, None, 0

    # ---- the radio ----
    def _fly(self, flying, other, data):
        start = max([self.now] + [p.end for p in flying])
        a = Air(start, data)
        if self.collide:
            for b in other:
                if a.start < b.end and b.start < a.end:
                    a.hit = b.hit = True
        flying.append(a)

    def _land(self, flying):
        out = b""
        while flying and flying[0].end <= self.now:
            a = flying.pop(0)
            d, r = bytearray(a.data), self.rng.random()
            if a.hit:
                r = self.rng.random() * self.bad if self.bad else 0.0
                d = bytearray(self.rng.randbytes(len(d)))
            elif r < self.bad * 0.4:
                continue                                        # lost
            elif r < self.bad * 0.7:                            # damaged
                for _ in range(self.rng.randint(1, 4)):
                    d[self.rng.randrange(len(d))] ^= self.rng.randint(1, 255)
            elif r < self.bad * 0.85:
                d = d[:self.rng.randrange(len(d))]              # cut short
            elif r < self.bad:
                d = d + d                                       # repeated
            out += bytes(d)
        return out

    def step(self):
        self.now += STEP
        rev, out = self.drone.step(STEP, self._land(self.up))
        if rev != self.rev:
            self.rev = rev
            if self.on_change:
                self.on_change(self.drone.mission()[1])
        if out:
            if not out.strip(b"\0"):                    # zeros that wake up a deaf receiver
                self.flushes += 1
                self._fly(self.down, self.up, out)
                return self._hear()
            for m in self.raw.parse_buffer(out.lstrip(b"\0")) or []:
                assert m.get_type() != "BAD_DATA"
                self.sent_by_drone.append(m)
                self._fly(self.down, self.up, bytes(m.get_msgbuf()))
        self._hear()

    def _hear(self):
        d = self._land(self.down)
        for m in (self.rx.parse_buffer(d) or []) if d else []:
            if m.get_type() != "BAD_DATA":
                self.got.append(m)

    def send(self, msg, **kw):
        self._fly(self.up, self.down, msg.pack(self.tx, **kw))

    def run(self, ms):
        for _ in range(int(ms // STEP)):
            self.step()

    def wait(self, want, ms):
        """First new message for which want(m) is true, or None."""
        self.got.clear()
        for _ in range(int(ms // STEP)):
            self.step()
            for i, m in enumerate(self.got):
                if want(m):
                    del self.got[:i + 1]
                    return m
        return None

    # ---- ground station work ----
    def item(self, i, w, **over):
        f = dict(target_system=1, target_component=1, seq=i, frame=3, command=16, current=0,
                 autocontinue=1, param1=float(w[3]), param2=w[4] / 100, param3=0.0, param4=0.0,
                 x=w[0], y=w[1], z=w[2] / 100, mission_type=0)
        f.update(over)
        return mav.MAVLink_mission_item_int_message(**f)

    def upload(self, items, stop_at=None, over=None, count=None):
        """Returns the drone's answer code, or None if no answer came."""
        wire = [(85240000, 769360000, 5000, 0, 0)] + list(items)
        def reply(m):
            return m.get_type() in ("MISSION_REQUEST_INT", "MISSION_ACK")
        msg = mav.MAVLink_mission_count_message(1, 1, len(wire) if count is None else count, 0)
        wait_ms, tries = 700, 3
        while tries:
            self.send(msg)
            m = self.wait(reply, wait_ms)
            tries -= 1
            while m is not None:
                if m.get_type() == "MISSION_ACK":
                    return m.type
                if stop_at is not None and m.seq >= stop_at:
                    return None                 # the ground station disappears
                if m.seq >= len(wire):
                    return None
                msg = self.item(m.seq, wire[m.seq], **((over or {}).get(m.seq, {})))
                wait_ms, tries = 450, 10
                self.send(msg)
                m = self.wait(reply, wait_ms)
                tries -= 1
        return None

    def ask(self, msg, want, ms=700, tries=12):
        for _ in range(tries):
            self.send(msg)
            m = self.wait(want, ms)
            if m is not None:
                return m
        return None

    def download(self):
        m = self.ask(mav.MAVLink_mission_request_list_message(1, 1, 0),
                     lambda m: m.get_type() == "MISSION_COUNT")
        if m is None:
            return None
        out = []
        for i in range(m.count):
            it = self.ask(mav.MAVLink_mission_request_int_message(1, 1, i, 0),
                          lambda m: m.get_type() == "MISSION_ITEM_INT" and m.seq == i)
            if it is None:
                return None
            out.append(it)
        return out

    def command(self, command, p1=0.0, p2=0.0, system=1):
        m = self.ask(mav.MAVLink_command_long_message(system, 1, command, 0, p1, p2, 0, 0, 0, 0, 0),
                     lambda m: m.get_type() == "COMMAND_ACK" and m.command == command, 2000, 3)
        return None if m is None else m.result

    def last(self, mtype, ms=1500):
        self.got.clear()
        self.run(ms)
        found = [m for m in self.got if m.get_type() == mtype]
        assert found, f"no {mtype}"
        return found[-1]

    def texts(self):
        return [m.text for m in self.sent_by_drone if m.get_type() == "STATUSTEXT"]


def ACK(m):
    return m.get_type() == "MISSION_ACK"


def plan(rng, n):
    return [(rng.randint(80000000, 90000000), rng.randint(760000000, 770000000),
             rng.randint(100, 12000), rng.randint(0, 600), rng.randint(50, 5000)) for _ in range(n)]


@pytest.fixture
def gcs():
    s = Station()
    yield s
    s.drone.close()


OLD = plan(random.Random(1), 5)
NEW = plan(random.Random(2), 16)


# ---- connecting ----

def test_mode_names_and_identity(gcs):
    hb = gcs.last("HEARTBEAT")
    assert (hb.autopilot, hb.type) == (mav.MAV_AUTOPILOT_ARDUPILOTMEGA, mav.MAV_TYPE_QUADROTOR)
    assert (hb.get_srcSystem(), hb.get_srcComponent()) == (1, 1)
    assert mavutil.mode_string_v10(hb) == "STABILIZE"
    assert not hb.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED
    gcs.drone.cmd("arm 1")
    for setup, name in [("alt 1", "ALT_HOLD"), ("nav 1", "AUTO"), ("nav 2", "BRAKE"),
                        ("nav 3", "BRAKE"), ("nav 4", "RTL"), ("nav 5", "LAND"), ("nav 0", "ALT_HOLD"),
                        ("fsd 1", "LAND")]:
        gcs.drone.cmd(setup)
        hb = gcs.last("HEARTBEAT")
        assert mavutil.mode_string_v10(hb) == name, setup
        assert hb.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED
    gcs.drone.cmd("fsd 0")
    gcs.drone.cmd("nav 1")
    gcs.drone.cmd("arm 0")                      # a mode left over from the last flight
    assert mavutil.mode_string_v10(gcs.last("HEARTBEAT")) == "ALT_HOLD"


@pytest.mark.parametrize("seed", range(4))
def test_parameters_until_complete(seed):
    """Mission Planner waits for every index; it asks again by index."""
    s = Station(seed, bad=0.3)
    s.send(mav.MAVLink_param_request_list_message(1, 1))
    have = {}
    for _ in range(30):
        m = s.wait(lambda m: m.get_type() == "PARAM_VALUE", 1000)
        if m is not None:
            have[m.param_index] = (m.param_id, m.param_value)
            total = m.param_count
        if have and len(have) == total:
            break
        if m is None:
            missing = [i for i in range(3) if i not in have]
            s.send(mav.MAVLink_param_request_read_message(1, 1, b"", missing[0]))
    assert have == {0: ("FRAME_CLASS", 1), 1: ("MIS_TOTAL", 0), 2: ("SYSID_THISMAV", 1)}
    s.drone.close()


def test_parameters_are_read_only(gcs):
    gcs.send(mav.MAVLink_param_set_message(1, 1, b"SYSID_THISMAV", 7.0, 9))
    m = gcs.wait(lambda m: m.get_type() == "PARAM_VALUE", 1000)
    assert (m.param_id, m.param_value) == ("SYSID_THISMAV", 1.0)
    for name, index in [(b"NOT_THERE", -1), (b"", 3), (b"", 32767)]:
        gcs.send(mav.MAVLink_param_request_read_message(1, 1, name, index))
        assert gcs.wait(lambda m: m.get_type() == "PARAM_VALUE", 1000) is None


@pytest.mark.parametrize("how", [512, 520, 183])
def test_version(gcs, how):
    want = lambda m: m.get_type() == "AUTOPILOT_VERSION"                    # noqa: E731
    if how == 183:
        gcs.send(mav.MAVLink_autopilot_version_request_message(1, 1))
    else:
        gcs.send(mav.MAVLink_command_long_message(1, 1, how, 0, 148 if how == 512 else 1,
                                                  0, 0, 0, 0, 0, 0))
    m = gcs.wait(want, 1000)
    assert m.capabilities == (mav.MAV_PROTOCOL_CAPABILITY_MISSION_INT |
                              mav.MAV_PROTOCOL_CAPABILITY_COMMAND_INT |
                              mav.MAV_PROTOCOL_CAPABILITY_MAVLINK2)


def test_mavlink1_frames_are_understood(gcs):
    """Mission Planner starts with version 1 packets."""
    gcs.send(mav.MAVLink_param_request_list_message(1, 1), force_mavlink1=True)
    assert gcs.wait(lambda m: m.get_type() == "PARAM_VALUE", 1000) is not None
    assert all(m.get_msgbuf()[0] == 0xFD for m in gcs.sent_by_drone)


# ---- telemetry ----

def test_battery(gcs):
    s = gcs.last("SYS_STATUS")
    assert (s.voltage_battery, s.current_battery, s.battery_remaining) == (0xFFFF, -1, -1)
    gcs.drone.cmd("batt 15432 1250 76")
    s = gcs.last("SYS_STATUS")
    assert (s.voltage_battery, s.current_battery, s.battery_remaining) == (15432, 1250, 76)
    gcs.run(3000)                               # nobody measures any more
    assert gcs.last("SYS_STATUS").voltage_battery == 0xFFFF


def test_gps(gcs):
    gcs.drone.cmd("gps 0")
    assert gcs.last("GPS_RAW_INT").fix_type == 0
    gcs.drone.cmd("gps 2")
    assert gcs.last("GPS_RAW_INT").fix_type == 2
    gcs.drone.cmd("gps 3")
    m = gcs.last("GPS_RAW_INT")
    assert (m.fix_type, m.satellites_visible, m.lat, m.lon, m.alt) == (3, 11, 85241234, 769366123, 51000)
    assert (m.eph, m.h_acc, m.v_acc) == (0xFFFF, 1500, 2500)


def test_mission_progress(gcs):
    m = gcs.last("MISSION_CURRENT")
    assert (m.seq, m.total, m.mission_state) == (0, 0xFFFF, mav.MISSION_STATE_NO_MISSION)
    assert gcs.upload(OLD) == 0
    m = gcs.last("MISSION_CURRENT", 2500)
    assert (m.seq, m.total, m.mission_state) == (1, 5, mav.MISSION_STATE_NOT_STARTED)
    gcs.drone.cmd("arm 1")
    gcs.drone.cmd("nav 1")
    m = gcs.last("MISSION_CURRENT")
    assert (m.mission_state, m.mission_mode) == (mav.MISSION_STATE_ACTIVE, 1)
    gcs.drone.cmd("reached 2")
    assert gcs.last("MISSION_ITEM_REACHED").seq == 3
    for nav, state in [(3, mav.MISSION_STATE_PAUSED), (2, mav.MISSION_STATE_COMPLETE)]:
        gcs.drone.cmd(f"nav {nav}")
        assert gcs.last("MISSION_CURRENT").mission_state == state


def test_no_gap_in_sequence_numbers(gcs):
    gcs.upload(OLD)
    gcs.download()
    gcs.run(8000)
    seq = [m.get_seq() for m in gcs.sent_by_drone]
    assert len(seq) > 40 and all((b - a) % 256 == 1 for a, b in zip(seq, seq[1:]))


# ---- mission, good radio ----

def test_upload_download_replace_clear(gcs):
    assert gcs.upload(OLD) == 0
    assert gcs.drone.mission() == (0, OLD)
    assert gcs.upload(NEW) == 0
    assert gcs.drone.mission() == (0, NEW)
    gcs.run(300)
    assert "Mission stored: 16 waypoints" in gcs.texts()

    items = gcs.download()
    assert len(items) == 17
    home = items[0]
    assert (home.x, home.y, home.z) == (85240000, 769360000, 50.0)      # sent back as it came
    back = [(m.x, m.y, round(m.z * 100), round(m.param1), round(m.param2 * 100)) for m in items[1:]]
    assert back == NEW
    assert {(m.command, m.frame) for m in items[1:]} == {(16, 3)}
    assert [m.current for m in items[:3]] == [0, 1, 0]

    assert gcs.ask(mav.MAVLink_mission_clear_all_message(1, 1, 0), ACK).type == 0
    assert gcs.drone.mission() == (0, [])
    assert gcs.download() == []
    assert gcs.upload(OLD) == 0 and gcs.upload([]) == 0                 # only home: empty plan
    assert gcs.drone.mission() == (0, [])


@pytest.mark.parametrize("over, code", [
    (dict(command=22), mav.MAV_MISSION_UNSUPPORTED),                    # takeoff
    (dict(command=20), mav.MAV_MISSION_UNSUPPORTED),                    # return home
    (dict(frame=0), mav.MAV_MISSION_UNSUPPORTED_FRAME),                 # height above the sea
    (dict(frame=10), mav.MAV_MISSION_UNSUPPORTED_FRAME),                # above terrain
    (dict(param1=NAN), mav.MAV_MISSION_INVALID_PARAM1),
    (dict(param1=-1.0), mav.MAV_MISSION_INVALID_PARAM1),
    (dict(param1=601.0), mav.MAV_MISSION_INVALID_PARAM1),
    (dict(param2=float("inf")), mav.MAV_MISSION_INVALID_PARAM2),
    (dict(param2=0.1), mav.MAV_MISSION_INVALID_PARAM2),
    (dict(param3=2.0), mav.MAV_MISSION_INVALID_PARAM3),
    (dict(x=0, y=0), mav.MAV_MISSION_INVALID_PARAM5_X),
    (dict(x=900000001), mav.MAV_MISSION_INVALID_PARAM5_X),
    (dict(y=-2147483648), mav.MAV_MISSION_INVALID_PARAM6_Y),
    (dict(z=NAN), mav.MAV_MISSION_INVALID_PARAM7),
    (dict(z=-10.0), mav.MAV_MISSION_INVALID_PARAM7),
    (dict(z=0.99), mav.MAV_MISSION_INVALID_PARAM7),
    (dict(z=121.0), mav.MAV_MISSION_INVALID_PARAM7),
    (dict(z=1e30), mav.MAV_MISSION_INVALID_PARAM7),
])
@pytest.mark.parametrize("at", [1, 16])
def test_bad_item_keeps_the_old_mission(gcs, over, code, at):
    assert gcs.upload(OLD) == 0
    rev = gcs.rev
    assert gcs.upload(NEW, over={at: over}) == code
    # Mission Planner sends an item even after a refusal: same answer again
    assert gcs.ask(gcs.item(0, NEW[0]), ACK, 450, 10).type == code
    gcs.run(1000)
    assert gcs.drone.mission() == (0, OLD) and gcs.rev == rev
    assert any(t.startswith(f"Mission refused: item {at}") for t in gcs.texts())


def test_too_many_items(gcs):
    assert gcs.upload(OLD) == 0
    assert gcs.upload(NEW, count=18) == mav.MAV_MISSION_NO_SPACE
    assert gcs.upload(NEW, count=65535) == mav.MAV_MISSION_NO_SPACE
    assert gcs.drone.mission() == (0, OLD)


def test_hold_time_is_never_shortened(gcs):
    assert gcs.upload(OLD, over={1: dict(param1=5.2), 2: dict(param2=0.0)}) == 0
    items = gcs.drone.mission()[1]
    assert items[0][3] == 6 and items[1][4] == 200          # 0 = the default radius


def test_unfinished_upload_is_dropped(gcs):
    assert gcs.upload(OLD) == 0
    for stop in (0, 1, 9, 16):
        assert gcs.upload(NEW, stop_at=stop) is None
        gcs.run(9000)
        assert gcs.drone.mission() == (0, OLD)
        acks = [m.type for m in gcs.sent_by_drone if m.get_type() == "MISSION_ACK"]
        assert acks[-1] == mav.MAV_MISSION_OPERATION_CANCELLED
        gcs.run(2000)
    assert gcs.upload(NEW) == 0                             # and it still works afterwards


def test_fence_and_rally_are_refused(gcs):
    gcs.send(mav.MAVLink_mission_count_message(1, 1, 3, 1))
    m = gcs.wait(lambda m: m.get_type() == "MISSION_ACK", 1000)
    assert (m.type, m.mission_type) == (mav.MAV_MISSION_UNSUPPORTED, 1)
    gcs.send(mav.MAVLink_mission_request_list_message(1, 1, 2))
    m = gcs.wait(lambda m: m.get_type() == "MISSION_ACK", 1000)
    assert (m.type, m.mission_type) == (mav.MAV_MISSION_UNSUPPORTED, 2)


def test_mission_is_locked_while_flown(gcs):
    assert gcs.upload(OLD) == 0
    gcs.drone.cmd("arm 1")
    gcs.drone.cmd("nav 1")
    assert gcs.upload(NEW) == mav.MAV_MISSION_DENIED
    assert gcs.ask(mav.MAVLink_mission_clear_all_message(1, 1, 0), ACK).type == mav.MAV_MISSION_DENIED
    gcs.send(mav.MAVLink_mission_set_current_message(1, 1, 3))
    gcs.run(500)
    assert gcs.drone.mission() == (0, OLD)
    assert len(gcs.download()) == 6                         # reading is fine


def test_mission_started_during_an_upload(gcs):
    assert gcs.upload(OLD) == 0
    assert gcs.upload(NEW, stop_at=16) is None              # only the last one missing
    gcs.drone.cmd("arm 1")
    gcs.drone.cmd("nav 1")
    assert gcs.ask(gcs.item(16, NEW[15]), ACK, 450, 10).type == mav.MAV_MISSION_DENIED
    assert gcs.drone.mission() == (0, OLD)


def test_set_current(gcs):
    assert gcs.upload(OLD) == 0
    for wire, index in [(3, 2), (5, 4), (0, 0), (1, 0)]:
        m = gcs.ask(mav.MAVLink_mission_set_current_message(1, 1, wire),
                    lambda m: m.get_type() == "MISSION_CURRENT" and m.seq == index + 1, 2000, 5)
        assert m is not None and gcs.drone.mission()[0] == index
    for wire in (6, 17, 65535):
        gcs.send(mav.MAVLink_mission_set_current_message(1, 1, wire))
        gcs.run(300)
        assert gcs.drone.mission()[0] == 0
    assert gcs.command(mav.MAV_CMD_DO_SET_MISSION_CURRENT, 4.0) == 0
    assert gcs.drone.mission()[0] == 3
    assert gcs.command(mav.MAV_CMD_DO_SET_MISSION_CURRENT, NAN) != 0


def test_second_ground_station_cannot_mix_in(gcs):
    assert gcs.upload(NEW, stop_at=4) is None
    other = mav.MAVLink(None, srcSystem=200, srcComponent=190)
    real, gcs.tx = gcs.tx, other
    gcs.send(mav.MAVLink_mission_count_message(1, 1, 3, 0))
    m = gcs.wait(lambda m: m.get_type() == "MISSION_ACK", 1000)
    assert (m.type, m.target_system) == (mav.MAV_MISSION_DENIED, 200)
    gcs.send(gcs.item(4, OLD[0]))
    gcs.run(200)
    gcs.tx = real
    for i in range(4, 17):
        gcs.send(gcs.item(i, NEW[i - 1]))
        gcs.run(300)
    assert gcs.drone.mission() == (0, NEW)


# ---- commands ----

def test_commands_without_navigation_are_not_accepted(gcs):
    assert gcs.upload(OLD) == 0
    gcs.drone.cmd("arm 1")
    for c in (300, 20, 21, 193):
        assert gcs.command(c) == mav.MAV_RESULT_UNSUPPORTED


def test_commands(gcs):
    gcs.drone.cmd("handler 1")
    assert gcs.upload(OLD) == 0
    for c in (300, 20, 21, 193):                            # disarmed: nothing, and no arming
        assert gcs.command(c) == mav.MAV_RESULT_TEMPORARILY_REJECTED
    gcs.drone.cmd("arm 1")
    for c, call in [(300, START), (193, ABORT), (20, RTL), (21, LAND)]:
        assert gcs.command(c) == mav.MAV_RESULT_ACCEPTED
        assert gcs.drone.cmd("calls") == call
    gcs.drone.cmd("nav 0")
    gcs.drone.cmd("handler 2")                              # the navigation says no
    assert gcs.command(20) == mav.MAV_RESULT_TEMPORARILY_REJECTED
    gcs.drone.cmd("handler 1")
    gcs.drone.cmd("calls")
    assert gcs.command(300, 2.0, 3.0) == mav.MAV_RESULT_DENIED      # only part of the mission
    assert gcs.command(193, 1.0) == mav.MAV_RESULT_UNSUPPORTED
    gcs.send(mav.MAVLink_mission_clear_all_message(1, 1, 0))
    gcs.run(500)
    assert gcs.command(300) == mav.MAV_RESULT_TEMPORARILY_REJECTED  # nothing to fly
    assert gcs.drone.cmd("calls") == ""


@pytest.mark.parametrize("mode, call", [(3, START), (6, RTL), (9, LAND), (17, ABORT), (5, ABORT),
                                        (16, ABORT), (0, None), (2, None), (4, None), (1, None)])
def test_mode_buttons(gcs, mode, call):
    """Mission Planner sends one press three times."""
    assert gcs.upload(OLD) == 0
    gcs.drone.cmd("handler 1")
    gcs.drone.cmd("arm 1")
    got = gcs.command(mav.MAV_CMD_DO_SET_MODE, 1.0, float(mode))
    assert got == (mav.MAV_RESULT_ACCEPTED if call else mav.MAV_RESULT_DENIED)
    for _ in range(2):
        gcs.send(mav.MAVLink_set_mode_message(1, 1, mode))
    gcs.run(500)
    assert gcs.drone.cmd("calls") == (call or "")


def test_never_arms_or_spins(gcs):
    gcs.drone.cmd("handler 1")
    for p1, p2 in [(1.0, 0.0), (1.0, 21196.0), (0.0, 21196.0)]:
        assert gcs.command(mav.MAV_CMD_COMPONENT_ARM_DISARM, p1, p2) == mav.MAV_RESULT_DENIED
    assert gcs.command(mav.MAV_CMD_DO_MOTOR_TEST, 1.0, 1.0) == mav.MAV_RESULT_DENIED
    for c in (22, 183, 184, 185, 187, 241, 246, 42428):     # takeoff, servo, terminate, reboot...
        assert gcs.command(c, 1.0) == mav.MAV_RESULT_UNSUPPORTED
    assert not gcs.last("HEARTBEAT").base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED
    assert gcs.drone.cmd("calls") == ""


def test_command_for_another_drone_is_ignored(gcs):
    gcs.drone.cmd("handler 1")
    gcs.drone.cmd("arm 1")
    for system in (0, 2, 255):
        assert gcs.command(20, system=system) is None
    assert gcs.drone.cmd("calls") == ""


# ---- bad radio ----

def one_bad_flight(seed, bad):
    s = Station(seed, bad=bad)
    rng = random.Random(seed + 1000)
    old, answers = [], []
    for _ in range(3):
        new = plan(rng, rng.randint(1, 16))
        seen = []
        s.on_change = seen.append
        stop = rng.choice([None, None, None, rng.randint(0, len(new))])
        spoil = {rng.randint(1, len(new)): dict(z=NAN)} if rng.random() < 0.2 else None
        answer = s.upload(new, stop_at=stop, over=spoil)
        s.run(11000)                                        # late packets, time-outs
        stored = s.drone.mission()[1]
        assert all(m == new for m in seen), "something in between was stored"
        assert stored in (old, new)
        if spoil or stop is not None:
            assert stored == old and answer != 0
        elif answer == 0:
            assert stored == new
        elif answer is not None:
            assert stored == old
        answers.append(answer if not spoil and stop is None else "bad")
        old = stored
        if (got := s.download()) is not None:
            assert [(m.x, m.y, round(m.z * 100)) for m in got[1:]] == [w[:3] for w in stored]
    s.drone.close()
    return answers


@pytest.mark.parametrize("bad, least", [(0.0, 1.0), (0.1, 0.95), (0.3, 0.8), (0.6, 0.0)])
def test_lost_and_damaged_packets(bad, least):
    answers = [a for seed in range(15) for a in one_bad_flight(seed, bad) if a != "bad"]
    good = answers.count(0)
    print(f"{bad:.0%} bad packets: {good} of {len(answers)} uploads accepted")
    assert good >= least * len(answers)


def test_damaged_length_does_not_deafen(gcs):
    """A packet that claims 255 bytes would swallow the next ones; a pause ends it."""
    gcs.up.append(Air(gcs.now, bytes([0xFD, 255, 0, 0, 1, 255, 190, 44, 0, 0])))
    gcs.run(150)
    gcs.send(mav.MAVLink_param_request_list_message(1, 1))
    assert gcs.wait(lambda m: m.get_type() == "PARAM_VALUE", 500) is not None


def test_deaf_ground_station_is_woken_up(gcs):
    """The same the other way round: our packet reaches it with a damaged length."""
    gcs.run(1000)
    assert gcs.flushes == 0                     # never without a reason
    gcs.rx.parse_buffer(bytes([0xFD, 255, 0, 0, 1, 1, 1, 0, 0, 0]))
    assert gcs.upload(OLD) == 0
    assert gcs.flushes >= 1
    assert gcs.drone.mission() == (0, OLD)


def test_noise_and_nonsense(gcs):
    """Random bytes, and well-formed packets full of nonsense."""
    rng = random.Random(7)
    gcs.drone.cmd("handler 1")
    gcs.collide = False
    assert gcs.upload(OLD) == 0
    ids = [11, 20, 21, 23, 40, 41, 43, 47, 51, 73, 75, 76, 183]
    for i in range(1500):
        if i % 3 == 0:
            gcs.up.append(Air(gcs.now, rng.randbytes(rng.randint(1, 200))))
        else:
            cls = mav.mavlink_map[rng.choice(ids)]
            size = struct.calcsize(cls.unpacker.format)
            body = bytearray(rng.choice([rng.randbytes(size), bytes(size), b"\xff" * size]))
            names = cls.ordered_fieldnames
            m = cls(*cls.unpacker.unpack(body)) if not names else None
            values = dict(zip(names, cls.unpacker.unpack(body)))
            if "target_system" in values:
                values["target_system"] = 1
            if "target_component" in values:
                values["target_component"] = 1
            m = cls(**{k: values[k] for k in cls.fieldnames})
            gcs.send(m)
        gcs.step()
    while gcs.up:                                           # the radio is far behind
        gcs.step()
    gcs.run(12000)
    stored = gcs.drone.mission()[1]
    assert stored == OLD
    assert not gcs.last("HEARTBEAT").base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED
    assert gcs.drone.cmd("calls") == ""                     # disarmed: nothing may start
    assert gcs.upload(NEW) == 0
