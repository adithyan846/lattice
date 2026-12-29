"""tools/flog_tool.py against a flash image written by the real logger (app/src/flog.c,
built as test_flog), served by a stand-in for the board that loses some replies."""

import csv
import os
import struct
import subprocess
import sys

import pytest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "tools"))
import flog_tool as ft  # noqa: E402
import tune_proto as tp  # noqa: E402

GEN = os.path.join(ROOT, "build", "host-tests", "test_flog")


@pytest.fixture(scope="module")
def image(tmp_path_factory):
    assert os.path.exists(GEN), "run it with `make test-host`"
    path = tmp_path_factory.mktemp("flog") / "flash.bin"
    subprocess.run([GEN, "--image", str(path)], check=True)
    data = bytearray(path.read_bytes())
    data[ft.FW_HEADER:ft.FW_HEADER + 4] = struct.pack("<I", 122368)
    return data


class FakeBoard:
    """Answers as tune_link.c does.  Every 29th reply is lost, every 37th damaged."""

    def __init__(self, image, armed=False, erase=True):
        self.mem, self.armed, self.erase = bytearray(image), armed, erase
        self.out, self.count, self.commands = b"", 0, []

    def reply(self, ftype, payload):
        self.count += 1
        frame = tp.encode(ftype, payload)
        if self.count % 37 == 0:
            frame = frame[:9] + bytes([frame[9] ^ 1]) + frame[10:]
        if self.count % 29:
            self.out += b"[ORCH] text\r\n" + frame

    def send(self, frame):
        t, p = frame[2], frame[4:-2]
        self.commands.append(t)
        if t == tp.PING:
            self.reply(tp.ACK, struct.pack("<BBH", t, 0, 0))
            self.reply(tp.HEARTBEAT, struct.pack("<BBBBIHHHHHHHB", 3, 2 + self.armed, self.armed, 0,
                                                 1000, 0, 30, 0, 0, 0, 0, 0, 7))
        elif t == tp.FLASH_INFO:
            self.reply(tp.FLASH_INFO_R, b"\0\x1f\x86\x01" + struct.pack("<III", 0x200000, 0x1FE000, 0x200000))
        elif t == tp.FLASH_READ:
            a, n = struct.unpack("<IB", p)
            assert n <= 48
            self.reply(tp.FLASH_DATA, struct.pack("<IbB", a, 0, n) + bytes(self.mem[a:a + n]))
        elif t == ft.FLOG_ERASE and self.erase:
            self.mem[ft.LOG_START:ft.LOG_END] = b"\xff" * (ft.LOG_END - ft.LOG_START)
            self.out += tp.encode(tp.ACK, struct.pack("<BBH", t, 0, 0))

    def recv(self):
        data, self.out = self.out[:100], self.out[100:]
        return data

    def close(self):
        pass


def rows(path):
    with open(path, encoding="utf-8") as f:
        return list(csv.DictReader(f))


def test_download_to_csv(image, tmp_path):
    out = tmp_path / "logs"
    assert ft.main(["download", "-o", str(out)], FakeBoard(image)) == 0
    assert sorted(p.name for p in out.glob("*.flog")) == ["log001.flog", "log002.flog", "log003.flog"]
    start = ft.LOG_START
    assert (out / "log001.flog").read_bytes() == image[start:start + (out / "log001.flog").stat().st_size]

    r = rows(out / "log001.csv")
    assert 245 <= len(r) <= 255                             # 2 s armed + 3 s after, 50 Hz
    first, last = r[0], r[-1]
    assert (first["mode"], first["airborne"], first["rc_link"]) == ("ARMED", "1", "1")
    assert [first[f"gyro_{a}_dps"] for a in "xyz"] == ["100.5", "-20.0", "0.3"]
    assert [first[f"accel_{a}_mg"] for a in "xyz"] == ["15", "-250", "-1003"]
    assert (first["roll_deg"], first["pitch_deg"]) == ("-12.50", "3.25")
    assert [first[f"stick_{a}_us"] for a in ("roll", "pitch", "throttle", "yaw")] == ["1501", "1400", "1650", "2000"]
    assert [first[f"motor{m}_us"] for m in range(1, 5)] == ["1100", "1300", "1500", "1700"]
    assert (first["altitude_m"], first["heading_deg"], first["battery_v"]) == ("912.34", "", "")
    assert (last["mode"], last["altitude_m"], last["heading_deg"], last["battery_v"]) == \
        ("DISARMED", "914.34", "270.10", "11.850")
    times = [float(x["time_s"]) for x in r]
    assert all(0.018 <= b - a <= 0.022 for a, b in zip(times, times[1:]))

    ev = rows(out / "log001_events.csv")
    assert [e["code"] for e in ev] == ["1", "3", "5"]
    assert "Board started" in first["events"] and "State: ARMED" in first["events"]
    lost = [x for x in r if "signal LOST" in x["events"]]
    assert len(lost) == 1 and lost[0]["altitude_m"] == "914.34"


def test_log_cut_by_power_loss_is_readable(image, tmp_path, capsys):
    out = tmp_path / "logs"
    ft.main(["download", "-o", str(out), "--log", "2"], FakeBoard(image))
    r = rows(out / "log002.csv")
    assert 49 <= len(r) <= 50                               # the 50th write was cut
    os.remove(out / "log002.csv")
    assert ft.main(["decode", str(out / "log002.flog")]) == 0
    assert rows(out / "log002.csv") == r


def test_damaged_record_is_left_out_not_shown(image, tmp_path):
    raw = bytes(image[ft.LOG_START:ft.LOG_START + 4096])
    good, _, bad = ft.decode_log(raw)
    assert bad == 0
    hurt = bytearray(raw)
    hurt[256 + 16 + 5] ^= 0x10                              # a record in the 2nd page
    hurt[512 + 3] ^= 0x01                                   # header of the 3rd page
    left, _, bad = ft.decode_log(bytes(hurt))
    assert (len(good) - len(left), bad) == (7, 2)


def test_check(image, tmp_path, capsys):
    fw = tmp_path / "firmware.bin"
    fw.write_bytes(bytes(image[ft.FW_START:ft.FW_START + 5000]))
    assert ft.main(["check", "--bin", str(fw)], FakeBoard(image)) == 0
    fw.write_bytes(b"x" * 5000)
    assert ft.main(["check", "--bin", str(fw)], FakeBoard(image)) == 1
    other = bytearray(image)
    other[0x1F0000:0x1F0010] = b"not a log, no no"
    capsys.readouterr()
    assert ft.main(["check"], FakeBoard(other)) == 1
    assert "1 sectors with other data" in capsys.readouterr().out
    long = bytearray(image)
    long[ft.FW_HEADER:ft.FW_HEADER + 4] = struct.pack("<I", 0x50000)
    assert ft.main(["check"], FakeBoard(long)) == 1


def test_only_erase_changes_the_board(image, tmp_path, monkeypatch):
    b = FakeBoard(image)
    ft.main(["check"], b)
    ft.main(["list"], b)
    ft.main(["download", "-o", str(tmp_path / "x")], b)
    assert set(b.commands) <= {tp.PING, tp.FLASH_INFO, tp.FLASH_READ}

    monkeypatch.setattr(ft.time, "sleep", lambda s: None)
    monkeypatch.setattr("builtins.input", lambda _: "yes")
    assert ft.main(["erase"], b) == 1
    assert ft.FLOG_ERASE not in b.commands
    monkeypatch.setattr("builtins.input", lambda _: "ERASE")
    assert ft.main(["erase"], b) == 0
    assert b.mem[:ft.LOG_START] == image[:ft.LOG_START] and b.mem[ft.LOG_END:] == image[ft.LOG_END:]


def test_refuses_an_armed_board(image):
    b = FakeBoard(image, armed=True)
    with pytest.raises(SystemExit):
        ft.main(["list"], b)
    assert set(b.commands) == {tp.PING}


def test_layout_is_the_one_in_board_h():
    text = open(os.path.join(ROOT, "platform", "thejas32", "board", "board.h")).read()
    assert f"BOARD_FLASH_LOG_START    0x{ft.LOG_START:06X}UL" in text
    assert f"BOARD_FLASH_LOG_END      0x{ft.LOG_END:06X}UL" in text
