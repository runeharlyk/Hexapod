"""The script that saves the main board's currents, against a stand-in for POST /api/currents
(firmware/src/power/current_log.cpp). test/test_current_record checks the entries' bytes on the firmware's side."""
import json
import threading
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path

import pytest

import main_board_currents as currents
from main_board_currents import ENDED, ENTRY, LEG, NO_ANSWER, ON, OVER, SUM

REASONS = ["none", *(f"reason {i}" for i in range(1, 15))]
OVERLOAD = 10
REASONS[OVERLOAD] = currents.OVERLOAD


def record(*entries, lost=0) -> bytes:
    head = json.dumps({"entries": len(entries), "lost": lost, "reasons": REASONS}).encode()
    return head + b"\n" + b"".join(ENTRY.pack(at % 2**32, value, what, index) for at, value, what, index in entries)


def alarm(start: int, totals: list[int], step=500) -> list[tuple]:
    """Both sides' sums, half the total each, a step apart."""
    return [entry for i, total in enumerate(totals)
            for entry in ((start + i * step, total // 2, SUM, 0), (start + i * step + 120, total - total // 2, SUM, 1))]


def summary(*entries) -> list[currents.Run]:
    return [currents.sum_up(run) for run in currents.runs_of(currents.rows_of(record(*entries))[0])]


def test_the_firmwares_bytes():
    assert ENTRY.unpack(bytes([4, 3, 2, 1, 0x1C, 0x25, 0, 1])) == (0x01020304, 9500, SUM, 1)


def test_each_run_has_its_highest_total_and_its_longest_time_above():
    first = [(0, 0, ON, 0), *alarm(100_000, [16000, 18000, 18400, 16000]), *alarm(300_000, [17500]), (400_000, 0, ENDED, 0)]
    second = [(500_000, 0, ON, 0), *alarm(600_000, [19200, 19400, 19600]), (602_000, 10, ENDED, 0)]
    one, two = summary(*first, *second)
    assert (one.highest_total, one.end) == (18400, "off")
    assert one.ms_above_17 == pytest.approx(1.0, abs=0.13)
    assert one.ms_above_19 == 0
    assert (two.highest_total, two.end) == (19600, f"cut: {currents.OVERLOAD}")
    assert two.ms_above_19 == pytest.approx(1.12, abs=0.13)


def test_two_alarms_do_not_add_up():
    [run] = summary((0, 0, ON, 0), *alarm(1000, [18000, 18000]), *alarm(9000, [18000, 18000]))
    assert run.ms_above_17 < 1


def test_sums_of_two_alarms_make_no_total():
    [run] = summary((0, 0, ON, 0), (1000, 9900, SUM, 0), (50_000, 9900, SUM, 1))
    assert run.highest_total is None


def test_the_highest_leg_counts_a_peak_only_its_flag_tells_of():
    [run] = summary((0, 0, ON, 0), (1000, 3000, LEG, 4), (2000, 0b010, OVER, 1), (3000, NO_ANSWER, LEG, 2))
    assert (run.highest_leg, run.leg_flagged) == (3000, True)
    rows, _ = currents.rows_of(record((0, 0, ON, 0), (1000, 3000, LEG, 4), (2000, 0b010, OVER, 1)))
    assert rows[2]["event"] == "over 7.5 A: leg 4"
    assert "7.50 or more" in currents.describe(rows)[1]


@pytest.mark.parametrize("readings, reason, ended_at, timing", [
    (alarm(300_000, [18000, 18400]), OVERLOAD, 302_000, True),
    ([], OVERLOAD, 302_000, True),
    (alarm(300_000, [18000, 19000]), OVERLOAD, 302_000, False),
    ([(300_000, 0b001, OVER, 0)], OVERLOAD, 302_000, False),
    ([(300_000, 7500, LEG, 0)], OVERLOAD, 302_000, False),
    (alarm(300_000, [18000, 18400]), OVERLOAD - 1, 302_000, False),
    ([], OVERLOAD, 20_000, False),
    (alarm(300_000, [18000]), 0, 302_000, False),
])
def test_an_overload_cut_without_an_overload_is_a_timing_cut(readings, reason, ended_at, timing):
    rows, _ = currents.rows_of(record((0, 0, ON, 0), *readings, (ended_at, reason, ENDED, 0)))
    assert currents.sum_up(rows).timing_cut is timing
    assert ("timing cut: " in currents.describe(rows)[1]) is timing


def test_the_overloads_name_is_the_firmwares():
    supply = (Path(__file__).parents[2] / "firmware/include/power/servo_supply.h").read_text()
    assert f'case ServoBlock::OVERLOAD: return "{currents.OVERLOAD}";' in supply


def test_the_time_goes_on_when_the_robots_clock_starts_again():
    rows, _ = currents.rows_of(record((2**32 - 100, 0, ON, 0), (900, 1, LEG, 0), (850, 2, LEG, 1)))
    assert [row["time_ms"] for row in rows] == [0, 1.0, 0.95]


@pytest.fixture
def robot():
    replies, asked = [], []

    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):
            asked.append(self.path)
            code, data = replies.pop(0)
            self.send_response(code)
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def log_message(self, *_):
            pass

    server = HTTPServer(("127.0.0.1", 0), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    server.replies, server.asked = replies, asked
    yield server
    server.shutdown()
    server.server_close()


def run(robot, monkeypatch, *arguments) -> int:
    monkeypatch.setattr("sys.argv", ["main_board_currents.py", "--robot", f"127.0.0.1:{robot.server_port}",
                                     *map(str, arguments)])
    return currents.main()


RECORD = record((0, 0, ON, 0), *alarm(1000, [18000, 18000]), (9000, 0, ENDED, 0), lost=7)


def test_a_saved_file_sums_up_as_the_robots_record_did(robot, monkeypatch, capsys, tmp_path):
    robot.replies += [(200, RECORD), (200, b"")]
    assert run(robot, monkeypatch, "save", tmp_path / "run.csv") == 0
    assert robot.asked == ["/api/currents?do=read", "/api/currents?do=clear"]
    saved = capsys.readouterr().out
    assert "FULL: 7" in saved
    assert "18.00" in saved
    assert run(robot, monkeypatch, "show", tmp_path / "run.csv") == 0
    assert capsys.readouterr().out.splitlines() == saved.splitlines()[-2:]


def test_the_robot_keeps_its_record_until_the_file_is_written(robot, monkeypatch, capsys, tmp_path):
    (tmp_path / "run.csv").write_text("an earlier run")
    robot.replies += [(200, RECORD), (200, RECORD[:-1])]
    assert run(robot, monkeypatch, "save", tmp_path / "run.csv") == 1
    assert run(robot, monkeypatch, "save", tmp_path / "other.csv") == 1
    assert "incomplete" in capsys.readouterr().err
    assert robot.asked == ["/api/currents?do=read"] * 2
    assert (tmp_path / "run.csv").read_text() == "an earlier run"


def test_a_robot_without_memory_for_the_record_says_so(robot, monkeypatch, capsys, tmp_path):
    robot.replies.append((200, record(lost=12)))
    assert run(robot, monkeypatch, "save", tmp_path / "run.csv") == 1
    assert "no memory" in capsys.readouterr().err


def test_a_refusal_names_its_reason(robot, monkeypatch, capsys, tmp_path):
    robot.replies += [(409, b"the servos have power"), (405, b"")]
    assert run(robot, monkeypatch, "save", tmp_path / "run.csv") == 1
    assert "the servos have power" in capsys.readouterr().err
    assert run(robot, monkeypatch, "save", tmp_path / "run.csv") == 1
    assert "main-board-measure" in capsys.readouterr().err
