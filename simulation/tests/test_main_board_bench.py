"""The bench script against a stand-in for the firmware's POST /api/bench (firmware/src/power/bench.cpp)."""
import json
import threading
from http.server import BaseHTTPRequestHandler, HTTPServer
from urllib.parse import parse_qs, urlparse

import pytest

import main_board_bench

STATUS = {"battery_v": 7.4, "servos_blocked": "none", "servos_powered": False, "servos_last_off": "none",
          "alarm_line_low": False, "v6": False, "v6_ended": "its time was up", "v6_alarmed": False,
          "legs_ma": [1190, 0, 0, 1210, 0, 0], "legs_mv": [6040, 0, 0, 6020, 0, 0]}


@pytest.fixture
def robot():
    replies, asked = [], []

    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):
            asked.append({key: value[0] for key, value in parse_qs(urlparse(self.path).query).items()})
            code, body = replies.pop(0)
            data = (body if isinstance(body, str) else json.dumps(body)).encode()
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
    monkeypatch.setattr("sys.argv", ["main_board_bench.py", "--robot", f"127.0.0.1:{robot.server_port}", *arguments])
    return main_board_bench.main()


def test_the_supply_is_followed_until_the_robot_ends_it(robot, monkeypatch, capsys):
    monkeypatch.setattr(main_board_bench, "POLL_S", 0)
    on = STATUS | {"v6": True, "v6_ended": "still on", "legs_ma": None, "legs_mv": None}
    robot.replies += [(200, on), (200, on), (200, STATUS)]
    assert run(robot, monkeypatch, "v6", "3") == 0
    assert robot.asked == [{"do": "v6", "seconds": "3"}, {"do": "status"}, {"do": "status"}]
    out = capsys.readouterr().out
    assert "sum 2.40" in out
    assert "off, its time was up" in out


def test_a_refusal_names_its_reason_and_fails(robot, monkeypatch, capsys):
    robot.replies.append((409, "USB is plugged in"))
    assert run(robot, monkeypatch, "v6", "1") == 1
    assert "USB is plugged in" in capsys.readouterr().err


def test_the_normal_firmware_is_told_from_the_bench_build(robot, monkeypatch, capsys):
    robot.replies.append((405, "Request method for this URI is not handled by server"))
    assert run(robot, monkeypatch, "status") == 1
    assert "main-board-bench" in capsys.readouterr().err


def test_a_scan_names_what_is_missing(robot, monkeypatch, capsys):
    robot.replies.append((200, {"servo_bus": [0x40, 0x41, 0x43, 0x6B], "sensor_bus": None}))
    assert run(robot, monkeypatch, "scan") == 0
    out = capsys.readouterr().out
    assert "0x42 right currents: MISSING" in out
    assert "0x40 left servos\n" in out
    assert "not running" in out
