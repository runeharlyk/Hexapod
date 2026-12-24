"""Commands for the first power-on of the main board, sent over WiFi to the firmware built for it alone
(`pio run -e main-board-bench`, firmware/include/power/bench.h). USB does not serve: plugged in, it blocks the 6 V.
Plain Python without any package; the computer has to be on the robot's own access point or its network.

    python main_board_bench.py status         # battery, why the servos are off, the legs' currents, the alarm line
    python main_board_bench.py scan           # the addresses on both I2C buses, while the 6 V is off
    python main_board_bench.py v6 3           # 6 V for 3 s, the servos' outputs off; ends by itself, 60 s at the most
    python main_board_bench.py off            # ends it early
    python main_board_bench.py restart        # or crash, or hang: does the 6 V fall?
    python main_board_bench.py --robot 192.168.1.42 status
"""
import argparse
import json
import sys
import time
import urllib.error
import urllib.parse
import urllib.request

ACCESS_POINT = "192.168.4.1"
POLL_S = 0.25
NAMES = {
    "servo_bus": {0x40: "left servos", 0x41: "right servos", 0x42: "right currents", 0x43: "left currents",
                  0x6B: "IMU"},
    "sensor_bus": {0x29: "distance sensor", 0x30: "camera", 0x6B: "charger", 0x73: "gestures"},
}


class Refused(Exception):
    """The robot answered, and said why not."""


def ask(robot: str, command: str, **arguments) -> dict:
    query = urllib.parse.urlencode({"do": command, **arguments})
    request = urllib.request.Request(f"http://{robot}/api/bench?{query}", data=b"", method="POST")
    try:
        with urllib.request.urlopen(request, timeout=5) as reply:
            return json.load(reply)
    except urllib.error.HTTPError as error:
        if error.code in (404, 405):
            raise Refused("this firmware has no bench commands: flash main-board-bench") from None
        raise Refused(error.read().decode(errors="replace")) from None


def describe_currents(status: dict) -> str:
    legs = status["legs_ma"]
    if legs is None:
        return "currents: not read yet, which takes 0.1 s with the 6 V on"
    each = ", ".join(f"leg {leg} {ma / 1000:.2f}" for leg, ma in enumerate(legs))
    return f"currents, A: {each}; sum {sum(legs) / 1000:.2f}"


def describe(status: dict) -> list[str]:
    lines = [
        f"battery: {status['battery_v']:.2f} V",
        f"servos blocked: {status['servos_blocked']}",
        f"servos last refused or cut: {status['servos_last_off']}",
        f"6 V by command: {'ON' if status['v6'] else 'off, ' + status['v6_ended']}",
        f"alarm line: {'LOW' if status['alarm_line_low'] else 'high'}"
        f"{', and it was low during the last 6 V by command' if status['v6_alarmed'] else ''}",
        describe_currents(status),
    ]
    if status["legs_mv"] is not None:
        lines.append("voltages as the time ended, V: "
                     + ", ".join(f"leg {leg} {mv / 1000:.2f}" for leg, mv in enumerate(status["legs_mv"])))
    return lines


def describe_scan(found: dict) -> list[str]:
    lines = []
    for bus, names in NAMES.items():
        lines.append(f"{bus.replace('_', ' ')}:")
        if found[bus] is None:
            lines.append("  the bus is not running, or was in use: try again")
            continue
        lines += [f"  0x{address:02X} {names.get(address, 'unknown')}" for address in found[bus]]
        lines += [f"  0x{address:02X} {name}: MISSING" for address, name in names.items() if address not in found[bus]]
    return lines


def run_supply(robot: str, seconds: int) -> list[str]:
    status = ask(robot, "v6", seconds=seconds)
    print(f"6 V is on for {seconds} s", flush=True)
    while status["v6"]:
        time.sleep(POLL_S)
        status = ask(robot, "status")
    return describe(status)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--robot", default=ACCESS_POINT, help="address (default: its own access point's, %(default)s)")
    commands = parser.add_subparsers(dest="command", required=True)
    for name in ("status", "scan", "off", "restart", "crash", "hang"):
        commands.add_parser(name)
    commands.add_parser("v6").add_argument("seconds", type=int, choices=range(1, 61), metavar="SECONDS")
    args = parser.parse_args()
    try:
        if args.command == "v6":
            lines = run_supply(args.robot, args.seconds)
        elif args.command == "off":
            lines = describe(ask(args.robot, "v6", seconds=0))
        elif args.command == "status":
            lines = describe(ask(args.robot, "status"))
        elif args.command == "scan":
            lines = describe_scan(ask(args.robot, "scan"))
        else:
            ask(args.robot, args.command)
            lines = [f"{args.command}: commanded"]
    except Refused as refused:
        print(f"refused: {refused}", file=sys.stderr)
        return 1
    except OSError as error:
        print(f"no answer from {args.robot}: {error}", file=sys.stderr)
        return 1
    print("\n".join(lines))
    return 0


if __name__ == "__main__":
    sys.exit(main())
