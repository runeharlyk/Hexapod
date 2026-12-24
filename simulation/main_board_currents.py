"""The servos' currents of the runs with the firmware built to record them (`pio run -e main-board-measure`,
firmware/include/power/current_record.h), fetched over WiFi while the servos are off. The record holds every run since
the last save. Plain Python without any package.

    python main_board_currents.py save run_60.csv    # writes the file, sums it up, then clears the robot's record
    python main_board_currents.py show run_60.csv    # sums a saved file up again
    python main_board_currents.py --robot 192.168.1.42 save run_60.csv

The sides' sums are read about every half millisecond while a side is above 8.5 A, so a total from 17 A on is seen, and
not at all below that. A peak shorter than a reading can be missed. A leg's own current is read every 0.12 s only, but
a peak over 7.5 A is always told, so "highest leg" says little about peaks below that.

"timing cut" marks an overload cut in a run without a total of 19 A or a leg over 7.5 A: the readings came too late to
prove the load harmless, so the run says nothing about the gait and has to be repeated.
"""
import argparse
import csv
import json
import struct
import sys
import urllib.error
import urllib.request
from dataclasses import dataclass
from itertools import pairwise
from pathlib import Path

ACCESS_POINT = "192.168.4.1"
ENTRY = struct.Struct("<IhBB")  # CurrentRecord::Entry
SUM, LEG, OVER, ON, ENDED = range(5)  # CurrentRecord::What
NO_ANSWER = -32768
SIDES = ("right", "left")
LEG_LIMIT_MA = 7500  # OverloadGuard's, as the next
LIMIT_MA = 19000
OVERLOAD = "the servos drew too much current"  # ServoBlock::OVERLOAD's name
# While the servos are switched on, OverloadGuard::START_US at the most, an alarm cuts at once and nothing is read.
START_MS = 200
# An alarm renews every proof within this time or ends in a cut, so sums further apart have no alarm between them.
PROOF_MS = 1.2
COLUMNS = ["time_ms", "right_ma", "left_ma", *(f"leg_{leg}_ma" for leg in range(6)), "event"]


class Refused(Exception):
    """The robot answered, and said why not."""


def ask(robot: str, command: str) -> bytes:
    request = urllib.request.Request(f"http://{robot}/api/currents?do={command}", data=b"", method="POST")
    try:
        with urllib.request.urlopen(request, timeout=30) as reply:
            return reply.read()
    except urllib.error.HTTPError as error:
        if error.code in (404, 405):
            raise Refused("this firmware keeps no currents: flash main-board-measure") from None
        raise Refused(error.read().decode(errors="replace")) from None


def rows_of(record: bytes) -> tuple[list[dict], int]:
    """The rows of the file, and how many entries found no room on the robot."""
    head, _, body = record.partition(b"\n")
    about = json.loads(head)
    if len(body) != about["entries"] * ENTRY.size:
        raise Refused("the record came incomplete: try again")
    rows, clock_us, previous = [], 0, None
    for at, value, what, index in ENTRY.iter_unpack(body):
        # Of 32 bits, and an entry may have begun a little before the one written ahead of it.
        step = 0 if previous is None else (at - previous + 2**31) % 2**32 - 2**31
        clock_us, previous = clock_us + step, at
        row = dict.fromkeys(COLUMNS, "")
        row["time_ms"] = clock_us / 1000
        if what == OVER:
            legs = [index * 3 + i for i in range(3) if value & 1 << i]
            row["event"] = (f"{SIDES[index]} flags: no answer" if value == NO_ANSWER
                            else "over 7.5 A: leg " + ", ".join(map(str, legs)))
        elif what == ON:
            row["event"] = "on"
        elif what == ENDED:
            row["event"] = f"cut: {about['reasons'][value]}" if value else "off"
        elif value == NO_ANSWER:
            row["event"] = f"{SIDES[index]} sum: no answer" if what == SUM else f"leg {index}: no answer"
        else:
            row[f"{SIDES[index]}_ma" if what == SUM else f"leg_{index}_ma"] = value
        rows.append(row)
    return rows, about["lost"]


@dataclass
class Run:
    highest_total: int | None
    ms_above_17: float
    ms_above_19: float
    highest_leg: int | None
    leg_flagged: bool
    end: str
    timing_cut: bool


def longest_above(totals: list[tuple[float, int]], limit: int) -> float:
    """From the first reading at the limit or above to the first below it, or to the last one of its alarm."""
    longest, since = 0.0, None
    for (at, total), (after, _) in pairwise([*totals, (float("inf"), 0)]):
        since = (at if since is None else since) if total >= limit else None
        if since is None:
            continue
        gap = after - at > PROOF_MS
        longest = max(longest, (at if gap else after) - since)
        if gap:
            since = None
    return longest


def sum_up(rows: list[dict]) -> Run:
    totals, sides, legs = [], {}, []
    for row in rows:
        at = float(row["time_ms"])
        for side in SIDES:
            if row[f"{side}_ma"] != "":
                sides[side] = (at, int(row[f"{side}_ma"]))
                if len(sides) == 2 and max(t for t, _ in sides.values()) - min(t for t, _ in sides.values()) <= PROOF_MS:
                    totals.append((at, sum(ma for _, ma in sides.values())))
        legs += [int(row[f"leg_{leg}_ma"]) for leg in range(6) if row[f"leg_{leg}_ma"] != ""]
    events = [row["event"] for row in rows]
    ends = [event for event in events if event == "off" or event.startswith("cut")]
    end = ends[-1] if ends else "not recorded"
    highest_total = max((total for _, total in totals), default=None)
    leg_flagged = any(event.startswith("over") for event in events)
    overloaded = leg_flagged or (highest_total or 0) >= LIMIT_MA or max(legs, default=0) >= LEG_LIMIT_MA
    started = float(rows[-1]["time_ms"]) - float(rows[0]["time_ms"]) > START_MS
    return Run(highest_total=highest_total,
               ms_above_17=longest_above(totals, 17000), ms_above_19=longest_above(totals, LIMIT_MA),
               highest_leg=max(legs, default=None), leg_flagged=leg_flagged, end=end,
               timing_cut=end == f"cut: {OVERLOAD}" and started and not overloaded)


def runs_of(rows: list[dict]) -> list[list[dict]]:
    runs = []
    for row in rows:
        if row["event"] == "on" or not runs:
            runs.append([])
        runs[-1].append(row)
    return runs


def amps(milliamps: int | None) -> str:
    return "-" if milliamps is None else f"{milliamps / 1000:.2f}"


def describe(rows: list[dict]) -> list[str]:
    lines = ["run  highest total, A  longest from 17 A, ms  from 19 A, ms  highest leg, A  end"]
    for number, rows_of_run in enumerate(runs_of(rows), 1):
        run = sum_up(rows_of_run)
        total = amps(run.highest_total) if run.highest_total is not None else "under 17"
        # A flag tells of a peak that no reading may have met.
        leg = amps(max(run.highest_leg or 0, LEG_LIMIT_MA)) + " or more" if run.leg_flagged else amps(run.highest_leg)
        lines.append(f"{number:3}  {total:>16}  {run.ms_above_17:21.1f}  {run.ms_above_19:13.1f}  {leg:>14}  "
                     f"{'timing ' if run.timing_cut else ''}{run.end}")
    return lines


def save(robot: str, path: Path) -> list[str]:
    rows, lost = rows_of(ask(robot, "read"))
    if lost and not rows:
        raise Refused("the robot had no memory for a record: restart it")
    if not rows:
        return ["nothing recorded since the last save"]
    with path.open("x", newline="") as file:
        writer = csv.DictWriter(file, COLUMNS)
        writer.writeheader()
        writer.writerows(rows)
    ask(robot, "clear")
    full = [f"THE RECORD WAS FULL: {lost} entries are missing at the end, so save after fewer runs"] if lost else []
    return [f"{len(rows)} entries in {path}", *full, *describe(rows)]


def show(path: Path) -> list[str]:
    with path.open(newline="") as file:
        return describe(list(csv.DictReader(file)))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--robot", default=ACCESS_POINT, help="address (default: its own access point's, %(default)s)")
    commands = parser.add_subparsers(dest="command", required=True)
    for name in ("save", "show"):
        commands.add_parser(name).add_argument("file", type=Path)
    args = parser.parse_args()
    try:
        lines = save(args.robot, args.file) if args.command == "save" else show(args.file)
    except Refused as refused:
        print(f"refused: {refused}", file=sys.stderr)
        return 1
    except FileExistsError:
        print(f"{args.file} exists already, and the robot keeps its record: choose another name", file=sys.stderr)
        return 1
    except OSError as error:
        print(f"no answer from {args.robot}, or no file: {error}", file=sys.stderr)
        return 1
    print("\n".join(lines))
    return 0


if __name__ == "__main__":
    sys.exit(main())
