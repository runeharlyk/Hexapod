"""Walks the robot through simulated rooms with the firmware's own mapping, way-finding, goal moves and gait, and
measures them against the truth. Everything is simulated: room, lidar, floor and robot.

    python room_run.py                       # every case, 5 seeds each
    python room_run.py --case glass --seeds 2 --goals 1
    python room_run.py --table               # the results so far

Each run is a process of its own and leaves runs/rooms/<case>_<seed>.json and .png. A finished run is not run again
unless the firmware's library or the simulation has changed since, or with --fresh.
"""
import argparse
import hashlib
import json
import math
import os
import sys
from concurrent.futures import ProcessPoolExecutor, as_completed
from dataclasses import asdict, dataclass, field
from pathlib import Path

import numpy as np
from tqdm import tqdm

from src.sim import room, room_navigation, virtual_robot
from src.sim.firmware_loop import FirmwareLoop
from src.sim.room import Box, Errors, Person, RoomSim, legs, walls
from src.sim.room_navigation import CELL_M, ENDED, Navigation, RoomNavigation, Shape, Tracking

OUT = Path(__file__).parent / "runs" / "rooms"

TRI_GATE = 0
FORWARD, TURN = 0, 2  # GoalKind
SETTLING, RUNNING = 1, 2  # GoalState
SPEED = 1.0  # share of the gait's top speed
HEIGHT = 0.070  # m, the femur axes above the floor at the posture asked for: the robot's own belief, not the truth
IMU_LATE = 0.005  # s that the IMU's reading is older than its time stamp
ANSWER_LATE = 0.05  # s from the end of a scan's packets to the robot being told, for the time the S3 needs
GOAL_PATIENCE = 120.0  # s for one goal
LIFT = 0.4  # m
CARRY_S = 3.0


@dataclass(frozen=True)
class Carry:
    """Picked up `after` s into the way to goal number `goal`, or before it with 0, and set down at a place."""
    goal: int
    after: float
    to: tuple[float, float, float]


@dataclass(frozen=True)
class Case:
    about: str
    boxes: list[Box]
    goals: list[tuple[float, float]]
    start: tuple[float, float] = (0.0, 0.0)
    person: Person | None = None
    carry: Carry | None = None
    friction: float = 1.0  # the feet's on the floor; the model's own is 2.0
    ground_sensor: bool = False
    by_hand: bool = False  # plain goal moves from place to place, so that only the place in the map is judged


FURNITURE = [
    Box(1.5, 1.0, 2.7, 1.8, 0.8), Box(-2.5, -2.2, -1.8, -1.0, 1.8), Box(2.9, -2.4, 3.5, -1.6, 0.9),
    Box(-4.0, 1.6, -3.4, 3.0, 2.0), Box(-0.4, 2.6, 0.6, 3.0, 0.8),
    *legs(0.3, -1.9, 1.7, -1.1, 0.05, 0.72), *legs(0.8, -0.95, 1.2, -0.55, 0.035, 0.45)]
LIVING_ROOM = walls(-4, -3, 4, 3) + FURNITURE
ROUND_THE_ROOM = [(2.2, 0.2), (3.3, 0.8), (3.0, 2.4), (-1.5, 2.0), (-3.2, -0.3), (-3.2, -2.2), (-0.8, -2.4),
                  (2.2, -2.45), (0.0, 0.0)]

# Four rooms round a closed core, each 0.80 m door to the next, so that a lap ends where it began.
FLAT = (walls(-5, -4, 5, 4) + [Box(-1.5, -1.0, 1.5, 1.0)]
        + [Box(x - 0.05, a, x + 0.05, b) for x, door, low, high in
           ((-1.5, 2.2, 1.0, 4.0), (1.5, 2.8, 1.0, 4.0), (1.5, -2.5, -4.0, -1.0), (-1.5, -2.0, -4.0, -1.0))
           for a, b in ((low, door - 0.4), (door + 0.4, high))]
        + [Box(-5.0, 2.6, -4.2, 4.0, 2.0), Box(-0.6, 3.5, 0.6, 4.0, 0.9), Box(4.2, 0.6, 5.0, 2.2, 0.8),
           Box(-0.5, -4.0, 1.0, -3.4, 0.9), *legs(3.0, -1.7, 4.4, -0.9, 0.05, 0.72), Box(-5.0, -1.0, -4.4, 0.6, 0.6)])
LAP = [(-3.0, 2.2), (0.0, 2.5), (3.0, 2.8), (3.2, -0.2), (2.9, -2.6), (0.0, -2.3), (-3.0, -2.0), (-3.2, 0.0)]

ACROSS = walls(-4, -3, 4, 3) + [Box(-4.0, 1.6, -3.4, 3.0, 2.0), Box(2.6, 2.2, 4.0, 3.0, 0.8),
                                Box(2.9, -2.4, 3.5, -1.6, 0.9), Box(-2.5, -2.8, -1.4, -2.0, 1.2)]

CASES = {
    "room": Case("a furnished room of 8 x 6 m, 9 goals round it", LIVING_ROOM, ROUND_THE_ROOM),
    "flat": Case("four rooms in a ring, two laps through doors of 0.80 m", FLAT, LAP * 2, start=(-3.2, 0.0)),
    "slip": Case("the furnished room on a slippery floor", LIVING_ROOM, ROUND_THE_ROOM, friction=0.25),
    "corridor": Case("a bare corridor of 30 x 1.4 m, its ends out of reach", walls(-0.7, -15, 0.7, 15),
                     [(0.0, 5.0), (0.0, 0.0)], by_hand=True),
    "corridor_goal": Case("the same, asked for a goal in it", walls(-0.7, -15, 0.7, 15), [(0.0, 1.5), (0.0, 5.0)]),
    "black": Case("a black cupboard across the way that returns nothing",
                  ACROSS + [Box(-1.0, 1.0, 1.0, 1.4, 1.0, kind="black")],
                  [(1.7, 1.2), (0.0, 2.2), (0.0, 0.0)]),
    "glass": Case("a pane of glass across the way", ACROSS + [Box(-1.0, 1.2, 1.0, 1.21, 2.0, kind="glass")],
                  [(-0.7, 2.2), (0.6, 0.0)], start=(0.6, 0.0)),
    "person": Case("a person who walks to and fro across the way", LIVING_ROOM, ROUND_THE_ROOM,
                   person=Person((-2.6, 0.7), (1.2, 0.5))),
    "carried_far": Case("picked up between two goals and set down 4 m away, turned",
                        LIVING_ROOM, [(2.2, 0.2), (-1.5, 2.0), (0.0, 0.0)], carry=Carry(1, 0.0, (-3.0, -0.6, 2.0))),
    "carried_near": Case("picked up in its walk and set down 0.6 m away, turned 30 deg",
                         LIVING_ROOM, [(2.2, 0.2), (-1.5, 2.0), (0.0, 0.0)], carry=Carry(1, 6.0, (0.9, 0.4, 1.7))),
    "low": Case("a box of 8 cm across the way, under the lidar", ACROSS + [Box(-0.6, 1.0, 0.6, 1.3, 0.08)],
                [(0.0, 2.2), (0.0, 0.0)]),
    "low_seen": Case("the same with a sensor that looks at the ground", ACROSS + [Box(-0.6, 1.0, 0.6, 1.3, 0.08)],
                     [(0.0, 2.2), (0.0, 0.0)], ground_sensor=True),
}


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], math.remainder(a[2] + b[2], 2 * math.pi)


def inverse(p):
    c, s = math.cos(p[2]), math.sin(p[2])
    return -(c * p[0] + s * p[1]), s * p[0] - c * p[1], -p[2]


@dataclass
class GoalResult:
    goal: tuple[float, float]
    end: str
    seconds: float
    off: float  # m from the goal, in truth


@dataclass
class Touch:
    """The robot against something of the room, from the first contact to the last with no gap over 1 s."""
    part: str
    thing: str
    start: float
    end: float
    force: float  # N, the greatest


@dataclass
class Result:
    case: str
    seed: int
    build: str
    goals: list[GoalResult] = field(default_factory=list)
    touches: list[Touch] = field(default_factory=list)
    place_error: dict = field(default_factory=dict)
    heading_error: dict = field(default_factory=dict)
    odometry_error: float = 0.0  # m, at the end, of the odometry alone
    walked: float = 0.0  # m
    seconds: float = 0.0
    tilt_deg: float = 0.0  # the greatest
    scans: int = 0
    poor_scans: int = 0
    lost: list[tuple[float, float]] = field(default_factory=list)  # when, and for how long
    found_off: list[float] = field(default_factory=list)  # m off the truth once it tracked again
    map_wrong: float = 0.0  # share of the occupied cells farther than 0.10 m from anything there


class Run:
    def __init__(self, name: str, seed: int, goals: int | None):
        self.case = CASES[name]
        self.rng = np.random.default_rng([seed, *name.encode()])
        self.errors = Errors.draw(self.rng, self.case.friction)
        self.sim = RoomSim(self.case.boxes, self.case.person, self.errors, self.rng)
        self.sim.start(*self.case.start, self.rng.uniform(-math.pi, math.pi))
        self.loop = FirmwareLoop(self.sim, TRI_GATE)
        self.nav = RoomNavigation(Shape(lidar=tuple(room.LIDAR_AT)), SPEED)
        self.result = Result(name, seed, build_of())
        self.goals = self.case.goals[:goals]
        self.waiting: list[tuple[float, room_navigation.Request]] = []
        self.history: list[tuple[float, float, float, float]] = []  # the truth: s, x, y, yaw
        self.track: list[tuple[float, ...]] = []  # s, then the truth and the estimate in the map's frame
        self.map_from_world = None
        self.odometry_from_world = None
        self.last_point = 0.0
        self.lost_since: float | None = None
        self.carried = False

    def now(self) -> float:
        return float(self.sim.data.time)

    def go(self) -> Result:
        self.loop.stand()
        while self.now() < 2.0:
            self.tick()
        for number, goal in enumerate(self.goals):
            self.head_for(number, goal)
        self.finish()
        return self.result

    def head_for(self, number: int, goal: tuple[float, float]) -> None:
        carry = self.case.carry if self.case.carry and self.case.carry.goal == number else None
        if carry and carry.after == 0:
            self.carry(carry.to)
        begun = self.now()
        if self.case.by_hand:
            self.walk_by_hand(goal)
            x, y, _ = self.sim.truth()
            self.result.goals.append(GoalResult(goal, "BY_HAND", self.now() - begun,
                                                math.hypot(x - goal[0], y - goal[1])))
            return
        self.nav.go_to(*compose(self.map_from_world, (*goal, 0))[:2], begun)
        self.tick()
        while self.nav.status().navigation not in ENDED and self.now() - begun < GOAL_PATIENCE:
            self.tick()
            if carry and carry.after and not self.carried and self.now() - begun >= carry.after:
                self.carry(carry.to)
        end = self.nav.status().navigation
        if end not in ENDED:
            self.nav.stop()
            for _ in range(200):
                self.tick()
        x, y, _ = self.sim.truth()
        self.result.goals.append(GoalResult(goal, end.name if end in ENDED else "TIMED_OUT", self.now() - begun,
                                            math.hypot(x - goal[0], y - goal[1])))

    def walk_by_hand(self, goal: tuple[float, float]) -> None:
        x, y, yaw = self.sim.truth()
        dx, dy = goal[0] - x, goal[1] - y
        turn = math.remainder(math.atan2(-dx, dy) - yaw, 2 * math.pi)
        for request in (room_navigation.Request(TURN, 0, turn, SPEED),
                        room_navigation.Request(FORWARD, math.hypot(dx, dy), 0, SPEED)):
            self.answer(request)
            self.tick()
            while int(self.loop.goal_status()[1]) in (SETTLING, RUNNING):
                self.tick()

    def carry(self, to: tuple[float, float, float]) -> None:
        """A hand's way from here to there: up, across and down, while the firmware does as it does."""
        self.carried = True
        start, begun, height = np.array(self.sim.truth()), self.now(), float(self.sim.data.qpos[2])
        way = np.array([to[0] - start[0], to[1] - start[1], math.remainder(to[2] - start[2], 2 * math.pi)])
        while (share := (self.now() - begun) / CARRY_S) < 1:
            x, y, yaw = start + way * share
            lift, rising = LIFT * math.sin(math.pi * share), LIFT * math.pi * math.cos(math.pi * share)
            vx, vy, turning = way / CARRY_S
            self.sim.place(x, y, height + lift, yaw, (vx, vy, rising / CARRY_S), turning)
            self.tick()
        self.sim.place(*to[:2], height, to[2])

    def tick(self) -> None:
        self.loop.tick()
        now, nav = self.now(), self.nav
        truth = self.sim.truth()
        if self.history:
            self.result.walked += math.hypot(truth[0] - self.history[-1][1], truth[1] - self.history[-1][2])
        self.history.append((now, *truth))
        self.result.tilt_deg = max(self.result.tilt_deg, self.sim.body_tilt_deg())
        nav.add_motion(self.sim.imu_read + IMU_LATE, self.loop.odometry(), self.sim.measured_up, HEIGHT)
        while self.sim.packets and self.sim.packets[0].arrival <= now:
            packet = self.sim.packets.pop(0)
            if nav.add_packet(packet.start, packet.end, packet.distances, packet.arrival):
                self.ask(nav.update(now, int(self.loop.goal_status()[1])), now)
                self.judge(self.last_point)
            self.last_point = packet.last_point
        for t, points in self.sim.ground_looks:
            if self.case.ground_sensor and len(points):
                self.ask(nav.add_ground(points, t), now)
        self.sim.ground_looks.clear()
        while self.waiting and self.waiting[0][0] <= now:
            self.answer(self.waiting.pop(0)[1])
        self.feel(now)

    def ask(self, request, now: float) -> None:
        if request is not None:
            self.waiting.append((now + ANSWER_LATE, request))

    def answer(self, request) -> None:
        if request.kind is None:
            self.loop.goal_cancel()
            return
        status = self.loop.goal_move(request.kind, request.distance, request.angle, 0, request.speed, TRI_GATE, 0, 0,
                                     0, 0)
        if status != 202:
            raise RuntimeError(f"the firmware answered a goal move with {status}")

    def judge(self, at: float) -> None:
        """Compares the place in the map with where the robot truly was at the scan's end."""
        times = [h[0] for h in self.history[-200:]]
        recent = np.array(self.history[-200:])
        truth = (np.interp(at, times, recent[:, 1]), np.interp(at, times, recent[:, 2]),
                 np.interp(at, times, np.unwrap(recent[:, 3])))
        if self.map_from_world is None:
            # The map is drawn as if the lidar pointed where it should, so all of it is turned by the lidar's own error.
            self.map_from_world = compose((0, 0, -self.errors.beam_yaw), inverse(truth))
            self.odometry_from_world = compose(self.loop.odometry()[:3], inverse(self.sim.truth()))
        status = self.nav.status()
        x, y, yaw = compose(self.map_from_world, truth)
        true = x, y, yaw + self.errors.beam_yaw
        self.track.append((at, *true, *status.pose, int(status.tracking)))
        self.result.scans += 1
        returns = status.occupied + status.free
        self.result.poor_scans += returns > 0 and status.occupied < 0.5 * returns
        off = math.hypot(true[0] - status.pose[0], true[1] - status.pose[1])
        if status.tracking == Tracking.LOST and self.lost_since is None:
            self.lost_since = at
        elif status.tracking == Tracking.TRACKING and self.lost_since is not None:
            self.result.lost.append((self.lost_since, at - self.lost_since))
            self.result.found_off.append(off)
            self.lost_since = None

    def feel(self, now: float) -> None:
        for part, thing, force in self.sim.touches():
            last = next((t for t in reversed(self.result.touches) if t.thing == thing), None)
            if last is None or now - last.end > 1.0:
                self.result.touches.append(Touch(part, thing, now, now, force))
            else:
                last.end, last.force = now, max(last.force, force)

    def finish(self) -> None:
        r, track = self.result, np.array(self.track)
        if self.lost_since is not None:
            r.lost.append((self.lost_since, self.now() - self.lost_since))
        known = track[track[:, 7] == Tracking.TRACKING]
        off = np.hypot(known[:, 1] - known[:, 4], known[:, 2] - known[:, 5])
        turned = np.degrees(np.abs(np.remainder(known[:, 3] - known[:, 6] + math.pi, 2 * math.pi) - math.pi))
        for errors, out in ((off, r.place_error), (turned, r.heading_error)):
            out.update(median=float(np.median(errors)), p95=float(np.percentile(errors, 95)), worst=float(errors.max()),
                       end=float(errors[-1]))
        by_odometry = self.loop.odometry()
        true = compose(self.odometry_from_world, self.sim.truth())
        r.odometry_error = math.hypot(true[0] - by_odometry[0], true[1] - by_odometry[1])
        r.seconds = self.now()
        self.lidar, self.low = self.nav.cells()
        rows, columns = np.nonzero(self.lidar >= 20)
        size = len(self.lidar)
        world = inverse(self.map_from_world)
        cells = np.array([compose(world, ((c - size / 2 + 0.5) * CELL_M, (w - size / 2 + 0.5) * CELL_M, 0))[:2]
                          for w, c in zip(rows, columns, strict=True)])
        r.map_wrong = float(np.mean(self.nearest_thing(cells) > 0.10))

    def nearest_thing(self, points: np.ndarray) -> np.ndarray:
        """How far each point is from the nearest thing the lidar's height meets."""
        nearest = np.full(len(points), np.inf)
        for b in self.case.boxes:
            if b.bottom < 0.15 < b.top:
                outside = np.maximum(np.maximum((b.x0, b.y0) - points, points - (b.x1, b.y1)), 0)
                nearest = np.minimum(nearest, np.hypot(*outside.T))
        return nearest

    def draw(self, path: Path) -> None:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from matplotlib.patches import Rectangle

        fig, ax = plt.subplots(figsize=(9, 8))
        half = len(self.lidar) * CELL_M / 2
        shade = np.where(self.low > 0, -60, self.lidar)
        ax.imshow(shade, origin="lower", extent=(-half, half, -half, half), cmap="Greys", vmin=-100, vmax=100)
        colours = {"solid": "tab:orange", "glass": "tab:cyan", "black": "tab:purple"}
        for b in self.case.boxes:
            x, y, yaw = compose(self.map_from_world, (b.x0, b.y0, 0))
            ax.add_patch(Rectangle((x, y), b.x1 - b.x0, b.y1 - b.y0, angle=math.degrees(yaw), fill=False,
                                   edgecolor=colours[b.kind], lw=0.8, ls="-" if b.bottom < 0.15 < b.top else ":"))
        t = np.array(self.track)
        ax.plot(t[:, 1], t[:, 2], "tab:green", lw=1.5, label="truth")
        ax.plot(t[:, 4], t[:, 5], "tab:blue", lw=0.8, label="place in the map")
        for i, g in enumerate(self.goals):
            x, y, _ = compose(self.map_from_world, (*g, 0))
            ax.plot(x, y, "x", color="tab:red")
            ax.annotate(str(i + 1), (x, y), color="tab:red")
        rows, columns = np.nonzero(self.lidar)
        ax.set_xlim((columns.min() - 5) * CELL_M - half, (columns.max() + 5) * CELL_M - half)
        ax.set_ylim((rows.min() - 5) * CELL_M - half, (rows.max() + 5) * CELL_M - half)
        ax.set_title(f"{self.result.case}, seed {self.result.seed}: simulated, m")
        ax.legend(loc="upper right")
        fig.savefig(path, dpi=110, bbox_inches="tight")
        plt.close(fig)


def build_of() -> str:
    """Tells results apart by the code that made them."""
    files = [virtual_robot.LIBRARY, Path(room.__file__), Path(room_navigation.__file__), Path(__file__)]
    return hashlib.sha256(b"".join(f.read_bytes() for f in files)).hexdigest()[:12]


def run(name: str, seed: int, goals: int | None, out: Path) -> dict:
    one = Run(name, seed, goals)
    result = asdict(one.go())
    result["errors"] = asdict(one.errors)
    one.draw(out / f"{name}_{seed}.png")
    np.save(out / f"{name}_{seed}.npy", np.array(one.track))
    path = out / f"{name}_{seed}.json"
    path.with_suffix(".tmp").write_text(json.dumps(result, indent=1))
    os.replace(path.with_suffix(".tmp"), path)
    return result


def table(results: list[dict]) -> str:
    lines = ["| case | runs | goals reached | place error, median / 95 % / worst (m) | heading, 95 % / worst (deg) | "
             "odometry alone at the end (m) | walked (m) | touches | runs lost | map wrong |",
             "|---|---|---|---|---|---|---|---|---|---|"]
    for name in CASES:
        of = [r for r in results if r["case"] == name]
        if not of:
            continue
        goals = [g for r in of for g in r["goals"] if g["end"] != "BY_HAND"]
        place, heading = [r["place_error"] for r in of], [r["heading_error"] for r in of]
        lines.append(
            f"| {name} | {len(of)} | {sum(g['end'] == 'REACHED' for g in goals)} of {len(goals)} "
            f"| {np.median([p['median'] for p in place]):.3f} / {max(p['p95'] for p in place):.3f} / "
            f"{max(p['worst'] for p in place):.3f} | {max(h['p95'] for h in heading):.1f} / "
            f"{max(h['worst'] for h in heading):.1f} | {min(r['odometry_error'] for r in of):.2f} to "
            f"{max(r['odometry_error'] for r in of):.2f} | {np.mean([r['walked'] for r in of]):.0f} "
            f"| {sum(len(r['touches']) for r in of)} | {sum(bool(r['lost']) for r in of)} "
            f"| {max(r['map_wrong'] for r in of):.1%} |")
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--case", action="append", choices=CASES, help="one case, may be given again; default all")
    parser.add_argument("--seeds", type=int, default=5)
    parser.add_argument("--goals", type=int, help="only the first so many goals of each case")
    parser.add_argument("--limit", type=int, help="only the first so many runs")
    parser.add_argument("--jobs", type=int, default=min(12, os.cpu_count() or 1))
    parser.add_argument("--out", type=Path, default=OUT)
    parser.add_argument("--fresh", action="store_true", help="run again what is there already")
    parser.add_argument("--table", action="store_true", help="only print what is there")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    virtual_robot.native_library()  # built once, before the processes load it
    build = build_of()
    wanted = [(name, seed) for seed in range(args.seeds) for name in args.case or CASES][:args.limit]
    done = [json.loads(p.read_text()) for name, seed in wanted
            if (p := args.out / f"{name}_{seed}.json").exists() and not args.fresh]
    if not args.table:
        done = [r for r in done if r["build"] == build]
    ready = {(r["case"], r["seed"]) for r in done}
    todo = [] if args.table else [w for w in wanted if w not in ready]
    failed = 0
    with ProcessPoolExecutor(args.jobs, max_tasks_per_child=1) as pool:
        futures = {pool.submit(run, name, seed, args.goals, args.out): (name, seed) for name, seed in todo}
        for future in tqdm(as_completed(futures), total=len(futures), disable=not futures):
            try:
                done.append(future.result())
            except Exception as error:
                failed += 1
                print(f"{futures[future]} failed: {error!r}", file=sys.stderr)
    print(table(done))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
