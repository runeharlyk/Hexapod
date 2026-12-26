"""A furnished room round the MuJoCo robot, with the sensors that look at it: a simulated LD500 and a VL53L5CX that looks
at the ground ahead.

The lidar's figures are the STL-19P datasheet's (the LD500 speaks the same protocol): 5000 points a second at 10
revolutions, 12 m, and an error with a constant and a random part that grow with the range. Every return is cast from
where the robot is at that point's own time, through its legs and against the floor.

The ground sensor's figures are its datasheet's too (DS13754, 8x8 zones), but for two assumptions: that a floor scatters
light as the datasheet's matt cards do, and that glass returns nothing, of which it says nothing.
"""
import math
import tempfile
from collections.abc import Iterator
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np

from src.sim.mj_runtime import MODEL_PATH, HexapodSim
from src.sim.virtual_robot import FIRST_ROBOT, MAIN_BOARD

POINTS = 12  # a packet
POINT_S = 1 / 5000
WIRE_S = 0.00204  # a packet's 47 bytes at 230400 baud
LIDAR_RANGE = 12.0
GLASS_SEEN_COS = math.cos(math.radians(5))  # glass returns the beam only this near to square on
WALL_HEIGHT = 2.5

MODELS = {FIRST_ROBOT: Path(MODEL_PATH), MAIN_BOARD: Path(MODEL_PATH).with_name("model_main_board.xml")}
# The joints of a leg of the new robot as it stands, in deg (new_legs::STANCE).
NEW_LEG_STANDS = (0, 25, -115)

# The first robot's model has no lidar. The new robot carries it 80 mm above the femur axes and 50 mm behind the middle.
LIDAR_AT = np.array([0.0, -0.05, 0.08])

# The ground sensor in the middle of the new body's front wall (GroundMount in firmware/include/mapping/ground_look.h).
GROUND_AT = np.array([0.0, 0.117, 0.002])
GROUND_DOWN = math.radians(25)
GROUND_PERIOD = 1 / 15
GROUND_RANGE = 2.5
GROUND_DELAY = 0.045  # from the middle of a look to its arrival
GROUND_RAYS = 5  # each way in a zone
CARD_RANGE = 0.6  # m at which it just sees a card of 17 % grey: 0.4 to 0.6 in daylight, 0.6 to 0.9 in the dark
SHADE = 0.5  # share of the light that everything here returns, but for what is black or dark
DARK_SHADE = 0.2
ONE_TARGET = 0.6  # m: what lies closer together it reports as one


@dataclass(frozen=True)
class Box:
    x0: float
    y0: float
    x1: float
    y1: float
    top: float = WALL_HEIGHT
    bottom: float = 0.0
    # Or "glass", which the beam goes through, "black", which swallows it, "floor", which is walked on, or "dark floor",
    # which only colours the one it lies on.
    kind: str = "solid"


def walls(x0: float, y0: float, x1: float, y1: float, thick: float = 0.1) -> list[Box]:
    return [Box(x0 - thick, y0 - thick, x1 + thick, y0), Box(x0 - thick, y1, x1 + thick, y1 + thick),
            Box(x0 - thick, y0, x0, y1), Box(x1, y0, x1 + thick, y1)]


def legs(x0: float, y0: float, x1: float, y1: float, thick: float, top: float) -> list[Box]:
    """A table or a chair: four legs under a top, which is `top` above the floor."""
    corners = [(x, y) for x in (x0, x1 - thick) for y in (y0, y1 - thick)]
    return [Box(x, y, x + thick, y + thick, top) for x, y in corners] + [Box(x0, y0, x1, y1, top + 0.03, top)]


@dataclass(frozen=True)
class Person:
    """Two legs that walk to and fro between two places, and stand still while the robot is near."""
    a: tuple[float, float]
    b: tuple[float, float]
    speed: float = 0.8
    shy: float = 0.5  # m from the robot's middle


@dataclass(frozen=True)
class Errors:
    """What is wrong with this robot's sensors and floor, drawn once for a run."""
    range_bias: float  # of the datasheet's constant part, -1 to 1
    beam_tilt: tuple[float, float]  # rad about x and y, of the scan plane in the body
    beam_yaw: float  # rad
    imu_tilt: tuple[float, float]  # rad
    yaw_drift: float  # rad/s
    yaw_scale: float  # rad per rad turned
    foot_friction: float

    @classmethod
    def draw(cls, rng: np.random.Generator, foot_friction: float) -> "Errors":
        def around(size: float) -> tuple[float, float]:
            angle = rng.uniform(0, 2 * math.pi)
            return size * math.cos(angle), size * math.sin(angle)

        return cls(range_bias=rng.uniform(-1, 1), beam_tilt=around(math.radians(rng.uniform(0.5, 2.0))),
                   beam_yaw=math.radians(rng.uniform(-1, 1)), imu_tilt=around(math.radians(rng.uniform(0, 1))),
                   yaw_drift=math.radians(rng.uniform(-0.1, 0.1)), yaw_scale=rng.uniform(-0.01, 0.01),
                   foot_friction=foot_friction)


@dataclass(frozen=True)
class Look:
    """A frame of the ground sensor: each zone's depth in mm and its status, zone 0 up on the robot's left."""
    t: float  # s, the middle of the time it measured
    depths: np.ndarray
    status: np.ndarray


@dataclass(frozen=True)
class Packet:
    start: int  # 0.01 deg, clockwise from the lidar's zero, the body's front
    end: int
    distances: list[int]  # mm, 0 for no return
    arrival: float  # s


def rotation(roll: float, pitch: float, yaw: float) -> np.ndarray:
    quat, matrix = np.empty(4), np.empty(9)
    mujoco.mju_euler2Quat(quat, np.array([roll, pitch, yaw]), "XYZ")
    mujoco.mju_quat2Mat(matrix, quat)
    return matrix.reshape(3, 3)


def _scene(board: str, boxes: list[Box], person: Person | None, lower_floor: float) -> str:
    spec = mujoco.MjSpec.from_file(str(MODELS[board]))
    spec.geom("ground").pos = [0, 0, lower_floor]
    colours = {"solid": [0.6, 0.5, 0.4, 1], "glass": [0.5, 0.7, 0.9, 0.3], "black": [0.05, 0.05, 0.05, 1],
               "floor": [0.7, 0.7, 0.7, 1], "dark floor": [0.3, 0.2, 0.1, 1]}
    solid = dict(contype=1, conaffinity=6)
    for i, b in enumerate(boxes):
        spec.worldbody.add_geom(name=f"room_{b.kind}_{i}", type=mujoco.mjtGeom.mjGEOM_BOX, rgba=colours[b.kind],
                                pos=[(b.x0 + b.x1) / 2, (b.y0 + b.y1) / 2, (b.bottom + b.top) / 2],
                                size=[(b.x1 - b.x0) / 2, (b.y1 - b.y0) / 2, (b.top - b.bottom) / 2],
                                **(dict(contype=0, conaffinity=0) if b.kind == "dark floor" else solid))
    for side in ("left", "right") if person else ():
        body = spec.worldbody.add_body(name=f"person_{side}", mocap=True)
        body.add_geom(name=f"room_person_{side}", type=mujoco.mjtGeom.mjGEOM_CYLINDER, pos=[0, 0, 0.5],
                      size=[0.055, 0.5, 0], **solid)
    return spec.to_xml()


class RoomSim(HexapodSim):
    """HexapodSim in a room. The firmware reads its IMU through `errors`; packets and ground looks queue up here. With a
    `lower_floor` the robot's own floor is the boxes of that kind, and the model's lies so high beneath it."""

    def __init__(self, boxes: list[Box], person: Person | None, errors: Errors, rng: np.random.Generator,
                 ground_sensor: bool = False, lower_floor: float = 0.0, board: str = FIRST_ROBOT):
        self._board = board
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "room.xml"
            path.write_text(_scene(board, boxes, person, lower_floor))
            super().__init__(str(path))
        self.errors, self.person, self._rng, self.ground_sensor = errors, person, rng, ground_sensor
        self.model.geom_friction[self.foot_geom_ids, 0] = errors.foot_friction
        names = [self.model.geom(g).name for g in range(self.model.ngeom)]
        self._glass = np.array(["glass" in n for n in names])
        self._shade = np.array([0 if "black" in n else DARK_SHADE if "dark" in n else SHADE for n in names])
        self._is_room = np.array([n.startswith("room_") and "floor" not in n or n == "ground" and lower_floor < 0
                                  for n in names])
        self.geom_names = names
        self._base = self.model.body("base").id
        self._beam = rotation(*errors.beam_tilt, errors.beam_yaw)
        self._imu_tilt = rotation(*errors.imu_tilt, 0)
        self._person_at, self._person_from = 0.0, 0
        self.packets: list[Packet] = []
        self.looks: list[Look] = []

    @property
    def stand_pose(self) -> np.ndarray:
        return super().stand_pose if self._board == FIRST_ROBOT else np.radians(NEW_LEG_STANDS * 6)

    def start(self, x: float, y: float, yaw: float) -> None:
        self.reset_to_stand()
        self.place(x, y, float(self.data.qpos[2]), yaw)
        self._yaw_error, self._last_yaw = 0.0, yaw
        self._next_point, self._angle = 0.0, self._rng.uniform(0, 2 * math.pi)
        self._gathered: list[tuple[float, float, float]] = []
        self._next_look = 0.0
        self.imu_read = 0.0
        self._move_person(0.0)
        mujoco.mj_forward(self.model, self.data)

    def place(self, x: float, y: float, z: float, yaw: float, speed: tuple = (0, 0, 0), turning: float = 0) -> None:
        """Holds the body level at a place, as a hand would, moving on at `speed` in m/s and `turning` in rad/s."""
        self.data.qpos[:7] = [x, y, z, math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
        self.data.qvel[:6] = [*speed, 0, 0, turning]

    def truth(self) -> tuple[float, float, float]:
        return float(self.data.qpos[0]), float(self.data.qpos[1]), self.base_yaw()

    # What the IMU says, which HexapodSim answers with the truth.
    def base_quat(self) -> np.ndarray:
        yaw = self.base_yaw()
        elapsed = self.data.time - self.imu_read
        turned = math.remainder(yaw - self._last_yaw, 2 * math.pi)
        self._yaw_error += self.errors.yaw_drift * elapsed + self.errors.yaw_scale * turned
        self._last_yaw, self.imu_read = yaw, float(self.data.time)
        true, turn, quat = np.empty(9), np.array([math.cos(self._yaw_error / 2), 0, 0,
                                                  math.sin(self._yaw_error / 2)]), np.empty(4)
        mujoco.mju_quat2Mat(true, self.data.qpos[3:7])
        mujoco.mju_mat2Quat(quat, (true.reshape(3, 3) @ self._imu_tilt).ravel())
        out = np.empty(4)
        mujoco.mju_mulQuat(out, turn, quat)
        return out

    def mean_gyro(self, start: float, end: float) -> np.ndarray:
        rate = super().mean_gyro(start, end)
        return rate * (1, 1, 1 + self.errors.yaw_scale) + (0, 0, self.errors.yaw_drift)

    def step_physics(self, n: int | None = None) -> None:
        for _ in range(self.frame_skip if n is None else n):
            start, step = float(self.data.time), self.model.opt.timestep
            self._move_person(step)
            super().step_physics(1)
            # The step left every body's place as it was at its start, and qvel as it is at its end.
            self._scan(start, start + step)
            if self.ground_sensor and start >= self._next_look:
                self._next_look += GROUND_PERIOD
                self.looks.append(self._look_at_ground(start))

    def touches(self) -> Iterator[tuple[str, str, float]]:
        """The robot's contacts with the room: its own part, the room's, and the force between them in N."""
        force = np.zeros(6)
        for i in range(self.data.ncon):
            a, b = (int(g) for g in self.data.contact[i].geom)
            if self._is_room[a] == self._is_room[b]:
                continue
            mujoco.mj_contactForce(self.model, self.data, i, force)
            part, thing = (b, a) if self._is_room[a] else (a, b)
            yield self.geom_names[part], self.geom_names[thing], float(np.linalg.norm(force[:3]))

    def _cast(self, origin: np.ndarray, along: np.ndarray, reach: float, glass_seen_cos: float = GLASS_SEEN_COS):
        """How far each beam goes, what it meets, -1 for nothing, and the cosine it meets it at. Glass is gone through
        unless met as square on as that."""
        # The body carries the sensors, and the new one's shape holds the lidar.
        count = len(along)
        geom, way, normal = np.full(count, -1, np.int32), np.zeros(count), np.zeros(3 * count)
        mujoco.mj_multiRay(self.model, self.data, origin, along.ravel(), None, True, self._base, geom, way, normal, count, reach)
        way[geom < 0] = reach
        square = np.abs(np.einsum("ij,ij->i", normal.reshape(-1, 3), along))
        for i in np.nonzero((geom >= 0) & self._glass[geom] & (square < glass_seen_cos))[0]:
            hit, faces = np.array([-1], np.int32), np.zeros(3)
            while way[i] < reach:
                start = way[i] + 1e-4
                more = mujoco.mj_ray(self.model, self.data, origin + start * along[i], along[i], None, True,
                                    self._base, hit, faces)
                geom[i] = hit[0] if more >= 0 else -1
                way[i] = min(start + more, reach) if more >= 0 else reach
                square[i] = abs(faces @ along[i])
                if geom[i] < 0 or not self._glass[geom[i]]:
                    break
        return way, geom, square

    def _scan(self, start: float, end: float) -> None:
        times = []
        while self._next_point < end:
            times.append(self._next_point)
            self._next_point += POINT_S
        if not times:
            return
        speed = 2 * math.pi * 10 * (1 + 0.01 * math.sin(0.7 * start))
        angles = self._angle + speed * POINT_S * np.arange(len(times))
        self._angle = float(angles[-1] + speed * POINT_S)
        # Clockwise from the body's front.
        beams = np.stack([np.sin(angles), np.cos(angles), np.zeros(len(angles))], axis=1) @ self._beam.T
        body = self.data.xmat[self._base].reshape(3, 3)
        along = beams @ body.T
        turn = body @ self.data.qvel[3:6]
        along += np.cross(turn, along) * (np.array(times) - start)[:, None]
        along /= np.linalg.norm(along, axis=1)[:, None]
        origin = self.data.xpos[self._base] + body @ LIDAR_AT
        way, geom, _ = self._cast(origin, along, LIDAR_RANGE)
        for t, angle, r, g in zip(times, angles, way, geom, strict=True):
            seen = g >= 0 and self._shade[g] > 0 and r >= 0.03
            constant, spread = (0.01, 0.002) if r < 0.5 else (0.02, 0.004) if r < 2 else (0.03, 0.015)
            r += self.errors.range_bias * constant + self._rng.normal(0, spread)
            self._gathered.append((t, float(angle), r if seen else 0.0))
            if len(self._gathered) == POINTS:
                self._send()

    def _send(self) -> None:
        def hundredths(angle: float) -> int:
            return round(math.degrees(angle) * 100) % 36000

        last = self._gathered[-1][0]
        self.packets.append(Packet(hundredths(self._gathered[0][1]), hundredths(self._gathered[-1][1]),
                                   [max(round(r * 1000), 0) for _, _, r in self._gathered],
                                   last + WIRE_S + self._rng.uniform(0, 0.003)))
        self._gathered = []

    def _look_at_ground(self, now: float) -> Look:
        rays = 8 * GROUND_RAYS
        sideways = ((np.arange(rays) + 0.5) / rays * 2 - 1) * math.tan(math.radians(22.5))
        up, right = (a.ravel() for a in np.meshgrid(-sideways, sideways, indexing="ij"))
        cos, sin = math.cos(GROUND_DOWN), math.sin(GROUND_DOWN)
        beams = np.stack([right, cos + up * sin, up * cos - sin], axis=1)
        length = np.linalg.norm(beams, axis=1)  # for 1 m of depth
        body = self.data.xmat[self._base].reshape(3, 3)
        way, geom, square = self._cast(self.data.xpos[self._base] + body @ GROUND_AT, (beams / length[:, None]) @ body.T,
                                       GROUND_RANGE, glass_seen_cos=2)
        light = np.where(geom >= 0, self._shade[geom] * square / np.maximum(way, 0.01) ** 2, 0)

        def by_zone(a: np.ndarray) -> np.ndarray:
            return a.reshape(8, GROUND_RAYS, 8, GROUND_RAYS).swapaxes(1, 2).reshape(64, -1)

        depth, light = by_zone(way / length), by_zone(light)
        brightest = np.take_along_axis(depth, light.argmax(axis=1)[:, None], axis=1)
        light = np.where(np.abs(depth - brightest) < ONE_TARGET, light, 0)
        returned = light.sum(axis=1)
        seen = returned / light.shape[1] > 0.17 / CARD_RANGE ** 2 * np.exp(self._rng.normal(0, 0.1, 64))
        mean = (light * depth).sum(axis=1) / np.maximum(returned, 1e-9)
        # 2.7 sigma are 15 mm up to 0.2 m and 8 % beyond, in daylight.
        mean = np.maximum(mean + self._rng.normal(0, 1, 64) * np.where(mean < 0.2, 0.015, 0.08 * mean) / 2.7, 0)
        lit = np.where(light > 0, depth, np.nan)
        lit[~seen] = 0
        merged = np.nanmax(lit, axis=1) - np.nanmin(lit, axis=1) > 0.15
        return Look(now, np.where(seen, np.round(1000 * mean), 0).astype(np.uint16),
                    np.where(seen, np.where(merged, 9, 5), 255).astype(np.uint8))

    def _move_person(self, step: float) -> None:
        if self.person is None:
            return
        p = self.person
        ends = np.array([p.a, p.b])
        way = ends[1 - self._person_from] - ends[self._person_from]
        length = np.linalg.norm(way)
        at = ends[self._person_from] + way / length * self._person_at
        if np.linalg.norm(at - self.data.qpos[:2]) > p.shy or step == 0:
            self._person_at += p.speed * step
        if self._person_at >= length:
            self._person_at, self._person_from = 0.0, 1 - self._person_from
        across = np.array([-way[1], way[0]]) / length * 0.1
        stride = way / length * 0.25 * math.sin(self._person_at / 0.25)
        for i, side in enumerate((1, -1)):
            self.data.mocap_pos[i] = [*(at + side * (across + stride)), 0]
