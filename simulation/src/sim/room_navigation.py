"""The firmware's mapping, place and way (firmware/include/mapping/room_navigation.h) through its C interface, in the
library the virtual robot is built into. One per process.
"""
import ctypes
from dataclasses import dataclass
from enum import IntEnum

import numpy as np

from src.sim.virtual_robot import native_library

CELL_M = 0.05  # Grid::CELL_M

Tracking = IntEnum("Tracking", "STARTING TRACKING LOST", start=0)
Navigation = IntEnum("Navigation", "IDLE WAITING TURNING WALKING REACHED FAILED TAKEN_OVER", start=0)
Plan = IntEnum("Plan", "FOUND GOAL_CLOSED NO_WAY TOO_COMPLEX", start=0)

ENDED = (Navigation.IDLE, Navigation.REACHED, Navigation.FAILED, Navigation.TAKEN_OVER)


@dataclass(frozen=True)
class Shape:
    """RobotShape, in m."""
    lidar: tuple[float, float, float]
    self_radius: float = 0.22
    needed: float = 0.30
    wished: float = 0.45
    half_width: float = 0.20
    front: float = 0.22


@dataclass(frozen=True)
class Status:
    pose: tuple[float, float, float]
    variance: tuple[float, float, float]
    occupied: int
    free: int
    unseen: int
    tracking: Tracking
    navigation: Navigation
    plan: Plan
    search: int
    writes: int


@dataclass(frozen=True)
class Request:
    """What the robot is asked: a goal move, or with `kind` None the end of the one under way."""
    kind: int | None = None
    distance: float = 0.0
    angle: float = 0.0
    speed: float = 0.0


class RoomNavigation:
    def __init__(self, shape: Shape, speed: float):
        lib = self._lib = native_library()
        c_float, c_double, c_int = ctypes.c_float, ctypes.c_double, ctypes.c_int
        floats = ctypes.POINTER(c_float)
        bytes_ = np.ctypeslib.ndpointer(np.int8, flags="C")
        lib.mappingReset.argtypes = [c_float] * 9
        lib.mappingMotion.argtypes = [c_double, c_float, c_float, c_float, floats, c_float]
        lib.mappingPacket.argtypes = [c_int, c_int, ctypes.POINTER(ctypes.c_uint16), c_double]
        lib.mappingPacket.restype = ctypes.c_bool
        lib.mappingGround.argtypes = [np.ctypeslib.ndpointer(np.float32, flags="C"), c_int, c_double, floats]
        lib.mappingUpdate.argtypes = [c_double, c_int, floats]
        lib.mappingGoTo.argtypes = [c_float, c_float, c_double]
        lib.mappingStatus.argtypes = lib.mappingPath.argtypes = [floats]
        lib.mappingCells.argtypes = [bytes_, bytes_]
        lib.mappingReset(*shape.lidar, shape.self_radius, shape.needed, shape.wished, shape.half_width, shape.front,
                         speed)

    def add_motion(self, t: float, odometry, up, height: float) -> None:
        self._lib.mappingMotion(t * 1e6, *odometry[:3], (ctypes.c_float * 3)(*up), height)

    def add_packet(self, start: int, end: int, distances: list[int], arrival: float) -> bool:
        return self._lib.mappingPacket(start, end, (ctypes.c_uint16 * 12)(*distances), arrival * 1e6)

    def add_ground(self, points: np.ndarray, t: float) -> Request | None:
        out = (ctypes.c_float * 5)()
        self._lib.mappingGround(np.ascontiguousarray(points, np.float32), len(points), t * 1e6, out)
        return self._request(out)

    def update(self, now: float, goal_state: int) -> Request | None:
        out = (ctypes.c_float * 5)()
        self._lib.mappingUpdate(now * 1e6, goal_state, out)
        return self._request(out)

    def go_to(self, x: float, y: float, now: float) -> None:
        self._lib.mappingGoTo(x, y, now * 1e6)

    def stop(self) -> None:
        self._lib.mappingStop()

    def status(self) -> Status:
        out = (ctypes.c_float * 14)()
        self._lib.mappingStatus(out)
        return Status(tuple(out[0:3]), tuple(out[3:6]), *(int(v) for v in out[6:9]), Tracking(int(out[9])),
                      Navigation(int(out[10])), Plan(int(out[11])), int(out[12]), int(out[13]))

    def cells(self) -> tuple[np.ndarray, np.ndarray]:
        """The lidar's map and the other sensor's closed cells, row by row from the lowest y; the map's origin is at the
        middle."""
        size = self._lib.mappingSize()
        lidar, low = np.empty((size, size), np.int8), np.empty((size, size), np.int8)
        self._lib.mappingCells(lidar, low)
        return lidar, low

    def path(self) -> list[tuple[float, float]]:
        out = (ctypes.c_float * 80)()
        count = self._lib.mappingPath(out)
        return [(out[2 * i], out[2 * i + 1]) for i in range(count)]

    @staticmethod
    def _request(out) -> Request | None:
        if out[0] == 0:
            return None
        return Request() if out[0] == 1 else Request(int(out[1]), out[2], out[3], out[4])
