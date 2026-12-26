"""The firmware's walks over the map (firmware/include/mapping/room_walk.h) through their C interface, in the library
the virtual robot is built into and on its robot. One per process, made after the FirmwareLoop it runs beside.
"""
import ctypes
from dataclasses import dataclass
from enum import IntEnum

import numpy as np

from src.sim.virtual_robot import native_library

CELL_M = 0.05  # Grid::CELL_M

Tracking = IntEnum("Tracking", "STARTING TRACKING LOST", start=0)
Map = IntEnum("Map", "OFF NO_SCANS PAUSED TRACKING LOST", start=0)  # MapState
Walk = IntEnum("Walk", "IDLE WAITING TURNING WALKING ENDED", start=0)  # RoomWalkState
End = IntEnum("End", "UNDER_WAY REACHED STOPPED HANDHELD STICK MODE GAIT OTHER_GOAL TILTED SERVOS NO_SCAN PLACE_LOST "
                     "LINK_LOST GOAL_CLOSED NO_WAY TOO_MANY_WAYS REFUSED MAPPING_OFF "
                     "GROUND_UNSEEN", start=0)  # RoomWalkEnd


@dataclass(frozen=True)
class Shape:
    """RobotShape, in m."""
    lidar: tuple[float, float, float]
    self_radius: float = 0.22
    needed: float = 0.30
    wished: float = 0.45
    half_width: float = 0.20
    front: float = 0.22
    ground_sensor: bool = False


@dataclass(frozen=True)
class Status:
    pose: tuple[float, float, float]
    scan_at: float  # s
    occupied: int
    free: int
    tracking: Tracking
    map: Map
    walk: Walk
    end: End
    new_ways: int


class RoomWalk:
    """Times are the firmware's clock in s."""

    def __init__(self, shape: Shape):
        lib = self._lib = native_library()
        c_float, c_double, c_int = ctypes.c_float, ctypes.c_double, ctypes.c_int
        bytes_ = np.ctypeslib.ndpointer(np.int8, flags="C")
        lib.mappingReset.argtypes = [c_float] * 8 + [ctypes.c_bool]
        lib.mappingSetNoOpenStairs.argtypes = [ctypes.c_bool]
        lib.mappingClock.restype = c_double
        lib.mappingPacket.argtypes = [c_int, c_int, ctypes.POINTER(ctypes.c_uint16), c_double]
        lib.mappingLook.argtypes = [np.ctypeslib.ndpointer(np.uint16, shape=64, flags="C"),
                                    np.ctypeslib.ndpointer(np.uint8, shape=64, flags="C"), c_double]
        lib.mappingGoTo.argtypes = [c_float, c_float]
        lib.mappingStatus.argtypes = [ctypes.POINTER(c_double)]
        lib.mappingCells.argtypes = [bytes_, bytes_]
        lib.mappingReset(*shape.lidar, shape.self_radius, shape.needed, shape.wished, shape.half_width, shape.front,
                         shape.ground_sensor)

    def set_no_open_stairs(self, none: bool) -> None:
        """Whether the user vouches for every floor, so that the robot does not look at it before it walks there."""
        self._lib.mappingSetNoOpenStairs(none)

    def clock(self) -> float:
        return self._lib.mappingClock() * 1e-6

    def note_motion(self) -> None:
        self._lib.mappingNoteMotion()

    def add_packet(self, start: int, end: int, distances: list[int], arrival: float) -> None:
        self._lib.mappingPacket(start, end, (ctypes.c_uint16 * 12)(*distances), arrival * 1e6)

    def add_look(self, depths: np.ndarray, status: np.ndarray, t: float) -> None:
        self._lib.mappingLook(depths, status, t * 1e6)

    def step(self) -> None:
        self._lib.mappingStep()

    def go_to(self, x: float, y: float) -> int:
        """The reply's status: 202 when the goal is taken."""
        return self._lib.mappingGoTo(x, y)

    def client_heard(self) -> None:
        self._lib.mappingClientHeard()

    def status(self) -> Status:
        out = (ctypes.c_double * 11)()
        self._lib.mappingStatus(out)
        return Status(tuple(out[0:3]), out[3] * 1e-6, int(out[4]), int(out[5]), Tracking(int(out[6])), Map(int(out[7])),
                      Walk(int(out[8])), End(int(out[9])), int(out[10]))

    def cells(self) -> tuple[np.ndarray, np.ndarray]:
        """The lidar's map and the other sensor's closed cells, row by row from the lowest y; the map's origin is at the
        middle."""
        size = self._lib.mappingSize()
        lidar, low = np.empty((size, size), np.int8), np.empty((size, size), np.int8)
        self._lib.mappingCells(lidar, low)
        return lidar, low
