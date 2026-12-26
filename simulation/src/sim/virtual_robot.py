"""The firmware's Hexapod as a native library: firmware/host/virtual_robot.h, the real MotionService, gait,
kinematics, policy and animation runner on host stand-ins, built with the flags in firmware/features.ini. The same
build the app's simulation view runs as WebAssembly, so the simulation drives the robot with the firmware's code
instead of a port of it.

The library is compiled on first use and again whenever a firmware source is newer than it; the compiler is $CXX,
or g++, and needs C++20. Like the robot it holds one Hexapod per process: a new VirtualRobot starts it over.
The animation clips are not on the host's file system, so ANIMATE has nothing to play here.
The library also holds the WALK_NN control path the training environment runs (firmware_policy.py).
Each robot has a library of its own: the first robot's by default, and MAIN_BOARD's, whose sprint is offered here.
"""
import ctypes
import functools
import os
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
FIRMWARE = ROOT / "firmware"
GENERATED = FIRMWARE / "src" / "platform_shared"
WINDOWS = sys.platform == "win32"
FIRST_ROBOT, MAIN_BOARD = "FREENOVE_S3_CAM", "MAIN_BOARD"  # firmware/include/board.h's names
LIBRARIES = {board: ROOT / ".pio" / "virtual_robot" / (f"{name}.dll" if WINDOWS else f"lib{name}.so")
             for board, name in ((FIRST_ROBOT, "virtual_robot"), (MAIN_BOARD, "virtual_main_board"))}
SOURCES = [FIRMWARE / "host" / name for name in ("virtual_robot_api.cpp", "policy_api.cpp", "mapping_api.cpp",
                                                "filesystem_host.cpp")]
C_SOURCES = ([ROOT / "submodules" / "nanopb" / name for name in ("pb_common.c", "pb_decode.c", "pb_encode.c")]
             + [GENERATED / f"{name}.pb.c" for name in ("animation", "api", "message")])

DEACTIVATED, STAND, WALK = 0, 3, 4  # ModesEnum's wire values, which setMode takes
SAMPLE_BYTES = 1024  # an encoded TickSample is under 400 bytes (message.options' fixed counts)


def firmware_version() -> str:
    """APP_VERSION, as firmware/factory_settings.ini gives it to every build and the robot reports it."""
    return re.search(r'APP_VERSION=\\"([^"\\]*)\\"', (FIRMWARE / "factory_settings.ini").read_text())[1]


def _feature_flags() -> list[str]:
    flags = []
    for line in (FIRMWARE / "features.ini").read_text().splitlines():
        line = line.strip()
        if line.startswith("-D"):
            flags.append("-D" + line[2:].strip())
    return flags


def _inputs() -> list[Path]:
    trees = [FIRMWARE / "host", FIRMWARE / "include", ROOT / "platform_shared"]
    return [p for tree in trees for p in tree.rglob("*") if p.is_file()] + [FIRMWARE / "features.ini",
                                                                            Path(__file__)]


def _build(board: str) -> None:
    if not all(p.exists() for p in C_SOURCES[3:]):
        subprocess.run([sys.executable, str(FIRMWARE / "scripts" / "compile_protos.py")], cwd=ROOT, check=True)
    library = LIBRARIES[board]
    library.parent.mkdir(parents=True, exist_ok=True)
    cxx = os.environ.get("CXX", "g++")
    includes = [FIRMWARE / "host", FIRMWARE / "include", FIRMWARE / "src", GENERATED, ROOT / "submodules" / "nanopb"]
    command = [cxx, "-std=gnu++2a", "-O2", "-shared", *_feature_flags(), f"-DHEXAPOD_BOARD={board}", "-DOFFER_SPRINT=1",
               *(f"-I{d}" for d in includes),
               *(str(s) for s in SOURCES), "-x", "c", *(str(s) for s in C_SOURCES), "-x", "none",
               *(["-static", "-static-libgcc", "-static-libstdc++"] if WINDOWS else ["-fPIC"]), "-o", str(library)]
    try:
        subprocess.run(command, cwd=ROOT, check=True, capture_output=True, text=True)
    except FileNotFoundError as error:
        raise RuntimeError(f"no C++ compiler '{cxx}' for the virtual robot: set CXX to a C++20 g++ or clang++") from error
    except subprocess.CalledProcessError as error:
        raise RuntimeError(f"building the virtual robot failed:\n{error.stderr}") from error


@functools.cache
def native_library(board: str = FIRST_ROBOT) -> ctypes.CDLL:
    """The firmware's host build for a board, compiled when it is missing or older than a firmware source."""
    library = LIBRARIES[board]
    if not library.exists() or max(p.stat().st_mtime for p in _inputs()) > library.stat().st_mtime:
        _build(board)
    lib = ctypes.CDLL(str(library))
    floats = lambda n: [ctypes.c_float] * n  # noqa: E731
    lib.setMode.argtypes = lib.setGait.argtypes = lib.setStance.argtypes = [ctypes.c_int]
    lib.command.argtypes = [*floats(9), ctypes.c_int, ctypes.c_int]
    lib.setImu.argtypes = floats(9)
    lib.showLoad.argtypes = [ctypes.c_int, ctypes.c_int]
    lib.resetOdometry.restype = lib.setGait.restype = ctypes.c_bool
    lib.servoAngles.restype = ctypes.POINTER(ctypes.c_float)
    lib.servoWrites.restype = lib.jointWrites.restype = lib.drivenServos.restype = ctypes.c_uint
    lib.setJoint.argtypes = [ctypes.c_int, ctypes.c_float]
    lib.telemetrySample.argtypes = [ctypes.POINTER(ctypes.c_uint8), ctypes.c_int]
    lib.telemetrySample.restype = ctypes.c_int
    lib.classicWalkTarget.argtypes = [ctypes.c_int, *floats(8), ctypes.c_int, ctypes.POINTER(ctypes.c_float)]
    lib.autoWalk.argtypes = [ctypes.c_int, *floats(8), ctypes.POINTER(ctypes.c_float)]
    lib.autoWalk.restype = ctypes.c_int
    lib.clampPosture.argtypes = [ctypes.POINTER(ctypes.c_float), ctypes.c_int]
    lib.stanceFeet.argtypes = [ctypes.c_int, ctypes.c_float, ctypes.POINTER(ctypes.c_float)]
    lib.goalMove.argtypes = [ctypes.c_int, *floats(4), ctypes.c_int, *floats(4)]
    lib.goalMove.restype = ctypes.c_int
    lib.goalStatus.argtypes = lib.odometry.argtypes = [ctypes.POINTER(ctypes.c_float)]
    return lib


class VirtualRobot:
    """One pass of main.cpp's 5 ms control loop per tick(); modes, gaits and commands reach the motion through its
    own EventBus subscriptions, as from a transport."""

    def __init__(self, board: str = FIRST_ROBOT):
        self._lib = native_library(board)
        self._lib.reset()

    def set_mode(self, mode: int) -> None:
        self._lib.setMode(mode)

    def set_gait(self, gait: int) -> bool:
        """A GaitData message by its GaitEnum value; False when the robot refuses it: AUTO and TUNED in the crab,
        another robot's gait always."""
        return self._lib.setGait(gait)

    def set_stance(self, stance: int) -> None:
        """A StanceData message by its StanceEnum value, taken at the next tick."""
        self._lib.setStance(stance)

    def stance(self) -> int:
        """The stance in force, by its StanceEnum value."""
        return self._lib.stance()

    def command(self, lx=0.0, ly=0.0, rx=0.0, ry=0.0, h=0.0, s=0.0, s1=0.0, fd=0.0, stride=0.0,
                hold_heading=False, climb=False) -> None:
        """A ControllerInputData message, as request_handlers.cpp's handler turns it into a CommandMsg."""
        self._lib.command(lx, ly, rx, ry, h, s, s1, fd, stride, int(hold_heading), int(climb))

    def set_imu(self, rpy_rad, gravity_up, gyro_rad) -> None:
        """The IMU as Peripherals reports it: roll, pitch and yaw in radians, world up in the body frame, and
        body rates in rad/s."""
        self._lib.setImu(*rpy_rad, *gravity_up, *gyro_rad)

    def show_load(self, highest_ma: int, leg_lasts: bool = False) -> None:
        """What the current sensors show from now to the next tick: the servos' highest total, and whether a leg nears its
        lasting limit. From the first call on the walk keeps the currents down (firmware/include/power/step_rate_limit.h)."""
        self._lib.showLoad(highest_ma, int(leg_lasts))

    def tick(self) -> None:
        self._lib.tick()

    def driven_servos(self) -> list[bool]:
        """Which of the 18 servos are driven: the boards are awake and a pulse was sent since. The others are limp."""
        driven = self._lib.drivenServos()
        return [bool(driven >> servo & 1) for servo in range(18)]

    def servo_angles(self) -> list[float]:
        """The 18 joint angles the servos are driven to, in degrees, coxa, femur and tibia per leg in leg order."""
        return self._lib.servoAngles()[:18]

    def servo_writes(self) -> int:
        """Poses sent to the servos since the robot started over."""
        return self._lib.servoWrites()

    def set_joint(self, servo: int, degrees: float) -> None:
        """A JointAngleData message: one joint in degrees as the telemetry reports its angles, taken in IDLE alone."""
        self._lib.setJoint(servo, degrees)

    def joint_writes(self) -> int:
        """Single joints written in IDLE since the robot started over."""
        return self._lib.jointWrites()

    def telemetry_sample(self) -> bytes:
        """The last tick's TickSample encoded as the robot sends it, with the control loop's seq, t_us, period_us and
        compute_us left at 0."""
        out = (ctypes.c_uint8 * SAMPLE_BYTES)()
        size = self._lib.telemetrySample(out, SAMPLE_BYTES)
        if size == 0:
            raise RuntimeError(f"a TickSample did not encode into {SAMPLE_BYTES} bytes")
        return bytes(out[:size])

    def goal_move(self, kind: int, distance: float, angle: float, radius: float, speed: float, gait: int,
                  stride: float, s1: float, h: float, fd: float) -> int:
        """A GoalMove request in the body frame (m and rad) from a client with no transport, so no silence ends it:
        the reply's status, 202 when the goal starts on the next tick."""
        return self._lib.goalMove(kind, distance, angle, radius, speed, gait, stride, s1, h, fd)

    def goal_cancel(self) -> None:
        self._lib.goalCancel()

    def goal_status(self) -> list[float]:
        """The newest goal's GoalStatus fields in their protobuf order: id, state, kind, target, progress, x, y, yaw
        and passes."""
        out = (ctypes.c_float * 9)()
        self._lib.goalStatus(out)
        return list(out)

    def odometry(self) -> list[float]:
        """After the last tick, in the body frame: x, y, yaw, kinematic yaw and distance."""
        out = (ctypes.c_float * 5)()
        self._lib.odometry(out)
        return list(out)

    def reset_odometry(self) -> bool:
        """Takes effect on the next tick; refused, False and nothing reset, while a goal drives."""
        return self._lib.resetOdometry()
