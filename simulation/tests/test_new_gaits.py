"""The new robot's gaits: the generated header is its source's, and the firmware's own motion
(firmware/host/virtual_robot.h, built for the main board) turns the joints as the tuned foot paths do."""
import hashlib
import json
import math

import numpy as np
import pytest

import export_new_gaits
from src.robot.firmware_gait import Kinematics
from src.sim.firmware_loop import FIRMWARE_DT
from src.sim.virtual_robot import MAIN_BOARD, STAND, WALK, VirtualRobot

SOURCE = json.loads(export_new_gaits.SOURCE.read_text())
WIRE = {"walk": 6, "run": 7, "sprint": 8, "steady_run": 9}  # GaitEnum
MOUNT_ANGLE = np.radians([35, 0, -35, 145, 180, 215])


def test_the_header_is_generated_from_its_source():
    assert export_new_gaits.HEADER.read_text() == export_new_gaits.header(SOURCE)


def test_a_new_tuning_replaces_the_copy_with_its_own_figures_and_hash():
    gaits = SOURCE["gaits"]
    final = json.dumps({key: {export_new_gaits.DESIGN: {**gaits[name], "stroke": 50.0}, "another design": {}}
                        for name, key in export_new_gaits.TRIPODS.items()}).encode()
    legless = {key: value for key, value in gaits["run"].items() if key not in export_new_gaits.GEOMETRY}
    runner = json.dumps({"run": {**legless, "stroke": 60.0}}).encode()
    copy = export_new_gaits.tuned(final, runner)
    assert {name: gait["stroke"] for name, gait in copy["gaits"].items()} == {
        "walk": 50.0, "run": 60.0, "sprint": 50.0, "steady_run": 50.0}
    for result in (final, runner):
        assert hashlib.sha256(result).hexdigest() in export_new_gaits.header(copy)


def test_a_gait_for_other_legs_is_refused():
    gait = SOURCE["gaits"]["walk"]
    with pytest.raises(ValueError, match="different legs"):
        export_new_gaits.header({**SOURCE, "gaits": {**SOURCE["gaits"], "walk": {**gait, "femur": 80}}})


def kinematics(gait: dict) -> Kinematics:
    kin = Kinematics()
    x, y = (gait["corner_x"], gait["middle_x"], gait["corner_x"]), (gait["corner_y"], 0, -gait["corner_y"])
    kin.mount_pos = np.array([[*x, *(-v for v in x)], [*y, *y], [0.0] * 6]).T
    kin.ca, kin.sa = np.cos(MOUNT_ANGLE), np.sin(MOUNT_ANGLE)
    kin.root_j1, kin.j1_j2, kin.j2_j3, kin.j3_tip = 0, gait["coxa"], gait["femur"], gait["tibia"]
    return kin


def tuned_angles(gait: dict, phase: np.ndarray, side: float, forward: float, turn: float) -> np.ndarray:
    """Joint angles (n, 18) in degrees of the tuner's foot paths (plain_walk.foot_paths on branch geometry-search), at
    shares of the full stroke along each axis."""
    kin, duty = kinematics(gait), gait["duty"]
    rest = kin.mount_pos + gait["radius"] * np.array([kin.ca, kin.sa, np.zeros(6)]).T - [0, 0, gait["height"]]
    reach = np.hypot(rest[:, 0], rest[:, 1]).max()
    move = np.stack([side - turn * rest[:, 1] / reach, forward + turn * rest[:, 0] / reach], axis=1)
    p = np.mod(phase[:, None] + gait["offsets"], 1.0)
    standing = p < duty
    u = np.clip((p - duty) / (1 - duty), 0, 1)
    slope = (1 - duty) / duty
    along = np.where(standing, 0.5 - p / duty, (1 + slope) * u * u * (3 - 2 * u) - slope * u - 0.5)
    lift = np.where(standing, gait["dip"] * np.sin(np.pi * p / duty), gait["lift"] * np.sin(np.pi * u) ** 2)
    feet = np.broadcast_to(rest, (*p.shape, 3)).copy()
    feet[..., :2] += gait["stroke"] * along[..., None] * move
    feet[..., 2] += lift
    offset = feet - kin.mount_pos
    lx = offset[..., 0] * kin.ca + offset[..., 1] * kin.sa
    ly = offset[..., 0] * kin.sa - offset[..., 1] * kin.ca
    radial = np.hypot(lx, ly) - kin.j1_j2
    far = np.hypot(radial, offset[..., 2])
    femur = np.arccos((far**2 + kin.j2_j3**2 - kin.j3_tip**2) / (2 * kin.j2_j3 * far))
    tibia = np.arccos((far**2 - kin.j2_j3**2 + kin.j3_tip**2) / (2 * kin.j3_tip * far))
    angles = np.stack([-np.arctan2(ly, lx), np.arctan2(offset[..., 2], radial) + femur, -(femur + tibia)], axis=-1)
    return np.degrees(angles).reshape(len(phase), 18)


def phase_of(gait: dict, walked: np.ndarray, stick: tuple, cycles: np.ndarray) -> float:
    """The robot's own phase at the first tick: the best of a coarse scan, refined about it."""
    start, width = 0.0, 0.5
    for _ in range(4):
        tried = start + np.linspace(-width, width, 201)
        errors = [np.abs(tuned_angles(gait, cycles[:40] + s, stick[0], stick[1], -stick[2]) - walked[:40]).max()
                  for s in tried]
        start, width = tried[int(np.argmin(errors))], width / 50
    return start


@pytest.mark.parametrize("stick", [(0, 1, 0), (1, 0, 0), (0, 0, 1), (-0.25, 0.5, 0.25)])
@pytest.mark.parametrize("name", WIRE)
def test_the_firmware_walks_the_tuned_paths(name, stick):
    gait = export_new_gaits.fitted(name, SOURCE["gaits"][name])
    robot = VirtualRobot(MAIN_BOARD)
    robot.set_gait(WIRE[name])
    walked = []
    for tick in range(2600):
        if tick == 0:
            robot.set_mode(STAND)
        if tick == 1200:
            robot.set_mode(WALK)
        if tick % 4 == 0:
            robot.command(lx=stick[0], ly=stick[1], rx=stick[2], s=1.0)
        robot.tick()
        walked.append(robot.servo_angles())
    walked = np.array(walked[-400:])
    cycles = np.arange(400) * FIRMWARE_DT * gait["cadence"]
    # The stick turns clockwise, the paths counter-clockwise.
    start = phase_of(gait, walked, stick, cycles)
    assert np.abs(tuned_angles(gait, cycles + start, stick[0], stick[1], -stick[2]) - walked).max() < 0.1


def test_the_turn_moves_the_farthest_foot_by_the_whole_stroke():
    for gait in SOURCE["gaits"].values():
        kin = kinematics(gait)
        feet = kin.mount_pos[:, :2] + gait["radius"] * np.array([kin.ca, kin.sa]).T
        assert export_new_gaits.farthest_foot(gait) == pytest.approx(max(math.hypot(*foot) for foot in feet))
