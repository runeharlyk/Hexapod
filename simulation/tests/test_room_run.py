"""The firmware's mapping and way-finding walk the simulated robot through a room (room_run.py)."""
import math

import numpy as np
import pytest

from room_run import FORWARD, GAITS, RUNNING, SETTLING, TURN, Run
from src.sim.virtual_robot import MAIN_BOARD


@pytest.mark.parametrize("board", GAITS)
def test_the_feet_stay_in_the_room_the_way_finding_keeps_free(board):
    run = Run("room", 0, board=board)
    sim, loop = run.sim, run.loop
    loop.stand()
    for _ in range(400):
        loop.tick()

    def reach_of(kind: int, distance: float, angle: float) -> np.ndarray:
        """Aside, ahead and round, in m, once the feet stand as the gait wants them."""
        assert loop.goal_move(kind, distance, angle, 0, 1.0, run.gait, 0, 0, 0, 0) == 202
        most = np.zeros(3)
        while (state := int(loop.goal_status()[1])) in (SETTLING, RUNNING):
            loop.tick()
            if state == RUNNING:
                x, y, yaw = sim.truth()
                feet = sim.data.geom_xpos[sim.foot_geom_ids][:, :2] - (x, y)
                aside, ahead = feet @ (math.cos(yaw), math.sin(yaw)), feet @ (-math.sin(yaw), math.cos(yaw))
                most = np.maximum(most, [np.abs(aside).max(), ahead.max(), np.hypot(aside, ahead).max()])
        return most + sim.model.geom_size[sim.foot_geom_ids[0], 0]

    turning, walking = reach_of(TURN, 0, 2.0), reach_of(FORWARD, 0.8, 0)
    half_width, front, circle = run.nav.footprint()
    assert half_width - 0.03 < walking[0] <= half_width
    assert front - 0.04 < walking[1] <= front
    assert circle - 0.05 < turning[2] < circle - 0.025  # the rest is for the robot's place on the map


def test_the_new_robot_walks_to_goals_on_the_map_it_draws():
    result = Run("room", 0, goals=2, board=MAIN_BOARD).go()
    assert [g.end for g in result.goals] == ["REACHED", "REACHED"]
    assert max(g.off for g in result.goals) < 0.12
    assert result.touches == []
    assert result.place_error["worst"] < 0.06
    assert result.map_wrong < 0.02


def test_the_robot_walks_to_goals_on_the_map_it_draws():
    result = Run("room", 0, goals=2).go()
    assert [g.end for g in result.goals] == ["REACHED", "REACHED"]
    assert max(g.off for g in result.goals) < 0.12
    assert result.touches == []
    assert result.place_error["worst"] < 0.06
    assert result.map_wrong < 0.02


def test_a_box_the_lidar_misses_is_bumped_into_and_walked_round():
    result = Run("low", 0, goals=1).go()
    assert result.goals[0].end == "REACHED"
    assert result.touches
    assert max(t.end - t.start for t in result.touches) < 10
    assert result.place_error["worst"] < 0.10


def test_a_robot_carried_in_its_walk_keeps_its_place():
    result = Run("carried_near", 0, goals=2).go()
    assert [g.end for g in result.goals] == ["REACHED", "REACHED"]
    assert result.place_error["worst"] < 0.10


def test_with_the_ground_sensor_the_same_box_is_walked_round():
    result = Run("low_seen", 0, goals=1).go()
    assert result.goals[0].end == "REACHED"
    assert result.touches == []


def test_a_robot_with_the_ground_sensor_stays_upstairs():
    result = Run("stair_10", 2).go()
    assert result.goals[0].end != "REACHED"  # there is no way
    assert result.goals[0].seconds > 30  # though it did look for one
    assert result.foot_past < 0
    assert result.goals[1].end == "REACHED"  # and back it walks
    assert result.tilt_deg < 3
