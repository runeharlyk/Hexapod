"""The firmware's mapping and way-finding walk the simulated robot through a room (room_run.py)."""
from room_run import Run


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
