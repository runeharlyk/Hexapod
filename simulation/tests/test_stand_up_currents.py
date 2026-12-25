"""What the new robot's servos draw while a stand-up switches them on from limp: the firmware's own motion in MuJoCo.
A servo's current is taken as its motor's share of the torque it can give, times a stall current that nobody has
measured yet. That holds for legs that carry nothing, so only until the feet are set down. Braking, which can draw up to
twice as much, is not in this model."""
import numpy as np
import pytest

from src.sim.firmware_loop import FIRMWARE_DT, FirmwareLoop
from src.sim.mj_runtime import HexapodSim
from src.sim.room import MODELS
from src.sim.virtual_robot import MAIN_BOARD

ALL_LIMIT_A, SIDE_LIMIT_A, LEG_LIMIT_A = 19.0, 9.5, 7.5  # the overload alarms'
SPREAD_S = 3.0  # StandUp::SPREAD_S (stand_up.h)
WALK = 6  # GaitEnum
POSES = {"straight": (0, 0, 0), "up": (0, 85, -10), "aside": (25, 0, 0)}


@pytest.fixture(scope="module", params=POSES)
def legs(request) -> np.ndarray:
    """Each leg's current every tick, in stall currents of a servo, from the robot lying on the floor with limp legs."""
    sim = HexapodSim(str(MODELS[MAIN_BOARD]))
    sim.data.qpos[2] = 0.03
    sim.data.qpos[sim.qpos_adr] = np.radians(np.tile(POSES[request.param], 6))
    sim.set_powered(False)
    sim.step_physics(200)
    loop = FirmwareLoop(sim, WALK, MAIN_BOARD)
    loop.stand()
    drawn = []
    for _ in range(round(SPREAD_S / FIRMWARE_DT)):
        loop.tick()
        drawn.append((np.abs(sim.data.ctrl[sim.act_ids]) / sim.motor_torque_cap).reshape(6, 3).sum(1))
    assert sim.powered.all()
    return np.array(drawn)


@pytest.mark.parametrize("stall", (1.05, 1.5, 2.0))  # A: assumed, and what it may be instead
def test_the_start_draws_too_little_for_an_alarm(legs, stall):
    amps = legs * stall
    assert amps.max() > 0.9 * stall
    assert amps.sum(1).max() < 0.8 * ALL_LIMIT_A
    assert amps.reshape(-1, 2, 3).sum(2).max() < 0.8 * SIDE_LIMIT_A
    assert amps.max() < 0.8 * LEG_LIMIT_A
