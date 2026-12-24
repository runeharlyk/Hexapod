"""Write `model_main_board.xml`, the new robot in MuJoCo, from the URDF its CAD exports.

The CAD is kept outside this repository (cad/urdf/hexapod.urdf of the main-board record), so the model is a copy: its
masses, joints and collision shapes, without the drawings. The feet, motors, sensors, names and contact rules are
build_model.py's, as HexapodSim wants them.

Run:  python -m src.resources.import_main_board_model <path to hexapod.urdf>
"""
import argparse
import re
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco

from src.resources.build_model import (ARMATURE, CA_FOOT, CA_GROUND, CA_LINK, CT_FOOT, CT_GROUND, CT_LINK, CTRL_LIMIT,
                                       FOOT_FRICTION)

MODEL = Path(__file__).with_name("model_main_board.xml")


def bare(urdf: str) -> str:
    """The URDF without its drawings, and without the sensors' frames, which weigh nothing."""
    robot = ET.fromstring(urdf)
    weightless = {link.get("name") for link in robot.iter("link") if link.find("inertial") is None}
    for element in list(robot):
        child = element.find("child") if element.tag == "joint" else None
        if element.get("name") in weightless or child is not None and child.get("link") in weightless:
            robot.remove(element)
        for drawing in element.findall("visual"):
            element.remove(drawing)
    return ET.tostring(robot, encoding="unicode")


def model(urdf: str) -> str:
    spec = mujoco.MjSpec.from_string(bare(urdf))
    spec.modelname = "hexapod_main_board"
    spec.compiler.degree = False
    spec.option.timestep, spec.option.iterations = 0.002, 10
    spec.option.cone, spec.option.integrator = mujoco.mjtCone.mjCONE_ELLIPTIC, mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.option.disableflags |= mujoco.mjtDisableBit.mjDSBL_EULERDAMP
    base = spec.body("base")
    base.pos = [0, 0, 0.075]
    base.add_freejoint(name="root")
    base.add_site(name="imu", size=[0.005] * 3)
    friction = [float(v) for v in FOOT_FRICTION.split()]
    boxes = 0
    for geom in spec.geoms:
        geom.solref, geom.solimp[:3] = [0.01, 1], [0.9, 0.95, 0.001]
        if geom.type == mujoco.mjtGeom.mjGEOM_CYLINDER:
            geom.name = geom.parent.name.replace("tibia", "foot")
            geom.contype, geom.conaffinity, geom.condim, geom.priority = CT_FOOT, CA_FOOT, 3, 1
            geom.friction = friction
            geom.parent.add_site(name=geom.name, pos=geom.pos, size=[0.005] * 3)
        else:
            geom.name = "chassis" if geom.parent == base and boxes == 0 else f"link_{geom.parent.name}_{boxes}"
            geom.contype, geom.conaffinity = CT_LINK, CA_LINK
            boxes += 1
    for joint in spec.joints:
        if joint.name != "root":
            # The servo's torque and speed are mj_runtime.py's to limit.
            joint.actfrclimited, joint.armature = False, ARMATURE
            motor = spec.add_actuator(name=joint.name, target=joint.name, trntype=mujoco.mjtTrn.mjTRN_JOINT,
                                      ctrllimited=True, ctrlrange=[-CTRL_LIMIT, CTRL_LIMIT])
            motor.gear[0] = 1
    for name, kind in (("imu_quat", mujoco.mjtSensor.mjSENS_FRAMEQUAT), ("imu_gyro", mujoco.mjtSensor.mjSENS_GYRO),
                       ("imu_acc", mujoco.mjtSensor.mjSENS_ACCELEROMETER)):
        spec.add_sensor(name=name, type=kind, objtype=mujoco.mjtObj.mjOBJ_SITE, objname="imu")
    spec.worldbody.add_light(pos=[0, 0, 2], dir=[0, 0, -1], diffuse=[0.8] * 3)
    spec.worldbody.add_geom(name="ground", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[5, 5, 0.1], condim=3,
                            friction=[1.0, 0.02, 0.001], solref=[0.01, 1], solimp=[0.9, 0.95, 0.001, 0.5, 2],
                            contype=CT_GROUND, conaffinity=CA_GROUND)
    spec.compile()
    return re.sub(r"[ \t]+\n", "\n", spec.to_xml())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("urdf", type=Path)
    MODEL.write_text(model(parser.parse_args().urdf.read_text(encoding="utf-8")), encoding="utf-8", newline="\n")
    print(f"wrote {MODEL}")
