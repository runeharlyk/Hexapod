"""Takes the new robot's drawn model over into the app (static/main-board) from a full URDF with its meshes:
  uv run --no-project python scripts/take_robot_model.py <directory of hexapod.urdf>

What the 3D view needs stays: the links that show something, their joints and the meshes they name. The legs are put in
the order motion.ts's urdfJointOrder hands the angles out in, and the body gets the place in the model that it has in
model.xacro: turned half a turn about z (src/lib/model-frame.ts), its origin above the model's by the first robot's
stance height, on which the scene is founded (src/lib/animation/handles.ts).
"""
import argparse
import shutil
from pathlib import Path
from xml.etree import ElementTree as ET

NAME = "main-board"
LEGS = [3, 0, 4, 1, 5, 2]
BODY_HEIGHT_M = 0.066
OUT = Path(__file__).parents[1] / "static" / NAME


def kept(element, *tags):
    copy = ET.Element(element.tag, element.attrib)
    copy.extend(child for child in element if child.tag in tags)
    return copy


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("source", type=Path)
    source = parser.parse_args().source
    robot = ET.parse(source / "hexapod.urdf").getroot()

    links = {link.get("name"): kept(link, "visual") for link in robot.iter("link") if link.find("visual") is not None}
    joints = {joint.get("name"): kept(joint, "origin", "parent", "child", "axis", "limit") for joint in robot.iter("joint")}
    names = [f"{part}_{leg}" for leg in LEGS for part in ("coxa", "femur", "tibia")]
    assert set(links) == {"base", *names}, "other links than a base and six legs"

    model = ET.Element("robot", name=NAME)
    model.extend(material for material in robot.findall("material"))
    model.append(ET.Element("link", name="model"))
    model.extend(links[name] for name in ["base", *names])
    turn = ET.SubElement(model, "joint", name="body", type="fixed")
    ET.SubElement(turn, "origin", xyz=f"0 0 {BODY_HEIGHT_M}", rpy="0 0 3.14159265")
    ET.SubElement(turn, "parent", link="model")
    ET.SubElement(turn, "child", link="base")
    model.extend(joints[name] for name in names)

    OUT.mkdir(parents=True, exist_ok=True)
    for old in OUT.iterdir():
        old.unlink()
    for mesh in model.iter("mesh"):
        file = Path(mesh.get("filename")).name
        shutil.copyfile(source / "meshes" / file, OUT / file)
        mesh.set("filename", f"package://{NAME}/{file}")
    ET.indent(model, "  ")
    (OUT / "model.urdf").write_text(ET.tostring(model, encoding="unicode") + "\n", encoding="utf-8", newline="\n")


if __name__ == "__main__":
    main()
