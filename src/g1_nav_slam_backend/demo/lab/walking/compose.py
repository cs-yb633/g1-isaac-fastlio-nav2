"""Keep the furnished lab geometry intact and append the G1 model."""

import os
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco as mj
import numpy as np

G = (
    Path(os.environ["WBC_ROOT"])
    / "upstream/decoupled_wbc/sim2mujoco/resources/robots/g1"
)
L = Path(os.environ["LAB_XML"])
# Keep the scene portable. The separate meshes bundle belongs to the G1 model.
if not Path("meshes").exists():
    Path("meshes").symlink_to((G / "meshes").resolve(), target_is_directory=True)
lab = ET.parse(L).getroot()
robot = ET.parse(G / "g1_gear_wbc.xml").getroot()
lab.find("compiler").set("meshdir", "meshes")
lab.append(robot.find("default"))
lab.append(ET.Element("option", timestep="0.005"))
ET.SubElement(lab.find("option"), "flag", nativeccd="disable")
lab.find("asset").extend(robot.find("asset"))
body = robot.find("worldbody").find("body")
body.set("pos", "5.7341 1.9369642 0.793")
for g in body.iter("geom"):
    g.set("group", "3" if g.get("contype") == "0" else "4")
lab.find("worldbody").append(body)
for item in ("actuator", "sensor"):
    lab.append(robot.find(item))
out = sys.argv[1] if len(sys.argv) > 1 else "scene.xml"
ET.ElementTree(lab).write(out)
m = mj.MjModel.from_xml_path(out)
d = mj.MjData(m)
mj.mj_forward(m, d)
print(
    m.nq,
    m.nv,
    m.ngeom,
    m.nbody,
    m.nu,
    np.bincount(m.geom_group),
    m.body("pelvis").id,
    m.body("torso_link").id,
)
