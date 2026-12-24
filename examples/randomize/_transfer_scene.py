# Copyright (C) 2020-2026 Motphys Technology Co., Ltd. All Rights Reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
# ==============================================================================

"""UR5e transfer bench. Retain UR5e link inertias and fix the five non-test axes."""

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

UR = Path(__file__).resolve().parents[1] / "assets/gripper_tactile_grasp"

DT = 0.005
GOAL = math.pi / 2
JOINT = "shoulder_pan_joint"
# The tool points down. Its translation is the wrist flange plus 139 mm.
ANGLES = [-1.15, 1.65, -math.pi / 2 - 0.50, -math.pi / 2, 0.0]
TOOL_LENGTH = 0.239


def vec(a):
    return " ".join(f"{n:.10g}" for n in a)


def geom(parent, shape, pos, size, color, **kw):
    return ET.SubElement(
        parent, "geom", type=shape, pos=vec(pos), size=vec(size), rgba=color + " 1", contype="0", conaffinity="0", **kw
    )


def build():
    # Reuse the arm from the tactile demo. The workpiece is bolted to the wrist,
    # so leave out the gripper, its sensors, tendons and gravity compensation.
    source = ET.parse(UR / "ur5e_2f85.xml")
    root = ET.Element("mujoco", model="UR5e rotary transfer")
    compiler = source.find("compiler")
    compiler.set("meshdir", str(UR / "assets"))
    root.append(compiler)
    ET.SubElement(root, "option", timestep=str(DT))
    ET.SubElement(root, "default").append(source.find("default/default[@class='ur5e']"))
    assets = ET.SubElement(root, "asset")
    assets.extend(source.findall("asset/material[@class='ur5e']"))
    assets.extend(mesh for mesh in source.findall("asset/mesh") if mesh.get("class") != "2f85")
    world = source.find("worldbody")
    root.append(world)
    wrist = world.find(".//body[@name='wrist_3_link']")
    wrist.remove(wrist.find("body[@name='base_mount']"))
    for link in world.iter("body"):
        link.attrib.pop("gravcomp", None)
    ET.SubElement(
        ET.SubElement(root, "actuator"), "position", name="drive", joint=JOINT, kp="70", kv="3", forcerange="-150 150"
    )
    ET.SubElement(ET.SubElement(root, "visual"), "global", fovy="29")
    ET.SubElement(world, "light", type="directional", pos="0 -2 4", dir="0.35 0.35 -1", diffuse=".85 .88 1")
    ET.SubElement(
        world, "light", type="directional", pos="2 1 3", dir="-.5 -.7 -1", diffuse=".35 .38 .40", castshadow="false"
    )
    base = world.find("body")
    body = base.find("body")
    orientation = Rotation.identity()
    position = np.fromstring(body.get("pos"), sep=" ")
    for theta in ANGLES:
        body = body.find("body")
        joint = body.find("joint")
        position += orientation.apply(np.fromstring(body.get("pos"), sep=" "))
        axis = np.fromstring(joint.get("axis", "0 1 0"), sep=" ")
        rotation = Rotation.from_quat(np.fromstring(body.get("quat", "1 0 0 0"), sep=" "), scalar_first=True)
        rotation = rotation * Rotation.from_rotvec(theta * axis)
        body.set("quat", vec(rotation.as_quat(scalar_first=True)))
        body.remove(joint)
        orientation = orientation * rotation
    tcp = position + orientation.apply([0, TOOL_LENGTH, 0])
    radius = np.linalg.norm(tcp[:2])
    yaw = -3 * math.pi / 4 - math.atan2(tcp[1], tcp[0])
    base.set("quat", vec(Rotation.from_euler("z", yaw).as_quat(scalar_first=True)))
    for parent in base.iter("body"):
        for g in list(parent.findall("geom")):
            if g.get("class") != "visual":
                parent.remove(g)
    # The tool and workpiece are fixed to the flange, with explicit mass.
    dark = "0.048 0.068 0.098"
    silver = "0.58 0.67 0.74"
    gold = "1 0.38 0.035"
    tool = ET.SubElement(body, "body", name="fixture")
    geom(tool, "box", [0, 0.123, 0], [0.058, 0.023, 0.097], dark, mass=".34")
    for sign in (-1, 1):
        geom(tool, "box", [0, 0.191, sign * 0.074], [0.032, 0.054, 0.009], silver, mass=".08")
        geom(tool, "box", [0, 0.231, sign * 0.062], [0.033, 0.022, 0.003], dark, mass=".02")
    load = ET.SubElement(tool, "body", name="part", pos=vec([0, TOOL_LENGTH, 0]))
    geom(load, "box", [0, 0, 0], [0.069, 0.052, 0.059], gold, mass="1", name="workpiece")
    # Surface markings, target gauges and trays have no collision response.
    geom(world, "plane", [0, 0, -0.147], [0, 0, 0.01], "0.08 0.10 0.14")
    geom(world, "box", [0, -0.24, -0.074], [1.03, 0.67, 0.07], "0.14 0.19 0.25")
    geom(world, "cylinder", [0, 0, -0.002], [0.16, 0.004], dark)
    for i in range(8):
        a = i * math.pi / 4
        geom(world, "cylinder", [0.134 * math.cos(a), 0.134 * math.sin(a), 0.004], [0.009, 0.006], silver)
    for x in [-0.98, 0.98]:
        geom(world, "box", [x, -0.24, -0.003], [0.012, 0.65, 0.002], silver)
    for i in range(25):
        angle = -3 * math.pi / 4 + GOAL * i / 24
        geom(world, "cylinder", [radius * math.cos(angle), radius * math.sin(angle), -0.002], [0.005, 0.002], silver)
    for sign, color in [(-1, ".11 .52 .92"), (1, ".04 .85 .54")]:
        x = sign * radius / math.sqrt(2)
        y = -radius / math.sqrt(2)
        geom(world, "box", [x, y, 0.012], [0.169, 0.169, 0.016], dark)
        geom(world, "box", [x, y, 0.031], [0.154, 0.154, 0.003], color)
        geom(world, "box", [x, y, 0.042], [0.138, 0.138, 0.008], dark)
        geom(world, "cylinder", [x, y, 0.052], [0.117, 0.002], color)
        geom(world, "cylinder", [x, y, 0.056], [0.103, 0.002], dark)
        for j in range(4):
            a = j * math.pi / 2
            geom(
                world,
                "box",
                [x + 0.126 * math.cos(a), y + 0.126 * math.sin(a), 0.06],
                [0.026, 0.005, 0.002],
                color,
                euler=vec([0, 0, a]),
            )
    return ET.tostring(root, encoding="unicode"), radius
