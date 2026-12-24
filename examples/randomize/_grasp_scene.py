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

"""Build an actuated Franka Panda, with fixed fingertips and one uniform sphere."""

import math
import xml.etree.ElementTree as ET
from functools import lru_cache
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

ARM = Path(__file__).resolve().parents[1] / "assets/franka_emika_panda"
X = 0.42
LAND = 0.54
LIFT = 0.14
Z = 0.13
DROP = 0.1034
R = 0.029
DT = 0.001
GRAY = ".15 .19 .25"
STEEL = ".5 .62 .74"
BLUE = ".06 .48 .93"
GOLD = "1 .32 .04"
WHITE = ".86 .92 1"


def vec(x):
    return " ".join(f"{a:.10g}" for a in x)


@lru_cache
def arm_links():
    links = []
    wrist = ET.parse(ARM / "panda.xml").find("worldbody/body")
    for _ in range(8):
        wrist = wrist.find("body")
        links.append(
            (
                np.fromstring(wrist.get("pos", "0 0 0"), sep=" "),
                Rotation.from_quat(np.fromstring(wrist.get("quat", "1 0 0 0"), sep=" "), scalar_first=True).as_matrix(),
            )
        )

    return links


def hand_pose(angles):
    p = np.zeros(3)
    mat = np.eye(3)
    for a, (t, r) in zip([*angles, 0], arm_links(), strict=True):
        p += mat @ t
        mat = mat @ r @ Rotation.from_rotvec([0, 0, a]).as_matrix()
    return p, mat


def path(targets):
    """Solve the planar Panda joints for (pinch x, pinch z, wrist pitch)."""

    def residual(u, target, z, pitch):
        p, mat = hand_pose([0, u[0], 0, u[1], 0, u[2], math.pi / 4])
        pinch = p + DROP * mat[:, 2]
        return [pinch[0] - target, pinch[2] - z, u[0] - u[1] - u[2] - pitch]

    out = []
    x = [0.35, -2.2, 2.55]
    for target in targets:
        result = least_squares(residual, x, args=tuple(target))
        if np.linalg.norm(result.fun) > 1e-6:
            raise ValueError(f"Unreachable grasp pose: {target}")
        x = result.x
        out.append([0, x[0], 0, x[1], 0, x[2], math.pi / 4])
    return np.array(out)


def geom(body, typ, pos, size, color, collision=False, **kw):
    if not collision:
        kw.update(contype="0", conaffinity="0")
    return ET.SubElement(body, "geom", type=typ, pos=vec(pos), size=vec(size), rgba=color + " 1", **kw)


def build(visual=True):
    root = ET.parse(ARM / "panda.xml").getroot()
    root.find("compiler").set("meshdir", str(ARM / "assets"))
    root.find("option").attrib = dict(timestep=str(DT), iterations="50")
    for tag in ("tendon", "equality", "actuator"):
        root.remove(root.find(tag))
    cls = root.find("default/default")
    cls.remove(cls.find("material"))
    act = ET.SubElement(root, "actuator")
    world = root.find("worldbody")
    world.remove(world.find("light"))
    ET.SubElement(ET.SubElement(root, "visual"), "global", fovy="28")
    for mesh in list(root.find("asset").findall("mesh")):
        if not visual or mesh.get("name"):
            root.find("asset").remove(mesh)
    for b in world.iter("body"):
        for g in list(b.findall("geom")):
            if not visual or g.get("class") != "visual":
                b.remove(g)
    for i in range(1, 8):
        ET.SubElement(
            act,
            "position",
            joint=f"joint{i}",
            kp="24000" if i <= 4 else "5500",
            kv="450" if i <= 4 else "65",
            forcerange="-87 87" if i <= 4 else "-12 12",
        )
    for i, side in enumerate(["left", "right"], 1):
        finger = world.find(f".//body[@name='{side}_finger']")
        finger.find("joint").set("armature", ".02")
        ET.SubElement(act, "position", joint=f"finger_joint{i}", kp="1800", kv="20", forcerange="-14 14")
        # Fixed contact surface coinciding with the original finger_1 visual mesh.
        contact = geom(
            finger,
            "box",
            [0, 0.005, 0.045],
            [0.0085, 0.005, 0.0085],
            GRAY,
            True,
            name=f"rubber{i}",
            condim="6",
            priority="2",
            solref=".004 1",
            friction="1 0 0",
        )
        contact.set("rgba", "0 0 0 0")
    # The part has six free DOFs. Its only loads are gravity and contacts.
    part = ET.SubElement(world, "body", name="part", pos=vec([X, 0, Z + 0.0001]))
    ET.SubElement(part, "freejoint")
    mass = 0.106
    inertia = 0.4 * mass * R**2
    ET.SubElement(part, "inertial", pos="0 0 0", mass=str(mass), diaginertia=vec([inertia] * 3))
    geom(part, "sphere", [0, 0, 0], [R], GOLD, True, name="piece", conaffinity="3")
    geom(
        world,
        "box",
        [0.46, 0, Z - R - 0.019 - 0.015],
        [0.31, 0.35, 0.019],
        ".14 .20 .28",
        True,
        name="table",
        contype="2",
        conaffinity="0",
        priority="1",
        friction="1 .005 .025",
        condim="6",
    )
    geom(
        world,
        "box",
        [X, 0, Z - R - 0.0075],
        [0.047, 0.055, 0.0075],
        STEEL,
        True,
        contype="2",
        conaffinity="0",
        priority="1",
        friction="1 .005 .025",
        condim="6",
    )
    geom(
        world,
        "box",
        [LAND + 0.060, 0, Z - R - 0.0075],
        [0.120, 0.055, 0.0075],
        ".23 .36 .49",
        True,
        name="landing",
        contype="2",
        conaffinity="0",
        priority="1",
        friction="1.1 .004 .013",
        condim="6",
    )
    if visual:
        decorate(world, part)
    return ET.tostring(root, encoding="unicode")


def decorate(world, part):
    ET.SubElement(world, "light", type="directional", pos="0 -2 5", dir=".24 .33 -1")
    # Workcell, locating marks and tool details are visual only.
    geom(world, "box", [0, 0, -0.075], [4, 4, 0.045], ".095 .135 .2")
    geom(world, "box", [0, 0, -0.015], [0.13, 0.13, 0.015], GRAY)
    desk = Z - R - 0.015
    geom(world, "box", [0.46, 0, (desk - 0.068) / 2], [0.304, 0.344, (desk - 0.008) / 2], GRAY)
    for x in [0.18, 0.74]:
        for y in [-0.32, 0.32]:
            geom(world, "cylinder", [x, y, desk], [0.009, 0.001], STEEL)
            geom(world, "cylinder", [x, y, desk + 0.001], [0.004, 0.0005], GRAY)
    for x in (0.16, 0.76):
        geom(world, "box", [x, 0, desk], [0.002, 0.35, 0.0003], BLUE)
    for y in (-0.09, 0.09):
        geom(world, "box", [X + 0.03, y, desk], [0.14, 0.001, 0.0002], STEEL)
        for x in [-0.11, 0.17]:
            geom(world, "box", [X + x, 0.84 * y, desk], [0.001, 0.015, 0.0003], STEEL)
    geom(world, "box", [-1, 0, 0.5], [0.025, 3, 1], ".075 .126 .19")
    geom(world, "box", [0, 1.2, 0.5], [3, 0.025, 1], ".075 .126 .19")
    for y in (-0.042, 0.042):
        geom(world, "box", [LAND, y, Z - R], [0.001, 0.012, 0.0003], WHITE)
        for k in range(1, 13):
            geom(world, "box", [LAND + 0.01 * k, y, Z - R], [0.0006, 0.006 if k % 5 else 0.010, 0.0003], STEEL)
    # Visual markings make rotation visible without changing mass or contact geometry.
    geom(part, "cylinder", [0, 0, 0], [R + 0.0003, 0.0015], ".02 .20 .34")
    geom(part, "cylinder", [0, 0, 0], [R + 0.0004, 0.0014], WHITE, euler="1.5707963 0 0")
    geom(part, "cylinder", [R - 0.0002, 0, 0], [0.009, 0.0005], ".025 .08 .14", euler="0 1.5707963 0")
    geom(part, "cylinder", [R + 0.0004, 0, 0], [0.0057, 0.0004], WHITE, euler="0 1.5707963 0")
    geom(part, "cylinder", [0, 0, R], [0.005, 0.0006], ".08 .89 .86")
    geom(part, "cylinder", [0, 0, -R], [0.005, 0.0006], ".02 .12 .22")
