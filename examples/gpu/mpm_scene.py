# Copyright (C) 2020-2026 Motphys Technology Co., Ltd. All Rights Reserved.
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Reuse the common flat scene's appearance for the MPM viewers."""

from pathlib import Path
from xml.etree import ElementTree as ET

from motrixsim import msd

FLAT_SCENE = Path(__file__).resolve().parents[1] / "assets" / "common" / "flat_scene.xml"


def load_mpm_world(xml, *, mesh=None, default_skybox=True) -> msd.World:
    """Load the rigid scene before adding MPM settings and deformable bodies."""
    if mesh is None:
        return msd.from_str(xml)

    scene = ET.fromstring(xml)
    flat_scene = ET.parse(FLAT_SCENE).getroot()
    visual = scene.find("visual")
    if visual is None:
        visual = ET.SubElement(scene, "visual")
    visual.append(flat_scene.find("visual/headlight"))
    visual.append(flat_scene.find("visual/rgba"))

    worldbody = scene.find("worldbody")
    if worldbody.find("light") is None:
        worldbody.append(flat_scene.find("worldbody/light"))
    floor = worldbody.find("geom[@name='floor']")
    floor.set("material", "motphys-ground")
    floor.attrib.pop("rgba", None)

    assets = scene.find("asset")
    if assets is None:
        assets = ET.SubElement(scene, "asset")
    if default_skybox and assets.find("texture[@type='skybox']") is None:
        assets.append(flat_scene.find("asset/texture[@type='skybox']"))
    materials = ET.parse(FLAT_SCENE.with_name("materials.xml")).getroot().find("asset")
    ground = materials.find("material[@name='motphys-ground']")
    half_width, half_depth, _ = map(float, floor.get("size").split())
    half_span = max(half_width, half_depth)
    if half_span > 0:
        # Fit at least one repeat across the longer edge of a finite floor.
        repeat = max(float(ground.get("texrepeat").split()[0]), 0.5 / half_span)
        ground.set("texrepeat", f"{repeat:g} {repeat:g}")
    assets.extend(materials)

    world = msd.from_str(ET.tostring(scene, encoding="unicode"), file_path=str(FLAT_SCENE))
    mesh.configure(world)
    return world
