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

"""Regression checks for the three-screw joint bench example without opening a viewer."""

import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import motrixsim as mx

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "examples"))

from physics import screw_joint  # noqa: E402

_LFS_POINTER_PREFIX = b"version https://git-lfs.github.com/spec/v1"


def _is_lfs_pointer(path: Path) -> bool:
    if not path.is_file():
        return False
    with path.open("rb") as f:
        return f.read(len(_LFS_POINTER_PREFIX)) == _LFS_POINTER_PREFIX


def _mesh_asset_name(mesh: ET.Element) -> str:
    return mesh.get("name") or Path(mesh.get("file") or "").stem


def _unsmudged_lfs_meshes(scene_path: Path) -> set[str]:
    """Return mesh asset names whose files are unsmudged Git LFS pointers."""
    root = ET.fromstring(scene_path.read_text(encoding="utf-8"))
    compiler = root.find("compiler")
    meshdir = compiler.get("meshdir", "") if compiler is not None else ""
    base_dir = scene_path.parent / meshdir if meshdir else scene_path.parent
    asset = root.find("asset")
    if asset is None:
        return set()
    return {
        _mesh_asset_name(mesh)
        for mesh in asset.findall("mesh")
        if (mesh_file := mesh.get("file")) and _is_lfs_pointer(base_dir / mesh_file)
    }


def _strip_visual_meshes(scene_path: Path, mesh_names: set[str], dst_path: Path) -> Path:
    """Write a copy of scene_path with the named visual-only meshes removed.

    `test:motrixsim-docs` runs with `GIT_LFS_SKIP_SMUDGE=1`, so newly added
    LFS-tracked `.glb` meshes remain text pointers in CI. In `screw_assembly/scene.xml`,
    every mesh geom is visual-only (`contype="0" conaffinity="0"`) while all contacts
    and inertias come from analytical primitives and explicit `<inertial>` tags, so
    removing those meshes preserves the exact physics simulation.
    """
    root = ET.fromstring(scene_path.read_text(encoding="utf-8"))
    for parent in root.iter():
        for geom in list(parent.findall("geom")):
            if geom.get("mesh") in mesh_names:
                assert geom.get("contype") == "0" and geom.get("conaffinity") == "0", (
                    f"Mesh geom {geom.get('name')!r} participates in collision and cannot be stripped"
                )
                parent.remove(geom)
    asset = root.find("asset")
    if asset is not None:
        for mesh in list(asset.findall("mesh")):
            if _mesh_asset_name(mesh) in mesh_names:
                asset.remove(mesh)
    dst_path.write_text(ET.tostring(root, encoding="unicode"), encoding="utf-8")
    return dst_path


def test_screw_specs_from_msd():
    world = mx.msd.from_file(str(screw_joint.SCENE_PATH))
    specs = screw_joint.load_screw_specs(world)

    assert set(specs) == {"a_bolt_screw", "b_steel_screw", "b_brass_screw"}
    assert math.isclose(specs["a_bolt_screw"].lead_mm, 3.0, rel_tol=1e-4)
    assert math.isclose(specs["b_steel_screw"].lead_mm, 1.5, rel_tol=1e-4)
    assert math.isclose(specs["b_brass_screw"].lead_mm, 12.0, rel_tol=1e-4)

    assert specs["a_bolt_screw"].is_self_locking
    assert specs["b_steel_screw"].is_self_locking
    assert not specs["b_brass_screw"].is_self_locking


def test_strip_visual_meshes_builds_without_glb_assets(tmp_path):
    root = ET.fromstring(screw_joint.SCENE_PATH.read_text(encoding="utf-8"))
    asset = root.find("asset")
    all_meshes = {_mesh_asset_name(mesh) for mesh in asset.findall("mesh")} if asset is not None else set()
    assert all_meshes

    stripped_scene = _strip_visual_meshes(screw_joint.SCENE_PATH, all_meshes, tmp_path / "scene.xml")
    stripped_world = mx.msd.from_file(str(stripped_scene))
    assert screw_joint.load_screw_specs(stripped_world) == screw_joint.load_screw_specs(
        mx.msd.from_file(str(screw_joint.SCENE_PATH))
    )
    model = stripped_world.build()
    assert model.num_joints == 4


def test_screw_compare_headless(tmp_path, monkeypatch):
    unsmudged = _unsmudged_lfs_meshes(screw_joint.SCENE_PATH)
    if unsmudged:
        stripped_scene = _strip_visual_meshes(screw_joint.SCENE_PATH, unsmudged, tmp_path / "scene.xml")
        monkeypatch.setattr(screw_joint, "SCENE_PATH", stripped_scene)

    metrics = screw_joint.run_headless()

    # Same angular velocity drives 1.5 mm/rev steel nut and 12 mm/rev brass nut at a 1:8 axial speed ratio.
    assert math.isclose(metrics["feed_ratio"], 8.0, rel_tol=0.02)

    # Station A bolt compresses the compliant washer and retains preload after torque release.
    assert metrics["washer_compression_mm"] > 0.35
    assert metrics["bolt_contact_force_n"] > 5.0
    assert abs(metrics["bolt_omega_end"]) < 1e-3

    # Station B fine steel nut stays locked under gravity, while four-start brass nut backdrives past -50 mm.
    assert abs(metrics["steel_drift_mm"]) < 1e-3
    assert metrics["brass_drop_mm"] < -15.0
    assert metrics["brass_z_end_mm"] <= -50.0

    # Kinematic rigid coupling s = h * q holds across all three screws.
    assert metrics["max_coupling_err_m"] < 1e-6
