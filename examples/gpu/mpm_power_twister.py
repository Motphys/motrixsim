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

"""Power Twister studio — nine elastic MPM bars on four test benches.

Posed Unitree G1 hands press the bars on rubber-lined oak cradles.
The viewer loops every 13.4 seconds. The camera follows each press, pulls
back for an overview, then returns to the first bench.

  1. Equal force bends the soft blue, medium silver and stiff gold bars.
  2. The soft blue bar presses across a medium silver bar.
  3. The stiff gold bar presses across a medium silver bar.
  4. The soft blue bar presses across a stiff gold bar.

Blue and gold use fixed corotated elasticity. Silver uses stable Neo-Hookean
elasticity. Run with --describe for the moduli and full scene layout.
"""

from __future__ import annotations

import argparse
import json
import sys
import xml.etree.ElementTree as ET
from collections.abc import Sequence
from contextlib import redirect_stdout
from dataclasses import asdict, dataclass
from pathlib import Path
from time import perf_counter, sleep
from typing import NamedTuple
from xml.sax.saxutils import quoteattr

import numpy as np
import warp as wp
from scipy.spatial.transform import Rotation

from motrixsim import msd

# The GPU imports initialize Warp. Keep its banner out of the JSON stream.
with redirect_stdout(sys.stderr):
    from motrixsim.gpu.data import SceneData
    from motrixsim.gpu.mpm import MpmLocalRange
    from motrixsim.gpu.mpm.constitutive import MPM_STATUS_FAILURE_MASK
    from motrixsim.gpu.mpm.surface.bind import bind_gpu, make_particle_buckets
    from motrixsim.gpu.mpm.surface.normals import compute_vertex_normals
    from motrixsim.gpu.mpm.surface.skin import skin_kernel
    from motrixsim.gpu.mpm.types import MPM_CONTACT_STATUS_FAILURE_MASK
    from motrixsim.gpu.particle import ParticleRange
    from motrixsim.gpu.render import DeformableGeometryFrame, DeformableGeometryGroup
    from motrixsim.gpu.simulator.sim_model import SceneModel

if __package__:
    from ._mpm_points import add_material_points, coupling_method
else:
    from _mpm_points import add_material_points, coupling_method


LENGTH = 0.56
PHYSICS_RADIUS = 0.022
GRID_SPACING = 0.015
PARTICLE_SPACING = GRID_SPACING / 2
BIND_K = 8

BAR_TIERS = {
    "soft": msd.ConstitutiveModel.fixed_corotated(youngs_modulus=1.57e5, poisson_ratio=0.35),
    "medium": msd.ConstitutiveModel.stable_neo_hookean(youngs_modulus=4.396e5, poisson_ratio=0.38),
    "stiff": msd.ConstitutiveModel.fixed_corotated(youngs_modulus=1.099e6, poisson_ratio=0.30),
}

# In draw order, with (rgba, metallic, roughness, reflectance) for each surface.
_MATERIALS = {
    "pt_handle": ("0.09 0.10 0.12 1", 0.0, 0.78, 0.06),
    "pt_shaft": ("0.88 0.90 0.94 1", 0.95, 0.16, 0.6),
    "pt_coil_soft": ("0.20 0.56 0.96 1", 0.86, 0.24, 0.55),
    "pt_coil_medium": ("0.86 0.89 0.93 1", 0.93, 0.19, 0.6),
    "pt_coil_stiff": ("0.93 0.67 0.22 1", 0.88, 0.22, 0.55),
}


def power_twister_materials_xml() -> str:
    """Return the material elements to insert inside the scene's <asset>."""
    return "\n".join(
        f'<material name="{name}" rgba="{rgba}" metallic="{metallic}" '
        f'roughness="{roughness}" reflectance="{reflectance}"/>'
        for name, (rgba, metallic, roughness, reflectance) in _MATERIALS.items()
    )


def configure_power_twister_render(world, total_vertices: int, total_indices: int) -> None:
    """Reserve one shared frame and a default draw item for each material."""
    config = msd.DeformableRenderConfig()
    config.vertex_capacity = total_vertices
    config.index_capacity = total_indices
    surfaces = []
    for name in _MATERIALS:
        surface = msd.DeformableSurfaceSpec()
        surface.name = name
        surface.material = name
        surfaces.append(surface)
    config.surfaces = surfaces
    world.visual.deformable_render = config


class PowerTwisterMesh(NamedTuple):
    """Local vertices, triangle indices and face row numbers for each material part."""

    vertices: np.ndarray
    faces: np.ndarray
    parts: dict[str, np.ndarray]


def _profile() -> tuple[np.ndarray, np.ndarray]:
    """Symmetric axial profile in millimetres, from left end cap to right end cap."""
    # Sample both crests and troughs. Leave 1 mm to roll the last groove into the shaft.
    t = np.linspace(0, 1, 25 * 6 + 1)
    coil_x = 114 * (2 * t - 1)
    # Keep the 28.9 mm crest just inside the 29.3 mm contact tube so
    # opposing windings clear each other under compression and rebound.
    coil_r = 21 + 4.1 * np.sin(np.pi * t) ** 2 - 3.8 * np.cos(2 * np.pi * 25 * t)
    # Extra shaft rings let the smooth section follow bending between the coil and guard.
    # Sample the flanks too, so adjacent slopes don't cancel in the smooth grip normals.
    grip = [(199 + 5.5 * i, 20.15 - 0.55 * np.cos(i * np.pi / 2)) for i in range(13)]
    end = np.array(
        [
            *((x, 15.5) for x in (115, 117, 133, 150, 167, 185)),
            (186, 20),
            (187.5, 24),
            (189, 25),
            (192, 25),
            (194, 22),
            (196, 20),
            *grip,
            (266, 20),
            (268, 21.5),
            (271, 22),
            (276, 22),
            (279, 20.5),
            (280, 18),
        ]
    )
    x, r = end.T
    return np.r_[-x[::-1], coil_x, x], np.r_[r[::-1], coil_r, r]


def build_power_twister_mesh(length: float = LENGTH, radial_segments: int = 28) -> PowerTwisterMesh:
    """Revolve the profile about X, sharing rings across material boundaries."""
    if not np.isfinite(length) or length <= 0 or radial_segments < 3:
        raise ValueError("Expected a positive length and at least three radial segments")
    x, radius = _profile()
    n = radial_segments
    theta = np.arange(n) * (2 * np.pi / n)
    rings = np.empty((len(x), n, 3), dtype=np.float32)
    rings[:, :, 0] = x[:, None] * (length / (2 * x[-1]))
    rings[:, :, 1] = radius[:, None] * np.cos(theta) / 1000
    rings[:, :, 2] = radius[:, None] * np.sin(theta) / 1000
    poles = np.array([[-length / 2, 0, 0], [length / 2, 0, 0]], dtype=np.float32)
    vertices = np.vstack((rings.reshape(-1, 3), poles))

    # Increasing angle crossed with increasing X points radially outwards.
    ids = np.arange(len(x) * n, dtype=np.int32).reshape(-1, n)
    a = ids[:-1].ravel()
    b = np.roll(ids[:-1], -1, axis=1).ravel()
    sides = np.column_stack((a, b, b + n, a, b + n, a + n)).reshape(-1, 3)
    left = np.column_stack((np.full(n, ids.size), np.roll(ids[0], -1), ids[0]))
    right = np.column_stack((np.full(n, ids.size + 1), ids[-1], np.roll(ids[-1], -1)))
    faces = np.vstack((sides, left, right)).astype(np.int32)

    # Assign whole strips using the unscaled profile. Both cap fans belong to the grips.
    axial = np.repeat(np.abs((x[1:] + x[:-1]) / 2), 2 * n)
    axial = np.r_[axial, np.full(2 * n, x[-1])]
    parts = {
        "handle": np.flatnonzero(axial >= 185),
        "shaft": np.flatnonzero((axial >= 115) & (axial < 185)),
        "coil": np.flatnonzero(axial < 115),
    }
    return PowerTwisterMesh(vertices, faces, parts)


def place_power_twister(points: np.ndarray, center=(0.0, 0.0, 0.0), yaw_rad: float = 0.0) -> np.ndarray:
    """Rotate local particles or vertices about +Z, then translate to the bar center."""
    c, s = np.cos(yaw_rad), np.sin(yaw_rad)
    rotation = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], dtype=np.float32)
    return points @ rotation.T + np.asarray(center, dtype=np.float32)


def _axial_count(length: float, particle_spacing: float) -> int:
    if not 0 < particle_spacing <= length or not np.isfinite(length):
        raise ValueError("Expected a finite length and particle spacing in (0, length]")
    return round(length / particle_spacing)


def sample_power_twister_particles(
    length: float = LENGTH, particle_spacing: float = PARTICLE_SPACING, *, center=(0.0, 0.0, 0.0), yaw_rad: float = 0.0
) -> np.ndarray:
    """Sample a centered, solid cylinder in axial order, one equal-sized disk per X."""
    nx = _axial_count(length, particle_spacing)
    nr = max(1, round(2 * PHYSICS_RADIUS / particle_spacing))
    x = (np.arange(nx) - (nx - 1) / 2) * particle_spacing
    transverse = (np.arange(nr) - (nr - 1) / 2) * particle_spacing
    y, z = np.meshgrid(transverse, transverse)
    inside = y**2 + z**2 <= PHYSICS_RADIUS**2
    points = np.empty((nx, inside.sum(), 3), dtype=np.float32)
    points[:, :, 0] = x[:, None]
    points[:, :, 1] = y[inside]
    points[:, :, 2] = z[inside]
    return place_power_twister(points.reshape(-1, 3), center, yaw_rad)


@dataclass(frozen=True)
class BarSpec:
    """Placement and particle range from the corresponding model.low.mpm binding."""

    name: str
    tier: str
    center: tuple[float, float, float]
    yaw_rad: float
    particles: MpmLocalRange | ParticleRange


def _group_faces(mesh: PowerTwisterMesh, bars: Sequence[BarSpec]):
    """Pack triangles by surface while leaving vertex rows in bar order."""
    chunks = {name: [] for name in _MATERIALS}
    for i, bar in enumerate(bars):
        for part, rows in mesh.parts.items():
            surface = f"pt_coil_{bar.tier}" if part == "coil" else f"pt_{part}"
            chunks[surface].append(mesh.faces[rows] + i * len(mesh.vertices))
    groups = []
    indices = []
    offset = 0
    for name, blocks in chunks.items():
        if blocks:
            count = sum(block.size for block in blocks)
            groups.append(DeformableGeometryGroup(name, offset, count))
            indices.extend(blocks)
            offset += count
    return np.concatenate(indices).ravel().astype(np.uint32), groups


class PowerTwisterSkinSet:
    """Bind each bar in isolation, then skin and render all bars together in world 0."""

    def __init__(
        self,
        model: SceneModel,
        bars: Sequence[BarSpec],
        *,
        length: float = LENGTH,
        particle_spacing: float = PARTICLE_SPACING,
    ):
        self.bars = tuple(bars)
        if not bars or len({bar.name for bar in bars}) != len(bars):
            raise ValueError("Expected at least one bar and unique bar names")
        available = {(b.particles.start, b.particles.end) for b in model.low.mpm.bindings}
        # The skin kernel addresses positions and deformation gradients with the same ID.
        # Compiled MPM ranges are local, so check their alignment with the particle domain.
        global_ids = model.low.mpm.global_particle_ids.numpy()
        mesh = build_power_twister_mesh(length)
        self.vertices_per_bar = len(mesh.vertices)
        self.vertex_count = self.vertices_per_bar * len(bars)
        self.rest_particles = model.low.particle.initial_position
        rest_host = model.low.particle.initial_position_host
        radius = 3 * particle_spacing
        self._axial_t = np.linspace(0, 1, _axial_count(length, particle_spacing))
        vertices = []
        indices = []
        self.bind_w = wp.empty(self.vertex_count * BIND_K, dtype=wp.float32)
        for i, bar in enumerate(bars):
            if bar.tier not in BAR_TIERS:
                raise ValueError(f"Unknown elastic tier {bar.tier!r}")
            start, end = int(bar.particles.start), bar.particles.end
            if (start, end) not in available or not bar.particles.count:
                raise ValueError(f"{bar.name} requires its own nonempty MPM binding")
            available.remove((start, end))
            if not np.array_equal(global_ids[start:end], np.arange(start, end)):
                raise ValueError(f"{bar.name} requires matching particle and MPM indices")
            if bar.particles.count % len(self._axial_t):
                raise ValueError(f"{bar.name} particle count does not match the axial lattice")
            placed = place_power_twister(mesh.vertices, bar.center, bar.yaw_rad)
            vertices.append(placed)
            # Buckets and KNN both use local IDs, even where two bars touch.
            stride = self.vertices_per_bar * BIND_K
            local_idx, _ = bind_gpu(
                placed,
                self.rest_particles[start:end],
                K=BIND_K,
                radius=radius,
                buckets=make_particle_buckets(rest_host[start:end], radius, cell_scale=1.0),
                out_w=self.bind_w[i * stride : (i + 1) * stride],
            )
            idx = local_idx.numpy()
            idx[idx >= 0] += start
            indices.append(idx)

        self.rest_vertices = wp.array(np.concatenate(vertices), dtype=wp.vec3)
        self.bind_idx = wp.array(np.concatenate(indices), dtype=wp.int32)
        self.indices, self.groups = _group_faces(mesh, bars)
        self.faces = wp.array(self.indices.astype(np.int32), dtype=wp.int32)
        self.skinned_positions = wp.empty(self.vertex_count, dtype=wp.vec3)
        self.normals = wp.empty(self.vertex_count, dtype=wp.vec3)
        self._normal_acc = [wp.empty(self.vertex_count, dtype=wp.float32) for _ in range(3)]
        # There are no cuts. Both read-only vertex masks can share the zero buffer.
        self._particle_sides = wp.zeros(len(self.rest_particles), dtype=wp.int32)
        self._vertex_sides = wp.zeros(self.vertex_count, dtype=wp.int32)
        self._empty_int = wp.empty(0, dtype=wp.int32)
        self._empty_vec3 = wp.empty(0, dtype=wp.vec3)

    def update(self, data: SceneData) -> DeformableGeometryFrame:
        """Run the two GPU passes and publish packed renderer inputs after the step."""
        wp.launch(
            skin_kernel,
            self.vertex_count,
            inputs=[
                self.skinned_positions,
                self.rest_vertices,
                self.bind_idx,
                self.bind_w,
                data.low.domains["particle"].position[0],
                self.rest_particles,
                data.low.domains["mpm"].deformation_gradient[0],
                self._particle_sides,
                self._vertex_sides,
                self._vertex_sides,
                0,
                self.vertex_count,
                BIND_K,
            ],
        )
        compute_vertex_normals(
            self.rest_vertices,
            self.skinned_positions,
            self.faces,
            self._vertex_sides,
            self.vertex_count,
            self.indices.size // 3,
            self._empty_int,
            self._empty_vec3,
            self._empty_vec3,
            0,
            *self._normal_acc,
            self.normals,
        )
        frame = DeformableGeometryFrame(
            self.skinned_positions.numpy().ravel(), self.normals.numpy().ravel(), self.indices, self.groups
        )
        data.render_deformable_geometry = frame
        return frame

    def bar_centerline_metrics(self, data: SceneData) -> dict[str, dict[str, float]]:
        """Signed midpoint travel and maximum absolute Z deviation from the end chord, in metres."""
        positions = data.low.domains["particle"].position[0].numpy()
        metrics = {}
        t = self._axial_t
        for bar in self.bars:
            # The sampler stores complete transverse disks contiguously, even after yaw.
            z = positions[bar.particles.start : bar.particles.end, 2].reshape(len(t), -1).mean(axis=1, dtype=np.float64)
            chord = z[0] + t * (z[-1] - z[0])
            metrics[bar.name] = {
                "midpoint_displacement_z": float(np.interp(0.5, t, z) - bar.center[2]),
                "max_deflection_z": float(np.max(np.abs(z - chord))),
            }
        return metrics


# Keep the Bessel points on grid columns. Each lane has the same sub-cell phase.
SUPPORT_X = 0.155
GRID = SUPPORT_X / 4
STATION_STEP = 21 * GRID
STATION_X = -STATION_STEP
SPACING = 0.012
DENSITY = 915.0
TIMESTEP = 0.00308
MAX_SUBSTEP_DT = 0.000386
SETTLE = 0.35
FULL_LOAD = 0.80
RELEASE = 1.10
UNLOADED = 2.02
FRAME_STEPS = round(1 / (60 * TIMESTEP))
ACT_DURATION = 2.8
CYCLE_STEPS = round((4 * ACT_DURATION + 2.2) / TIMESTEP)
CYCLE_TIME = CYCLE_STEPS * TIMESTEP
# Reduced effective gravity limits self-weight sag of the unsupported upper
# cantilevers. All nine specimens retain the same density and tier moduli.
GRAVITY = 0.25
PRESS_FORCE = 6.8
RETRACT_FORCE = 0.8
PRESS_MASS = 0.08
# Collision envelopes include a few millimetres for the sampled grid contact.
SUPPORT_RADIUS = 0.039
HEAD_RADIUS = 0.055
HEAD_Z = 0.091
DUEL_FORCE = 12.0
CROSS_Z = 0.060
GRIP_Z = 0.073
DECK_Z = 0.03675
GRID_OFFSET = 0.026
SUPPORT_DROP = 0.012
CENTER_Z = 0.28


@dataclass(frozen=True)
class Placement:
    name: str
    tier: str
    center: tuple[float, float, float]
    yaw: float = 0.0


# Tiered decks give a low viewing angle down the workbench without occlusion.
STATION_ONE = tuple(
    Placement(tier, tier, (STATION_X, lane * 6 * GRID, CENTER_Z + lane * 3 * GRID))
    for lane, tier in enumerate(("soft", "medium", "stiff"), -1)
)

# Each duel lists the supported lower bar first, then the transverse bar.
DUELS = (
    ("duel12", 0.0, "medium", "soft"),
    ("duel23", STATION_STEP, "medium", "stiff"),
    ("duel13", 2 * STATION_STEP, "stiff", "soft"),
)
LAST_X = DUELS[-1][1]
TABLE_X = (STATION_X + LAST_X) / 2
TABLE_HALF_LENGTH = (LAST_X - STATION_X) / 2 + 0.42
BARS = STATION_ONE + tuple(
    bar
    for name, x, lower, upper in DUELS
    for bar in (
        Placement(f"{name}_{lower}", lower, (x, 0, CENTER_Z)),
        Placement(f"{name}_{upper}", upper, (x, 0, CENTER_Z + CROSS_Z), np.pi / 2),
    )
)

MESH_DIR = Path(__file__).resolve().parents[1] / "assets" / "g1" / "assets"
G1 = ET.parse(MESH_DIR.parent / "g1_with_hands.xml")
# The optional Menagerie checkout supplies grain. The stand also works in a
# standalone gpu-pkg checkout with just the oak base color.
WOOD = Path(__file__).resolve().parents[2] / "assets/mujoco_menagerie/hello_robot_stretch/assets/wood.png"

STUDIO = """
<visual>
  <headlight ambient=".17 .17 .18" diffuse=".05 .05 .06" specular=".22 .23 .25"/>
  <map envmapintensity="1250"/>
</visual>
"""
LIGHTS = """
<light name="key" directional="true" pos="-1 -1 2" dir=".5 .6 -1" diffuse=".83 .78 .71" castshadow="true"/>
<light name="fill" directional="true" pos="2 -.5 1" dir="-1 .35 -.65" diffuse=".50 .62 .76" castshadow="false"/>
<light name="rim" directional="true" pos="0 1 1" dir="-.22 -1 -.90" diffuse=".82 .93 1" castshadow="true"/>
<light name="strip" directional="true" pos="-1 -2 0.7" dir=".3 1 -.18" diffuse=".38 .44 .54" castshadow="false"/>
"""
FINISHES = """
<material name="floor" rgba=".35 .37 .40 1" roughness=".77"/>
<material name="backdrop" rgba=".465 .485 .53 1" roughness="1"/>
<material name="worktop" rgba=".78 .79 .80 1" roughness=".6" reflectance=".15"/>
<material name="edge" rgba=".60 .635 .67 1" roughness=".56"/>
<material name="rubber" rgba=".115 .13 .15 1" roughness=".88"/>
<material name="porcelain" rgba=".88 .90 .94 1" roughness=".31" metallic=".15"/>
<material name="alloy" rgba=".62 .67 .73 1" roughness=".28" metallic=".68"/>
<material name="carbon" rgba=".15 .18 .22 1" roughness=".4" metallic=".45"/>
"""


def _vec(values):
    return " ".join(map(str, values))


def _arm(side):
    return G1.find(f'.//body[@name="{side}_elbow_link"]')


def _assets():
    meshes = [
        geom.attrib["mesh"] for side in ("left", "right") for geom in _arm(side).iterfind('.//geom[@class="visual"]')
    ]
    oak = '<material name="oak" rgba=".76 .51 .32 1" roughness=".62"/>'
    if WOOD.is_file():
        oak = f"""
        <texture name="grain" type="2d" colorspace="sRGB" file={quoteattr(str(WOOD))}/>
        <material name="oak" rgba=".72 .53 .38 1" roughness=".62" texture="grain"/>
        """
    return FINISHES + oak + "".join(f'<mesh name="{m}" file="{m}.STL"/>' for m in meshes)


def _hand(side, *, upper_tier=None):
    """Freeze the G1 elbow subtree at a palm-down pose relative to the existing slide."""
    sign = 1 if side == "left" else -1
    if upper_tier:
        # The inboard edge follows the steeper tangent of the loaded blue bar.
        # Leave the fingers open enough to clear the collar through rebound.
        soft = upper_tier == "soft"
        height = -0.0249 if soft else -0.0320
        tilt = 0.11 if soft else 0.025
        wrist = Rotation.from_euler("x", sign * tilt) * Rotation.from_matrix([[-1, 0, 0], [0, 0, sign], [0, sign, 0]])
        origin = [0.100, -sign * SUPPORT_X, height]
        curl = (0.90, 1.05)
        thumb = (-0.18 if soft else -0.045, 1.32)
        pitch, yaw = 0.46, sign * 1.1
    else:
        # Local X runs down the fingers, -Y is the left palm normal. The
        # bottom of the palm is ~15 mm below this wrist at the spring crest.
        wrist = Rotation.from_matrix([[0, 0, -1], [-1, 0, 0], [0, 1, 0]])
        origin = [0, 0.110, -0.03685]
        curl = (0.54, 1.27)
        thumb = (-0.49, 1.41)
        pitch, yaw = -1.28, 1.5

    angles = {"wrist_roll": 0.84 if upper_tier else 0.63, "wrist_pitch": pitch, "wrist_yaw": yaw}
    for digit in ("index", "middle"):
        for i, angle in enumerate(curl):
            angles[f"hand_{digit}_{i}"] = -sign * angle
    for i, angle in enumerate(thumb, 1):
        angles[f"hand_thumb_{i}"] = sign * angle

    def transform(body):
        name = body.attrib["name"].removeprefix(f"{side}_").removesuffix("_link")
        axis = np.fromstring(body.find("joint").attrib["axis"], sep=" ")
        return np.fromstring(body.attrib["pos"], sep=" "), Rotation.from_rotvec(axis * angles.get(name, 0))

    # Back-solve the fixed elbow transform from the desired wrist frame.
    elbow = _arm(side)
    chain = []
    body = elbow
    for joint in ("roll", "pitch", "yaw"):
        body = body.find(f'body[@name="{side}_wrist_{joint}_link"]')
        chain.append(transform(body))
    for offset, rotation in reversed(chain):
        wrist = wrist * rotation.inv()
        origin = origin - wrist.apply(offset)

    def visual(body):
        pos, rotation = (origin, wrist) if body is elbow else transform(body)
        node = ET.Element("body", pos=_vec(pos), quat=_vec(np.roll(rotation.as_quat(), 1)))
        for geom in body.findall('geom[@class="visual"]'):
            mesh = geom.attrib["mesh"]
            finish = "porcelain"
            if any(part in mesh for part in ("wrist_pitch", "thumb_0", "thumb_2", "index_1", "middle_1")):
                finish = "carbon"
            elif "wrist_roll" in mesh or "thumb_1" in mesh:
                finish = "alloy"
            ET.SubElement(
                node,
                "geom",
                type="mesh",
                mesh=mesh,
                pos=geom.get("pos", "0 0 0"),
                material=finish,
                contype="0",
                conaffinity="0",
                mass="0",
            )
        node.extend(visual(child) for child in body.findall("body"))
        return node

    return ET.tostring(visual(elbow), encoding="unicode")


def _box(size, pos, material):
    return (
        f'<geom type="box" size="{_vec(size)}" pos="{_vec(pos)}" material="{material}" '
        'contype="0" conaffinity="0" mass="0"/>'
    )


def _table():
    parts = [
        _box((12, 12, 0.01), (0, 0, -0.76), "floor"),
        _box((12, 0.01, 4), (0, 4, 3.25), "backdrop"),
        _box((TABLE_HALF_LENGTH, 0.42, 0.018), (TABLE_X, 0, DECK_Z - 0.018), "worktop"),
        _box((TABLE_HALF_LENGTH - 0.02, 0.40, 0.012), (TABLE_X, 0, DECK_Z - 0.048), "oak"),
    ]
    for side in (-1, 1):
        x = TABLE_X + side * (TABLE_HALF_LENGTH - 0.10)
        for y in (-0.33, 0.33):
            parts.append(_box((0.039, 0.039, (DECK_Z + 0.69) / 2), (x, y, (DECK_Z - 0.81) / 2), "oak"))
    return "".join(parts)


def _supports(x, y, z):
    deck = z - 0.127
    parts = []
    for side in (-1, 1):
        sx = x + side * SUPPORT_X
        rz = z - SUPPORT_DROP - SUPPORT_RADIUS
        parts.extend(
            [
                f'<geom type="capsule" size="{SUPPORT_RADIUS} .034" pos="{sx} {y} {rz}" '
                'quat="1 1 0 0" friction=".18 0 0" rgba="0 0 0 0"/>',
                _box((0.030, 0.046, 0.004), (sx, y, deck + 0.004), "rubber"),
                _box((0.024, 0.041, 0.045), (sx, y, deck + 0.053), "oak"),
                _box((0.017, 0.019, 0.003), (sx, y, z - 0.026), "rubber"),
                _box((0.006, 0.019, 0.002), (sx, y, z - 0.021), "rubber"),
            ]
        )
        for end in (-1, 1):
            sy = y + end * 0.030
            parts.extend(
                [
                    _box((0.024, 0.011, 0.013), (sx, sy, z - 0.016), "oak"),
                    _box((0.024, 0.011, 0.003), (sx, sy, z), "rubber"),
                ]
            )
    return "".join(parts)


def _duel(name, x, upper_tier):
    bed = CENTER_Z - 0.127
    parts = [
        _box((0.30, 0.075, (bed - DECK_Z - 0.016) / 2), (x, 0, (bed + DECK_Z - 0.016) / 2), "edge"),
        _box((0.31, 0.085, 0.008), (x, 0, bed - 0.008), "worktop"),
        _supports(x, 0, CENTER_Z),
        f"""
        <body name="press_{name}" pos="{x} 0 {CENTER_Z + CROSS_Z + GRIP_Z}">
          <joint name="slide_{name}" type="slide" axis="0 0 1" limited="true" range="-.115 0" damping="14"/>
        """,
    ]
    for side, hand in ((-1, "left"), (1, "right")):
        parts.append(
            f'<geom type="capsule" size="{HEAD_RADIUS} .034" pos="0 {side * SUPPORT_X} 0" quat="1 0 1 0" '
            f'mass="{PRESS_MASS / 2}" friction=".18 0 0" rgba="0 0 0 0"/>'
        )
        parts.append(_hand(hand, upper_tier=upper_tier))
    return "".join(parts) + "</body>"


def _lane(bar):
    x, y, z = bar.center
    deck = z - 0.127
    riser = ""
    if deck > DECK_Z + 0.016:
        riser = _box((0.34, 0.083, (deck - DECK_Z - 0.016) / 2), (x, y, (deck + DECK_Z - 0.016) / 2), "edge")
        riser += _box((0.35, 0.083, 0.008), (x, y, deck - 0.008), "worktop")
    return f"""
    {riser}
    {_supports(x, y, z)}
    <body name="press_{bar.name}" pos="{x} {y} {z + HEAD_Z}">
      <joint name="slide_{bar.name}" type="slide" axis="0 0 1" limited="true" range="-.15 0" damping="6"/>
      <geom type="capsule" size="{HEAD_RADIUS} .04" quat="1 1 0 0" mass="{PRESS_MASS}"
            friction=".18 0 0" rgba="0 0 0 0"/>
      {_hand("left")}
    </body>"""


def _particles(bar):
    # Homogenize the wound spring as a thin tube at its crest radius. Keep the
    # axial disk ordering and mass of the solid sampler for the MLS skin.
    points = sample_power_twister_particles(particle_spacing=SPACING)
    radial = points[:, 1:]
    radii = np.linalg.norm(radial, axis=1, keepdims=True)
    if np.any(radii == 0):
        raise ValueError("Tube sampling needs an even number of transverse lattice rows")
    radial *= 0.0293 / radii
    return place_power_twister(points, bar.center, bar.yaw)


@dataclass(frozen=True)
class CameraPose:
    lookat: tuple[float, float, float]
    distance: float
    elevation: float
    azimuth: float


HERO = CameraPose((STATION_X - 0.061, 0, CENTER_Z + 0.01), 1.82, -37, 108)


def _blue_cross(x):
    return CameraPose((x - 0.020, 0, 0.337), 1.14, -20, 64)


CROSS_12 = _blue_cross(DUELS[0][1])
CROSS_23 = CameraPose((DUELS[1][1] + 0.034, 0, 0.318), 1.08, -8, 48)
CROSS_23_HIGH = CameraPose((DUELS[1][1], 0, 0.35), 1.31, -28, 46)
CROSS_13 = _blue_cross(DUELS[2][1])
OVERVIEW = CameraPose((TABLE_X - 0.18, 0, 0.15), 5.05, -36, 55)
# Dip to bar height to reveal the silver bow below the gold. The final glide
# lands on exactly the initial pose with zero velocity and acceleration.
GLIDES = (
    (2.0, 3.10, HERO, CROSS_12),
    (4.8, 5.90, CROSS_12, CROSS_23_HIGH),
    (5.90, 6.60, CROSS_23_HIGH, CROSS_23),
    (6.90, 7.60, CROSS_23, CROSS_23_HIGH),
    (7.60, 8.70, CROSS_23_HIGH, CROSS_13),
    (10.40, 11.70, CROSS_13, OVERVIEW),
    (12.25, CYCLE_TIME, OVERVIEW, HERO),
)
ACT_STILLS = (
    (RELEASE, "act1_equal_force.png"),
    (ACT_DURATION + RELEASE, "act2_cross_12.png"),
    (2 * ACT_DURATION + RELEASE, "act3_cross_23.png"),
    (3 * ACT_DURATION + RELEASE, "act4_cross_13.png"),
    (11.9, "act5_overview.png"),
)


def camera_pose(t):
    """Sample the camera in cycle seconds. Quintic glides join each hold with C² continuity."""
    for start, end, a, b in GLIDES:
        if t <= start:
            return a
        if t < end:
            u = (t - start) / (end - start)
            w = u**3 * (10 + u * (6 * u - 15))

            def blend(x, y):
                return x + w * (y - x)

            return CameraPose(
                tuple(map(blend, a.lookat, b.lookat)),
                blend(a.distance, b.distance),
                blend(a.elevation, b.elevation),
                blend(a.azimuth, b.azimuth),
            )
    return HERO


def build_model(*, grid="sparse", coupler="staggered", capture=False):
    """Build all four stations in one MPM domain, optionally with an offscreen camera."""
    motors = "".join(f'<motor name="load_{b.name}" joint="slide_{b.name}"/>' for b in STATION_ONE)
    motors += "".join(f'<motor name="load_{name}" joint="slide_{name}"/>' for name, *_ in DUELS)
    world = msd.from_str(f"""
    <motrix>
      <compiler meshdir={quoteattr(str(MESH_DIR))}/>
      <option timestep="{TIMESTEP}" gravity="0 0 -{GRAVITY}"/>
      {STUDIO}
      <asset>{_assets()}{power_twister_materials_xml()}</asset>
      <worldbody>
        {LIGHTS}
        {_table()}
        {"".join(_lane(b) for b in STATION_ONE)}
        {"".join(_duel(name, x, upper) for name, x, _, upper in DUELS)}
      </worldbody>
      <actuator>{motors}</actuator>
    </motrix>""")
    world.assets.materials["backdrop"].cast_shadow = False
    camera = world.system_camera
    camera.fovy = 28
    if capture:
        camera.render_target = msd.RenderTarget.Image
        camera.resolution = [2048, 1536]
    world.simulate_option.coupling_method = coupling_method(coupler)
    backend = {"sparse": msd.MpmGridBackend.Sparse, "dense": msd.MpmGridBackend.Dense}[grid]
    lower = (STATION_X - GRID * 12, -GRID * 12, CENTER_Z - 7 * GRID + GRID_OFFSET)
    upper = (LAST_X + GRID * 12, GRID * 12, CENTER_Z + 7 * GRID)
    world.mpm_options = msd.MpmBuildOptions(
        msd.MpmSimulationDomain(lower, upper),
        GRID,
        grid_backend=backend,
        # Size for the swept volume of all nine bars, including rebound.
        sparse_block_capacity=192 if grid == "sparse" else None,
        max_substep_dt=MAX_SUBSTEP_DT,
    )
    for b in BARS:
        add_material_points(
            world,
            b.name,
            _particles(b),
            constitutive=BAR_TIERS[b.tier],
            density=DENSITY,
            volume=SPACING**3,
            friction=0.18,
            priority=2,
        )
    mesh = build_power_twister_mesh()
    configure_power_twister_render(world, len(BARS) * len(mesh.vertices), len(BARS) * mesh.faces.size)
    return SceneModel.from_world(world)


def _ramp(t):
    u = min(1.0, max(0.0, t))
    return u * u * (3 - 2 * u)


def motor_force(t, force=PRESS_FORCE):
    """Common signed motor force in N. Compensate the identical carriage weights."""
    load = _ramp((t - SETTLE) / (FULL_LOAD - SETTLE)) - _ramp((t - RELEASE) / (UNLOADED - RELEASE))
    return PRESS_MASS * GRAVITY + (1 - load) * RETRACT_FORCE - load * force


class Demo:
    """Drive the six presses and skin all nine bars from one simulation clock."""

    def __init__(self, model, *, graph=True):
        self.model = model
        self.data = SceneData(model)
        bars = [
            BarSpec(b.name, b.tier, b.center, b.yaw, binding.particles)
            for b, binding in zip(BARS, model.low.mpm.bindings, strict=True)
        ]
        self.skin = PowerTwisterSkinSet(model, bars, particle_spacing=SPACING)
        self.graph = graph
        self.advance = model.step if graph else model.step_no_capture
        ctrl = self.data.actuator_ctrls
        lanes = len(STATION_ONE)
        self.controls = (ctrl[:, :lanes], *(ctrl[:, i : i + 1] for i in range(lanes, lanes + len(DUELS))))
        self.active_blocks = wp.empty(FRAME_STEPS, dtype=wp.int32)
        self.statuses = wp.empty((FRAME_STEPS, 4), dtype=wp.int32)
        self.positions = wp.empty((FRAME_STEPS, model.low.mpm.particle_count), dtype=wp.vec3)
        self.steps = 0

    def reset(self):
        """Rewind the scene and load schedule while retaining the captured CUDA graph."""
        self.data.reset(self.model)
        self.steps = 0

    def step(self):
        self.steps += 1
        t = self.steps * TIMESTEP
        for i, control in enumerate(self.controls):
            control.fill_(motor_force(t - i * ACT_DURATION, PRESS_FORCE if i == 0 else DUEL_FORCE))
        self.advance(self.data)

    def step_checked(self, count=1):
        """Retain every step's diagnostics on device until the next skinning frame."""
        domains = self.data.low.domains
        mpm = domains["mpm"]
        if not 1 <= count <= FRAME_STEPS:
            raise ValueError("Expected at most one frame of physics steps")
        sources = (domains["coupler"].status, mpm.status, mpm.contact_status, mpm.out_of_grid_status)
        xyz = domains["particle"].position
        for i in range(count):
            self.step()
            for j, value in enumerate(sources):
                wp.copy(self.statuses, value, dest_offset=i * 4 + j)
            wp.copy(self.active_blocks, mpm.active_grid_block_counts, dest_offset=i)
            wp.copy(self.positions, xyz, dest_offset=i * xyz.size)
        bits = np.bitwise_or.reduce(self.statuses.numpy()[:count])
        status = {
            "coupler": int(bits[0]),
            "material": int(bits[1]) & MPM_STATUS_FAILURE_MASK,
            "contact": int(bits[2]) & MPM_CONTACT_STATUS_FAILURE_MASK,
            "out_of_grid": int(bits[3]),
        }
        positions = self.positions.numpy()[:count]
        if any(status.values()) or not np.isfinite(positions).all():
            raise RuntimeError(f"Invalid state by step {self.steps}: {status}")
        return status, positions


def _save_stills(model, frames):
    """Render the recorded link poses and MLS surfaces without advancing simulation."""
    from motrixsim.gpu.render import RenderApp, RenderSettings

    renderer = RenderApp(headless=True)
    try:
        renderer.launch(model, render_settings=RenderSettings.quality())
        camera = renderer.system_camera
        for step, poses, surface, paths in frames:
            camera.set_view(**asdict(camera_pose(step * TIMESTEP)))
            renderer.sync(poses, wait=True)
            # Rigid and deformable shaders finish loading independently. A
            # colored coil alone does not guarantee that the benches are lit.
            deadline = perf_counter() + 12
            while True:
                for _ in range(32):
                    renderer.sync_deformable_geometry(surface, wait=True)
                    sleep(0.016)
                task = camera.capture()
                renderer.sync_deformable_geometry(surface, wait=True)
                image = task.take_image()
                if image is not None:
                    rgb = image.pixels[::8, ::8, :3].astype(np.int16)
                    chroma = rgb[:, :, 2] - rgb[:, :, 0]
                    if np.std(rgb) > 24 and np.count_nonzero(np.abs(chroma) > 65) > 40:
                        break
                if perf_counter() > deadline:
                    raise RuntimeError(f"Studio camera did not finish rendering step {step}")
            for path in paths:
                path.parent.mkdir(parents=True, exist_ok=True)
                image.save_to_disk(str(path))
    finally:
        renderer.close()


def _millimetres(values):
    return {b.name: round(float(value) * 1000, 3) for b, value in zip(BARS, values, strict=True)}


_AXIAL = np.linspace(0, 1, round(LENGTH / SPACING))


def bar_deflections(positions):
    """Return maximum bend from the end-to-end chord and midspan height in metres per step and bar."""
    # Disks are contiguous in binding order even for the rotated bars.
    z = positions[:, :, 2].reshape(len(positions), len(BARS), len(_AXIAL), -1).mean(axis=-1, dtype=np.float64)
    chord = z[:, :, :1] + _AXIAL * (z[:, :, -1:] - z[:, :, :1])
    return np.abs(z - chord).max(axis=-1), z[:, :, len(_AXIAL) // 2]


def run_headless(demo, steps=CYCLE_STEPS, capture=None, capture_acts=None):
    """Time checked physics and skinning, excluding warmup and still photography."""
    if steps < 1:
        raise ValueError("Expected a positive step count")
    if demo.graph:
        demo.model.capture_step(demo.data)
    demo.step()
    demo.skin.update(demo.data)
    demo.reset()
    wp.synchronize()

    # Evaluate every saved step, including between the display frames.
    peak = np.zeros(len(BARS))
    peak_blocks = 0
    min_gap = np.full(len(DUELS), np.inf)
    rest = None
    settle_step = round(SETTLE / TIMESTEP)
    shots = {}
    for i, (t, filename) in enumerate(ACT_STILLS):
        paths = []
        if capture_acts:
            paths.append(capture_acts / filename)
        if i == 0 and capture:
            paths.append(capture)
        if paths:
            shots[round(t / TIMESTEP)] = paths

    frames = []
    start = perf_counter()
    while demo.steps < steps:
        count = min(FRAME_STEPS, steps - demo.steps)
        for event in (settle_step, *shots):
            if demo.steps < event:
                count = min(count, event - demo.steps)
        status, positions = demo.step_checked(count)
        surface = demo.skin.update(demo.data)
        bend, mid = bar_deflections(positions)
        peak_blocks = max(peak_blocks, int(demo.active_blocks.numpy()[:count].max()))
        pairs = mid[:, len(STATION_ONE) :].reshape(count, len(DUELS), 2)
        gaps = pairs[:, :, 1] - pairs[:, :, 0]
        min_gap = np.minimum(min_gap, gaps.min(axis=0))
        if demo.steps == settle_step:
            rest = _millimetres(bend[-1])
        if demo.steps > settle_step:
            peak = np.maximum(peak, bend.max(axis=0))

        if demo.steps in shots:
            frames.append((demo.steps, demo.data.sync_high_level_poses().copy(), surface, shots[demo.steps]))
    wp.synchronize()
    wall = perf_counter() - start
    if frames:
        _save_stills(demo.model, frames)

    capacity = demo.model.low.mpm.execution_groups[0].sparse_block_capacity
    return dict(
        steps=steps,
        time_s=round(steps * TIMESTEP, 6),
        rest_mm=rest,
        peak_mm=_millimetres(peak),
        final_mm=_millimetres(bend[-1]),
        min_cross_gap_mm={name: round(float(gap) * 1000, 3) for (name, *_), gap in zip(DUELS, min_gap, strict=True)},
        status=status,
        sparse_active_blocks=peak_blocks if capacity is not None else None,
        sparse_block_capacity=capacity,
        graph_captured=demo.graph,
        wall_time_s=round(wall, 4),
        mean_step_ms=round(wall * 1000 / steps, 3),
        realtime_factor=round(steps * TIMESTEP / wall, 3),
    )


def view(demo, *, free_camera=False):
    """Loop the five acts, following the presses unless the user controls the camera."""
    from motrixsim.gpu.render import RenderApp, RenderSettings

    if demo.graph:
        demo.model.capture_step(demo.data)
    renderer = RenderApp()
    renderer.launch(demo.model, render_settings=RenderSettings.quality())
    renderer.system_camera.set_view(**asdict(HERO))

    def frame(index, count):
        for _ in range(count):
            if demo.steps >= CYCLE_STEPS:
                demo.reset()
            demo.step()
        if not free_camera:
            renderer.system_camera.set_view(**asdict(camera_pose(demo.steps * TIMESTEP)))
        demo.skin.update(demo.data)
        return demo.data

    try:
        renderer.render_loop(frame)
    finally:
        renderer.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--free-camera", action="store_true", help="Orbit manually instead of following the presses")
    parser.add_argument(
        "--describe", action="store_true", help="Print scene and material JSON and exit before stepping"
    )
    parser.add_argument("--headless", action="store_true", help="Check every step and print a JSON benchmark report")
    parser.add_argument(
        "--steps", type=int, default=CYCLE_STEPS, help="Headless step count (default %(default)s, one cycle)"
    )
    parser.add_argument(
        "--capture-peak", type=Path, metavar="PNG", help="Run headless and save the Act 1 full-load still"
    )
    parser.add_argument(
        "--capture-acts", type=Path, metavar="DIR", help="Run headless and save four full-load PNGs and the overview"
    )
    parser.add_argument("--grid", choices=("sparse", "dense"), default="sparse", help="MPM grid (default %(default)s)")
    parser.add_argument(
        "--coupler",
        choices=("staggered", "multirate"),
        default="staggered",
        help="Rigid–MPM coupling (default %(default)s)",
    )
    parser.add_argument("--no-graph", action="store_true", help="Step without CUDA graph capture or replay")
    args = parser.parse_args()
    if args.steps < 1:
        parser.error("--steps must be positive")
    if args.capture_peak and args.steps < round(RELEASE / TIMESTEP):
        parser.error("--capture-peak needs enough steps to reach full load")
    if args.capture_acts and args.steps < round(ACT_STILLS[-1][0] / TIMESTEP):
        parser.error("--capture-acts needs enough steps to reach the overview")
    wp.config.log_level = wp.LOG_WARNING
    model = build_model(grid=args.grid, coupler=args.coupler, capture=bool(args.capture_peak or args.capture_acts))
    group = model.low.mpm.execution_groups[0]
    metadata = dict(
        grid=args.grid,
        coupler=args.coupler,
        particles=model.low.mpm.particle_count,
        timestep=TIMESTEP,
        substeps=group.fixed_substep_count,
        substep_dt=group.substep_dt,
        press_force_n=PRESS_FORCE,
        duel_force_n=DUEL_FORCE,
        gravity_m_s2=GRAVITY,
        cycle_time_s=round(CYCLE_TIME, 6),
        motor_command_n=round(motor_force(FULL_LOAD), 4),
    )
    if args.describe:
        metadata.update(
            station_one=[asdict(b) for b in STATION_ONE],
            bars=[asdict(b) for b in BARS],
            materials={name: dict(model=m.variant, **m.value) for name, m in BAR_TIERS.items()},
            density=DENSITY,
            support_x=SUPPORT_X,
            max_substep_dt=MAX_SUBSTEP_DT,
            sparse_block_capacity=group.sparse_block_capacity,
            grid_spacing=GRID,
        )
    elif args.headless or args.capture_peak or args.capture_acts:
        metadata.update(
            run_headless(Demo(model, graph=not args.no_graph), args.steps, args.capture_peak, args.capture_acts)
        )
    else:
        view(Demo(model, graph=not args.no_graph), free_camera=args.free_camera)
        return
    print(json.dumps(metadata, indent=2))


if __name__ == "__main__":
    main()
