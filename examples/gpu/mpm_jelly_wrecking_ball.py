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
"""Two-way GPU rigid-deformable coupling demo: hyperelastic silicone wrecking ball vs. rigid tower.

A hinged pendulum carries a thick Stable Neo-Hookean silicone ball into a 22-piece
rigid tower composed of boxes, cylinders, and ellipsoids. On impact, the soft ball
compresses and reverses the pendulum arm while transferring momentum to topple the tower.
"""

from __future__ import annotations

import argparse
import math
import time
from dataclasses import dataclass
from itertools import pairwise

import numpy as np
import warp as wp
from _mpm_ball_contacts import BlockContacts
from _mpm_ball_surface import ball_surface, ball_vertices, fit_plate
from _mpm_camera import pendulum_track
from _mpm_points import add_material_points
from _mpm_studio import ASSETS, MlsSkin, material, setup_camera, setup_surfaces, show, textures, unit
from scipy.spatial.transform import Rotation

from motrixsim import msd
from motrixsim.gpu import SceneData, SceneModel
from motrixsim.gpu.render import DeformableGeometryFrame, RenderApp, RenderSettings

PENDULUM = ASSETS / "pendulum"
FOV = 23.0


def _rot_y(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], dtype=np.float64)


@dataclass
class Design:
    dt: float = 0.002
    dx: float = 0.06
    ppc: float = 2.17
    radius: float = 0.444
    young: float = 36600.0
    poisson: float = 0.36
    rho: float = 430.0
    length: float = 1.68
    bottom: float = 0.84
    start_deg: float = 73.0
    core: float = 0.172
    stem: float = 0.045
    head_kg: float = 22.0
    rod_kg: float = 8.0
    drag: float = 2.0
    tower_x: float = 0.43
    mass_scale: float = 1.22
    friction: float = 0.66
    recovery: float = 0.005
    offset: float = 0.017
    cap: float = 0.54
    widen: float = 1.39
    gap: float = 9.0e-5
    solver_iters: int = 3
    contact_limit: int = 90
    duration: float = 2.88

    def pivot(self) -> np.ndarray:
        return np.array([0.0, 0.0, self.length + self.bottom], dtype=np.float64)

    def angle(self) -> float:
        return math.radians(self.start_deg)

    def axis(self, q: float = 0.0) -> np.ndarray:
        return _rot_y(self.angle() + q)

    def ball_center(self, q: float = 0.0) -> np.ndarray:
        return self.pivot() - self.axis(q)[:, 2] * self.length

    def particles(self) -> np.ndarray:
        h = self.dx / self.ppc
        a = np.arange(-int(self.radius / h), int(self.radius / h) + 1) * h
        u = np.stack(np.meshgrid(a, a, a, indexing="ij"), axis=-1).reshape(-1, 3)
        r = np.linalg.norm(u, axis=-1)
        u = u[
            (r <= self.radius)
            & (np.linalg.norm(u / [1.0, self.widen, 1.0], axis=1) > self.core + h * 0.45)
            & ((u[:, 2] < 0.0) | (np.linalg.norm(u[:, :2], axis=1) > self.stem + h * 0.45))
        ]
        return (u @ self.axis().T + self.ball_center()).astype(np.float32)


@dataclass
class _Part:
    kind: str
    center: tuple[float, float, float]
    size: tuple[float, ...]
    mass: float
    finish: str

    @property
    def half(self) -> np.ndarray:
        if self.kind == "cylinder":
            radius, height = self.size
            return np.array([radius, radius, height], dtype=np.float32)
        return np.asarray(self.size, dtype=np.float32)


def _tower_parts(c: Design) -> list[_Part]:
    items: list[_Part] = []
    for row, x in enumerate((c.tower_x, c.tower_x + 0.335)):

        def put(
            kind: str,
            y: float,
            z: float,
            size: tuple[float, ...],
            mass: float,
            finish: str,
            layer: int,
            dx: float = 0.0,
        ):
            weight = mass * c.mass_scale * (c.cap if layer >= 4 else 1.0)
            items.append(_Part(kind, (x + dx, y + c.offset, z + c.gap * layer), size, weight, finish))

        rise = 0.04 * row
        for y in (-0.282, 0.282):
            put("box", y, 0.177, (0.143, 0.131, 0.177), 33.0, "oak", 1)
            put("cylinder", y, 0.547, (0.129, 0.193), 23.0, "cement", 2)
            put("box", y, 1.005 + rise, (0.134, 0.122, 0.141 + rise), 19.0, "oak", 4)
            put("ellipsoid", y, 1.242 + rise * 2, (0.136, 0.123, 0.096), 10.0, "inox", 5)
        put("box", 0.0, 0.802, (0.154, 0.426, 0.062), 42.0, "walnut", 3)
        put("box", 0.0, 0.207, (0.149, 0.129, 0.207), 32.0, "walnut", 1, -0.01)
        put("ellipsoid", 0.0, 0.542, (0.152, 0.127, 0.128), 19.0, "inox", 2, -0.01)
    return items


def _fmt(values) -> str:
    return " ".join(f"{v:.10g}" for v in values)


def _scene_xml(c: Design, parts: list[_Part]) -> str:
    radii = _fmt([c.core, c.widen * c.core, c.core])
    rigid = "\n".join(
        f'    <body name="block{i:02}" pos="{_fmt(p.center)}"><freejoint/>'
        f'<geom name="piece{i:02}" gap="0.0" conaffinity="3" type="{p.kind}" size="{_fmt(p.size)}" '
        f'mass="{p.mass}" friction=".55 0 0" solref="0.002 1" solimp=".94 .99 .001"/></body>'
        for i, p in enumerate(parts)
    )
    return f"""<mujoco model="Silicone Wrecking Ball">
  <compiler angle="radian"/>
  <option timestep="{c.dt}" gravity="0 0 -9.81"/>
  <worldbody>
    <geom type="plane" size="10 10 .05" friction=".57 0 0"
          solref="0.002 1" solimp=".94 .99 .001"/>
    <body name="pendulum" pos="{_fmt(c.pivot())}" quat="{math.cos(c.angle() / 2)} 0 {math.sin(c.angle() / 2)} 0">
      <joint name="pivot" type="hinge" axis="0 1 0" damping="{c.drag}"/>
      <geom name="core" type="ellipsoid" priority="4" gap="0.0" pos="0 0 {-c.length}"
            size="{radii}" mass="{c.head_kg}" friction="{c.friction} 0 0"/>
      <geom name="stem" type="cylinder" priority="4" gap="0.0" pos="0 0 {-c.length / 2}"
            size="{c.stem} {c.length / 2}" mass="{c.rod_kg}" friction="{c.friction} 0 0"/>
    </body>
{rigid}
  </worldbody>
</mujoco>"""


class JellyWreckingBallDemo:
    def __init__(self, design: Design | None = None) -> None:
        self.c = design or Design()
        self.parts = _tower_parts(self.c)
        world = msd.from_str(_scene_xml(self.c, self.parts))
        pts = self.c.particles()
        vol = (self.c.dx / self.c.ppc) ** 3

        world.simulate_option.coupling_method = msd.CouplingMethod.Staggered
        world.mpm_options = msd.MpmBuildOptions(
            msd.MpmSimulationDomain((-2.28, -0.90, -0.23), (2.28, 0.90, 2.65)),
            self.c.dx,
            contact_method=msd.MpmContactMethod.Particle,
            particle_contact_solver=msd.MpmParticleContactSolverOptions(iterations=6, relaxation=1.15),
        )
        add_material_points(
            world,
            "jelly",
            pts,
            constitutive=msd.ConstitutiveModel.stable_neo_hookean(self.c.young, self.c.poisson),
            density=self.c.rho,
            volume=vol,
            friction=self.c.friction,
            priority=2,
            recovery=msd.MpmContactRecovery(self.c.recovery, 2.0, slop=0.0001, coupled_only=False),
        )

        self.model = SceneModel.from_world(
            world,
            max_contacts=self.c.contact_limit,
            max_contact_constraints=self.c.contact_limit * 3,
        )
        self.model.options.solver_backend = "auto"
        self.model.options.max_iterations = self.c.solver_iters
        self.data = SceneData(self.model)

        self.skin = MlsSkin(ball_vertices(self.c), pts, 3 * self.c.dx / self.c.ppc)
        self.total_steps = round(self.c.duration / self.c.dt)
        self.step_index = 0
        self.particle_count = len(pts)

    def reset(self) -> None:
        self.data.reset(self.model)
        self.step_index = 0

    def snapshot(self) -> tuple[np.ndarray, np.ndarray]:
        return self.skin.evaluate(self.data), self.data.dof_pos.numpy()[0]

    def step(self, count: int = 1) -> None:
        while count > 0:
            if self.step_index == self.total_steps:
                self.reset()
            steps = min(count, self.total_steps - self.step_index)
            self.model.step_n(self.data, steps)
            self.step_index += steps
            count -= steps


def _studio_xml(width: int, height: int) -> str:
    return f"""<motrix>
    <visual>
      <global fovy="{FOV}"/>
      <map znear=".015" zfar="200" envmapintensity="166"/>
      <quality shadowsize="2048"/>
      <tonemapping method="aces"/>
      <ssao active="true"/>
      <headlight ambient=".003 .003 .003" diffuse=".004 .004 .004" specular="0 0 0"/>
    </visual>
    <asset>
      <texture name="loft" type="envhdr" file="studio.hdr" colorspace="linear"/>
      {textures("steel", "cast", "iron", "props", "silicone")}
      {material("steel", 0.46)}
      {material("cast", 0.46)}
      {material("iron", 0.46)}
      {material("props", 0.48)}
      {material("silicone", 0.455, metallic=0)}
      <texture name="floor-rgb" type="2d" builtin="dynamic" width="{width}" height="{height}"
               nchannel="3" colorspace="sRGB"/>
      <texture name="floor-normal" type="2d" file="floor-normal.jpg" colorspace="linear"/>
      <texture name="floor-orm" type="2d" file="floor-orm.jpg" colorspace="linear"/>
      {material("stage", 0.37, "floor")}
    </asset>
    <worldbody>
      <light type="directional" dir="1.09 .48 -1.12" diffuse="1 .988 .983"
             castshadow="true" depthbias=".00145" normalbias=".76" intensity="5390"/>
      <light type="directional" dir="-.34 -.82 -.57" diffuse=".84 .91 1" castshadow="false" intensity="690"/>
      <light type="directional" dir="-.72 .89 .35" diffuse=".82 .906 1" castshadow="false" intensity="118"/>
    </worldbody>
    </motrix>"""


class PendulumStudio:
    """The tower, arm and clamp share a UV-mapped draw buffer with the moving silicone."""

    scale = 1.36
    fovy = FOV

    def __init__(self, demo: JellyWreckingBallDemo, window: bool = True):
        self.c = demo.c
        self.parts = demo.parts
        with np.load(PENDULUM / "studio.npz") as scene:
            # The props atlas packs oak, walnut, concrete and brushed steel in tower order.
            if scene["finishes"].tolist() != [part.finish for part in self.parts]:
                raise ValueError("The tower must match the material order in the studio atlas")
            self.vertices = scene["vertices"]
            self.normals = scene["normals"]
            self.uv = scene["uv"]
            self.indices = scene["indices"]
            self.floor_x = scene["floor_x"]
            self.floor_y = scene["floor_y"]
            # Vertex ranges follow the bodies in _scene_xml. Index ranges group the same faces by PBR material.
            offsets = scene["offsets"]
            self.ball, *self.rigids, self.flange, self.sleeve, _room = [slice(a, b) for a, b in pairwise(offsets)]
            world = msd.from_str(
                _studio_xml(len(self.floor_x), len(self.floor_y)), file_path=str(PENDULUM / "studio.xml")
            )
            self.groups = setup_surfaces(
                world, len(self.vertices), scene["materials"].tolist(), scene["counts"].tolist()
            )

        self.positions = self.vertices.copy()
        self.shading_normals = self.normals.copy()
        bloom = msd.BloomSettings()
        bloom.intensity = 0.014
        bloom.threshold = 1.0
        bloom.threshold_softness = 0.45
        world.visual.bloom = bloom
        setup_camera(world, window, FOV, 0.05, 200.0)
        self.model = world.build()

    def launch(self, renderer: RenderApp) -> None:
        renderer.launch(self.model, render_settings=RenderSettings.quality())
        rgb = renderer.load_texture(str(PENDULUM / "floor-rgb.jpg")).pixels
        self.contacts = BlockContacts(self.parts, self.floor_x, self.floor_y, rgb)
        self.floor = renderer.get_texture("floor-rgb")

    def _place(self, region, rotation, position) -> None:
        self.positions[region] = self.vertices[region] @ rotation.T + position
        self.shading_normals[region] = self.normals[region] @ rotation.T

    def draw(self, renderer: RenderApp, before, after, fraction: float) -> None:
        first, q0 = before
        second, q1 = after
        points = first + fraction * (second - first)
        # Take the short arc if a free joint changed quaternion sign between physics steps.
        q = q0 + fraction * (q1 - q0)
        a = q0[1:].reshape(-1, 7)[:, 3:]
        b = q1[1:].reshape(-1, 7)[:, 3:]
        flip = np.sum(a * b, axis=1) < 0
        q[1:].reshape(-1, 7)[flip, 3:] = a[flip] * (1 - fraction) - b[flip] * fraction
        poses = q[1:].reshape(-1, 7)
        poses[:, 3:] = unit(poses[:, 3:])
        axis = self.c.axis(q[0])
        rotations = np.concatenate((axis[None], Rotation.from_quat(poses[:, 3:]).as_matrix())).astype(np.float32)
        centers = np.vstack((self.c.pivot(), poses[:, :3])).astype(np.float32)
        for region, rotation, position in zip(self.rigids, rotations, centers, strict=True):
            self._place(region, rotation, position)

        self.floor.pixels = self.contacts.update(poses)
        vertices, normals = ball_surface(points, self.contacts)
        self.positions[self.ball] = vertices.reshape(-1, 3)
        self.shading_normals[self.ball] = normals.reshape(-1, 3)
        center, tilt = fit_plate(vertices, self.c.ball_center(q[0]), axis)
        self._place(self.flange, tilt, center)
        self._place(self.sleeve, axis, center)
        frame = DeformableGeometryFrame(
            (self.positions * self.scale).ravel(), self.shading_normals.ravel(), self.indices, self.groups, self.uv
        )
        renderer.sync_deformable_geometry(frame)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true", help="Run without opening a window and print benchmark")
    parser.add_argument("--steps", type=int, default=1440, help="Steps in headless mode (default: 1440 = 2.88 s)")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    demo = JellyWreckingBallDemo()
    if args.headless:
        # Warm up CUDA Graph capture before timing.
        demo.step(5)
        demo.skin.evaluate(demo.data)
        demo.reset()
        wp.synchronize()
        t0 = time.perf_counter()
        demo.step(args.steps)
        demo.skin.evaluate(demo.data)
        wp.synchronize()
        elapsed = time.perf_counter() - t0
        sim_s = args.steps * demo.c.dt
        hinge_vel = float(demo.data.dof_vel.numpy()[0, 0])
        print(
            f"[Silicone Wrecking Ball] {demo.particle_count} particles, {args.steps} steps ({sim_s:.2f} s sim) "
            f"in {elapsed:.3f} s ({sim_s / elapsed:.2f}x real-time) | final hinge vel={hinge_vel:+.2f} rad/s"
        )
        return

    show(demo, PendulumStudio(demo), pendulum_track(), demo.c.dt)


if __name__ == "__main__":
    main()
