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
"""Side-by-side GPU MPM comparison: Stable Neo-Hookean vs. Plasticine under compression.

Two identical deformable ducks are compressed by the same three-rib press and
released. The left teal sample (Stable Neo-Hookean hyperelasticity) rebounds to
its original shape, while the right terracotta sample (Plasticine elastoplasticity)
retains three permanent grooves.
"""

from __future__ import annotations

import argparse
import time
from dataclasses import dataclass

import numpy as np
import warp as wp
from _mpm_camera import press_track
from _mpm_points import add_material_points
from _mpm_studio import ASSETS, MlsSkin, material, setup_camera, setup_surfaces, show, textures, unit
from scipy.sparse import csr_matrix
from scipy.spatial.transform import Rotation

from motrixsim import msd
from motrixsim.gpu import SceneData, SceneModel
from motrixsim.gpu.render import DeformableGeometryFrame, RenderApp, RenderSettings

PRESS = ASSETS / "press"
FOV = 21.5
DISPLAY_SCALE = 18.0
OFFSET = 0.116

SCALE = 2.0
SAMPLE_SPACING = 0.0039
DX = 0.0096 * SCALE
RADIUS = 0.03150
SPREAD = 0.034 * SCALE
TAPER = 0.006 * SCALE
LENGTH = 0.043 * SCALE
DIE_X = 0.01160
START = 0.468 - RADIUS
BOTTOM = 0.160 - RADIUS
RETURN = 0.680 - RADIUS

HZ = 1500
DT = 1.0 / HZ
DOWN = 333 / HZ
DWELL = 60 / HZ
UP = 220 / HZ
DURATION = 3.60
TOTAL_STEPS = round(DURATION * HZ)

FRICTION = 0.35
GRIP = 0.24
DENSITY = 1000.0
GEL_YOUNG, GEL_POISSON = 70000.0, 0.24
CLAY_YOUNG, CLAY_POISSON, CLAY_YIELD_STRAIN = 81000.0, 0.35, 0.034
CONTACT_ITERATIONS = 9
GAP = 0.43
DIE_MARGIN = 0.00586 / (SAMPLE_SPACING * SCALE)
PLATEN_MARGIN = 0.79
RECOVERY_TIME = 0.00012
MAX_RECOVERY_SPEED = 3.6


def _smoothstep(x: float) -> float:
    x = min(1.0, max(0.0, x))
    return x * x * (3.0 - 2.0 * x)


def _die_height(t: float) -> float:
    return START + (BOTTOM - START) * _smoothstep(t / DOWN) + (RETURN - BOTTOM) * _smoothstep((t - DOWN - DWELL) / UP)


def _die_trajectory() -> tuple[np.ndarray, np.ndarray]:
    times = np.arange(TOTAL_STEPS + 1, dtype=np.float64) * DT
    z = np.array([RADIUS + _die_height(float(t)) for t in times], dtype=np.float64)
    vz = np.diff(z) / DT
    commands = np.column_stack((np.full(TOTAL_STEPS, DIE_X), z[:-1], vz)).astype(np.float32)
    return z.astype(np.float32), commands


def _die_capsules_xml(margin: float) -> str:
    return "\n".join(
        f'<geom type="capsule" name="rib{k}" size="{RADIUS} {LENGTH}" '
        f'pos="{i * SPREAD} 0 {abs(i) * TAPER}" quat=".707106781 .707106781 0 0" '
        f'margin="{margin}" priority="2" friction="{GRIP} 0 0"/>'
        for k, i in enumerate((-1, 0, 1))
    )


@wp.kernel
def _prescribe_die(
    tick: wp.array(dtype=wp.int32),
    commands: wp.array(dtype=wp.vec3),
    pose: wp.array(dtype=wp.transform),
    velocity: wp.array(dtype=wp.vec3),
):
    k = wp.min(tick[0], commands.shape[0] - 1)
    cmd = commands[k]
    pose[0] = wp.transform(wp.vec3(cmd[0], 0.0, cmd[1]), wp.quat(0.0, 0.0, 0.0, 1.0))
    velocity[0] = wp.vec3(0.0, 0.0, cmd[2])
    tick[0] = k + 1


@dataclass
class _Station:
    model: SceneModel
    data: SceneData
    tick: wp.array
    commands: wp.array
    skin: MlsSkin

    def reset(self) -> None:
        self.data.reset(self.model)
        self.tick.zero_()


def _build_station(name: str, sample: dict[str, np.ndarray], commands: np.ndarray) -> _Station:
    spacing = float(sample["spacing"])
    shift = np.array([0.0, 0.0, GAP * spacing], dtype=np.float32)
    xml = f"""<mujoco><option timestep="{DT}" gravity="0 0 -9.81"/>
    <worldbody>
      <geom name="floor" type="plane" size="1 1 0.01" margin="{PLATEN_MARGIN * spacing}"
            priority="2" friction="{FRICTION} 0 0"/>
      <body name="die" mocap="true" pos="{DIE_X} 0 {RADIUS + START}">
        {_die_capsules_xml(DIE_MARGIN * spacing)}
      </body>
    </worldbody></mujoco>"""
    world = msd.from_str(xml)
    nx, ny, nz = np.ceil(np.array([0.128, 0.099, 0.255]) * SCALE / DX).astype(int).tolist()
    world.mpm_options = msd.MpmBuildOptions(
        msd.MpmSimulationDomain((-nx * DX, -ny * DX, -5 * DX), (nx * DX, ny * DX, nz * DX)),
        spacing=DX,
        max_substep_dt=DT * 1.0001,
        grid_backend=msd.MpmGridBackend.Dense,
        contact_method=msd.MpmContactMethod.Particle,
        particle_contact_solver=msd.MpmParticleContactSolverOptions(iterations=CONTACT_ITERATIONS),
    )
    constitutive = (
        msd.ConstitutiveModel.stable_neo_hookean(GEL_YOUNG, GEL_POISSON)
        if name == "gel"
        else msd.ConstitutiveModel.plasticine(
            CLAY_YOUNG, CLAY_POISSON, CLAY_YIELD_STRAIN, msd.ElasticModel.StableNeoHookean
        )
    )
    points = (sample["p"] + shift).astype(np.float32)
    add_material_points(
        world,
        name,
        points,
        constitutive=constitutive,
        density=DENSITY,
        volume=spacing**3,
        friction=0.3,
        priority=0,
        recovery=msd.MpmContactRecovery(recovery_time=RECOVERY_TIME, max_speed=MAX_RECOVERY_SPEED),
    )
    model = SceneModel.from_world(world)
    data = SceneData(model)

    return _Station(
        model=model,
        data=data,
        tick=wp.zeros(1, dtype=wp.int32),
        commands=wp.array(commands, dtype=wp.vec3),
        skin=MlsSkin(sample["v"] + shift, points, 2.65 * spacing),
    )


def _studio_xml() -> str:
    return f"""<motrix>
    <visual>
      <global fovy="{FOV}"/>
      <map znear=".01" zfar="220" envmapintensity="480"/>
      <quality shadowsize="4096"/>
      <tonemapping method="aces"/>
      <ssao active="true"/>
      <ssgi active="true" resolutionscale="2" raycount="6" stepcount="12" thickness=".13"
            intensity="1.20" gidenoiseoffset="3" rraycount="64" rdenoiseoffset="3"/>
      <headlight ambient=".025 .035 .055" diffuse=".008 .008 .008" specular="0 0 0"/>
    </visual>
    <asset>
      <texture name="studio" type="envhdr" file="room.hdr" colorspace="linear"/>
      <texture name="hall-rgb" type="2d" file="hall.jpg" colorspace="sRGB"/>
      <material name="hall" rgba="0 0 0 1" roughness="1" reflectance="0" metallic="0"
                emission="1 1 1 1" emissionintensity=".38" castshadow="false">
        <layer texture="hall-rgb" role="emissive"/>
      </material>
      {textures("gel", "clay", "plat", "table", "steel")}
      {material("gel", 0.54)}
      {material("clay", 0.36)}
      {material("padA", 0.19, "plat")}
      {material("padB", 0.19, "plat")}
      {material("table", 0.185, color=".61 .665 .76")}
      {material("chrome", 0.53, "steel", roughness=0.76)}
      {material("steel", 0.5, color=".88 .9 .93")}
      {material("shell", 0.4, "steel", ".34 .39 .43", metallic=0.86)}
      {material("amber", 0.46, "steel", "1 .679 .37", metallic=0.94)}
      <material name="rim" rgba=".64 .69 .71 1" roughness=".235" metallic=".9" reflectance=".48"/>
      <material name="black" rgba=".07 .095 .115 1" roughness=".34" metallic=".51" reflectance=".4"/>
      <material name="dark" rgba=".073 .099 .149 1" roughness=".89" metallic="0" reflectance=".06"/>
    </asset>
    <worldbody>
      <body name="key">
        <freejoint/><inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/>
        <light type="directional" dir=".95 .61 -1.21" diffuse="1 .884 .768" castshadow="true"
               intensity="4780" depthbias=".0002" normalbias=".33"/>
      </body>
      <body name="rim">
        <freejoint/><inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/>
        <light type="directional" dir="-.65 -1.25 -.56" diffuse=".54 .83 1" castshadow="true"
               intensity="5200" depthbias=".0002" normalbias=".33"/>
      </body>
      <light name="fill" type="directional" dir="-.45 .81 -.03" diffuse=".79 .89 1"
             castshadow="false" intensity="385"/>
      <body name="gantry" mocap="true"/>
      <geom type="box" pos="0 0 -1.08" size="36 5.76 .45" material="dark" contype="0" conaffinity="0"/>
      <geom type="box" pos="0 25.56 9" size="45 .9 12.6" material="dark" contype="0" conaffinity="0"/>
    </worldbody>
    </motrix>"""


def _install_meshes(world, link, name: str) -> None:
    """One visual mesh per finish, with the original machined profiles, normals and UVs."""
    with np.load(PRESS / f"{name}.npz") as parts:
        for finish in parts["materials"].tolist():
            mesh = msd.MeshData()
            mesh.name = f"{name}_{finish}"
            mesh.vertices = parts[f"{finish}_p"] * DISPLAY_SCALE
            mesh.normal = parts[f"{finish}_n"]
            mesh.triangles = parts[f"{finish}_f"].astype(np.uint32)
            mesh.texcoord = parts[f"{finish}_uv"]
            asset = msd.MeshAsset()
            asset.source = msd.MeshSource.buffer(mesh)
            world.assets.meshes[mesh.name] = asset
            geom = msd.Geometry()
            geom.name = mesh.name
            geom.shape = msd.ShapeType.Mesh
            geom.mesh = mesh.name
            geom.visual.material = finish
            geom.set_visual_only()
            link.geoms.append(geom)


class PressStudio:
    """Render both physics stations under a single gantry in the workshop's coordinate frame."""

    scale = DISPLAY_SCALE
    fovy = FOV

    def __init__(self, faces: np.ndarray, window: bool = True):
        world = msd.from_str(_studio_xml(), file_path=str(PRESS / "studio.xml"))
        _install_meshes(world, world.hierarchy, "bench")
        _install_meshes(world, world.find_body("gantry").link, "gantry")
        setup_camera(world, window, FOV, 0.04, 220.0)
        # Each UV island has its own corners. Their mapping points back to the shared physics vertices.
        with np.load(PRESS / "duck_uv.npz") as atlas:
            self.source = atlas["mapping"]
            indices = atlas["indices"]
            self.uv = np.tile(atlas["uv"], (2, 1))
        if not np.array_equal(self.source[indices].reshape(-1, 3), faces):
            raise ValueError("Duck UVs and the MPM surface must use the same triangle order")
        self.indices = np.concatenate((indices, indices + len(self.source)))
        self.groups = setup_surfaces(world, len(self.uv), ["gel", "clay"], [len(indices)] * 2)
        self.model = SceneModel.from_world(world)
        self.data = SceneData(self.model)
        self.gantry = self.model.get_body("gantry").mocap

        # Smooth the welded shell before duplicating vertices along the UV seams.
        self.faces = faces
        edges = np.vstack([faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]])
        adjacency = csr_matrix((np.ones(len(edges), np.float32), edges.T))
        self.neighbors = adjacency.multiply(1.0 / adjacency.sum(1)).tocsr()
        self.rotation = Rotation.from_euler("z", -34, degrees=True).as_matrix().T.astype(np.float32)

    def launch(self, renderer: RenderApp) -> None:
        renderer.launch(self.model, render_settings=RenderSettings.quality())

    def _surface(self, raw: np.ndarray, offset: float, *, gloss: bool) -> tuple[np.ndarray, np.ndarray]:
        vertices = (0.75 * raw + 0.25 * (self.neighbors @ raw)) / SCALE @ self.rotation
        vertices[:, 0] += offset
        a, b, c = vertices[self.faces].transpose(1, 0, 2)
        area_normals = np.cross(b - a, c - a)
        normals = np.zeros_like(vertices)
        for corners in self.faces.T:
            np.add.at(normals, corners, area_normals)
        normals = unit(normals)
        if gloss:
            normals = unit(0.45 * normals + 0.55 * (self.neighbors @ normals))
        return vertices[self.source], normals[self.source]

    def draw(self, renderer: RenderApp, before, after, fraction: float) -> None:
        gel, clay, height = (a + fraction * (b - a) for a, b in zip(before, after, strict=True))
        left, left_normals = self._surface(gel, -OFFSET, gloss=True)
        right, right_normals = self._surface(clay, OFFSET, gloss=False)
        # The tool and both skins share the same scale and yaw relative to the physics stations.
        center = np.array([DIE_X, 0, height], dtype=np.float32)
        position = (center / SCALE @ self.rotation) * self.scale
        self.gantry.set_pose(self.data, [*position, 0.0, 0.0, 0.0, 1.0])
        self.model.forward_kinematic(self.data)
        self.data.render_deformable_geometry = DeformableGeometryFrame(
            (np.vstack((left, right)) * self.scale).ravel(),
            np.vstack((left_normals, right_normals)).ravel(),
            self.indices,
            self.groups,
            self.uv,
        )
        renderer.sync(self.data)


class MaterialComparisonDemo:
    total_steps = TOTAL_STEPS

    def __init__(self) -> None:
        with np.load(ASSETS / "rubber_duck_mpm.npz") as archive:
            sample = dict(archive)
        self.faces = sample["f"]
        self.die_z, commands = _die_trajectory()
        self.gel = _build_station("gel", sample, commands)
        self.clay = _build_station("clay", sample, commands)
        self.step_index = 0

        # Capture both stations into one CUDA Graph for steady-state real-time execution.
        self.reset()
        self._step_once_eager()
        self.reset()
        with wp.ScopedCapture() as cap:
            self._step_once_eager()
        self._graph = cap.graph
        self.reset()

    def _step_once_eager(self) -> None:
        for st in (self.gel, self.clay):
            fwd = st.data.low.domains["forward"]
            wp.launch(
                _prescribe_die,
                dim=1,
                inputs=[st.tick, st.commands, fwd.mocap_poses, fwd.mocap_linear_velocities],
            )
            st.model.step_no_capture(st.data)

    def reset(self) -> None:
        self.gel.reset()
        self.clay.reset()
        self.step_index = 0

    def snapshot(self) -> tuple[np.ndarray, np.ndarray, float]:
        return (
            self.gel.skin.evaluate(self.gel.data),
            self.clay.skin.evaluate(self.clay.data),
            self.die_z[self.step_index],
        )

    def step(self, count: int = 1) -> None:
        for _ in range(count):
            if self.step_index >= self.total_steps:
                self.reset()
            wp.capture_launch(self._graph)
            self.step_index += 1


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true", help="Run without opening a window and print benchmark")
    parser.add_argument(
        "--steps", type=int, default=TOTAL_STEPS, help=f"Steps in headless mode (default: {TOTAL_STEPS})"
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    demo = MaterialComparisonDemo()
    if args.headless:
        demo.snapshot()
        wp.synchronize()
        t0 = time.perf_counter()
        demo.step(args.steps)
        gel, clay, _ = demo.snapshot()
        wp.synchronize()
        elapsed = time.perf_counter() - t0
        sim_s = args.steps * DT
        gel_z = gel[:, 2].max()
        clay_z = clay[:, 2].max()
        print(
            f"[MPM Material Comparison] {args.steps} steps ({sim_s:.2f} s sim) in {elapsed:.3f} s "
            f"({sim_s / elapsed:.2f}x real-time) | peak z: gel={gel_z * 1e3:.1f} mm, clay={clay_z * 1e3:.1f} mm"
        )
        return

    show(demo, PressStudio(demo.faces), press_track(), DT)


if __name__ == "__main__":
    main()
