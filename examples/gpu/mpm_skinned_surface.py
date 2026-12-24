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

"""Render a no-cut MPM block through the existing bind, skin, and normal kernels.

The surface is one fixed-topology box shell driven by the same MLS skinning
contract as ``motrixsim.gpu.mpm.surface``. Each frame puts the resulting
world-space positions, normals, and triangle indices in ``SceneData`` and
submits them through the normal ``RenderApp.sync(data)`` boundary.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass

import numpy as np
import warp as wp

from motrixsim import msd
from motrixsim.gpu.data import SceneData
from motrixsim.gpu.mpm import (
    FixedCorotatedParameters,
    MpmBindingBuilder,
    MpmCompiler,
    MpmConstitutiveBuildRef,
    MpmResolvedGridConfigBuilder,
    MpmSolverConfigBuilder,
    MpmUniformRestVolume,
    fixed_corotated_model,
    run_mpm_step,
)
from motrixsim.gpu.mpm.surface.bind import bind_gpu, make_particle_buckets
from motrixsim.gpu.mpm.surface.normals import (
    compute_vertex_normals,
)
from motrixsim.gpu.mpm.surface.skin import skin_kernel
from motrixsim.gpu.particle import ParticleBuilder, ParticleRange
from motrixsim.gpu.render import DeformableGeometryFrame, DeformableGeometryGroup, RenderApp
from motrixsim.gpu.simulator.sim_model import SceneModel
from motrixsim.run import render_loop

SCENE_TIMESTEP = 0.005
FIXED_SUBSTEP_COUNT = 2
POINTS_PER_AXIS = 7
POINT_SPACING = 0.05
GRID_SPACING = 0.075
GRID_ORIGIN = (-0.9, -0.9, 0.15)
GRID_DIMENSIONS = (25, 25, 25)
DENSITY = 1000.0
REST_VOLUME = POINT_SPACING**3
BODY_SIZE = (POINTS_PER_AXIS * POINT_SPACING,) * 3
BODY_CENTER = (0.0, 0.0, 1.05)
SURFACE_EDGE = POINT_SPACING
BIND_K = 8
BIND_RADIUS = 3.0 * POINT_SPACING
GRAVITY = (0.0, 0.0, -0.35)
RESET_AFTER_STEPS = 300


def _initial_particles() -> tuple[np.ndarray, np.ndarray]:
    axis = (np.arange(POINTS_PER_AXIS, dtype=np.float32) - 0.5 * (POINTS_PER_AXIS - 1)) * POINT_SPACING
    local = np.stack(np.meshgrid(axis, axis, axis, indexing="ij"), axis=-1).reshape((-1, 3))
    positions = local + np.asarray(BODY_CENTER, dtype=np.float32)
    angular_velocity = np.asarray([0.0, 0.0, 1.8], dtype=np.float32)
    velocities = np.cross(np.broadcast_to(angular_velocity, local.shape), local)
    return positions, velocities


def _box_shell_mesh(size, center, edge) -> tuple[np.ndarray, np.ndarray]:
    """Return a welded, outward-wound tessellated box surface."""
    sx, sy, sz = (float(value) for value in size)
    hx, hy, hz = sx * 0.5, sy * 0.5, sz * 0.5
    cx, cy, cz = (float(value) for value in center)
    nx = max(2, int(round(sx / edge)))
    ny = max(2, int(round(sy / edge)))
    nz = max(2, int(round(sz / edge)))

    vertices: list[tuple[float, float, float]] = []
    index: dict[tuple[float, float, float], int] = {}

    def add_vertex(x: float, y: float, z: float) -> int:
        key = (round(x, 6), round(y, 6), round(z, 6))
        if key not in index:
            index[key] = len(vertices)
            vertices.append(key)
        return index[key]

    def lin(a: float, b: float, count: int) -> list[float]:
        return [a + (b - a) * i / count for i in range(count + 1)]

    xs, ys, zs = lin(-hx, hx, nx), lin(-hy, hy, ny), lin(-hz, hz, nz)
    faces: list[tuple[int, int, int]] = []

    def add_quad(ids, i: int, j: int, sign: int) -> None:
        if sign > 0:
            a, b, c, d = ids[i][j], ids[i + 1][j], ids[i + 1][j + 1], ids[i][j + 1]
        else:
            a, b, c, d = ids[i][j], ids[i][j + 1], ids[i + 1][j + 1], ids[i + 1][j]
        faces.append((a, b, c))
        faces.append((a, c, d))

    for sign in (+1, -1):
        base = hx * sign
        ids = [[add_vertex(cx + base, cy + ys[i], cz + zs[j]) for j in range(nz + 1)] for i in range(ny + 1)]
        for i in range(ny):
            for j in range(nz):
                add_quad(ids, i, j, sign)
    for sign in (+1, -1):
        base = hy * sign
        ids = [[add_vertex(cx + xs[i], cy + base, cz + zs[j]) for j in range(nz + 1)] for i in range(nx + 1)]
        for i in range(nx):
            for j in range(nz):
                add_quad(ids, i, j, sign)
    for sign in (+1, -1):
        base = hz * sign
        ids = [[add_vertex(cx + xs[i], cy + ys[j], cz + base) for j in range(ny + 1)] for i in range(nx + 1)]
        for i in range(nx):
            for j in range(ny):
                add_quad(ids, i, j, sign)

    vertex_positions = np.asarray(vertices, dtype=np.float32)
    rest_faces = np.asarray(faces, dtype=np.int32)
    centers = vertex_positions[rest_faces].mean(axis=1)
    normals = np.cross(
        vertex_positions[rest_faces[:, 1]] - vertex_positions[rest_faces[:, 0]],
        vertex_positions[rest_faces[:, 2]] - vertex_positions[rest_faces[:, 0]],
    )
    inward = np.sum(normals * (centers - np.asarray(center, dtype=np.float32)), axis=1) < 0.0
    rest_faces[inward] = rest_faces[inward][:, [0, 2, 1]]
    return vertex_positions, rest_faces


@dataclass
class MpmSkinnedSurfaceDemo:
    """One MPM block plus its fixed-topology, per-frame skinned surface."""

    model: object
    data: object
    particle_data: object
    render_model: SceneModel
    render_data: SceneData
    rest_vertex_positions: wp.array
    faces: wp.array
    bind_idx: wp.array
    bind_w: wp.array
    particle_rest_positions: wp.array
    particle_sides: wp.array
    mesh_side: wp.array
    skin_side: wp.array
    skinned_positions: wp.array
    normal_acc_x: wp.array
    normal_acc_y: wp.array
    normal_acc_z: wp.array
    normals: wp.array
    empty_int: wp.array
    empty_vec3: wp.array
    render_indices: np.ndarray
    vertex_count: int
    face_count: int
    step_count: int = 0

    def reset(self) -> None:
        """Restore the particle state and the visible pre-compressed shape."""
        self.particle_data.reset()
        self.data.reset()
        deformation = np.repeat(
            np.diag([0.78, 1.18, 1.0]).astype(np.float32)[None, :, :],
            self.model.particle_count,
            axis=0,
        )
        self.data.deformation_gradient.assign([deformation])
        self.step_count = 0

    def step(self, count: int = 1) -> None:
        """Advance the no-collision MPM block and reset it before leaving the grid."""
        for _ in range(count):
            if self.step_count == RESET_AFTER_STEPS:
                self.reset()
            run_mpm_step(
                self.model,
                self.data,
                self.particle_data,
                gravity=GRAVITY,
                scene_timestep=SCENE_TIMESTEP,
            )
            self.step_count += 1

    def skinned_surface_arrays(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Run the production MLS skin and normal pipeline and return renderer inputs."""
        wp.launch(
            skin_kernel,
            self.vertex_count,
            inputs=[
                self.skinned_positions,
                self.rest_vertex_positions,
                self.bind_idx,
                self.bind_w,
                self.particle_data.position[0],
                self.particle_rest_positions,
                self.data.deformation_gradient[0],
                self.particle_sides,
                self.mesh_side,
                self.skin_side,
                0,
                self.vertex_count,
                BIND_K,
            ],
        )
        compute_vertex_normals(
            self.rest_vertex_positions,
            self.skinned_positions,
            self.faces,
            self.mesh_side,
            self.vertex_count,
            self.face_count,
            self.empty_int,
            self.empty_vec3,
            self.empty_vec3,
            0,
            self.normal_acc_x,
            self.normal_acc_y,
            self.normal_acc_z,
            self.normals,
        )
        wp.synchronize()
        return (
            self.skinned_positions.numpy().reshape(-1),
            self.normals.numpy().reshape(-1),
            self.render_indices,
        )

    def render(self, renderer: RenderApp) -> None:
        """Publish the surface through the normal scene-data sync boundary."""
        positions, normals, indices = self.skinned_surface_arrays()
        self.render_data.render_deformable_geometry = DeformableGeometryFrame(
            positions,
            normals,
            indices,
            [DeformableGeometryGroup("skinned_surface", 0, len(indices))],
        )
        renderer.sync(self.render_data)


def create_demo() -> MpmSkinnedSurfaceDemo:
    """Build the no-collision MPM block and bind its box shell to the particles."""
    positions, velocities = _initial_particles()
    point_count = positions.shape[0]
    mass = DENSITY * REST_VOLUME

    particles = ParticleBuilder()
    particles.allocate(
        positions,
        initial_velocity=velocities,
        inverse_mass=np.full(point_count, 1.0 / mass, dtype=np.float32),
    )
    particle_model = particles.finalize()
    particle_data = particle_model.create_data(1)

    solver_configs = MpmSolverConfigBuilder()
    solver_config = solver_configs.add(FIXED_SUBSTEP_COUNT)
    grid_configs = MpmResolvedGridConfigBuilder()
    grid_config = grid_configs.add(GRID_ORIGIN, GRID_SPACING, GRID_DIMENSIONS)
    bindings = MpmBindingBuilder()
    bindings.add(
        ParticleRange(0, point_count),
        solver_config,
        grid_config,
        density=DENSITY,
        rest_volume=MpmUniformRestVolume(REST_VOLUME),
        constitutive=MpmConstitutiveBuildRef(
            fixed_corotated_model,
            FixedCorotatedParameters(4000.0, 0.2),
        ),
    )
    model = MpmCompiler(particle_model).compile(
        bindings.finalize(),
        solver_configs.finalize(),
        grid_configs.finalize(),
        SCENE_TIMESTEP,
    )

    rest_vertices, rest_faces = _box_shell_mesh(BODY_SIZE, BODY_CENTER, SURFACE_EDGE)
    vertex_count = rest_vertices.shape[0]
    face_count = rest_faces.shape[0]
    particle_rest = particle_model.initial_position
    rest_particle_numpy = particle_rest.numpy()
    buckets = make_particle_buckets(rest_particle_numpy, BIND_RADIUS)
    bind_idx, bind_w = bind_gpu(
        rest_vertices,
        particle_rest,
        K=BIND_K,
        radius=BIND_RADIUS,
        buckets=buckets,
    )
    render_model = SceneModel.from_cmodel(_render_model(vertex_count, face_count * 3))

    demo = MpmSkinnedSurfaceDemo(
        model=model,
        data=model.create_data(1),
        particle_data=particle_data,
        render_model=render_model,
        render_data=SceneData(render_model, batch=1),
        rest_vertex_positions=wp.array(rest_vertices, dtype=wp.vec3),
        faces=wp.array(rest_faces.reshape(-1), dtype=wp.int32),
        bind_idx=bind_idx,
        bind_w=bind_w,
        particle_rest_positions=particle_rest,
        particle_sides=wp.zeros(point_count, dtype=wp.int32),
        mesh_side=wp.zeros(vertex_count, dtype=wp.int32),
        skin_side=wp.zeros(vertex_count, dtype=wp.int32),
        skinned_positions=wp.zeros(vertex_count, dtype=wp.vec3),
        normal_acc_x=wp.zeros(vertex_count, dtype=wp.float32),
        normal_acc_y=wp.zeros(vertex_count, dtype=wp.float32),
        normal_acc_z=wp.zeros(vertex_count, dtype=wp.float32),
        normals=wp.zeros(vertex_count, dtype=wp.vec3),
        empty_int=wp.zeros(0, dtype=wp.int32),
        empty_vec3=wp.zeros(0, dtype=wp.vec3),
        render_indices=rest_faces.reshape(-1).astype(np.uint32, copy=False),
        vertex_count=vertex_count,
        face_count=face_count,
    )
    demo.reset()
    return demo


def _render_model(vertex_count: int, index_count: int):
    world = msd.from_str(
        f'<mujoco><option timestep="{SCENE_TIMESTEP}" gravity="0 0 0"/><worldbody>'
        '<light pos="0 -1 3" dir="0 0 -1"/>'
        f'<geom type="plane" pos="0 0 {0.65}" size="2 2 0.02" rgba="0.22 0.24 0.28 1"/>'
        "</worldbody></mujoco>"
    )
    config = msd.DeformableRenderConfig()
    config.vertex_capacity = vertex_count
    config.index_capacity = index_count
    surface = msd.DeformableSurfaceSpec()
    surface.name = "skinned_surface"
    config.surfaces = [surface]
    world.visual.deformable_render = config
    return world.build()


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true", help="render without opening a window")
    parser.add_argument("--frames", type=int, default=None, help="run a fixed number of frames, then exit")
    args = parser.parse_args(argv)
    if args.frames is not None and args.frames <= 0:
        parser.error("--frames must be positive")

    demo = create_demo()
    renderer = RenderApp(headless=args.headless)
    renderer.launch(demo.render_model)
    renderer.system_camera.set_view(
        lookat=BODY_CENTER,
        distance=2.3,
        elevation=-18.0,
        azimuth=-65.0,
    )
    print(
        "MPM skinned-surface demo: the box surface is driven by the existing bind, "
        "MLS skin, and normal kernels; no cutting is performed."
    )

    frame_limit = args.frames
    if frame_limit is None and args.headless:
        frame_limit = 3

    try:
        if frame_limit is None:
            render_loop(
                SCENE_TIMESTEP,
                60.0,
                lambda: demo.step(1),
                lambda: demo.render(renderer),
            )
        else:
            for _ in range(frame_limit):
                demo.step(1)
                demo.render(renderer)
    finally:
        renderer.close()


if __name__ == "__main__":
    main()
