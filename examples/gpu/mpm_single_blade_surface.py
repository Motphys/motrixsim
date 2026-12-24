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

"""Cut an MPM block in two passes and update its triangular surface.

The first press stops partway through the block. The second press completes
the cut, then the two halves slide apart. The surface reads the solver's
particle side labels to update the seam as the blade moves.

Use --backend offline to check the mesh without opening an OpenGL window.
The interactive Warp viewer requires pyglet.
"""

from __future__ import annotations

import argparse
import time
from dataclasses import dataclass

import numpy as np
import warp as wp
import warp.render

from motrixsim.gpu.mpm import (
    FixedCorotatedParameters,
    MpmBindingBuilder,
    MpmCompiler,
    MpmConstitutiveBuildRef,
    MpmConstitutiveStabilityContext,
    MpmResolvedGridConfigBuilder,
    MpmSolverConfigBuilder,
    MpmUniformRestVolume,
    fixed_corotated_compiler_adapter,
    fixed_corotated_model,
)
from motrixsim.gpu.mpm.cutting import MpmBlade, MpmSingleBladeCutting
from motrixsim.gpu.mpm.model import MpmGridModelView
from motrixsim.gpu.mpm.runtime import finalize_mpm, initialize_mpm
from motrixsim.gpu.mpm.surface import KnifeSpec, SurfaceMesh, SurfaceState
from motrixsim.gpu.particle import ParticleBuilder, ParticleRange
from motrixsim.gpu.utils.launch import launch

SCENE_TIMESTEP = 0.01
GRID_SPACING = 0.03
GRID_ORIGIN = (0.1, -0.75, 0.35)
GRID_DIMENSIONS = (24, 40, 30)
DENSITY = 400.0
YOUNGS_MODULUS = 5.0e4
POISSON_RATIO = 0.3
GRAVITY = (0.0, 0.0, -9.8)
# Let the production adapter resolve the substep count from the conservative
# Fixed-Corotated CFL limit instead of hardcoding one that silently violates it.
FIXED_SUBSTEP_COUNT = fixed_corotated_compiler_adapter.resolve_fixed_substep_count(
    FixedCorotatedParameters(YOUNGS_MODULUS, POISSON_RATIO),
    MpmConstitutiveStabilityContext(
        density=DENSITY,
        spacing=GRID_SPACING,
        scene_timestep=SCENE_TIMESTEP,
    ),
)

BLOCK_SIZE = (0.4, 0.6, 0.3)
BLOCK_CENTER = (0.4, 0.0, 0.65)
POINT_SPACING = GRID_SPACING * 0.5
SHELL_EDGE = 0.02

FLOOR_Z = 0.5
# The blade's own rectangle limits which material the extension can stamp
# (|z - centre| <= half_length along the blade axis, |y - centre| <= half_width
# across it), so both in-plane extents cover the whole block with margin;
# otherwise the material just outside the rectangle keeps no side bit and would
# stay behind in the seam.
BLADE_HALF_LENGTH = 0.2
BLADE_HALF_WIDTH = 0.5 * BLOCK_SIZE[1] + 0.1
BLADE_HALF_THICKNESS = GRID_SPACING
DESCEND_START_Z = BLOCK_CENTER[2] + BLOCK_SIZE[2] * 0.5 + BLADE_HALF_LENGTH
# Two-press timeline (the phases below add up to ``FRAMES``): the first press
# takes the blade down through the upper half of the seam, the lift takes it clear
# of the block (rectangle bottom 0.86 > block top 0.80), the second press takes it
# through the rest.  Parking the blade at the block centre at the end of the
# second press keeps its band over the whole block, so the seam stays decoupled
# through the separation phase.
PRESS1_END_Z = BLOCK_CENTER[2] + 0.15
LIFT_END_Z = DESCEND_START_Z + 0.06
DESCEND_END_Z = BLOCK_CENTER[2]
PRESS1_STEPS = 60
LIFT_STEPS = 40
PRESS2_STEPS = 60
SEPARATION_STEPS = 60
COAST_STEPS = 40
FRAMES = PRESS1_STEPS + LIFT_STEPS + PRESS2_STEPS + SEPARATION_STEPS + COAST_STEPS
SEPARATION_SPEED = 0.12
# The tagged band is thin (the extension never pushes material itself), so the
# untagged bulk re-couples the halves through the seam region.  Holding the
# separation velocity for ``SEPARATION_STEPS`` is what actually opens a visible
# gap; the cut-plane clamp keeps the two sides from crossing back.
# Frictionless floor: bleed the sliding velocity off after the push so the two
# halves glide to a stop instead of coasting forever.
COAST_DAMPING = 0.9
# The seam plane is x = BLOCK_CENTER[0]; the blade sweeps it top-down, so the
# render-side front axis runs along -z from the sweep origin.
SWEEP_TANGENT1 = (0.0, 0.0, -1.0)
SHELL_COLOR = (0.9, 0.8, 0.6)
BLADE_COLOR = (0.65, 0.65, 0.72)


@wp.kernel
def _floor_response(
    grid_momentum: wp.array2d(dtype=wp.vec3),
    grid: MpmGridModelView,
    floor_z: wp.float32,
):
    """Project grid velocity against the demo floor before G2P."""
    world, local_node = wp.tid()
    node = grid.node_offset + local_node
    z = local_node // (grid.node_dimensions[0] * grid.node_dimensions[1])
    node_z = grid.origin[2] + grid.spacing * wp.float32(z)
    if node_z <= floor_z + grid.spacing:
        velocity = grid_momentum[world, node]
        grid_momentum[world, node] = wp.vec3(velocity[0], velocity[1], wp.max(velocity[2], 0.0))


@dataclass
class _CutSource:
    """Zero-copy view of the solver-owned state the surface stack consumes.

    Exposes exactly ``positions`` / ``deformation_gradients`` /
    ``particle_sides``; nothing here is copied or allocated per frame.
    """

    data: object
    cutting: MpmSingleBladeCutting

    @property
    def positions(self):
        return self.data.working_position[0]

    @property
    def deformation_gradients(self):
        return self.data.deformation_gradient[0]

    @property
    def particle_sides(self):
        return self.cutting.cutting_data.p_side[0]


def _renderer_frame(vec, w, up_axis):
    """Map a world vector into Warp's internal (up-axis) renderer frame."""
    model = np.asarray(
        warp.render.OpenGLRenderer.compute_model_matrix("XYZ".index(up_axis), 1.0), dtype=np.float64
    ).reshape(4, 4)
    return tuple((model @ np.array([float(vec[0]), float(vec[1]), float(vec[2]), w]))[:3])


def _rotate_by_quat(points, quat):
    """Rotate ``(n, 3)`` points by a ``(x, y, z, w)`` quaternion."""
    x, y, z, w = (float(v) for v in quat)
    rot = np.asarray(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ]
    )
    return np.asarray(points, dtype=np.float64) @ rot.T


class _OpenGLView:
    """Minimal Warp OpenGL view for the skinned shell mesh."""

    interactive = True

    def __init__(self, device=None):
        # The scene is Z-up (gravity -z, the block sits on a z=0.5 floor), while
        # Warp's OpenGL renderer draws everything through its up-axis model
        # matrix and expects the camera vectors in that same internal frame, so
        # both have to be converted (``up_axis="Z"`` permutes x/y/z).
        up_axis = "Z"
        cam_pos = np.asarray([1.45, 0.95, 1.5])
        cam_dir = np.asarray([0.4, 0.0, 0.65]) - cam_pos
        cam_dir /= np.linalg.norm(cam_dir)
        cam_pos = _renderer_frame(cam_pos, 1.0, up_axis)
        cam_dir = _renderer_frame(cam_dir, 0.0, up_axis)
        cam_up = _renderer_frame(np.asarray([0.0, 0.0, 1.0]), 0.0, up_axis)
        self._r = warp.render.OpenGLRenderer(
            title="mpm_single_blade_surface",
            screen_width=1280,
            screen_height=720,
            up_axis=up_axis,
            camera_pos=cam_pos,
            camera_front=cam_dir,
            camera_up=cam_up,
            device=device,
        )
        self._r._sun_direction = np.asarray([-0.5, 0.8, 0.3])
        self._r._sun_direction /= np.linalg.norm(self._r._sun_direction)
        self._r.enable_backface_culling = False

    def begin_frame(self, t=None):
        self._r.begin_frame(t)

    def render_mesh(self, name, verts, faces, colors=None):
        if len(verts) == 0 or len(faces) == 0:
            return
        self._r.render_mesh(name, verts, faces, colors=colors, update_topology=True)

    def render_box(self, name, pos, rot, extents, color=None):
        """Wireframe box (half-extents, like ``renderer.render_box``).

        A solid ``render_box`` is dropped by Warp as soon as the per-frame
        surface mesh is drawn in the same frame, so the blade is drawn as a line
        list instead - that coexists with the mesh.
        """
        hx, hy, hz = (float(v) for v in extents)
        signs = ((-1, -1, -1), (1, -1, -1), (1, 1, -1), (-1, 1, -1), (-1, -1, 1), (1, -1, 1), (1, 1, 1), (-1, 1, 1))
        corners = np.asarray([[sx * hx, sy * hy, sz * hz] for sx, sy, sz in signs], dtype=np.float64)
        quat = np.asarray(rot, dtype=np.float64)
        if quat.shape == (4,) and not np.allclose(quat, (0.0, 0.0, 0.0, 1.0)):
            corners = _rotate_by_quat(corners, quat)
        corners = corners + np.asarray(pos, dtype=np.float64)
        edges = [0, 1, 1, 2, 2, 3, 3, 0, 4, 5, 5, 6, 6, 7, 7, 4, 0, 4, 1, 5, 2, 6, 3, 7]
        self._r.render_line_list(
            name, [tuple(float(v) for v in corner) for corner in corners], edges, color=color, radius=0.006
        )

    def end_frame(self):
        self._r.end_frame()

    @property
    def is_running(self):
        """False once the window is closed (the loop then stops cleanly)."""
        return self._r.is_running()

    def close(self):
        self._r.close()


class _OfflineView:
    """Headless backend: run the physics/skinning path without a window."""

    interactive = False

    @property
    def is_running(self):
        return True

    def begin_frame(self, t=None):
        pass

    def render_mesh(self, name, verts, faces, colors=None):
        pass

    def render_box(self, name, pos, rot, extents, color=None):
        pass

    def end_frame(self):
        pass

    def close(self):
        pass


def _box_shell_mesh(size, center, edge):
    """Tessellated closed box surface (rest shell for the surface stack)."""
    sx, sy, sz = (float(value) for value in size)
    hx, hy, hz = sx * 0.5, sy * 0.5, sz * 0.5
    cx, cy, cz = (float(value) for value in center)
    nx = max(2, int(round(sx / edge)))
    ny = max(2, int(round(sy / edge)))
    nz = max(2, int(round(sz / edge)))

    verts = []
    index = {}

    def add(x, y, z):
        key = (round(x, 6), round(y, 6), round(z, 6))
        if key not in index:
            index[key] = len(verts)
            verts.append((x, y, z))
        return index[key]

    def lin(a, b, n):
        return [a + (b - a) * i / n for i in range(n + 1)]

    xs, ys, zs = lin(-hx, hx, nx), lin(-hy, hy, ny), lin(-hz, hz, nz)
    faces = []

    def quad(ids, i, j, sign):
        if sign > 0:
            a, b, c, d = ids[i][j], ids[i + 1][j], ids[i + 1][j + 1], ids[i][j + 1]
        else:
            a, b, c, d = ids[i][j], ids[i][j + 1], ids[i + 1][j + 1], ids[i + 1][j]
        faces.append((int(a), int(b), int(c)))
        faces.append((int(a), int(c), int(d)))

    for sign in (+1, -1):
        base = hx * sign
        ids = [[add(cx + base, cy + ys[i], cz + zs[j]) for j in range(nz + 1)] for i in range(ny + 1)]
        for i in range(ny):
            for j in range(nz):
                quad(ids, i, j, sign)
    for sign in (+1, -1):
        base = hy * sign
        ids = [[add(cx + xs[i], cy + base, cz + zs[j]) for j in range(nz + 1)] for i in range(nx + 1)]
        for i in range(nx):
            for j in range(nz):
                quad(ids, i, j, sign)
    for sign in (+1, -1):
        base = hz * sign
        ids = [[add(cx + xs[i], cy + ys[j], cz + base) for j in range(ny + 1)] for i in range(nx + 1)]
        for i in range(nx):
            for j in range(ny):
                quad(ids, i, j, sign)

    vertex_positions = np.asarray(verts, dtype=np.float32)
    rest_faces = np.asarray(faces, dtype=np.int32)
    centers = (
        vertex_positions[rest_faces[:, 0]] + vertex_positions[rest_faces[:, 1]] + vertex_positions[rest_faces[:, 2]]
    ) / 3.0
    normals = np.cross(
        vertex_positions[rest_faces[:, 1]] - vertex_positions[rest_faces[:, 0]],
        vertex_positions[rest_faces[:, 2]] - vertex_positions[rest_faces[:, 0]],
    )
    inward = np.sum(normals * (centers - np.asarray(center, dtype=np.float32)), axis=1) < 0.0
    if inward.any():
        rest_faces[inward] = rest_faces[inward][:, [0, 2, 1]]

    # The input shell is the rest mesh the stack owns; a cut appends rows to it.
    return SurfaceMesh(vertex_positions=vertex_positions, faces=rest_faces)


def _lattice_points(size, center, spacing):
    """Regular material-point lattice filling the block."""
    counts = [max(2, int(round(extent / spacing))) for extent in size]
    axes = [np.linspace(-0.5, 0.5, count) * extent for count, extent in zip(counts, size)]
    local = np.stack(np.meshgrid(*axes, indexing="ij"), axis=-1).reshape((-1, 3))
    return (local + np.asarray(center, dtype=np.float64)).astype(np.float32)


def _blade_at_z(center_z):
    return MpmBlade(
        center=(BLOCK_CENTER[0], BLOCK_CENTER[1], float(center_z)),
        normal=(1.0, 0.0, 0.0),
        blade_axis=(0.0, 0.0, 1.0),
        half_length=BLADE_HALF_LENGTH,
        half_width=BLADE_HALF_WIDTH,
        half_thickness=BLADE_HALF_THICKNESS,
    )


def _blade_phase(frame):
    """``(phase, blade centre z)`` of the two-press timeline at ``frame``."""
    press2_start = PRESS1_STEPS + LIFT_STEPS
    separate_start = press2_start + PRESS2_STEPS
    if frame < PRESS1_STEPS:
        return "press-1", DESCEND_START_Z + (frame / PRESS1_STEPS) * (PRESS1_END_Z - DESCEND_START_Z)
    if frame < press2_start:
        lift = (frame - PRESS1_STEPS) / LIFT_STEPS
        return "lift", PRESS1_END_Z + lift * (LIFT_END_Z - PRESS1_END_Z)
    if frame < separate_start:
        press2 = (frame - press2_start) / PRESS2_STEPS
        return "press-2", LIFT_END_Z + press2 * (DESCEND_END_Z - LIFT_END_Z)
    return "separate", DESCEND_END_Z


def _knife_spec(blade):
    """Caller-owned sweep description consumed by the surface stack.

    The render layer measures the cut front itself from ``p_side``; the only
    things it cannot know are the blade pose and the fixed sweep frame, so the
    caller keeps supplying both (see the multi-blade design, section 7).
    """
    return KnifeSpec(
        center=blade.center,
        normal=blade.normal,
        sweep=SWEEP_TANGENT1,
        blade_index=0,
        assign_plane_center=(BLOCK_CENTER[0], BLOCK_CENTER[1], DESCEND_START_Z),
    )


def _build_scene(device):
    """Compile the production MPM model plus its cutting extension."""
    positions = _lattice_points(BLOCK_SIZE, BLOCK_CENTER, POINT_SPACING)
    point_count = positions.shape[0]
    mass = DENSITY * POINT_SPACING**3
    particles = ParticleBuilder()
    particles.allocate(
        positions,
        initial_velocity=np.zeros((point_count, 3), dtype=np.float32),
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
        rest_volume=MpmUniformRestVolume(POINT_SPACING**3),
        constitutive=MpmConstitutiveBuildRef(
            fixed_corotated_model,
            FixedCorotatedParameters(YOUNGS_MODULUS, POISSON_RATIO),
        ),
    )
    model = MpmCompiler(particle_model).compile(
        bindings.finalize(),
        solver_configs.finalize(),
        grid_configs.finalize(),
        SCENE_TIMESTEP,
    )
    data = model.create_data(1)
    cutting = MpmSingleBladeCutting.create(model, data, _blade_at_z(DESCEND_START_Z))
    return model, data, particle_data, cutting, point_count


def _apply_floor_response(model, data):
    grid = model.grid_view(0)
    node_count = model.execution_groups[0].grid_nodes.count
    launch(
        _floor_response,
        (data.num_worlds, node_count),
        inputs=[data.grid_momentum, grid, wp.float32(FLOOR_Z)],
    )


def _inject_separation(model, data):
    """Slide the two halves apart along the seam normal once the cut is done."""
    x = data.working_position.numpy()[0][:, 0]
    velocities = np.zeros((model.particle_count, 3), dtype=np.float32)
    velocities[:, 0] = np.where(x < BLOCK_CENTER[0], -SEPARATION_SPEED, SEPARATION_SPEED)
    data.working_velocity.assign(wp.array([velocities], dtype=wp.vec3))


def _damp_sliding(data):
    """Bleed off the sideways drift once the separation push is over."""
    velocities = data.working_velocity.numpy()
    velocities[..., 0] *= COAST_DAMPING
    data.working_velocity.assign(wp.array(velocities, dtype=wp.vec3))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--backend", choices=["opengl", "offline"], default="opengl")
    ap.add_argument("--frames", type=int, default=FRAMES)
    ap.add_argument("--fps", type=float, default=60.0)
    ap.add_argument("--report-every", type=int, default=40)
    args = ap.parse_args()

    wp.init()
    device = wp.get_device()
    print(f"[env] warp device: {device}")

    model, data, particle_data, cutting, point_count = _build_scene(device)
    initialize_mpm(model, data, particle_data)
    source = _CutSource(data=data, cutting=cutting)
    mesh = _box_shell_mesh(BLOCK_SIZE, BLOCK_CENTER, SHELL_EDGE)
    surface = SurfaceState(source, mesh)
    print(
        f"[scene] particles={point_count} shell_verts={len(mesh.vertex_positions)}"
        f" shell_faces={len(mesh.faces)} substeps={FIXED_SUBSTEP_COUNT}"
    )

    view = _OpenGLView(device=device) if args.backend == "opengl" else _OfflineView()
    target_period = 1.0 / max(args.fps, 1.0e-6)
    print(
        f"[phases] press-1 0-{PRESS1_STEPS} -> z={PRESS1_END_Z:.3f}"
        f" | lift {PRESS1_STEPS}-{PRESS1_STEPS + LIFT_STEPS} -> z={LIFT_END_Z:.3f}"
        f" | press-2 {PRESS1_STEPS + LIFT_STEPS}-{PRESS1_STEPS + LIFT_STEPS + PRESS2_STEPS} -> z={DESCEND_END_Z:.3f}"
        f" | separate {PRESS1_STEPS + LIFT_STEPS + PRESS2_STEPS}+"
    )
    previous_phase = ""
    try:
        for frame in range(args.frames):
            t0 = time.perf_counter()
            phase, center_z = _blade_phase(frame)
            phase_changed = phase != previous_phase
            previous_phase = phase
            cutting.blade = _blade_at_z(center_z)
            initialize_mpm(model, data, particle_data)
            if phase == "separate":
                if frame < PRESS1_STEPS + LIFT_STEPS + PRESS2_STEPS + SEPARATION_STEPS:
                    _inject_separation(model, data)
                else:
                    _damp_sliding(data)
            cutting.run_step(GRAVITY, after_grid_update=lambda: _apply_floor_response(model, data))
            finalize_mpm(model, data, particle_data)

            # The blade is handed to the stack on every frame, lift included.
            knife = _knife_spec(cutting.blade)
            surface.update(source, knife)
            view.begin_frame(frame / max(1, args.frames))
            points = surface.skinned_positions
            faces = np.asarray(surface.faces, dtype=np.int32).reshape((-1, 3))
            view.render_mesh("surface", points, faces, colors=SHELL_COLOR)
            blade = cutting.blade
            # ``render_box`` extents are half-extents: the blade is a plane thin
            # along its normal, spanning the block in y and ``half_length`` in z.
            view.render_box(
                "blade",
                [blade.center[0], blade.center[1], blade.center[2]],
                [0.0, 0.0, 0.0, 1.0],
                [blade.half_thickness, 0.5 * BLOCK_SIZE[1] + 0.1, blade.half_length],
                color=BLADE_COLOR,
            )
            view.end_frame()
            if not view.is_running:
                # Interactive run: stop as soon as the window is closed.
                print(f"[view] window closed at frame {frame}")
                break

            if phase_changed:
                print(f"[phase] {phase:8s} starts at frame {frame:4d} (blade z={center_z:.3f})")
            if args.report_every > 0 and (frame % args.report_every == 0 or phase_changed or frame == args.frames - 1):
                sides = cutting.cutting_data.p_side.numpy()[0]
                cut = int(np.count_nonzero(sides))
                print(
                    f"[frame {frame:4d} {phase:8s}] z={float(cutting.blade.center[2]):.3f}"
                    f" cut_particles={cut}/{point_count} shell_verts={len(surface.skinned_positions)}"
                )
            if view.interactive:
                dt = time.perf_counter() - t0
                if dt < target_period:
                    time.sleep(target_period - dt)
    finally:
        view.close()

    sides = cutting.cutting_data.p_side.numpy()[0]
    groups, counts = np.unique(sides, return_counts=True)
    positions = data.working_position.numpy()[0]
    means = {int(side): float(positions[sides == side, 0].mean()) for side in groups if side != 0}
    print(f"[surface] frames={args.frames} groups={list(zip(groups.tolist(), counts.tolist()))}")
    print(f"[surface] mean_x per side={ {side: round(value, 4) for side, value in means.items()} }")
    print(f"[surface] shell_verts={len(surface.skinned_positions)}")
    skinned = np.asarray(surface.skinned_positions)
    seam_distance = np.abs(skinned[:, 0] - BLOCK_CENTER[0])
    gap = int(np.count_nonzero(seam_distance < 0.02))
    print(
        f"[surface] shell_seam_band_verts={gap}"
        f" shell_nearest_seam={float(seam_distance.min()):.4f}"
        f" (the shell must show a gap at the seam, not vertices sitting on it)"
    )
    status = data.status.numpy()
    out_of_grid = data.out_of_grid_status.numpy()
    print(
        f"[solver] status_flags={int(np.count_nonzero(status))}"
        f" out_of_grid_flags={int(np.count_nonzero(out_of_grid))}"
        f" (both must be 0: no non-finite material, nothing left the grid)"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
