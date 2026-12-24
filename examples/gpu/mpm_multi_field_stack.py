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

"""Stack MPM cubes and two rigid boxes on a sparse grid.

Uses SceneModel/SceneData/RenderApp with automatic multi-field continuum contact
and two-way rigid-MPM coupling, following mpm_box_stack.py. All cubes have a
0.2 m edge, with rigid boxes between the MPM layers. The default
--elastic preset uses elastic cubes with Young's moduli of
70, 50 and 30 kPa from bottom to top. Use --mix for an elastomer cube, a rigid
box, a plasticine cube and a second rigid box, in that order.

Run with a viewer, or use --headless --steps 1000 for a checked simulation.
Use --describe to build and inspect the scene without allocating runtime data.
Use --coupler multirate to compare against the default staggered coupler.
"""

from __future__ import annotations

import argparse
import json
from dataclasses import dataclass
from itertools import zip_longest
from time import perf_counter

import numpy as np
import warp as wp

from motrixsim import msd
from motrixsim.gpu.data import SceneData
from motrixsim.gpu.mpm.constitutive import MPM_STATUS_FAILURE_MASK
from motrixsim.gpu.mpm.types import MPM_CONTACT_STATUS_FAILURE_MASK
from motrixsim.gpu.simulator.sim_model import SceneModel

if __package__:
    from ._mpm_points import add_material_points, coupling_method
    from .mpm_scene import load_mpm_world
    from .mpm_surface import MpmSurfaceMesh
else:
    from _mpm_points import add_material_points, coupling_method
    from mpm_scene import load_mpm_world
    from mpm_surface import MpmSurfaceMesh

CUBE_EDGE = 0.2
STACK_GAP = 0.02
GRID_SPACING = 0.04
PARTICLE_SPACING = 0.02
CUBE_COUNT_PER_AXIS = int(round(CUBE_EDGE / PARTICLE_SPACING))
PARTICLES_PER_BODY = CUBE_COUNT_PER_AXIS**3

FRICTION = 0.6
RIGID_BOX_SPECS = (
    ("lower_box", 0.4, "0.95 0.55 0.12 1"),
    ("middle_box", 0.5, "0.30 0.80 0.45 1"),
)
MPM_BODY_SPECS = (
    (
        "fixed_corotated",
        msd.ConstitutiveModel.fixed_corotated(youngs_modulus=3.2e4, poisson_ratio=0.38),
        500.0,
        FRICTION,
        (0.15, 0.65, 1.0),
    ),
    (
        "plasticine",
        msd.ConstitutiveModel.plasticine(youngs_modulus=3.2e4, poisson_ratio=0.3, yield_strain=0.055),
        400.0,
        FRICTION,
        (0.95, 0.42, 0.32),
    ),
)
ELASTIC_BODY_SPECS = tuple(
    (
        f"elastic_{layer}",
        msd.ConstitutiveModel.fixed_corotated(youngs_modulus=7.0e4 - 2e4 * index, poisson_ratio=0.43),
        500.0,
        FRICTION,
        color,
    )
    for index, (layer, color) in enumerate(
        (("bottom", (0.15, 0.65, 1.0)), ("middle", (0.95, 0.42, 0.32)), ("top", (0.92, 0.96, 1.0)))
    )
)
BODY_PRESETS = {"elastic": ELASTIC_BODY_SPECS, "mix": MPM_BODY_SPECS}

TIMESTEP = 0.00125
LOOP_STEPS = 2300
# Align grid layer k=5 slightly above z=0 (k=4..7 in one 4x4x4 sparse Z block)
# so quadratic B-spline stencils clamp above the floor instead of missing z=0.
FLOOR_CLAMP_Z = min(0.006, 0.2 * GRID_SPACING)
FLOOR_CONTACT_MARGIN = FLOOR_CLAMP_Z + min(0.0005, 0.05 * GRID_SPACING)
FLOOR_MIN_Z = 0.0
CONTACT_RECOVERY = msd.MpmContactRecovery(recovery_time=0.02, max_speed=0.2)
DOMAIN_LOWER = (-2.0, -2.0, FLOOR_CLAMP_Z - 4.0 * GRID_SPACING)
DOMAIN_UPPER = (2.0, 2.0, 1.65)
FLOOR_HALF_WIDTH = 2.5


def stack_height(body_specs):
    layers = len(body_specs) + len(RIGID_BOX_SPECS)
    return layers * CUBE_EDGE + (layers - 1) * STACK_GAP


def scene_inputs(*, preset="elastic", box_mass_scale=1.0, coupler="staggered", grid_backend="sparse", mesh=None):
    if not np.isfinite(box_mass_scale) or box_mass_scale <= 0:
        raise ValueError("box_mass_scale must be finite and positive")
    if grid_backend not in ("sparse", "dense"):
        raise ValueError("unknown grid backend")

    body_specs = BODY_PRESETS[preset]
    half_height = stack_height(body_specs) / 2
    half = CUBE_EDGE / 2
    box_xml = []
    for box_index, (name, base_mass, rgba) in enumerate(RIGID_BOX_SPECS):
        center_z = (2 * box_index + 1) * (CUBE_EDGE + STACK_GAP) + half
        mass = base_mass * box_mass_scale
        box_xml.append(
            f'<body name="{name}" pos="0 0 {center_z:.6f}"><freejoint/>'
            f'<geom name="{name}_geom" type="box" size="{half} {half} {half}" '
            f'mass="{mass:.6f}" friction="{FRICTION} 0 0" rgba="{rgba}"/></body>'
        )
    xml = (
        f'<mujoco><option timestep="{TIMESTEP}" gravity="0 0 -9.81"/>'
        f'<statistic center="0 0 {half_height:.6f}" extent="{half_height:.6f}"/>'
        '<visual><global azimuth="86" elevation="20"/></visual><worldbody>'
        f'<geom name="floor" type="plane" size="{FLOOR_HALF_WIDTH} {FLOOR_HALF_WIDTH} 0.02" '
        f'margin="{FLOOR_CONTACT_MARGIN:.6f}" friction="{FRICTION} 0 0" rgba="0.30 0.34 0.39 1"/>'
        f"{''.join(box_xml)}</worldbody></mujoco>"
    )
    world = load_mpm_world(xml, mesh=mesh)
    world.simulate_option.coupling_method = coupling_method(coupler)
    world.mpm_options = msd.MpmBuildOptions(
        msd.MpmSimulationDomain(DOMAIN_LOWER, DOMAIN_UPPER),
        GRID_SPACING,
        grid_backend=msd.MpmGridBackend.Sparse if grid_backend == "sparse" else msd.MpmGridBackend.Dense,
    )
    horizontal = (np.arange(CUBE_COUNT_PER_AXIS, dtype=np.float32) + 0.5 - CUBE_COUNT_PER_AXIS / 2) * PARTICLE_SPACING
    body_surfaces = []
    particle_offset = 0
    for body_index, (name, constitutive, density, mu, _color) in enumerate(body_specs):
        # MPM cubes occupy even layers, rigid boxes occupy odd layers.
        bottom = (2 * body_index) * (CUBE_EDGE + STACK_GAP)
        vertical = (np.arange(CUBE_COUNT_PER_AXIS, dtype=np.float32) + 0.5) * PARTICLE_SPACING + bottom
        points = np.stack(np.meshgrid(horizontal, horizontal, vertical, indexing="ij"), axis=-1).reshape(-1, 3)
        surface = np.any((points == points.min(axis=0)) | (points == points.max(axis=0)), axis=1)
        add_material_points(
            world,
            name,
            points,
            constitutive=constitutive,
            density=density,
            volume=PARTICLE_SPACING**3,
            friction=mu,
            priority=2,
            recovery=CONTACT_RECOVERY,
        )
        body_surfaces.append(particle_offset + np.flatnonzero(surface))
        particle_offset += len(points)

    return world, tuple(body_surfaces), body_specs


@dataclass
class Demo:
    model: SceneModel
    data: SceneData
    body_surfaces: tuple[np.ndarray, ...]
    body_specs: tuple
    preset: str
    steps: int = 0
    min_particle_z: float = float("inf")

    def step(self, count=1):
        for _ in range(count):
            self.model.step(self.data)
            self.steps += 1

    def _check_status_and_floor(self):
        particles = self.data.low.domains["particle"]
        mpm = self.data.low.domains["mpm"]
        positions = particles.position.numpy()[0]
        coupling_status = self.data.low.domains["coupler"].status.numpy()
        material_status = mpm.status.numpy()
        contact_status = mpm.contact_status.numpy()
        out_of_grid = mpm.out_of_grid_status.numpy()
        min_z = float(positions[:, 2].min())
        self.min_particle_z = min(self.min_particle_z, min_z)
        if (
            not np.isfinite(positions).all()
            or min_z < FLOOR_MIN_Z
            or np.any(coupling_status)
            or np.any(material_status & MPM_STATUS_FAILURE_MASK)
            or np.any(contact_status & MPM_CONTACT_STATUS_FAILURE_MASK)
            or np.any(out_of_grid)
        ):
            raise RuntimeError(
                f"invalid stack state at step {self.steps}: min_particle_z={min_z:.4f}, "
                f"coupler={coupling_status.tolist()}, material={material_status.tolist()}, "
                f"contact={contact_status.tolist()}, out_of_grid={out_of_grid.tolist()}"
            )
        return positions, coupling_status, material_status, contact_status

    def step_checked(self, count=1):
        for _ in range(count):
            self.model.step(self.data)
            self.steps += 1
            self._check_status_and_floor()

    def report(self):
        particles = self.data.low.domains["particle"]
        mpm = self.data.low.domains["mpm"]
        positions, coupling_status, material_status, contact_status = self._check_status_and_floor()
        velocities = particles.velocity.numpy()[0]
        rigid = self.data.low.domains["forward"].dof_kinematics
        rigid_pos, rigid_vel = rigid.pos.numpy()[0], rigid.vel.numpy()[0]
        if not all(np.isfinite(value).all() for value in (velocities, rigid_pos, rigid_vel)):
            raise RuntimeError(f"non-finite velocities or rigid state at step {self.steps}")
        body_z = {}
        for (name, *_), binding in zip(self.body_specs, self.model.low.mpm.bindings, strict=True):
            z = positions[binding.particles.start : binding.particles.end, 2]
            body_z[name] = [round(float(z.min()), 4), round(float(z.max()), 4)]
        box_z = {name: round(float(rigid_pos[7 * index + 2]), 4) for index, (name, _, _) in enumerate(RIGID_BOX_SPECS)}
        group = self.model.low.mpm.execution_groups[0]
        result = {
            "preset": self.preset,
            "steps": self.steps,
            "time_s": round(self.steps * TIMESTEP, 4),
            "min_particle_z": round(float(self.min_particle_z), 4),
            "box_center_z": box_z,
            "mpm_z_ranges": body_z,
            "material_status": material_status.tolist(),
            "contact_status": contact_status.tolist(),
            "coupler_status": coupling_status.tolist(),
        }
        if group.sparse_block_capacity is not None:
            result["sparse_active_blocks"] = int(mpm.active_grid_block_counts.numpy()[0, 0])
            result["sparse_block_capacity"] = int(group.sparse_block_capacity)
        return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    presets = parser.add_mutually_exclusive_group()
    presets.add_argument("--elastic", dest="preset", action="store_const", const="elastic")
    presets.add_argument("--mix", dest="preset", action="store_const", const="mix")
    parser.set_defaults(preset="elastic")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--steps", type=int, default=1000)
    parser.add_argument("--box-mass-scale", type=float, default=1.0, help="Scale factor for both rigid box masses")
    parser.add_argument("--coupler", choices=("staggered", "multirate"), default="staggered")
    parser.add_argument("--grid", choices=("sparse", "dense"), default="sparse")
    parser.add_argument("--describe", action="store_true")
    args = parser.parse_args()
    if args.steps < 1:
        parser.error("--steps must be positive")
    mesh = None
    if not (args.headless or args.describe):
        specs = BODY_PRESETS[args.preset]
        mesh = MpmSurfaceMesh([(CUBE_COUNT_PER_AXIS,) * 3] * len(specs), colors=[spec[-1] for spec in specs])
    try:
        world, body_surfaces, body_specs = scene_inputs(
            preset=args.preset,
            box_mass_scale=args.box_mass_scale,
            coupler=args.coupler,
            grid_backend=args.grid,
            mesh=mesh,
        )
    except ValueError as error:
        parser.error(str(error))

    model = SceneModel.from_world(world)
    if args.describe:
        group = model.low.mpm.execution_groups[0]
        print(
            json.dumps(
                {
                    "preset": args.preset,
                    "cube_edge": CUBE_EDGE,
                    "stack_gap": STACK_GAP,
                    "stack_height": round(stack_height(body_specs), 4),
                    "layers_bottom_to_top": [
                        layer[0]
                        for pair in zip_longest(body_specs, RIGID_BOX_SPECS)
                        for layer in pair
                        if layer is not None
                    ],
                    "mpm_body_count": len(group.multi_field_bodies),
                    "mpm_execution_groups": len(model.low.mpm.execution_groups),
                    "particles": model.low.mpm.particle_count,
                    "particles_per_body": PARTICLES_PER_BODY,
                    "grid_backend": args.grid,
                    "grid_spacing": GRID_SPACING,
                    "sparse_block_capacity": group.sparse_block_capacity,
                    "grid_nodes": model.low.mpm.grid_node_capacity,
                    "coupler": args.coupler,
                    "substeps": group.fixed_substep_count,
                    "substep_dt": group.substep_dt,
                },
                indent=2,
            )
        )
        return

    demo = Demo(model, SceneData(model), body_surfaces, body_specs, args.preset)
    if args.headless:
        demo.step(1)
        wp.synchronize()
        demo.data.reset(demo.model)
        demo.steps = 0
        demo.min_particle_z = float("inf")
        wp.synchronize()
        started = perf_counter()
        demo.step_checked(args.steps)
        wp.synchronize()
        elapsed = perf_counter() - started
        state = demo.report()
        state.update(
            wall_time_s=round(elapsed, 3),
            mean_step_ms=round(1000.0 * elapsed / args.steps, 3),
            realtime_factor=round(args.steps * TIMESTEP / elapsed, 2),
        )
        print(json.dumps(state, indent=2))
        return

    from motrixsim.gpu.render import RenderApp

    renderer = RenderApp()
    renderer.launch(demo.model)
    height = stack_height(body_specs)
    renderer.system_camera.set_view(lookat=(0, 0, height / 2), distance=1.45 * height, elevation=-15, azimuth=52)
    surface = np.concatenate(demo.body_surfaces)

    def frame(_index, count):
        for _ in range(count):
            if demo.steps >= LOOP_STEPS:
                demo.data.reset(demo.model)
                demo.steps = 0
            demo.step()
        mesh.update(demo.data, surface)
        return demo.data

    renderer.render_loop(frame)


if __name__ == "__main__":
    main()
