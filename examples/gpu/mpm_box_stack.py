# Copyright (C) 2020-2026 Motphys Technology Co., Ltd. All Rights Reserved.
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
# http://www.apache.org/licenses/LICENSE-2.0

"""Stack four rigid boxes with two MPM cushions on a plane.

Uses two-way rigid-MPM coupling. From bottom to top: 0.1 m soft cube, 0.2 m box,
0.3 m box, 0.15 m soft cube, 0.4 m box, and 0.5 m box.
Rigid box masses are independently set to 0.5, 1, 2 and 1 kg by default.
All objects start at rest with 25 mm gaps between stacked objects.
The bottom cushion rests on the plane. The soft material uses
E = 50 kPa and nu = 0.4.

Run with a viewer, or use --headless --steps 1000 for a checked simulation.
Use --describe to build and inspect the scene without allocating runtime data.
"""

from __future__ import annotations

import argparse
import json
from dataclasses import dataclass

import numpy as np
from _mpm_points import add_material_points, coupling_method
from mpm_scene import load_mpm_world
from mpm_surface import MpmSurfaceMesh

from motrixsim import msd
from motrixsim.gpu.data import SceneData
from motrixsim.gpu.mpm import MPM_CONTACT_STATUS_FAILURE_MASK
from motrixsim.gpu.mpm.constitutive import MPM_STATUS_FAILURE_MASK
from motrixsim.gpu.simulator.sim_model import SceneModel

MPM_EDGES = (0.1, 0.15)  # Bottom cushion and cushion between the 0.3/0.4 m boxes.
MPM_BODY_COUNT = len(MPM_EDGES)
BOX_EDGE = 0.2
BOX_MASS = 0.5
UPPER_BOX_EDGE = 0.3
UPPER_BOX_MASS = 1.0
TOP_BOX_EDGE = 0.4
TOP_BOX_MASS = 2.0
CAP_BOX_EDGE = 0.5
CAP_BOX_MASS = 1.0
DENSITY = 800.0
YOUNGS_MODULUS = 0.5e5
POISSON_RATIO = 0.4
FRICTION = 0.6
STACK_GAP = 0.025
GRID_SPACING = 0.04
PARTICLE_SPACING = 0.005
MPM_COUNTS_PER_AXIS = tuple(int(round(edge / PARTICLE_SPACING)) for edge in MPM_EDGES)
MPM_PARTICLE_COUNTS = tuple(count**3 for count in MPM_COUNTS_PER_AXIS)
STACK_HEIGHT = sum(MPM_EDGES) + BOX_EDGE + UPPER_BOX_EDGE + TOP_BOX_EDGE + CAP_BOX_EDGE + 5 * STACK_GAP
TIMESTEP = 0.002
LOOP_STEPS = 2000
# Fixed MPM bounds cover the cushions, their fall to the floor, and motion margin.
# Rigid boxes may extend outside this domain; adding boxes must not enlarge it.
# Increase these bounds only if the MPM particles need more travel space.
DOMAIN_LOWER = (-1.5, -1.5, -0.15)
DOMAIN_UPPER = (1.5, 1.5, 1.5)
DOMAIN_HORIZONTAL_SPAN = DOMAIN_UPPER[0] - DOMAIN_LOWER[0]
FLOOR_HALF_WIDTH = 2.5  # Viewer floor extent is independent of the MPM grid.


def scene_inputs(
    youngs_modulus=YOUNGS_MODULUS, poisson_ratio=POISSON_RATIO, box_mass=BOX_MASS, coupler="staggered", *, mesh=None
):
    if not np.isfinite(box_mass) or box_mass <= 0:
        raise ValueError("box mass must be finite and positive")
    # Cell-centered sampling at the configured particle spacing.
    body_points, body_surfaces = [], []
    bottoms = (0.0, MPM_EDGES[0] + BOX_EDGE + UPPER_BOX_EDGE + 3 * STACK_GAP)
    for edge, count, bottom in zip(MPM_EDGES, MPM_COUNTS_PER_AXIS, bottoms):
        horizontal = (np.arange(count) + 0.5) * PARTICLE_SPACING - edge / 2
        vertical = (np.arange(count) + 0.5) * PARTICLE_SPACING + bottom
        points = np.stack(np.meshgrid(horizontal, horizontal, vertical, indexing="ij"), axis=-1).reshape(-1, 3)
        points = points.astype(np.float32)
        body_points.append(points)
        body_surfaces.append(np.any((points == points.min(axis=0)) | (points == points.max(axis=0)), axis=1))
    # Keep both cushions in one point set, in the same order as the render meshes.
    points = np.concatenate(body_points)
    surface = np.concatenate(body_surfaces)
    box_center_z = MPM_EDGES[0] + STACK_GAP + BOX_EDGE / 2
    upper_box_center_z = box_center_z + BOX_EDGE / 2 + STACK_GAP + UPPER_BOX_EDGE / 2
    top_box_center_z = bottoms[1] + MPM_EDGES[1] + STACK_GAP + TOP_BOX_EDGE / 2
    cap_box_center_z = top_box_center_z + TOP_BOX_EDGE / 2 + STACK_GAP + CAP_BOX_EDGE / 2
    xml = (
        f'<mujoco><option timestep="{TIMESTEP}" gravity="0 0 -9.81"/>'
        f'<statistic center="0 0 {STACK_HEIGHT / 2}" extent="{0.35 * STACK_HEIGHT}"/>'
        '<visual><global azimuth="90" elevation="0"/></visual><worldbody>'
        f'<geom name="floor" type="box" pos="0 0 -0.02" size="{FLOOR_HALF_WIDTH} {FLOOR_HALF_WIDTH} 0.02" '
        f'friction="{FRICTION} 0 0" rgba="0.35 0.38 0.42 1"/>'
        f'<body name="box" pos="0 0 {box_center_z}"><freejoint/>'
        f'<geom name="box_geom" type="box" size="{BOX_EDGE / 2} {BOX_EDGE / 2} {BOX_EDGE / 2}" '
        f'mass="{box_mass}" friction="{FRICTION} 0 0" rgba="0.95 0.5 0.08 1"/>'
        "</body>"
        f'<body name="upper_box" pos="0 0 {upper_box_center_z}"><freejoint/>'
        f'<geom name="upper_box_geom" type="box" '
        f'size="{UPPER_BOX_EDGE / 2} {UPPER_BOX_EDGE / 2} {UPPER_BOX_EDGE / 2}" '
        f'mass="{UPPER_BOX_MASS}" friction="{FRICTION} 0 0" rgba="0.35 0.85 0.45 1"/>'
        "</body>"
        f'<body name="top_box" pos="0 0 {top_box_center_z}"><freejoint/>'
        f'<geom name="top_box_geom" type="box" '
        f'size="{TOP_BOX_EDGE / 2} {TOP_BOX_EDGE / 2} {TOP_BOX_EDGE / 2}" '
        f'mass="{TOP_BOX_MASS}" friction="{FRICTION} 0 0" rgba="0.65 0.4 0.9 1"/>'
        "</body>"
        f'<body name="cap_box" pos="0 0 {cap_box_center_z}"><freejoint/>'
        f'<geom name="cap_box_geom" type="box" '
        f'size="{CAP_BOX_EDGE / 2} {CAP_BOX_EDGE / 2} {CAP_BOX_EDGE / 2}" '
        f'mass="{CAP_BOX_MASS}" friction="{FRICTION} 0 0" rgba="0.9 0.3 0.3 1"/>'
        "</body></worldbody></mujoco>"
    )
    world = load_mpm_world(xml, mesh=mesh)
    world.simulate_option.coupling_method = coupling_method(coupler)
    world.mpm_options = msd.MpmBuildOptions(
        msd.MpmSimulationDomain(DOMAIN_LOWER, DOMAIN_UPPER),
        GRID_SPACING,
        contact_method=msd.MpmContactMethod.Particle,
    )
    add_material_points(
        world,
        "cushions",
        points,
        constitutive=msd.ConstitutiveModel.fixed_corotated(youngs_modulus, poisson_ratio),
        density=DENSITY,
        volume=PARTICLE_SPACING**3,
        friction=FRICTION,
        priority=2,
    )
    return world, surface


@dataclass
class Demo:
    model: SceneModel
    data: SceneData
    surface: np.ndarray
    steps: int = 0

    def step(self, count=1):
        for _ in range(count):
            self.model.step(self.data)
            self.steps += 1

    def report(self):
        particles = self.data.low.domains["particle"]
        mpm = self.data.low.domains["mpm"]
        positions, velocities = particles.position.numpy()[0], particles.velocity.numpy()[0]
        rigid = self.data.low.domains["forward"].dof_kinematics
        rigid_pos, rigid_vel = rigid.pos.numpy()[0], rigid.vel.numpy()[0]
        coupling_status = self.data.low.domains["coupler"].status.numpy()
        material_status = mpm.status.numpy()
        contact_status = mpm.contact_status.numpy()
        out_of_grid = mpm.out_of_grid_status.numpy()
        if (
            not all(np.isfinite(value).all() for value in (positions, velocities, rigid_pos, rigid_vel))
            or np.any(coupling_status)
            or np.any(material_status & MPM_STATUS_FAILURE_MASK)
            or np.any(contact_status & MPM_CONTACT_STATUS_FAILURE_MASK)
            or np.any(out_of_grid)
        ):
            raise RuntimeError(
                f"invalid stack state at step {self.steps}: coupler={coupling_status.tolist()}, "
                f"material={material_status.tolist()}, contact={contact_status.tolist()}, "
                f"out_of_grid={out_of_grid.tolist()}"
            )
        return {
            "steps": self.steps,
            "time": self.steps * TIMESTEP,
            "box_center": rigid_pos[:3].tolist(),
            "box_velocity": rigid_vel.tolist(),
            "particle_center": positions.mean(axis=0, dtype=np.float64).tolist(),
            "particle_height_range": [float(positions[:, 2].min()), float(positions[:, 2].max())],
            "material_status": material_status.tolist(),
            "coupler_status": coupling_status.tolist(),
        }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--steps", type=int, default=1000)
    parser.add_argument("--youngs-modulus", type=float, default=YOUNGS_MODULUS)
    parser.add_argument("--poisson-ratio", type=float, default=POISSON_RATIO)
    parser.add_argument(
        "--box-mass", type=float, default=BOX_MASS, help="Lowest box mass in kg; other box masses are independent"
    )
    parser.add_argument("--coupler", choices=("staggered", "multirate"), default="staggered")
    parser.add_argument("--describe", action="store_true")
    args = parser.parse_args()
    if args.steps < 1:
        parser.error("steps must be positive")
    mesh = (
        MpmSurfaceMesh([(count,) * 3 for count in MPM_COUNTS_PER_AXIS])
        if not (args.headless or args.describe)
        else None
    )
    try:
        world, surface = scene_inputs(args.youngs_modulus, args.poisson_ratio, args.box_mass, args.coupler, mesh=mesh)
        model = SceneModel.from_world(world)
    except ValueError as error:
        parser.error(str(error))
    if args.describe:
        group = model.low.mpm.execution_groups[0]
        print(
            json.dumps(
                {
                    "mpm_edges": MPM_EDGES,
                    "mpm_body_count": MPM_BODY_COUNT,
                    "mpm_volumes": [edge**3 for edge in MPM_EDGES],
                    "mpm_masses": [DENSITY * edge**3 for edge in MPM_EDGES],
                    "particles": model.low.mpm.particle_count,
                    "particles_per_body": MPM_PARTICLE_COUNTS,
                    "mpm_execution_groups": len(model.low.mpm.execution_groups),
                    "box_edge": BOX_EDGE,
                    "box_volume": BOX_EDGE**3,
                    "box_mass": args.box_mass,
                    "upper_box_edge": UPPER_BOX_EDGE,
                    "upper_box_mass": UPPER_BOX_MASS,
                    "top_box_edge": TOP_BOX_EDGE,
                    "top_box_mass": TOP_BOX_MASS,
                    "cap_box_edge": CAP_BOX_EDGE,
                    "cap_box_mass": CAP_BOX_MASS,
                    "youngs_modulus": args.youngs_modulus,
                    "poisson_ratio": args.poisson_ratio,
                    "bulk_modulus": args.youngs_modulus / (3 * (1 - 2 * args.poisson_ratio)),
                    "shear_modulus": args.youngs_modulus / (2 * (1 + args.poisson_ratio)),
                    "stack_gap": STACK_GAP,
                    "coupler": args.coupler,
                    "substeps": group.fixed_substep_count,
                    "substep_dt": group.substep_dt,
                    "grid_nodes": model.low.mpm.grid_node_capacity,
                    "domain_lower": DOMAIN_LOWER,
                    "domain_upper": DOMAIN_UPPER,
                    "domain_horizontal_span": DOMAIN_HORIZONTAL_SPAN,
                }
            )
        )
        return
    demo = Demo(model, SceneData(model), surface)
    if args.headless:
        state = demo.report()
        minimum_box_height = state["box_center"][2]
        for _ in range(args.steps):
            demo.step()
            state = demo.report()
            minimum_box_height = min(minimum_box_height, state["box_center"][2])
        state["minimum_box_center_height"] = minimum_box_height
        print(json.dumps(state))
        return

    from motrixsim import run
    from motrixsim.gpu.render import RenderApp

    particles = demo.data.low.domains["particle"]

    def advance():
        if demo.steps >= LOOP_STEPS:
            demo.data.reset(demo.model)
            demo.steps = 0
        demo.step()

    with RenderApp() as renderer:
        renderer.launch(demo.model)

        def render_frame():
            demo.data.render_deformable_geometry = mesh.frame(particles.position.numpy()[0, demo.surface])
            renderer.sync(demo.data)

        run.render_loop(TIMESTEP, 60, advance, render_frame)


if __name__ == "__main__":
    main()
