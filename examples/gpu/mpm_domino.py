# Copyright (C) 2020-2026 Motphys Technology Co., Ltd. All Rights Reserved.
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
# http://www.apache.org/licenses/LICENSE-2.0

"""Domino: launch an elastic MPM block into a circular rigid-box layout.

Each box measures 0.15 x 0.05 x 0.675 m in its local x/y/z directions.
The 0.675 m dimension is vertical. Local x points radially outward and local y
is tangent to the circle. All orange boxes are removed;
blue and green have three boxes each, and purple retains its first at 285 degrees.
The original slots at 15, 45, 75, 315 and 345 degrees are empty.

All dominoes start upright and at rest, 1 mm above a static box's top at z=0.
The floor box spans the MPM domain in X/Y, with thickness set by FLOOR_THICKNESS.
A 0.25 x 0.05 x 0.15 m MPM block (local x/y/z) starts 0.08 m from the purple
box along its positive local-y face normal. Its center is level with the
box's top at z=0.676 m, so its lower half faces the box's side. It launches
along negative local y, perpendicular to the purple box's broad face.
The MPM block's local axes are aligned with the purple box's axes.
An optional vertical static wall guards the +X boundary behind the launch,
inset by three grid cells. It is enabled by default.
Run normally for the viewer, --describe to inspect the scene without runtime
allocation, or --headless --steps 1000 for checked simulation.
"""

from __future__ import annotations

import argparse
import json

import numpy as np
from _mpm_points import add_material_points
from mpm_scene import load_mpm_world
from mpm_surface import MpmSurfaceMesh

from motrixsim import msd
from motrixsim.gpu.data import SceneData
from motrixsim.gpu.mpm import MPM_CONTACT_STATUS_FAILURE_MASK
from motrixsim.gpu.mpm.constitutive import MPM_STATUS_FAILURE_MASK
from motrixsim.gpu.simulator.sim_model import SceneModel

SCENE_SCALE = 0.5  # Scale geometry while keeping particle/grid spacing fixed.
THICKNESS_SCALE = 1.0  # 0.05 m thickness after scene scaling: two grid cells.
BOX_SIZE = tuple(SCENE_SCALE * size for size in (0.3, 0.1 * THICKNESS_SCALE, 1.35))
BOX_MASS = 0.2  # Independently configured mass in kg per box.
BOXES_PER_QUADRANT = 3
RING_SLOT_COUNT = 4 * BOXES_PER_QUADRANT
ACTIVE_SLOTS = tuple(i for i in range(RING_SLOT_COUNT) if i not in (0, 1, 2, 10, 11))
BOX_COUNT = len(ACTIVE_SLOTS)
RING_RADIUS = SCENE_SCALE * 0.6 + 0.12
FLOOR_GAP = SCENE_SCALE * 0.002
FRICTION = 1.0  # MPM contact priority=2 preserves this value against rigid surfaces.
BOX_FRICTION = 0.9
BOX_CONTACT_TIME_CONSTANT = 0.01  # Seconds; default 0.02. Larger values soften box-box contact.
BOX_CONTACT_DAMPING_RATIO = 1.0
FLOOR_FRICTION = 1.5  # Floor priority=1 overrides box priority=0.
TIMESTEP = 0.002
LOOP_STEPS = 1300  # Reset the viewer scene after this many physics steps.
MPM_SIZE = (0.25, 0.05, 0.15)  # Local length, thickness (launch axis), height.
MPM_HEIGHT_OFFSET = -MPM_SIZE[2] / 2  # Bottom relative to domino top: overlap the upper side by half the soft height.
MPM_CENTER_Z = FLOOR_GAP + BOX_SIZE[2] + MPM_SIZE[2] / 2 + MPM_HEIGHT_OFFSET
MPM_DENSITY = 400.0
YOUNGS_MODULUS = 0.15e5
POISSON_RATIO = 0.20
PARTICLE_SPACING = 0.005
MPM_PARTICLE_SHAPE = tuple(round(extent / PARTICLE_SPACING) for extent in MPM_SIZE)
GRID_SPACING = 0.025
FLOOR_THICKNESS = 4 * GRID_SPACING  # Full height; keep the top face at z=0.
LAUNCH_SPEED = 0.5  # m/s.
LAUNCH_FACE_GAP = 0.08
LAUNCH_DISTANCE = (BOX_SIZE[1] + MPM_SIZE[1]) / 2 + LAUNCH_FACE_GAP
PURPLE_TARGET_INDEX = ACTIVE_SLOTS.index(9)  # Remaining purple box (285 degrees).
DOMAIN_HORIZONTAL_PADDING = 0.25  # Extend both sides of each horizontal axis.
DOMAIN_LOWER = (-SCENE_SCALE - DOMAIN_HORIZONTAL_PADDING, -SCENE_SCALE - DOMAIN_HORIZONTAL_PADDING, -0.1)
DOMAIN_UPPER = (SCENE_SCALE + DOMAIN_HORIZONTAL_PADDING, SCENE_SCALE + DOMAIN_HORIZONTAL_PADDING, 0.9)
ENABLE_BACK_WALL = True  # Toggle the right-side plane's geometry and collision together.
BACK_WALL_INSET = 3 * GRID_SPACING
BACK_WALL_X = DOMAIN_UPPER[0] - BACK_WALL_INSET  # +X is behind the current launch direction.
QUADRANT_COLORS = (
    (0.95, 0.5, 0.15, 1.0),
    (0.3, 0.7, 1.0, 1.0),
    (0.35, 0.85, 0.45, 1.0),
    (0.7, 0.45, 0.95, 1.0),
)


def initial_layout():
    angles = (np.array(ACTIVE_SLOTS) + 0.5) * (2 * np.pi / RING_SLOT_COUNT)
    positions = np.column_stack(
        (
            RING_RADIUS * np.cos(angles),
            RING_RADIUS * np.sin(angles),
            np.full(BOX_COUNT, BOX_SIZE[2] / 2 + FLOOR_GAP),
        )
    )
    return angles, positions


def projectile_geometry():
    angles, boxes = initial_layout()
    angle = angles[PURPLE_TARGET_INDEX]
    front_normal = np.array([-np.sin(angle), np.cos(angle), 0.0])
    center = boxes[PURPLE_TARGET_INDEX] + LAUNCH_DISTANCE * front_normal
    center[2] = MPM_CENTER_Z
    direction = -front_normal
    # Fit each axis exactly, including thicknesses not divisible by the target spacing.
    axes = [
        (np.arange(count) + 0.5) * (extent / count) - extent / 2 for count, extent in zip(MPM_PARTICLE_SHAPE, MPM_SIZE)
    ]
    local = np.stack(np.meshgrid(*axes, indexing="ij"), axis=-1).reshape(-1, 3)
    surface = np.any((local == local.min(axis=0)) | (local == local.max(axis=0)), axis=1)
    rotation = np.array(
        [
            [np.cos(angle), -np.sin(angle), 0.0],
            [np.sin(angle), np.cos(angle), 0.0],
            [0.0, 0.0, 1.0],
        ]
    )
    return (local @ rotation.T + center).astype(np.float32), surface, center, direction


def build_scene(*, mesh=None):
    points, surface, _, direction = projectile_geometry()
    world = load_mpm_world(scene_xml(), mesh=mesh)
    world.simulate_option.coupling_method = msd.CouplingMethod.Staggered
    world.mpm_options = msd.MpmBuildOptions(
        msd.MpmSimulationDomain(DOMAIN_LOWER, DOMAIN_UPPER),
        GRID_SPACING,
        # Resolve simultaneous contacts with smaller MPM steps.
        max_substep_dt=0.0005,
        contact_method=msd.MpmContactMethod.Particle,
    )
    add_material_points(
        world,
        "projectile",
        points,
        constitutive=msd.ConstitutiveModel.fixed_corotated(YOUNGS_MODULUS, POISSON_RATIO),
        density=MPM_DENSITY,
        volume=float(np.prod(MPM_SIZE) / len(points)),
        friction=FRICTION,
        priority=2,
        velocity=msd.DeformableInitialVelocity.uniform(direction * LAUNCH_SPEED),
    )
    # Fallen dominoes can create several simultaneous box and floor contacts.
    return SceneModel.from_world(world, max_contact_constraints=512), surface


def scene_xml():
    angles, positions = initial_layout()
    size = " ".join(str(value / 2) for value in BOX_SIZE)
    bodies = []
    for slot, angle, position in zip(ACTIVE_SLOTS, angles, positions):
        pos = " ".join(str(value) for value in position)
        color = " ".join(str(value) for value in QUADRANT_COLORS[slot // BOXES_PER_QUADRANT])
        bodies.append(
            f'<body name="domino_{slot + 1:02d}" pos="{pos}" '
            f'quat="{np.cos(angle / 2)} 0 0 {np.sin(angle / 2)}"><freejoint/>'
            f'<geom name="domino_geom_{slot + 1:02d}" type="box" size="{size}" '
            f'solref="{BOX_CONTACT_TIME_CONSTANT} {BOX_CONTACT_DAMPING_RATIO}" '
            f'mass="{BOX_MASS}" friction="{BOX_FRICTION} 0 0" priority="0" rgba="{color}"/>'
            "</body>"
        )
    return (
        f'<mujoco><option timestep="{TIMESTEP}" gravity="0 0 -9.81"/><worldbody>'
        f'<geom name="floor" type="box" '
        f'pos="{(DOMAIN_LOWER[0] + DOMAIN_UPPER[0]) / 2} '
        f'{(DOMAIN_LOWER[1] + DOMAIN_UPPER[1]) / 2} {-FLOOR_THICKNESS / 2}" '
        f'size="{(DOMAIN_UPPER[0] - DOMAIN_LOWER[0]) / 2} '
        f'{(DOMAIN_UPPER[1] - DOMAIN_LOWER[1]) / 2} {FLOOR_THICKNESS / 2}" '
        f'friction="{FLOOR_FRICTION} 0 0" priority="1" rgba="0.35 0.38 0.42 1"/>'
        + (
            # Rotate local +Z to world -X and place the inner face at BACK_WALL_X.
            f'<geom name="back_wall" type="box" '
            f'pos="{BACK_WALL_X + 0.02} {(DOMAIN_LOWER[1] + DOMAIN_UPPER[1]) / 2} '
            f'{(DOMAIN_LOWER[2] + DOMAIN_UPPER[2]) / 2}" '
            f'quat="{np.sqrt(0.5)} 0 {-np.sqrt(0.5)} 0" '
            f'size="{(DOMAIN_UPPER[2] - DOMAIN_LOWER[2]) / 2} '
            f'{(DOMAIN_UPPER[1] - DOMAIN_LOWER[1]) / 2} 0.02" '
            f'friction="{FLOOR_FRICTION} 0 0" priority="1" rgba="0.45 0.48 0.52 1"/>'
            if ENABLE_BACK_WALL
            else ""
        )
        + "".join(bodies)
        + "</worldbody></mujoco>"
    )


def report(data, steps):
    rigid = data.low.domains["forward"].dof_kinematics
    positions, velocities = rigid.pos.numpy(), rigid.vel.numpy()
    if not np.isfinite(positions).all() or not np.isfinite(velocities).all():
        raise RuntimeError(f"nonfinite domino state at step {steps}")
    particles = data.low.domains["particle"]
    particle_positions, particle_velocities = particles.position.numpy()[0], particles.velocity.numpy()[0]
    mpm = data.low.domains["mpm"]
    flags = {
        "material": mpm.status.numpy(),
        "contact": mpm.contact_status.numpy(),
        "out_of_grid": mpm.out_of_grid_status.numpy(),
        "coupler": data.low.domains["coupler"].status.numpy(),
    }
    if (
        not np.isfinite(particle_positions).all()
        or not np.isfinite(particle_velocities).all()
        or np.any(flags["material"] & MPM_STATUS_FAILURE_MASK)
        or np.any(flags["contact"] & MPM_CONTACT_STATUS_FAILURE_MASK)
        or any(np.any(flags[name]) for name in ("out_of_grid", "coupler"))
    ):
        raise RuntimeError(f"invalid MPM state at step {steps}: {flags}")
    return {
        "steps": steps,
        "time": steps * TIMESTEP,
        "rigid_positions": positions.tolist(),
        "rigid_velocities": velocities.tolist(),
        "mpm_center": particle_positions.mean(axis=0, dtype=np.float64).tolist(),
        "mpm_mean_velocity": particle_velocities.mean(axis=0, dtype=np.float64).tolist(),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--describe", action="store_true")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--steps", type=int, default=1000)
    args = parser.parse_args()
    if args.steps < 1:
        parser.error("steps must be positive")
    mesh = MpmSurfaceMesh((MPM_PARTICLE_SHAPE,)) if not (args.headless or args.describe) else None
    model, surface = build_scene(mesh=mesh)
    if args.describe:
        angles, positions = initial_layout()
        _, _, center, direction = projectile_geometry()
        print(
            json.dumps(
                {
                    "box_count": BOX_COUNT,
                    "boxes_per_quadrant": np.bincount(np.floor(angles / (np.pi / 2)).astype(int), minlength=4).tolist(),
                    "box_size": BOX_SIZE,
                    "box_mass": BOX_MASS,
                    "ring_radius": RING_RADIUS,
                    "floor_gap": FLOOR_GAP,
                    "timestep": TIMESTEP,
                    "back_wall_enabled": ENABLE_BACK_WALL,
                    "back_wall_x": BACK_WALL_X,
                    "back_wall_normal": [-1, 0, 0],
                    "back_wall_inset": BACK_WALL_INSET,
                    "box_friction": BOX_FRICTION,
                    "floor_friction": FLOOR_FRICTION,
                    "mpm_friction": FRICTION,
                    "mpm_enabled": model.low.mpm is not None and model.low.mpm.particle_count > 0,
                    "angles_degrees": np.rad2deg(angles).tolist(),
                    "centers": positions.tolist(),
                    "mpm_size": MPM_SIZE,
                    "mpm_center": center.tolist(),
                    "mpm_mass": float(MPM_DENSITY * np.prod(MPM_SIZE)),
                    "launch_direction": direction.tolist(),
                    "launch_velocity": (direction * LAUNCH_SPEED).tolist(),
                    "target": f"domino_{ACTIVE_SLOTS[PURPLE_TARGET_INDEX] + 1:02d}",
                    "launch_distance": LAUNCH_DISTANCE,
                    "youngs_modulus": YOUNGS_MODULUS,
                    "poisson_ratio": POISSON_RATIO,
                    "mpm_particles": model.low.mpm.particle_count,
                    "grid_nodes": model.low.mpm.grid_node_capacity,
                    "substeps": model.low.mpm.execution_groups[0].fixed_substep_count,
                }
            )
        )
        return
    data = SceneData(model)
    if args.headless:
        state = report(data, 0)
        for step in range(1, args.steps + 1):
            model.step(data)
            state = report(data, step)
        print(json.dumps(state))
        return

    from motrixsim import run
    from motrixsim.gpu.render import RenderApp

    particles = data.low.domains["particle"]
    steps = 0

    def advance():
        nonlocal steps
        if steps >= LOOP_STEPS:
            data.reset(model)
            steps = 0
        model.step(data)
        steps += 1

    with RenderApp() as renderer:
        renderer.launch(model)
        renderer.system_camera.set_view(lookat=(0, 0, 0.15), distance=1.95, elevation=-4, azimuth=90)

        def render_frame():
            data.render_deformable_geometry = mesh.frame(particles.position.numpy()[0, surface])
            renderer.sync(data)

        run.render_loop(TIMESTEP, 60, advance, render_frame)


if __name__ == "__main__":
    main()
