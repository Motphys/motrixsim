# Copyright (C) 2020-2026 Motphys Technology Co., Ltd. All Rights Reserved.
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
# http://www.apache.org/licenses/LICENSE-2.0


"""Compare identical MPM beams with one central support and two outer supports.

Beam: length 0.2 * 2/3 m along X, with a 0.025 x 0.025 m Y/Z cross-section.
Supports: fixed boxes with a 0.025 m square footprint. The first beam is at Y=-0.035;
the second is at Y=+0.035 with supports shifted outward by 0.025 m from
the 1/5 and 4/5 positions (support centers X=-0.065 and +0.065 m).
Run normally for the viewer, --describe for construction only, or
--headless --steps 1000 for checked simulation.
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

BEAM_SIZE = (0.2 * 2 / 3, 0.025, 0.025)  # Both beams: shorten X to 2/3; keep cross-section.
SUPPORT_SIZE = (0.025, 0.025, 0.052)  # Top raised by 2 mm; base stays at z=0.
BEAM_BOTTOM_Z = 0.10  # Release height above the floor, independent of the supports.
RELEASE_GAP = BEAM_BOTTOM_Z - SUPPORT_SIZE[2]
BEAM_CENTER = (0.0, 0.0, BEAM_BOTTOM_Z + BEAM_SIZE[2] / 2)
BEAM_Y_OFFSETS = (-0.035, 0.035)  # Symmetric about the floor center, 0.07 m apart.
SUPPORT_FRACTIONS = ((0.5,), (1 / 5, 4 / 5))  # Fractions measured from each beam's left end.
PAIRED_SUPPORT_OUTWARD_SHIFT = 0.025  # Each support in the second lane moves away from the midpoint.
DENSITY = 400.0
YOUNGS_MODULUS = 0.7e5
POISSON_RATIO = 0.22
FRICTION = 0.8
GRID_SPACING = 0.005  # Five grid cells across the beam thickness; finer grid contact.
PARTICLE_SPACING = 0.0025  # Keep two material points per grid axis.
BEAM_PARTICLE_SHAPE = tuple(max(1, round(extent / PARTICLE_SPACING)) for extent in BEAM_SIZE)
PARTICLE_RENDER_RADIUS = PARTICLE_SPACING * 0.6  # Reference radius for the legacy headless clearance metric.
TIMESTEP = 0.002
LOOP_STEPS = 1850
DOMAIN_LOWER = (-0.18, -0.12, -0.05)
DOMAIN_UPPER = (0.18, 0.12, 0.28)
BOUNDARY_RESET_MARGIN = 3 * GRID_SPACING


def beam_geometry():
    axes = [(np.arange(n) + 0.5) * extent / n - extent / 2 for n, extent in zip(BEAM_PARTICLE_SHAPE, BEAM_SIZE)]
    local = np.stack(np.meshgrid(*axes, indexing="ij"), axis=-1).reshape(-1, 3)
    surface = np.any((local == local.min(0)) | (local == local.max(0)), axis=1)
    points = np.concatenate([local + BEAM_CENTER + (0, y, 0) for y in BEAM_Y_OFFSETS])
    return points.astype(np.float32), np.tile(surface, len(BEAM_Y_OFFSETS))


def build_scene(*, mesh=None):
    points, surface = beam_geometry()
    world = load_mpm_world(scene_xml(), mesh=mesh)
    world.mpm_options = msd.MpmBuildOptions(
        msd.MpmSimulationDomain(DOMAIN_LOWER, DOMAIN_UPPER),
        GRID_SPACING,
        contact_method=msd.MpmContactMethod.Particle,
    )
    add_material_points(
        world,
        "beams",
        points,
        constitutive=msd.ConstitutiveModel.fixed_corotated(YOUNGS_MODULUS, POISSON_RATIO),
        density=DENSITY,
        volume=float(len(BEAM_Y_OFFSETS) * np.prod(BEAM_SIZE) / len(points)),
        friction=FRICTION,
        priority=2,
    )
    return SceneModel.from_world(world), surface


def support_x(lane, fraction):
    offset = (fraction - 0.5) * BEAM_SIZE[0]
    if lane == 1:
        offset += float(np.sign(offset)) * PAIRED_SUPPORT_OUTWARD_SHIFT
    return BEAM_CENTER[0] + offset


def scene_xml():
    half = tuple(value / 2 for value in SUPPORT_SIZE)
    supports = []
    for lane, (y, fractions) in enumerate(zip(BEAM_Y_OFFSETS, SUPPORT_FRACTIONS)):
        for index, fraction in enumerate(fractions):
            x = support_x(lane, fraction)
            supports.append(
                f'<geom name="support_{lane + 1}_{index + 1}" type="box" '
                f'pos="{x} {BEAM_CENTER[1] + y} {half[2]}" size="{half[0]} {half[1]} {half[2]}" '
                f'friction="{FRICTION} 0 0" rgba="0.35 0.55 0.75 1"/>'
            )
    return (
        f'<mujoco><option timestep="{TIMESTEP}" gravity="0 0 -9.81"/><worldbody>'
        f'<geom name="floor" type="box" pos="0 0 -0.01" '
        f'size="{(DOMAIN_UPPER[0] - DOMAIN_LOWER[0]) / 2} '
        f'{(DOMAIN_UPPER[1] - DOMAIN_LOWER[1]) / 2} 0.01" '
        f'friction="{FRICTION} 0 0" rgba="0.35 0.38 0.42 1"/>' + "".join(supports) + "</worldbody></mujoco>"
    )


def checked_positions(data):
    particles = data.low.domains["particle"]
    points = particles.position.numpy()[0]
    mpm = data.low.domains["mpm"]
    if not np.isfinite(points).all() or not np.isfinite(particles.velocity.numpy()).all():
        raise RuntimeError("Nonfinite particle state")
    if (
        np.any(mpm.status.numpy() & MPM_STATUS_FAILURE_MASK)
        or np.any(mpm.out_of_grid_status.numpy())
        or np.any(mpm.contact_status.numpy() & MPM_CONTACT_STATUS_FAILURE_MASK)
    ):
        raise RuntimeError("MPM material, domain, or contact status failed")
    return points


def support_gap_report(positions):
    """Measure particles whose XY centers lie over each support top.

    The sphere clearance is kept for comparison with older runs.
    Negative values mean overlap; None means no particle centers above that support.
    """
    lanes = positions.reshape(len(BEAM_Y_OFFSETS), -1, 3)
    results = []
    for lane, (y, fractions) in enumerate(zip(BEAM_Y_OFFSETS, SUPPORT_FRACTIONS)):
        for fraction in fractions:
            xy = np.array([support_x(lane, fraction), BEAM_CENTER[1] + y])
            over = np.all(np.abs(lanes[lane, :, :2] - xy) <= np.asarray(SUPPORT_SIZE[:2]) / 2, axis=1)
            gap = float(lanes[lane, over, 2].min() - SUPPORT_SIZE[2]) if np.any(over) else None
            results.append(
                {
                    "beam": lane + 1,
                    "support_fraction": (xy[0] - BEAM_CENTER[0]) / BEAM_SIZE[0] + 0.5,
                    "support_center_x": float(xy[0]),
                    "particle_center_gap_m": gap,
                    "display_sphere_gap_m": None if gap is None else gap - PARTICLE_RENDER_RADIUS,
                }
            )
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--describe", action="store_true")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--steps", type=int, default=1000)
    args = parser.parse_args()
    if args.steps < 1:
        parser.error("--steps must be positive")
    mesh = (
        MpmSurfaceMesh((BEAM_PARTICLE_SHAPE,) * len(BEAM_Y_OFFSETS)) if not (args.headless or args.describe) else None
    )
    model, surface = build_scene(mesh=mesh)
    print(
        json.dumps(
            {
                "beam_size_xyz": BEAM_SIZE,
                "beam_centers": [(np.array(BEAM_CENTER) + (0, y, 0)).tolist() for y in BEAM_Y_OFFSETS],
                "support_size_xyz": SUPPORT_SIZE,
                "support_fractions": SUPPORT_FRACTIONS,
                "paired_support_outward_shift": PAIRED_SUPPORT_OUTWARD_SHIFT,
                "release_gap": RELEASE_GAP,
                "beam_mass": float(DENSITY * np.prod(BEAM_SIZE)),
                "youngs_modulus": YOUNGS_MODULUS,
                "poisson_ratio": POISSON_RATIO,
                "particles": model.low.mpm.particle_count,
                "grid_nodes": model.low.mpm.grid_node_capacity,
                "grid_spacing": GRID_SPACING,
                "particle_spacing": PARTICLE_SPACING,
                "particle_render_radius": PARTICLE_RENDER_RADIUS,
                "domain_lower": DOMAIN_LOWER,
                "domain_upper": DOMAIN_UPPER,
                "substeps": model.low.mpm.execution_groups[0].fixed_substep_count,
            },
            indent=2,
        ),
        flush=True,
    )
    if args.describe:
        return
    data = SceneData(model)
    if args.headless:
        for _ in range(args.steps):
            model.step(data)
            checked_positions(data)
        positions = checked_positions(data)
        print(
            json.dumps(
                {
                    "steps": args.steps,
                    "time": args.steps * TIMESTEP,
                    "bounds": [positions.min(0).tolist(), positions.max(0).tolist()],
                    "support_gaps": support_gap_report(positions),
                }
            )
        )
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
        positions = checked_positions(data)
        if np.any(positions.min(0) < np.asarray(DOMAIN_LOWER) + BOUNDARY_RESET_MARGIN) or np.any(
            positions.max(0) > np.asarray(DOMAIN_UPPER) - BOUNDARY_RESET_MARGIN
        ):
            data.reset(model)
            steps = 0

    with RenderApp() as renderer:
        renderer.launch(model)
        renderer.system_camera.set_view(lookat=(-0.002, 0.006, 0.070), distance=0.23, elevation=-21, azimuth=25)

        def render_frame():
            data.render_deformable_geometry = mesh.frame(particles.position.numpy()[0, surface])
            renderer.sync(data)

        run.render_loop(TIMESTEP, 60, advance, render_frame)


if __name__ == "__main__":
    main()
