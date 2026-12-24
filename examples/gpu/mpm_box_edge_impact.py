# Copyright (C) 2020-2026 Motphys Technology Co., Ltd. All Rights Reserved.
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
# http://www.apache.org/licenses/LICENSE-2.0


"""Throw a rigid cube onto the left end of a horizontal elastic MPM block.

Run without arguments for the viewer, or with --headless --steps 600.
"""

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

SOFT_SIZE = (0.35, 0.10, 0.10)  # World XYZ, long axis along the floor.
BOX_EDGE = 0.09
BOX_MASS = 1.7
BOX_CENTER = (-0.15, 0.0, 0.22)
BOX_VELOCITY = (0.85, 0.0, -1.1)  # m/s, toward the block and downward.
DENSITY = 400.0
YOUNGS_MODULUS = 1.2e4
POISSON_RATIO = 0.25
FRICTION = 0.8
PARTICLE_SPACING = 0.005
SOFT_PARTICLE_SHAPE = tuple(round(extent / PARTICLE_SPACING) for extent in SOFT_SIZE)
GRID_SPACING = 0.01
TIMESTEP = 0.002
LOOP_STEPS = 1000


def build_scene(*, mesh=None):
    axes = [(np.arange(n) + 0.5) * size / n for n, size in zip(SOFT_PARTICLE_SHAPE, SOFT_SIZE)]
    axes[0] -= SOFT_SIZE[0] / 2
    axes[1] -= SOFT_SIZE[1] / 2
    points = np.stack(np.meshgrid(*axes, indexing="ij"), axis=-1).reshape(-1, 3)
    surface = np.any((points == points.min(axis=0)) | (points == points.max(axis=0)), axis=1)
    half = BOX_EDGE / 2
    xml = f"""<mujoco>
      <option timestep="{TIMESTEP}" gravity="0 0 -9.81"/>
      <statistic center="-0.05 0 0.14" extent="0.16"/>
      <visual><global azimuth="90" elevation="-12"/></visual>
      <worldbody>
        <geom name="floor" type="box" pos="0 0 -0.01" size="0.5 0.35 0.01"
              friction="{FRICTION} 0 0" rgba="0.25 0.27 0.32 1"/>
        <body name="projectile" pos="{" ".join(map(str, BOX_CENTER))}">
          <freejoint/>
          <geom type="box" size="{half} {half} {half}" mass="{BOX_MASS}"
                friction="{FRICTION} 0 0" rgba="1 0.48 0.08 1"/>
        </body>
      </worldbody>
    </mujoco>"""
    world = load_mpm_world(xml, mesh=mesh)
    world.simulate_option.coupling_method = msd.CouplingMethod.Staggered
    world.mpm_options = msd.MpmBuildOptions(
        msd.MpmSimulationDomain((-0.35, -0.18, -0.06), (0.45, 0.18, 0.30)),
        GRID_SPACING,
        contact_method=msd.MpmContactMethod.Particle,
    )
    add_material_points(
        world,
        "block",
        points,
        constitutive=msd.ConstitutiveModel.fixed_corotated(YOUNGS_MODULUS, POISSON_RATIO),
        density=DENSITY,
        volume=float(np.prod(SOFT_SIZE) / len(points)),
        friction=FRICTION,
        priority=2,
    )
    return SceneModel.from_world(world), surface


def launch_box(data):
    data.set_dof_vel([*BOX_VELOCITY, 0.0, 0.0, 0.0])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--steps", type=int, default=LOOP_STEPS, help="Number of headless steps")
    args = parser.parse_args()
    if args.steps < 1:
        parser.error("--steps must be positive")
    mesh = MpmSurfaceMesh((SOFT_PARTICLE_SHAPE,)) if not args.headless else None
    model, surface = build_scene(mesh=mesh)
    data = SceneData(model)
    launch_box(data)
    particles = data.low.domains["particle"]

    if args.headless:
        coupling = data.low.domains["coupler"]
        mpm = data.low.domains["mpm"]
        first_impact = None
        for step in range(1, args.steps + 1):
            model.step(data)
            if (
                np.any(coupling.status.numpy())
                or np.any(mpm.status.numpy() & MPM_STATUS_FAILURE_MASK)
                or np.any(mpm.contact_status.numpy() & MPM_CONTACT_STATUS_FAILURE_MASK)
                or np.any(mpm.out_of_grid_status.numpy())
            ):
                raise RuntimeError(f"Simulation error at step {step}")
            if first_impact is None and np.any(coupling.workspace.feedback.linear.numpy()):
                first_impact = {"time": step * TIMESTEP, "box_center": data.dof_pos.numpy()[0, :3].tolist()}
        print(json.dumps({"steps": args.steps, "first_box_mpm_impact": first_impact}))
        return

    from motrixsim import run
    from motrixsim.gpu.render import RenderApp

    steps = 0

    def advance():
        nonlocal steps
        if steps == LOOP_STEPS:
            data.reset(model)
            launch_box(data)
            steps = 0
        model.step(data)
        steps += 1

    with RenderApp() as renderer:
        renderer.launch(model)

        def render_frame():
            data.render_deformable_geometry = mesh.frame(particles.position.numpy()[0, surface])
            renderer.sync(data)

        run.render_loop(TIMESTEP, 60, advance, render_frame)


if __name__ == "__main__":
    main()
