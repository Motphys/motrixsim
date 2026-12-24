# Copyright (C) 2020-2026 Motphys Technology Co., Ltd. All Rights Reserved.
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
# http://www.apache.org/licenses/LICENSE-2.0

"""Compare five elastic cushions under identical falling boxes.

Each box and cushion measures 0.4 x 0.4 x 0.2 m.
Each 4 kg box starts at z=1.2 m, with a 0.9 m drop gap
above the cushion (4000 particles, density 300 kg/m^3).
Only Young's modulus varies: 3, 5, 8, 12 and 30 kPa from left to right
in the initial view. Poisson ratio is 0.25.

Each lane has an independent SceneModel with two-way rigid-MPM coupling.
Each simulation can choose its own stable substep count. RenderApp
displays the five identical rigid layouts above one shared infinite floor.
The offsets do not enlarge the simulation domains or affect the physics.

Run normally for the viewer, --describe for build-only inspection, or
--headless --steps 600 for checked simulation. --youngs-moduli accepts five
values in Pa. All lanes advance by the same physical time and reset together.
The viewer slows down the first impact so the compression is easier to compare.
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
from motrixsim.gpu.coupler.multirate_workspace import MultirateWorkspace
from motrixsim.gpu.data import SceneData
from motrixsim.gpu.mpm import MPM_CONTACT_STATUS_FAILURE_MASK
from motrixsim.gpu.mpm.constitutive import MPM_STATUS_FAILURE_MASK
from motrixsim.gpu.simulator.sim_model import SceneModel

TIMESTEP = 0.004
LOOP_STEPS = 750
PARTICLE_SPACING = 0.02

# Space the responses across the first impact, when the stiffest cushions rebound first.
YOUNGS_MODULI = (3_000, 5_000, 8_000, 12_000, 30_000)
POISSON_RATIO = 0.25
LANE_COUNT = 5
DENSITY = 300.0
CUSHION_SIZE = (0.4, 0.4, 0.2)
CUSHION_PARTICLE_SHAPE = tuple(round(extent / PARTICLE_SPACING) for extent in CUSHION_SIZE)
BOX_SIZE = CUSHION_SIZE
BOX_MASS = 4
DROP_GAP = 0.9  # Raise each box by 0.5 m from the previous 0.4 m gap.
FRICTION = 0.3
GRID_SPACING = 0.04
DOMAIN_LOWER = (-0.6, -0.6, -0.12)
DOMAIN_UPPER = (0.6, 0.6, 1.0)
# Positive Y points left in the initial view. Keep all boxes at the same camera depth.
LANE_OFFSETS = np.array([[0.0, (2 - i) * 0.64, 0.0] for i in range(LANE_COUNT)])


def validate_moduli(values):
    values = np.asarray(values, dtype=np.float64)
    if values.shape != (LANE_COUNT,) or not np.isfinite(values).all() or np.any(values <= 0):
        raise ValueError(f"provide {LANE_COUNT} finite, positive Young's moduli in Pa")
    return tuple(float(value) for value in values)


def scene_inputs(youngs_modulus, coupler="staggered", timestep=TIMESTEP, *, mesh=None):
    if not np.isfinite(timestep) or timestep <= 0:
        raise ValueError("timestep must be finite and positive")
    axes = [(np.arange(count) + 0.5) * PARTICLE_SPACING for count in CUSHION_PARTICLE_SHAPE]
    axes[0] -= CUSHION_SIZE[0] / 2
    axes[1] -= CUSHION_SIZE[1] / 2
    points = np.stack(np.meshgrid(*axes, indexing="ij"), axis=-1).reshape(-1, 3)
    surface = np.any((points == points.min(axis=0)) | (points == points.max(axis=0)), axis=1)
    center_surface = (np.abs(points[:, :2]) < 0.07).all(axis=1) & (points[:, 2] == points[:, 2].max())
    box_center_z = CUSHION_SIZE[2] + DROP_GAP + BOX_SIZE[2] / 2
    box_half_extents = " ".join(str(extent / 2) for extent in BOX_SIZE)
    scene_extent = sky_material = sky_geom = ""
    if mesh is not None:
        # Keep the sky enclosure out of the bounds used for shadows and camera setup.
        scene_extent = '<statistic center="0 0 0.3" extent="1"/>'
        sky_material = (
            '<asset><material name="geometry-sky" rgba="0.53 0.53 0.53 1" '
            'emission="0.53 0.53 0.53 1" emissionintensity="0.8" '
            'both_side="true" castshadow="false"/></asset>'
        )
        sky_geom = (
            '<geom name="geometry-sky" type="box" size="90 90 90" material="geometry-sky" contype="0" conaffinity="0"/>'
        )
    xml = (
        f'<motrix><option timestep="{timestep}" gravity="0 0 -9.81"/>'
        f"{scene_extent}"
        '<visual><map znear="0.02" zfar="400"/>'
        '<fog mode="atmospheric" color="0.56 0.64 0.75 1" visibility="90" '
        'extinction="0.25 0.25 0.25" inscattering="0.86 0.93 1" '
        'directionallightcolor="1 0.82 0.58 0.15" directionallightexponent="12"/></visual>'
        f"{sky_material}"
        '<worldbody><light name="key_light" pos="0 0 1.5" dir="-0.91 -0.37 -0.18" '
        'diffuse="1 0.88 0.70" directional="true"/>'
        # The thin box handles contact. The infinite plane is shared by the rendered lanes.
        '<geom name="floor" type="plane" size="0 0 0.02" contype="0" conaffinity="0"/>'
        f'<geom name="collision_floor" type="box" pos="0 0 -0.02" size="1 1 0.02" '
        f'friction="{FRICTION} 0 0" group="3" rgba="0 0 0 0"/>'
        f'<body name="box" pos="0 0 {box_center_z}"><freejoint/>'
        f'<geom type="box" size="{box_half_extents}" mass="{BOX_MASS}" '
        f'friction="{FRICTION} 0 0" rgba="0.95 0.5 0.08 1"/>'
        f"</body>{sky_geom}</worldbody></motrix>"
    )
    world = load_mpm_world(xml, mesh=mesh, default_skybox=False)
    world.simulate_option.coupling_method = coupling_method(coupler)
    world.mpm_options = msd.MpmBuildOptions(
        msd.MpmSimulationDomain(DOMAIN_LOWER, DOMAIN_UPPER),
        GRID_SPACING,
        contact_method=msd.MpmContactMethod.Particle,
    )
    add_material_points(
        world,
        "cushion",
        points,
        constitutive=msd.ConstitutiveModel.fixed_corotated(youngs_modulus, POISSON_RATIO),
        density=DENSITY,
        volume=PARTICLE_SPACING**3,
        friction=FRICTION,
        priority=2,
    )
    return world, surface, center_surface


def build_lanes(moduli=YOUNGS_MODULI, coupler="staggered", timestep=TIMESTEP, *, mesh=None):
    lanes = []
    for youngs in validate_moduli(moduli):
        # One model provides the shared render layout. The lanes only supply poses.
        world, surface, center_surface = scene_inputs(youngs, coupler, timestep, mesh=None if lanes else mesh)
        model = SceneModel.from_world(world)
        lanes.append((model, surface, center_surface))
    return lanes


@dataclass
class Demo:
    model: SceneModel
    data: SceneData
    surface: np.ndarray
    center_surface: np.ndarray
    steps: int = 0

    def step(self, count=1):
        for _ in range(count):
            self.model.step(self.data)
            self.steps += 1

    def report(self):
        coupling = self.data.low.domains["coupler"]
        positions = self.data.low.domains["particle"].position.numpy()[0]
        rigid_positions = self.data.low.domains["forward"].dof_kinematics.pos.numpy()
        rigid_velocities = self.data.low.domains["forward"].dof_kinematics.vel.numpy()
        workspace = coupling.workspace
        multirate = isinstance(workspace, MultirateWorkspace)
        feedback = workspace.accepted if multirate else workspace.feedback
        return {
            "steps": self.steps,
            "time": self.steps * self.model.low.options.timestep,
            "substeps": self.model.low.coupler.configuration.substeps,
            "status": coupling.status.numpy().tolist(),
            "finite": bool(all(np.isfinite(values).all() for values in (positions, rigid_positions, rigid_velocities))),
            "box_height": float(rigid_positions[0, 2]),
            "rigid_velocity": rigid_velocities.tolist(),
            "coupler": "multirate" if multirate else "staggered",
            "macro_dt": float(self.model.low.options.timestep),
            "substep_dt": self.model.low.mpm.execution_groups[workspace.binding.group].substep_dt,
            "pending_impulse": None if multirate else feedback.linear.numpy().tolist(),
            "pending_angular_impulse": None if multirate else feedback.angular.numpy().tolist(),
            "accepted_impulse": feedback.linear.numpy().tolist() if multirate else None,
            "accepted_angular_impulse": feedback.angular.numpy().tolist() if multirate else None,
            "particle_center": positions.mean(axis=0).tolist(),
            "particle_height_range": [float(positions[:, 2].min()), float(positions[:, 2].max())],
            "cushion_center_height": float(positions[self.center_surface, 2].mean()),
        }


@dataclass
class Comparison:
    lanes: list[Demo]
    moduli: tuple[float, ...]
    steps: int = 0

    def step(self):
        for lane in self.lanes:
            lane.step()
        self.steps += 1

    def reset(self):
        for lane in self.lanes:
            lane.data.reset(lane.model)
            lane.steps = 0
        self.steps = 0

    def report(self):
        reports = []
        for index, (lane, youngs) in enumerate(zip(self.lanes, self.moduli)):
            result = lane.report()
            mpm = lane.data.low.domains["mpm"]
            if (
                not result["finite"]
                or np.any(result["status"])
                or np.any(mpm.status.numpy() & MPM_STATUS_FAILURE_MASK)
                or np.any(mpm.contact_status.numpy() & MPM_CONTACT_STATUS_FAILURE_MASK)
                or np.any(mpm.out_of_grid_status.numpy())
            ):
                raise RuntimeError(f"invalid state in lane {index + 1}, E={youngs}, step={self.steps}: {result}")
            result.update(lane=index + 1, youngs_modulus=youngs, poisson_ratio=POISSON_RATIO)
            reports.append(result)
        return {"steps": self.steps, "lanes": reports}

    def render_poses(self):
        # RenderApp.sync accepts (num_instances, num_links, 7) NumPy poses.
        # Each lane has identical rigid topology; render_offset handles placement.
        return np.concatenate([lane.data.sync_high_level_poses() for lane in self.lanes], axis=0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--youngs-moduli", type=float, nargs=LANE_COUNT, default=YOUNGS_MODULI, metavar="E")
    parser.add_argument("--coupler", choices=("staggered", "multirate"), default="staggered")
    parser.add_argument("--timestep", type=float, default=TIMESTEP)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--steps", type=int, default=600)
    parser.add_argument("--describe", action="store_true")
    args = parser.parse_args()
    if args.steps < 1:
        parser.error("steps must be positive")
    mesh = MpmSurfaceMesh((CUSHION_PARTICLE_SHAPE,) * LANE_COUNT) if not (args.headless or args.describe) else None
    try:
        moduli = validate_moduli(args.youngs_moduli)
        built = build_lanes(moduli, args.coupler, args.timestep, mesh=mesh)
    except ValueError as error:
        parser.error(str(error))
    description = {
        "cushion_size": CUSHION_SIZE,
        "box_size": BOX_SIZE,
        "box_mass": BOX_MASS,
        "drop_gap": DROP_GAP,
        "poisson_ratio": POISSON_RATIO,
        "coupler": args.coupler,
        "timestep": args.timestep,
        "total_particles": sum(model.low.mpm.particle_count for model, _, _ in built),
        "total_grid_nodes": sum(model.low.mpm.grid_node_capacity for model, _, _ in built),
        "lanes": [
            {
                "lane": i + 1,
                "youngs_modulus": youngs,
                "render_offset": LANE_OFFSETS[i].tolist(),
                "particles": model.low.mpm.particle_count,
                "grid_nodes": model.low.mpm.grid_node_capacity,
                "substeps": model.low.mpm.execution_groups[0].fixed_substep_count,
                "substep_dt": model.low.mpm.execution_groups[0].substep_dt,
            }
            for i, (youngs, (model, _, _)) in enumerate(zip(moduli, built))
        ],
    }
    print(json.dumps(description))
    if args.describe:
        return
    demo = Comparison([Demo(model, SceneData(model), surface, center) for model, surface, center in built], moduli)
    if args.headless:
        state = demo.report()
        minima = [lane["box_height"] for lane in state["lanes"]]
        for _ in range(args.steps):
            demo.step()
            state = demo.report()
            minima = [min(value, lane["box_height"]) for value, lane in zip(minima, state["lanes"])]
        state["min_box_heights"] = minima
        print(json.dumps(state))
        return

    from motrixsim import run
    from motrixsim.gpu.render import RenderApp

    playback_ticks = 0

    def advance():
        nonlocal playback_ticks
        if demo.steps >= LOOP_STEPS:
            demo.reset()
        # Pace the viewer at 1/10 speed around first contact without changing the simulation timestep.
        if 0.40 <= demo.steps * args.timestep < 0.60:
            playback_ticks = (playback_ticks + 1) % 10
            if playback_ticks:
                return
        demo.step()

    with RenderApp() as renderer:
        renderer.launch(
            demo.lanes[0].model,
            batch=LANE_COUNT,
            render_offset=LANE_OFFSETS.tolist(),
        )
        renderer.system_camera.set_view(lookat=(0, 0, 0.46), distance=2.72, elevation=-10, azimuth=0)

        def render_frame():
            positions = np.concatenate(
                [
                    lane.data.low.domains["particle"].position.numpy()[0, lane.surface] + offset
                    for lane, offset in zip(demo.lanes, LANE_OFFSETS)
                ]
            )
            renderer.sync(demo.render_poses())
            renderer.sync_deformable_geometry(mesh.frame(positions))

        run.render_loop(args.timestep, 60, advance, render_frame)


if __name__ == "__main__":
    main()
