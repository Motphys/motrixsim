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

"""A free Box falls onto an elastic MPM cushion resting on a shared floor.

Run with a viewer, or use --headless --steps 600 to follow compression and rebound.
"""

from __future__ import annotations

import argparse
import json
from dataclasses import dataclass

import numpy as np

from motrixsim import msd
from motrixsim.gpu.coupler.multirate_workspace import MultirateWorkspace
from motrixsim.gpu.data import SceneData
from motrixsim.gpu.simulator.sim_model import SceneModel

if __package__:
    from ._mpm_points import add_material_points, coupling_method
    from .mpm_scene import load_mpm_world
    from .mpm_surface import MpmSurfaceMesh
else:
    from _mpm_points import add_material_points, coupling_method
    from mpm_scene import load_mpm_world
    from mpm_surface import MpmSurfaceMesh

TIMESTEP = 0.004
LOOP_STEPS = 750
PARTICLE_SPACING = 0.02
CUSHION_SHAPE = (20, 20, 10)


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


def create_demo(coupler="staggered", timestep=TIMESTEP, *, mesh=None):
    world = load_mpm_world(
        f'<mujoco><option timestep="{timestep}" gravity="0 0 -9.81"/><worldbody>'
        '<geom name="floor" type="plane" size="2 2 0.02" friction="0.6 0 0" rgba="0.35 0.38 0.42 1"/>'
        '<body name="box" pos="0 0 0.65"><freejoint/>'
        '<geom type="box" size="0.09 0.09 0.09" mass="1" friction="0.6 0 0" rgba="0.95 0.5 0.08 1"/>'
        "</body></worldbody></mujoco>",
        mesh=mesh,
    )
    if mesh is not None:
        # Grazing light makes the slope around the box visible as the cushion compresses.
        light = world.hierarchy.lights[0]
        light.direction = [0.29, 0.96, -0.23]
        light.color = [1.0, 0.95, 0.88]
        world.visual.head_light.luminous_power = 175
        world.visual.ambient_light.brightness = 350
        world.visual.env_map_intensity = 450
        world.visual.dir_shadow_size = 2048
        world.visual.ssao = True
    horizontal = (np.arange(CUSHION_SHAPE[0]) + 0.5 - CUSHION_SHAPE[0] / 2) * PARTICLE_SPACING
    vertical = (np.arange(CUSHION_SHAPE[2]) + 0.5) * PARTICLE_SPACING
    points = np.stack(np.meshgrid(horizontal, horizontal, vertical, indexing="ij"), axis=-1).reshape(-1, 3)
    world.simulate_option.coupling_method = coupling_method(coupler)
    world.mpm_options = msd.MpmBuildOptions(msd.MpmSimulationDomain((-0.6, -0.6, -0.12), (0.6, 0.6, 1.0)), 0.04)
    add_material_points(
        world,
        "cushion",
        points,
        constitutive=msd.ConstitutiveModel.fixed_corotated(5e3, 0.25),
        density=300,
        volume=PARTICLE_SPACING**3,
        friction=0.6,
        priority=2,
    )
    model = SceneModel.from_world(world)
    surface = np.any((points == points.min(axis=0)) | (points == points.max(axis=0)), axis=1)
    center_surface = (np.abs(points[:, :2]) < 0.07).all(axis=1) & (points[:, 2] == points[:, 2].max())
    return Demo(model, SceneData(model), surface, center_surface)


def run_headless(demo, steps):
    """Check every scene step and summarize the complete drop without resetting."""
    report = demo.report()
    min_height = report["box_height"]
    min_cushion_height = report["cushion_center_height"]
    max_upward_speed = 0.0
    rebound_peak = None
    for _ in range(steps):
        demo.step()
        report = demo.report()
        if any(report["status"]) or not report["finite"]:
            raise RuntimeError(f"coupling example reported invalid state at step {demo.steps}: {report}")
        min_height = min(min_height, report["box_height"])
        min_cushion_height = min(min_cushion_height, report["cushion_center_height"])
        upward_speed = report["rigid_velocity"][0][2]
        max_upward_speed = max(max_upward_speed, upward_speed)
        if upward_speed > 0 or rebound_peak is not None:
            rebound_peak = max(rebound_peak or report["box_height"], report["box_height"])
    report.update(
        min_box_height=min_height,
        min_cushion_center_height=min_cushion_height,
        max_upward_speed=max_upward_speed,
        rebound_peak_height=rebound_peak,
    )
    print(json.dumps(report))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--steps", type=int, default=600)
    parser.add_argument("--coupler", choices=("staggered", "multirate"), default="staggered")
    parser.add_argument("--timestep", type=float, default=TIMESTEP)
    args = parser.parse_args()
    if args.steps < 1 or not np.isfinite(args.timestep) or args.timestep <= 0:
        parser.error("steps and timestep must be positive")
    mesh = None if args.headless else MpmSurfaceMesh([CUSHION_SHAPE])
    demo = create_demo(args.coupler, args.timestep, mesh=mesh)
    if args.headless:
        run_headless(demo, args.steps)
        return

    from motrixsim.gpu.render import RenderApp

    renderer = RenderApp()
    renderer.launch(demo.model)
    renderer.system_camera.set_view(lookat=(0, 0, 0.345), distance=1.26, elevation=-34, azimuth=44)

    def frame(_index, count):
        for _ in range(count):
            if demo.steps == LOOP_STEPS:
                demo.data.reset(demo.model)
                demo.steps = 0
            demo.step()
        mesh.update(demo.data, demo.surface)
        return demo.data

    renderer.render_loop(frame)


if __name__ == "__main__":
    main()
