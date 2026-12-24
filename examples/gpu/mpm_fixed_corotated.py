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

"""Visualize the direct no-collision Fixed-Corotated MPM runtime."""

from __future__ import annotations

import argparse
import json
from dataclasses import dataclass

import numpy as np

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
from motrixsim.gpu.particle import ParticleBuilder, ParticleRange
from motrixsim.gpu.render import Color, RenderApp
from motrixsim.gpu.simulator.sim_model import SceneModel

SCENE_TIMESTEP = 0.005
FIXED_SUBSTEP_COUNT = 2
POINTS_PER_AXIS = 7
POINT_SPACING = 0.05
GRID_SPACING = 0.075
GRID_ORIGIN = (-0.9, -0.9, 0.15)
GRID_DIMENSIONS = (25, 25, 25)
DENSITY = 1000.0
REST_VOLUME = POINT_SPACING**3
RESET_AFTER_STEPS = 300


@dataclass
class MpmVisualDemo:
    """Callable state for the standalone MPM simulation and renderer bridge."""

    model: object
    data: object
    particle_data: object
    render_model: SceneModel
    render_data: SceneData
    step_count: int = 0

    def reset(self) -> None:
        """Restore the initial point cloud and pre-compressed deformation."""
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
        """Advance ``count`` scene steps, looping before the cloud leaves its grid."""
        for _ in range(count):
            if self.step_count == RESET_AFTER_STEPS:
                self.reset()
            run_mpm_step(
                self.model,
                self.data,
                self.particle_data,
                gravity=(0.0, 0.0, -0.35),
                scene_timestep=SCENE_TIMESTEP,
            )
            self.step_count += 1

    def draw(self, renderer: RenderApp) -> None:
        """Read back the current points once per frame and draw immediate-mode spheres."""
        positions = self.particle_data.position.numpy()[0]
        color = Color.rgb(0.12, 0.62, 1.0)
        for position in positions:
            renderer.gizmos.draw_sphere(0.018, position, color=color)


def _initial_points_and_velocities() -> tuple[np.ndarray, np.ndarray]:
    axis = (np.arange(POINTS_PER_AXIS, dtype=np.float32) - 0.5 * (POINTS_PER_AXIS - 1)) * POINT_SPACING
    local = np.stack(np.meshgrid(axis, axis, axis, indexing="ij"), axis=-1).reshape((-1, 3))
    positions = local + np.asarray([0.0, 0.0, 1.05], dtype=np.float32)
    angular_velocity = np.asarray([0.0, 0.0, 1.8], dtype=np.float32)
    velocities = np.cross(np.broadcast_to(angular_velocity, local.shape), local)
    return positions, velocities


def create_demo() -> MpmVisualDemo:
    """Build a callable standalone MPM demo on the current device."""
    positions, velocities = _initial_points_and_velocities()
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

    render_model = SceneModel.from_world(
        msd.from_str(
            '<mujoco><option timestep="0.005" gravity="0 0 0"/><worldbody>'
            '<light pos="0 0 3" dir="0 0 -1"/></worldbody></mujoco>'
        )
    )
    demo = MpmVisualDemo(
        model=model,
        data=model.create_data(1),
        particle_data=particle_data,
        render_model=render_model,
        render_data=SceneData(render_model, batch=1),
    )
    demo.reset()
    return demo


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--steps", type=int, default=RESET_AFTER_STEPS)
    args = parser.parse_args()
    if args.steps < 1:
        parser.error("--steps must be positive")

    demo = create_demo()
    if args.headless:
        for step in range(1, args.steps + 1):
            demo.step()
            if np.any(demo.data.status.numpy()) or np.any(demo.data.out_of_grid_status.numpy()):
                raise RuntimeError(f"Invalid MPM state at step {step}")
        positions = demo.particle_data.position.numpy()[0]
        print(json.dumps({"steps": args.steps, "particle_center": positions.mean(axis=0).tolist()}))
        return

    renderer = RenderApp()
    renderer.launch(demo.render_model)
    renderer.system_camera.set_view(
        lookat=(0.0, 0.0, 0.95),
        distance=2.3,
        elevation=-18.0,
        azimuth=-65.0,
    )
    print("MPM direct demo: blue points use Fixed-Corotated MLS-MPM; no collision or render pipeline.")

    def render_step(_loop_index: int, n_step: int) -> SceneData:
        demo.step(n_step)
        demo.draw(renderer)
        return demo.render_data

    renderer.render_loop(render_step)


if __name__ == "__main__":
    main()
