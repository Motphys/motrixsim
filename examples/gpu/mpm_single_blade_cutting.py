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

"""Visualize the single-blade CPIC seam cutting extension with point rendering.

A soft block is born in the air, drops under gravity, and settles on a static
floor plane through the unified MPM grid-plane collision response. Only after
the block has landed does a thin vertical blade descend through it, tagging the
seam progressively top-down, so the block is intact first and cut open layer by
layer. Once the blade has passed through, the two color-coded halves (blue /
orange) are pushed apart along the floor while the real contact response keeps
supporting them.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import warp as wp
from _mpm_cutting_demo import capture_cutting_step, visible_particle_indices
from _mpm_cutting_material import cutting_branch, parse_material_options, run_headless
from _mpm_points import add_material_points
from _mpm_toast import (
    DENSITY,
    DIMENSIONS,
    FRICTION_COEFFICIENT,
    GRID_SPACING,
    POISSON_RATIO,
    RELAXATION_RATIO,
    RELAXATION_TIME,
    SCENE_TIMESTEP,
    VOLUME,
    YOUNGS_MODULUS,
    sample_points,
)

from motrixsim import load_mjcf_str, msd
from motrixsim.gpu.build import _build_model_experimental, _ExperimentalBuildInputs, build_low_data, build_model
from motrixsim.gpu.data import SceneData
from motrixsim.gpu.mpm import (
    commit_mpm_contact_candidates,
    finalize_mpm_contact_worksets,
    lower_mpm_contacts,
    prepare_mpm_free_grid_velocities,
    reduce_mpm_contact_failures,
    reset_mpm_contact_epoch,
    solve_mpm_contact_candidates,
    validate_mpm_contact_candidates,
)
from motrixsim.gpu.mpm.cutting import MpmBlade, MpmSingleBladeCutting
from motrixsim.gpu.mpm.runtime import finalize_mpm, initialize_mpm
from motrixsim.gpu.render import Color, RenderApp
from motrixsim.gpu.simulator.sim_model import SceneModel
from motrixsim.gpu.unified_collision import UnifiedCollisionStageProvider
from motrixsim.run import render_loop

FLOOR_Z = 0.5
POINT_SPACING = GRID_SPACING / 2.0
# Keep the cutting action's 0.15 m landing clearance over the shared toast.
BLOCK_CENTER = (0.4, 0.0, FLOOR_Z + 0.15 + DIMENSIONS[2] / 2.0)
GRID_LOWER = (0.1, -0.25, FLOOR_Z - 0.05)
GRID_UPPER = (0.8, 0.25, FLOOR_Z + 0.5)
# Sliding friction between the soft block and the floor: the binding's
# priority outranks the plane's default material so the resolved coefficient
# is exactly this value instead of the equal-priority max with MuJoCo's
# default plane friction of 1.0. The two halves decelerate after separation.
FRICTION_PRIORITY = 1
SEPARATION_SPEED = 0.04
SETTLE_STEPS = round(1.2 / SCENE_TIMESTEP)
BLADE_HALF_LENGTH = DIMENSIONS[2] / 2.0 + 2.0 * GRID_SPACING
BLADE_HALF_WIDTH = DIMENSIONS[1] / 2.0 + 3.0 * GRID_SPACING
BLADE_HALF_THICKNESS = 0.6 * POINT_SPACING
# The blade clears the resting loaf initially and ends flush with the floor.
DESCEND_START_Z = FLOOR_Z + DIMENSIONS[2] + 3.0 * GRID_SPACING + BLADE_HALF_LENGTH
DESCEND_END_Z = FLOOR_Z + BLADE_HALF_LENGTH
DESCEND_STEPS = round(0.75 / SCENE_TIMESTEP)
SEPARATE_AT_STEP = SETTLE_STEPS + DESCEND_STEPS
RESET_AFTER_STEPS = round(3.3 / SCENE_TIMESTEP)

_COLOR_UNCUT = Color.rgb(0.95, 0.62, 0.25)
_COLOR_NEGATIVE = Color.rgb(0.16, 0.55, 1.0)
_COLOR_POSITIVE = Color.rgb(1.0, 0.55, 0.15)
_COLOR_BLADE = Color.rgb(0.15, 0.9, 1.0)


@dataclass
class MpmCuttingVisualDemo:
    """Callable state for the single-blade cutting demo and renderer bridge."""

    low_model: object
    low_data: object
    cutting: MpmSingleBladeCutting
    collision_stage_callbacks: tuple
    render_model: SceneModel
    render_data: SceneData
    gravity: tuple
    display_particles: np.ndarray
    step_count: int = 0
    step_graph: object | None = None

    @property
    def model(self) -> object:
        return self.low_model.mpm

    @property
    def data(self) -> object:
        return self.low_data.domains["mpm"]

    @property
    def particle_data(self) -> object:
        return self.low_data.domains["particle"]

    def reset(self) -> None:
        """Restart the descend-and-separate sequence from the intact block."""
        self.low_data.reset()
        self.cutting.reset()
        self.cutting.blade = _blade_at_z(DESCEND_START_Z)
        self.step_count = 0

    def step(self, count: int = 1) -> None:
        """Advance ``count`` scene steps of landing, cutting, and separation."""
        for _ in range(count):
            if self.step_count >= RESET_AFTER_STEPS:
                self.reset()
            # The blade stays withdrawn while the block falls and settles;
            # it descends only after the block rests on the collision floor.
            cutting_active = SETTLE_STEPS <= self.step_count < SEPARATE_AT_STEP
            self.cutting.blade_active = cutting_active
            if cutting_active:
                progress = (self.step_count - SETTLE_STEPS) / DESCEND_STEPS
                self.cutting.blade = _blade_at_z(DESCEND_START_Z + progress * (DESCEND_END_Z - DESCEND_START_Z))
            initialize_mpm(self.model, self.data, self.particle_data)
            if self.step_count == SEPARATE_AT_STEP:
                # The blade passed through the whole block; now slide the
                # halves apart along the floor. Inject after initialize_mpm,
                # which refreshes the working state from ParticleData.
                self._inject_separation_velocity()
            if self.step_graph is None:
                self.cutting.run_step(
                    self.gravity,
                    after_p2g=self._detect_and_lower_contacts,
                    after_grid_update=self._apply_contact_response,
                )
            else:
                wp.capture_launch(self.step_graph)
            finalize_mpm(self.model, self.data, self.particle_data)
            self.step_count += 1

    def _detect_and_lower_contacts(self) -> None:
        """Run this group's unified-collision stages, then lower and solve.

        The reset + detector wiring comes from the shared stage provider, so
        only this execution group's bindings are scheduled in multi-group
        scenes; the MPM-owned lowering consumes their output afterwards.
        The whole candidate flow (lower -> finalize -> prepare -> solve ->
        validate -> failure reduce) runs before grid_update turns momentum
        into the free velocity, mirroring the pipeline stage order.
        """
        # This standalone cutting loop owns a dense contact epoch per substep.
        reset_mpm_contact_epoch(self.model, self.data, 0, dense=True)
        for callback in self.collision_stage_callbacks:
            callback()
        lower_mpm_contacts(
            self.model,
            self.data,
            self.low_model.collision,
            self.low_data.domains["collision"],
            0,
            self.low_model.mpm_contact_response_plan,
        )
        finalize_mpm_contact_worksets(self.model, self.data, 0)
        prepare_mpm_free_grid_velocities(self.model, self.data, 0, self.gravity)
        solve_mpm_contact_candidates(self.model, self.data, 0)
        validate_mpm_contact_candidates(self.model, self.data, 0)
        reduce_mpm_contact_failures(self.model, self.data, 0)

    def _apply_contact_response(self) -> None:
        """Commit the accepted candidate velocities onto the updated grid."""
        commit_mpm_contact_candidates(
            self.model,
            self.data,
            self.low_model.collision,
            self.low_data.domains["collision"],
            0,
        )

    def _inject_separation_velocity(self) -> None:
        x = self.particle_data.position.numpy()[0][:, 0]
        velocities = np.zeros((self.model.particle_count, 3), dtype=np.float32)
        velocities[:, 0] = np.where(x < BLOCK_CENTER[0], -SEPARATION_SPEED, SEPARATION_SPEED)
        self.data.working_velocity.assign([velocities])

    def draw(self, renderer: RenderApp) -> None:
        """Draw the floor, the blade, and the side-colored material points."""
        blade = self.cutting.blade
        # Prescribed but inactive blades remain visible while the loaf lands.
        renderer.gizmos.draw_cuboid(
            [2.0 * blade.half_thickness, 2.0 * blade.half_width, 2.0 * blade.half_length],
            [blade.center[0], blade.center[1], blade.center[2]],
            [0.0, 0.0, 0.0, 1.0],
            _COLOR_BLADE,
        )
        positions = self.particle_data.position.numpy()[0]
        sides = self.cutting.cutting_data.p_side.numpy()[0]
        for position, side in zip(positions[self.display_particles], sides[self.display_particles]):
            color = _COLOR_UNCUT if side == 0 else (_COLOR_NEGATIVE if side == 1 else _COLOR_POSITIVE)
            renderer.gizmos.draw_sphere(0.55 * POINT_SPACING, position, color=color)


def _blade_at_z(center_z: float) -> MpmBlade:
    """Blade standing on the cut plane x=``BLOCK_CENTER[0]`` at height ``center_z``."""
    return MpmBlade(
        center=(BLOCK_CENTER[0], BLOCK_CENTER[1], center_z),
        normal=(1.0, 0.0, 0.0),
        blade_axis=(0.0, 0.0, 1.0),
        half_length=BLADE_HALF_LENGTH,
        half_width=BLADE_HALF_WIDTH,
        half_thickness=BLADE_HALF_THICKNESS,
    )


def _initial_points() -> np.ndarray:
    points = sample_points()
    points += np.asarray((BLOCK_CENTER[0], BLOCK_CENTER[1], BLOCK_CENTER[2] - DIMENSIONS[2] / 2), dtype=np.float32)
    return points


def create_demo(
    *, relaxation_ratio=RELAXATION_RATIO, relaxation_time=RELAXATION_TIME, shear_ratio=None, shear_relaxation_time=None
) -> MpmCuttingVisualDemo:
    """Build a single-blade tensor SLS demo; ``relaxation_ratio=None`` selects pure FC."""
    # The static floor plane feeds the unified grid-plane collision compiler;
    # the MSD world supplies the material block and dense grid.
    world = msd.from_str(
        f'<mujoco><option timestep="{SCENE_TIMESTEP}" gravity="0 0 -9.81"/><worldbody>'
        f'<geom type="plane" pos="0 0 {FLOOR_Z}" size="10 10 0.1"/>'
        "</worldbody></mujoco>"
    )
    points = _initial_points()
    world.mpm_options = msd.MpmBuildOptions(msd.MpmSimulationDomain(GRID_LOWER, GRID_UPPER), GRID_SPACING)
    add_material_points(
        world,
        "block",
        points,
        density=DENSITY,
        volume=VOLUME / len(points),
        constitutive=msd.ConstitutiveModel.fixed_corotated(YOUNGS_MODULUS, POISSON_RATIO),
        friction=FRICTION_COEFFICIENT,
        priority=FRICTION_PRIORITY,
    )
    raw = world.build()
    branch = cutting_branch(
        relaxation_ratio, relaxation_time, shear_ratio=shear_ratio, shear_relaxation_time=shear_relaxation_time
    )
    if branch is None:
        low_model = build_model(raw)
    else:
        low_model = _build_model_experimental(raw, _ExperimentalBuildInputs(viscoelastic={"block": branch}))
    if not low_model.collision.enabled:
        raise RuntimeError("the cutting demo requires the compiled MPM grid-plane collision model")
    low_data = build_low_data(raw, low_model, num_worlds=1)
    # Mirror the pipeline's gravity source (Pipeline.build_stage_list reads
    # model.options.gravity) instead of a local constant: the cutting
    # substeps' grid_update and the contact prepare below must consume one
    # identical gravity vector or the candidate free velocity diverges from
    # the actual free velocity.
    gravity = tuple(float(value) for value in low_model.options.gravity)
    cutting = MpmSingleBladeCutting.create(low_model.mpm, low_data.domains.get("mpm"), _blade_at_z(DESCEND_START_Z))
    # The demo drives its own cutting substeps, so it reuses the provider's
    # per-substep collision stages (reset + this group's detector bindings)
    # instead of re-wiring the bindings by hand.
    collision_stages = UnifiedCollisionStageProvider().stages_for_mpm_substep(low_model, low_data, 0, 0)

    render_model = SceneModel.from_cmodel(
        load_mjcf_str(
            f'<mujoco><option timestep="{SCENE_TIMESTEP}" gravity="0 0 0"/><worldbody>'
            '<light pos="0 -1 3" dir="0 0 -1"/>'
            f'<geom type="box" size="0.35 0.25 0.01" pos="{BLOCK_CENTER[0]} 0 {FLOOR_Z - 0.01}" '
            'rgba="0.32 0.20 0.10 1"/></worldbody></mujoco>'
        )
    )
    demo = MpmCuttingVisualDemo(
        low_model=low_model,
        low_data=low_data,
        cutting=cutting,
        collision_stage_callbacks=tuple(stage.callback for stage in collision_stages.stages),
        render_model=render_model,
        render_data=SceneData(render_model, batch=1),
        gravity=gravity,
        display_particles=visible_particle_indices(points, (BLOCK_CENTER[0],), POINT_SPACING),
    )
    demo.step_graph = capture_cutting_step(demo, gravity)
    return demo


def main() -> None:
    options = parse_material_options()
    demo = create_demo(
        relaxation_ratio=options.relaxation_ratio,
        relaxation_time=options.relaxation_time,
        shear_ratio=options.shear_ratio,
        shear_relaxation_time=options.shear_relaxation_time,
    )
    if options.headless_steps:
        run_headless(demo, options, SCENE_TIMESTEP)
        return
    renderer = RenderApp()
    renderer.launch(demo.render_model)
    renderer.system_camera.set_view(
        lookat=(BLOCK_CENTER[0], BLOCK_CENTER[1], FLOOR_Z + 0.15),
        distance=0.5,
        elevation=-25.0,
        azimuth=-50.0,
    )
    print(
        "MPM single-blade cutting demo: the block is born in the air, drops and"
        " lands on the floor through the unified grid-plane collision response,"
        " then the blade descends and cuts it open layer by layer, and finally"
        " the blue/orange halves slide apart on the ground."
    )
    print(f"Playback speed: {options.playback_speed:g}x; all {demo.model.particle_count} particles remain simulated.")

    def render_frame() -> None:
        demo.draw(renderer)
        renderer.sync(demo.render_data)

    render_loop(SCENE_TIMESTEP / options.playback_speed, 60.0, demo.step, render_frame)


if __name__ == "__main__":
    main()
