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

"""Visualize the multi-blade cutting extension with point rendering.

A soft block drops under gravity and settles on the static floor plane through
the unified MPM grid-plane collision response. Two thin vertical blades then
descend one after the other on parallel seams, tagging each seam with its own
side-bit pair, so the block ends up as three color-coded strips (blue / orange
/ green) that stay permanently separated. Finally the outer strips slide away
from the middle one along the floor.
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
from motrixsim.gpu.mpm.cutting import SIDE_PAIRS, MpmBlade, MpmCutting
from motrixsim.gpu.mpm.runtime import finalize_mpm, initialize_mpm
from motrixsim.gpu.render import Color, RenderApp
from motrixsim.gpu.simulator.sim_model import SceneModel
from motrixsim.gpu.unified_collision import UnifiedCollisionStageProvider
from motrixsim.run import render_loop

FLOOR_Z = 0.5
POINT_SPACING = GRID_SPACING / 2.0
BLOCK_CENTER = (0.4, 0.0, FLOOR_Z + 0.15 + DIMENSIONS[2] / 2.0)
GRID_LOWER = (0.1, -0.25, FLOOR_Z - 0.05)
GRID_UPPER = (0.8, 0.25, FLOOR_Z + 0.5)
GRAVITY = (0.0, 0.0, -9.81)
# Phase boundaries in scene steps: free fall and settle, then blade 0 cuts the
# left seam, blade 1 cuts the right seam, and both blades retreat along their
# normals so the separated strips follow them and the seams open.
SETTLE_STEPS = round(1.2 / SCENE_TIMESTEP)
BLADE_HALF_LENGTH = DIMENSIONS[2] / 2.0 + 2.0 * GRID_SPACING
BLADE_HALF_WIDTH = DIMENSIONS[1] / 2.0 + 3.0 * GRID_SPACING
BLADE_HALF_THICKNESS = 0.6 * POINT_SPACING
DESCEND_START_Z = FLOOR_Z + DIMENSIONS[2] + 3.0 * GRID_SPACING + BLADE_HALF_LENGTH
DESCEND_END_Z = FLOOR_Z + BLADE_HALF_LENGTH
DESCEND_STEPS = round(0.75 / SCENE_TIMESTEP)
SECOND_CUT_AT_STEP = SETTLE_STEPS + DESCEND_STEPS
SEPARATE_AT_STEP = SECOND_CUT_AT_STEP + DESCEND_STEPS
RETREAT_STEPS = round(0.6 / SCENE_TIMESTEP)
# Decreasing retreats: the middle strip follows only the left blade while the
# right strip follows both, so the right seam opens by the difference — equal
# retreats would translate those strips together and leave the seam closed.
LEFT_RETREAT_DISTANCE = 0.01
RIGHT_RETREAT_DISTANCE = 0.03
RESET_AFTER_STEPS = round(4.8 / SCENE_TIMESTEP)
# The blade planes sit exactly between particle columns (spacing 0.005), so
# both columns flanking each seam fall inside the assign band and the seam
# opens cleanly.
BLADE_OFFSET_X = 2.5 * GRID_SPACING

_LEFT_NEGATIVE, _LEFT_POSITIVE = SIDE_PAIRS[0]
_RIGHT_NEGATIVE, _RIGHT_POSITIVE = SIDE_PAIRS[1]

_COLOR_UNCUT = Color.rgb(0.95, 0.62, 0.25)
_COLOR_LEFT = Color.rgb(0.16, 0.55, 1.0)
_COLOR_MIDDLE = Color.rgb(1.0, 0.55, 0.15)
_COLOR_RIGHT = Color.rgb(0.25, 0.85, 0.45)
_COLOR_BLADE = Color.rgb(0.15, 0.9, 1.0)


@dataclass
class MpmMultiBladeCuttingDemo:
    """Callable state for the dual-blade cutting demo and renderer bridge."""

    low_model: object
    low_data: object
    cutting: MpmCutting
    collision_stage_callbacks: tuple
    render_model: SceneModel
    render_data: SceneData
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
        """Restart the sequence from the intact block."""
        self.low_data.reset()
        self.cutting.reset()
        self._prescribe_blades(0, DESCEND_START_Z)
        self._prescribe_blades(1, DESCEND_START_Z)
        self.step_count = 0

    def _prescribe_blades(self, index: int, center_z: float, retreat: float = 0.0) -> None:
        self.cutting.set_blade(index, _blade_at(index, center_z, retreat))

    def step(self, count: int = 1) -> None:
        """Advance ``count`` scene steps of landing, dual cutting, separation."""
        for _ in range(count):
            if self.step_count >= RESET_AFTER_STEPS:
                self.reset()
            for index, window_start in ((0, SETTLE_STEPS), (1, SECOND_CUT_AT_STEP)):
                cutting = window_start <= self.step_count < window_start + DESCEND_STEPS
                self.cutting.set_blade_active(index, cutting)
                if cutting:
                    progress = (self.step_count - window_start) / DESCEND_STEPS
                    self._prescribe_blades(index, DESCEND_START_Z + progress * (DESCEND_END_Z - DESCEND_START_Z))
            initialize_mpm(self.model, self.data, self.particle_data)
            for index, window_start in ((0, SETTLE_STEPS), (1, SECOND_CUT_AT_STEP)):
                if self.step_count == window_start + DESCEND_STEPS:
                    # The descent stamps only the seam band; complete the
                    # piece membership at the blade's final pose so whole
                    # strips follow the retreat and take a side color.
                    self.cutting.assign_all_sides(index)
            if self.step_count >= SEPARATE_AT_STEP:
                # Both blades passed through: retreat them along their normals
                # so every strip on their positive side follows rigidly and the
                # seams open — pose-driven separation, no velocity injection.
                # The blades also lift back out of the block: the exit motion
                # is along z, which projects to zero on the recorded slot
                # normals, so it never disturbs the push.
                progress = min(1.0, (self.step_count - SEPARATE_AT_STEP) / RETREAT_STEPS)
                exit_z = DESCEND_END_Z + progress * (DESCEND_START_Z - DESCEND_END_Z)
                for index in (0, 1):
                    retreat = LEFT_RETREAT_DISTANCE if index == 0 else RIGHT_RETREAT_DISTANCE
                    self.cutting.set_blade_active(index, True)
                    self._prescribe_blades(index, exit_z, progress * retreat)
            if self.step_graph is None:
                self.cutting.run_step(
                    GRAVITY,
                    after_p2g=self._detect_and_lower_contacts,
                    after_grid_update=self._apply_contact_response,
                )
            else:
                wp.capture_launch(self.step_graph)
            finalize_mpm(self.model, self.data, self.particle_data)
            self.step_count += 1

    def _detect_and_lower_contacts(self) -> None:
        """Run this group's unified-collision stages, then lower and solve.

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
        prepare_mpm_free_grid_velocities(self.model, self.data, 0, GRAVITY)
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

    def draw(self, renderer: RenderApp) -> None:
        """Draw prescribed blades and side-colored points above the rendered board."""
        for slot in self.cutting.blades:
            blade = slot.blade
            renderer.gizmos.draw_cuboid(
                [2.0 * blade.half_thickness, 2.0 * blade.half_width, 2.0 * blade.half_length],
                [blade.center[0], blade.center[1], blade.center[2]],
                [0.0, 0.0, 0.0, 1.0],
                _COLOR_BLADE,
            )
        positions = self.particle_data.position.numpy()[0]
        sides = self.cutting.cutting_data.p_side.numpy()[0]
        for position, side in zip(positions[self.display_particles], sides[self.display_particles]):
            color = _side_color(side)
            renderer.gizmos.draw_sphere(0.55 * POINT_SPACING, position, color=color)


def _side_color(side: int) -> Color:
    if side == 0:
        return _COLOR_UNCUT
    if side & _LEFT_NEGATIVE:
        return _COLOR_LEFT
    if side & _RIGHT_POSITIVE:
        return _COLOR_RIGHT
    return _COLOR_MIDDLE


def _blade_at(index: int, center_z: float, retreat: float = 0.0) -> MpmBlade:
    """Blade standing on the cut plane of ``index`` at height ``center_z``.

    ``retreat`` offsets the center along the blade normal (+x): the descent
    passes 0, the separation phase slides both blades +x so the strips on
    their positive sides follow and the seams open.
    """
    offset = -BLADE_OFFSET_X if index == 0 else BLADE_OFFSET_X
    return MpmBlade(
        center=(BLOCK_CENTER[0] + offset + retreat, BLOCK_CENTER[1], center_z),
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
) -> MpmMultiBladeCuttingDemo:
    """Build a dual-blade tensor SLS demo; ``relaxation_ratio=None`` selects pure FC."""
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
        priority=1,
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
    cutting = MpmCutting.create(
        low_model.mpm,
        low_data.domains.get("mpm"),
        [_blade_at(0, DESCEND_START_Z), _blade_at(1, DESCEND_START_Z)],
        max_blades=2,
    )
    collision_stages = UnifiedCollisionStageProvider().stages_for_mpm_substep(low_model, low_data, 0, 0)

    render_model = SceneModel.from_cmodel(
        load_mjcf_str(
            f'<mujoco><option timestep="{SCENE_TIMESTEP}" gravity="0 0 0"/><worldbody>'
            '<light pos="0 -1 3" dir="0 0 -1"/>'
            f'<geom type="box" size="0.35 0.25 0.01" pos="{BLOCK_CENTER[0]} 0 {FLOOR_Z - 0.01}" '
            'rgba="0.32 0.20 0.10 1"/></worldbody></mujoco>'
        )
    )
    demo = MpmMultiBladeCuttingDemo(
        low_model=low_model,
        low_data=low_data,
        cutting=cutting,
        collision_stage_callbacks=tuple(stage.callback for stage in collision_stages.stages),
        render_model=render_model,
        render_data=SceneData(render_model, batch=1),
        display_particles=visible_particle_indices(
            points, (BLOCK_CENTER[0] - BLADE_OFFSET_X, BLOCK_CENTER[0] + BLADE_OFFSET_X), POINT_SPACING
        ),
    )
    demo.step_graph = capture_cutting_step(demo, GRAVITY)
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
        "MPM multi-blade cutting demo: the block lands on the floor, two blades"
        " descend one after the other on parallel seams, and the block ends up"
        " as three permanently separated strips (blue / orange / green) that"
        " finally slide apart on the ground."
    )
    print(f"Playback speed: {options.playback_speed:g}x; all {demo.model.particle_count} particles remain simulated.")

    def render_frame() -> None:
        demo.draw(renderer)
        renderer.sync(demo.render_data)

    render_loop(SCENE_TIMESTEP / options.playback_speed, 60.0, demo.step, render_frame)


if __name__ == "__main__":
    main()
