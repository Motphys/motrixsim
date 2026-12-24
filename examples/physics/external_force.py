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

"""
Example demonstrating external force and torque application to links.

This example shows how to use add_external_force and add_external_torque APIs
to apply forces and torques to links in local coordinate frames.

A box rests on a pedestal. A world-frame force cancels its weight so the box
stays airborne once lifted, which keeps floor friction out of the picture.
Each phase then applies ONE kind of wrench, drawn as a gizmo:

Phases (cycle every 12 s):
1. Force at the center of mass (0-2s)   - pure translation, no rotation
2. Torque about the Z-axis (2-4s)       - pure rotation, no translation
3. Force at an offset point (4-12s)     - translation AND rotation
"""

from pathlib import Path

import numpy as np

from motrixsim import SceneData, forward_kinematic, load_model, run, step
from motrixsim.render import Color, RenderApp, RenderClosedError, RenderSettings

ASSETS = Path(__file__).resolve().parents[1] / "assets"

CYCLE = 12.0  # seconds per cycle
PHASE_1_END, PHASE_2_END = 2.0, 4.0  # phase 3 runs until the cycle ends
START_Z = 0.35  # box center at rest on the pedestal (m)
LIFT = 27.0  # N, upward force at the center of mass (phase 1)
TORQUE = 10.0  # N m, about the Z axis (phase 2)
PUSH = 12.0  # N, along +X at the offset point (phase 3)
POINT = [0.0, 0.25, 0.0]  # the offset point, in the link's local frame
FORCE_SCALE = 0.025  # gizmo arrow length per newton (m/N)
PRINT_INTERVAL = 60  # physics steps between console summaries


def main():
    # Create render window for visualization
    with RenderApp() as render:
        # The scene description file
        path = ASSETS / "external_force.xml"
        # Load the scene model
        model = load_model(path)
        # Create the render instance of the model with high-quality GI enabled.
        render_settings = RenderSettings.quality()
        render.launch(model, render_settings=render_settings)
        # Create the physics data of the model
        data = SceneData(model)

        # Frame the pedestal and the box.
        render.system_camera.set_view(lookat=[0.0, 0.0, 0.55], distance=5.0, elevation=-12.0, azimuth=90.0)

        # Get the box link for applying forces
        box_link = model.get_link("box")
        box_base = model.get_body("box").floatingbase
        # The box is a 0.5 m cube with density 1000, so it weighs 125 * 9.81 = 1226.25 N
        weight = box_link.mass * 9.81

        def reset_box():
            # Back to rest on the pedestal, where every cycle starts.
            box_base.set_translation(data, np.array([0.0, 0.0, START_Z]))
            box_base.set_rotation(data, np.array([0.0, 0.0, 0.0, 1.0]))
            box_base.set_global_linear_velocity(data, np.zeros(3))
            box_base.set_global_angular_velocity(data, np.zeros(3))
            forward_kinematic(model, data)

        reset_box()
        frame = 0
        phase = 0
        last_print = 0
        dt = model.options.timestep
        # Phase timing in whole physics steps (render_loop runs ~1.67 physics
        # steps per rendered frame, and dt is not exactly representable).
        f1, f2, fc = round(PHASE_1_END / dt), round(PHASE_2_END / dt), round(CYCLE / dt)

        def phys_step():
            nonlocal frame, phase
            cycle_frame = frame % fc
            if cycle_frame == 0 and frame > 0:
                reset_box()
                phase = 0

            # Keep the box airborne: cancel its weight with a force in the WORLD frame.
            box_link.add_external_force(data, [0.0, 0.0, weight], local=False)

            if cycle_frame < f1:
                # Phase 1: upward force at the center of mass -> pure translation
                if phase != 1:
                    phase = 1
                    print(f"Phase 1: local force [0, 0, {LIFT}] at the center of mass (upward translation)")
                box_link.add_external_force(data, [0.0, 0.0, LIFT], local=True)
            elif cycle_frame < f2:
                # Phase 2: local torque about the Z axis -> pure rotation.
                # Stop the upward motion left over from phase 1 so it spins in place.
                if phase != 2:
                    phase = 2
                    box_base.set_global_linear_velocity(data, np.zeros(3))
                    print(f"Phase 2: local torque [0, 0, {TORQUE}] about the Z axis (rotation)")
                box_link.add_external_torque(data, [0.0, 0.0, TORQUE], local=True)
            else:
                # Phase 3: local force at a point offset from the center of mass
                # -> translation AND rotation (the offset acts as a lever arm).
                if phase != 3:
                    phase = 3
                    box_base.set_global_angular_velocity(data, np.zeros(3))
                    print(f"Phase 3: local force [{PUSH}, 0, 0] at offset point {POINT} (translation + rotation)")
                box_link.add_external_force(data, [PUSH, 0.0, 0.0], point=POINT, local=True)

            step(model, data)
            frame += 1

        def render_step():
            nonlocal last_print
            gizmos = render.gizmos
            pose = np.asarray(box_link.get_pose(data))
            rot = np.asarray(box_link.get_rotation_mat(data))
            # Center of mass in world coordinates
            com = pose[:3] + rot @ np.asarray(box_link.center_of_mass)

            if phase == 1:
                # The local +Z force rotates with the box.
                gizmos.draw_arrow(
                    start=com, end=com + rot @ np.array([0.0, 0.0, LIFT * FORCE_SCALE]), color=Color.rgb(1, 0.9, 0.2)
                )
            elif phase == 2:
                # Torque drawn as an arrow along its axis (right-hand rule).
                gizmos.draw_arrow(start=com, end=com + rot @ np.array([0.0, 0.0, 0.5]), color=Color.rgb(0.2, 1.0, 0.4))
            elif phase == 3:
                # The offset point and the local +X force both rotate with the box.
                point = pose[:3] + rot @ np.array(POINT)
                gizmos.draw_sphere(0.03, point, color=Color.rgb(1, 1, 1))
                gizmos.draw_arrow(
                    start=point,
                    end=point + rot @ np.array([PUSH * FORCE_SCALE, 0.0, 0.0]),
                    color=Color.rgb(1, 0.4, 0.2),
                )

            # Console summary at most once every PRINT_INTERVAL physics steps.
            if frame - last_print >= PRINT_INTERVAL:
                last_print = frame
                v = np.asarray(box_link.get_linear_velocity(data))
                w = np.asarray(box_link.get_angular_velocity(data))
                print(
                    f"t = {frame * dt:5.1f}s phase {phase}  z = {pose[2]:4.2f} m  "
                    f"|v| = {np.linalg.norm(v):4.2f} m/s  |w| = {np.linalg.norm(w):4.2f} rad/s"
                )
            # Sync render objects from physic world
            render.sync(data)

        try:
            run.render_loop(model.options.timestep, 60, phys_step, render_step)
        except RenderClosedError:
            pass


if __name__ == "__main__":
    main()
