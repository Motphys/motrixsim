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

"""Compare per-environment output torque bounds on a position-servo pendulum.

Run from the repository root:
    uv run python examples/randomize/actuator_force_range.py
    uv run python examples/randomize/actuator_force_range.py --headless

The window repeats a three-second experiment. Headless mode runs once and
checks physical ordering, effective bounds, and both reset choices.
"""

import argparse
from pathlib import Path

import numpy as np

import motrixsim as mx

if __package__:
    from ._comparison import comparison_view
else:
    from _comparison import comparison_view

DURATION = 3.0
TARGET = 0.8  # radians


def prepare():
    """Load the existing pendulum and vary only the torque bounds."""
    model = mx.load_model(Path(__file__).resolve().parents[1] / "assets/randomize/force_comparison.xml")
    # tag::force_override[]
    data = mx.SceneData(model, batch=(4,))
    actuator = model.get_actuator("servo")
    limits = np.array([5.0, 20.0, 80.0, 320.0], dtype=np.float32)
    bounds = np.column_stack((-limits, limits))
    actuator.set_force_range_override(data, bounds)
    actuator.set_ctrl(data, TARGET)  # Same target angle (rad) in all four worlds.
    np.testing.assert_allclose(actuator.get_force_range_override(data), bounds)
    # end::force_override[]
    return model, data, bounds


def run(headless=False):
    model, data, bounds = prepare()
    actuator = model.get_actuator("servo")
    joint = model.get_joint("hinge")
    dt = model.options.timestep
    steps = round(DURATION / dt)
    labels = [f"±{limit:g} N·m" for limit in bounds[:, 1]]

    with comparison_view(model, "force", labels, DURATION, headless) as view:
        while view is None or not view.render.is_closed:
            model.forward_kinematic(data)
            if view:
                view.update(data, 0.0, joint.get_dof_pos(data)[:, 0])

            for step in range(1, steps + 1):
                model.step(data, post_kinematics=True)
                if view and step % view.sample_interval == 0:
                    if view.render.is_closed:
                        return
                    view.update(data, step * dt, joint.get_dof_pos(data)[:, 0])

            final = joint.get_dof_pos(data)[:, 0].copy()
            # Reset keeps the limits but clears the control input.
            data.reset(model, reset_overrides=False)
            if headless:
                assert final[0] < final[1] < final[2]
                np.testing.assert_allclose(actuator.get_force_range_override(data), bounds)
                data.reset(model)
                np.testing.assert_allclose(actuator.get_force_range_override(data), np.tile([-np.inf, np.inf], (4, 1)))
                print(f"force: final={final}; physical ordering and reset [PASS]")
                return final
            actuator.set_ctrl(data, TARGET)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true", help="Run one three-second comparison and validate it.")
    args = parser.parse_args()
    run(args.headless)
