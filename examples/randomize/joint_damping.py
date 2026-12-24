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

"""Compare passive joint damping in four parallel CPU environments.

Run from the repository root:
    uv run python examples/randomize/joint_damping.py

All rotors start at the same angle and velocity. Only passive damping varies;
there is no actuator. The torsion spring in rotor_mechanism.xml drives oscillation
about +90 degrees. Higher damping dissipates energy and reduces its amplitude.

Four six-second phases run in sequence: per-environment overrides, reassignment
without resetting state, reset preserving overrides, and reset to model defaults.
The chart starts a new trace at each phase boundary.
"""

from pathlib import Path

import numpy as np

from motrixsim import SceneData, load_model

if __package__:
    from ._comparison import angle_phase, comparison_view
else:
    from _comparison import angle_phase, comparison_view

DURATION = 6.0
DAMPING = np.array([0.0, 0.3, 1.0, 2.0], dtype=np.float32)


def main():
    model = load_model(Path(__file__).resolve().parents[1] / "assets/randomize/rotor_comparison.xml")
    data = SceneData(model, batch=(4,))
    joint = model.get_joint("rotor_joint")
    default_damping = joint.damping
    with comparison_view(model, "damping", DAMPING, DURATION, False) as view:

        def record_phase(title):
            coefficients = joint.get_damping_override(data).copy()
            print(f"{title}: damping = {coefficients.tolist()}", flush=True)
            view.panel.set_headers([f"{title}   c = {c:.1f}" for c in coefficients])
            return angle_phase(model, data, joint, view, DURATION, np.pi / 2)

        # Per-instance passive damping: shape matches data.shape, with one scalar per environment.
        def run_cycle():
            joint.set_damping_override(data, DAMPING)
            np.testing.assert_allclose(joint.get_damping_override(data), DAMPING)
            assert joint.damping == default_damping
            if not record_phase("1. Damping"):
                return False

            # Reassign during motion; positions and velocities remain continuous.
            reassigned = DAMPING[::-1].copy()
            joint.set_damping_override(data, reassigned)
            np.testing.assert_allclose(joint.get_damping_override(data), reassigned)
            if not record_phase("2. Reassign"):
                return False

            # Restart from the initial state, retaining the reassigned coefficients.
            data.reset(model, reset_overrides=False)
            np.testing.assert_allclose(joint.get_damping_override(data), reassigned)
            if not record_phase("3. Reset + keep"):
                return False

            # The default reset restores the MJCF coefficient (0.1) for every environment.
            data.reset(model)
            np.testing.assert_allclose(joint.get_damping_override(data), default_damping)
            return record_phase("4. Defaults")

        # Loop the four-phase demonstration until the window is closed.
        while run_cycle():
            data.reset(model)
            print("Restarting demonstration / 重新开始演示", flush=True)


if __name__ == "__main__":
    main()
