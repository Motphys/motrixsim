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


"""Compare four spring rotors with nominal periods of 4, 6, 8 and 10 seconds."""

from pathlib import Path

import numpy as np

from motrixsim import SceneData, load_model

if __package__:
    from ._comparison import angle_phase, comparison_view
else:
    from _comparison import angle_phase, comparison_view

# With no armature the shared rotor has a period of about 3.745 s.
# Estimate its effective inertia from T = 2π sqrt(I / k), neglecting weak damping.
_K_TORSION = 2.5
_I_BODY = _K_TORSION * (3.745 / (2 * np.pi)) ** 2


def _armature_for_period(period: np.ndarray) -> np.ndarray:
    """Return armature values (kg·m²) that produce the given oscillation periods.

    Inverts T = 2π × sqrt((I_body + armature) / k).
    """
    return _K_TORSION * (period / (2 * np.pi)) ** 2 - _I_BODY


def main():
    model = load_model(Path(__file__).resolve().parents[1] / "assets/randomize/rotor_comparison.xml")
    joint = model.get_joint("rotor_joint")
    periods = np.array([4, 6, 8, 10])
    armature = _armature_for_period(periods).astype(np.float32)
    data = SceneData(model, batch=(4,))
    joint.set_armature_override(data, armature)
    np.testing.assert_allclose(joint.get_armature_override(data), armature)
    labels = [f"{a:.2f} kg·m²   T ≈ {t} s" for a, t in zip(armature, periods)]
    duration = 10.0
    with comparison_view(model, "armature", labels, duration, False) as view:
        while angle_phase(model, data, joint, view, duration, np.pi / 2):
            data.reset(model, reset_overrides=False)


if __name__ == "__main__":
    main()
