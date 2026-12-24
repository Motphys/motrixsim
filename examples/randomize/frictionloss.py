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


"""Release four pendulums from 80° and compare their dry friction torques."""

from pathlib import Path

import numpy as np

from motrixsim import SceneData, load_model

if __package__:
    from ._comparison import angle_phase, comparison_view
else:
    from _comparison import angle_phase, comparison_view


def main():
    model = load_model(Path(__file__).resolve().parents[1] / "assets/randomize/pendulum.xml")
    joint = model.get_joint("pendulum_hinge")
    data = SceneData(model, batch=(4,))
    # The largest resistance exceeds the initial gravitational torque (~191 N·m).
    frictionloss = np.array([0, 20, 90, 200], dtype=np.float32)
    joint.set_frictionloss_override(data, frictionloss)
    np.testing.assert_allclose(joint.get_frictionloss_override(data), frictionloss)
    labels = [f"{loss:g} N·m" for loss in frictionloss]
    duration = 5.0
    with comparison_view(model, "frictionloss", labels, duration, False) as view:
        while angle_phase(model, data, joint, view, duration, np.deg2rad(80)):
            data.reset(model, reset_overrides=False)


if __name__ == "__main__":
    main()
