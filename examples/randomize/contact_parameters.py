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

"""Compare contact response or impedance in four CPU environments.

Run from the repository root, for example:
    uv run python examples/randomize/contact_parameters.py --parameter response
    uv run python examples/randomize/contact_parameters.py --parameter impedance

Four worlds share one model. Each comparison varies only the named parameter.
The window loops a three-second experiment with a live measurement chart.
Headless mode runs it once and checks getters, physical effects, and reset.
"""

import argparse
from pathlib import Path

import numpy as np

import motrixsim as mx

if __package__:
    from ._comparison import comparison_view
else:
    from _comparison import comparison_view

MODEL_PATH = Path(__file__).resolve().parents[1] / "assets/randomize/contact_parameters.xml"
DURATION = 3.0


def prepare(parameter):
    """Vary one contact parameter and hold the other fixed across four worlds."""
    model = mx.load_model(MODEL_PATH)
    data = mx.SceneData(model, batch=(4,))
    geom = model.get_geom("box_geom")  # Higher priority than the floor.

    if parameter == "response":
        times = [0.02, 0.04, 0.08, 0.16]
        response = np.array([[t, 1.0] for t in times], dtype=np.float32)
        geom.set_contact_impedance_override(data, [0.5, 0.5, 0.01, 0.5, 2.0])
        geom.set_contact_response_override(data, response)
        np.testing.assert_allclose(geom.get_contact_response_override(data), response)
        labels = [f"{t * 1000:g} ms" for t in times]
    else:
        levels = [0.2, 0.5, 0.8, 0.95]
        impedance = np.array([[d, d, 0.01, 0.5, 2.0] for d in levels], dtype=np.float32)
        geom.set_contact_response_override(data, [0.08, 1.0])
        geom.set_contact_impedance_override(data, impedance)
        np.testing.assert_allclose(geom.get_contact_impedance_override(data), impedance)
        labels = [f"{d:g}" for d in levels]
    return model, data, labels


def run(parameter, headless=False):
    model, data, labels = prepare(parameter)
    box = model.get_link("box")
    geom = model.get_geom("box_geom")
    if parameter == "response":
        getter, default = geom.get_contact_response_override, geom.contact_response
    else:
        getter, default = geom.get_contact_impedance_override, geom.contact_impedance
    expected = getter(data).copy()
    dt = model.options.timestep
    steps = round(DURATION / dt)

    with comparison_view(model, parameter, labels, DURATION, headless) as view:
        while view is None or not view.render.is_closed:
            model.forward_kinematic(data)
            if view:
                view.update(data, 0.0, box.get_position(data)[:, 2])

            for step in range(1, steps + 1):
                model.step(data, post_kinematics=True)
                if view and step % view.sample_interval == 0:
                    if view.render.is_closed:
                        return
                    view.update(data, step * dt, box.get_position(data)[:, 2])

            final = box.get_position(data)[:, 2].copy()
            # Replay from the initial pose without losing the contact overrides.
            data.reset(model, reset_overrides=False)
            if headless:
                change = final[-1] - final[0]
                assert change < 0 if parameter == "response" else change > 0
                np.testing.assert_allclose(getter(data), expected)
                data.reset(model)
                np.testing.assert_allclose(getter(data), np.tile(default, (4, 1)))
                print(f"{parameter}: final={final}; physical ordering and reset [PASS]")
                return final


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--parameter", choices=["response", "impedance"], default="response")
    parser.add_argument("--headless", action="store_true", help="Run one three-second comparison and validate it.")
    args = parser.parse_args()
    run(args.parameter, args.headless)
