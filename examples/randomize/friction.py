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

"""Compare one friction channel at a time in four CPU environments.

Run ``uv run python examples/randomize/friction.py --parameter slide`` from
this repository. Choose spin or roll for angular friction. Add --headless to
check the speed ordering without opening a window.
"""

import argparse
from contextlib import contextmanager

import numpy as np

import motrixsim as mx

if __package__:
    from ._comparison import ComparisonView, MeasurementPanel
else:
    from _comparison import ComparisonView, MeasurementPanel

DURATION = 2.0
COEFFICIENTS = {
    "slide": [0.01, 0.04, 0.08, 0.16],
    "spin": [0.003, 0.014, 0.028, 0.056],
    "roll": [0.002, 0.008, 0.016, 0.032],
}

# The vertical joint lets the floor support the weight in all three tests.
# The spinner rests on a single spherical tip: sliding at the rim of a flat
# cylinder would also slow it down, obscuring the torsional friction effect.
OBJECTS = {
    "slide": """
      <joint name="travel" type="slide" axis="0 1 0"/>
      <geom name="sample" type="box" size="0.17 0.17 0.08" pos="0 0 -0.10"
            priority="1" mass="1" material="enamel"/>
    """,
    "spin": """
      <joint name="rotation" type="hinge" axis="0 0 1"/>
      <geom name="sample" type="sphere" size="0.055" pos="0 0 -0.125"
            priority="1" condim="4" mass="0.05" rgba="0.2 0.25 0.3 1"/>
      <geom type="cylinder" size="0.31 0.055" mass="1" material="enamel" contype="0" conaffinity="0"/>
      <!-- Massless trim: the spindle and pointer rotate with the disc. -->
      <geom type="cylinder" size="0.29 0.004" pos="0 0 0.058" mass="0"
            material="steel" contype="0" conaffinity="0"/>
      <geom type="cylinder" size="0.282 0.005" pos="0 0 0.063" mass="0"
            material="dial" contype="0" conaffinity="0"/>
      <geom type="capsule" fromto="0 0 0.096 0.231 0 0.096" size="0.018" mass="0"
            material="steel" contype="0" conaffinity="0"/>
      <geom type="sphere" pos="0.231 0 0.096" size="0.035" mass="0"
            material="enamel" contype="0" conaffinity="0"/>
      <geom type="cylinder" size="0.067 0.024" pos="0 0 0.094" mass="0"
            material="steel" contype="0" conaffinity="0"/>
      <geom type="cylinder" size="0.05 0.005" pos="0 0 0.122" mass="0"
            material="dial" contype="0" conaffinity="0"/>
      <geom type="cylinder" size="0.032 0.005" pos="0 0 0.13" mass="0"
            material="enamel" contype="0" conaffinity="0"/>
    """,
    "roll": """
      <joint name="travel" type="slide" axis="0 1 0"/>
      <joint name="rotation" type="hinge" axis="-1 0 0"/>
      <geom name="sample" type="sphere" size="0.18" priority="1" condim="6" mass="1" material="enamel"/>
      <geom type="cylinder" size="0.181 0.016" euler="90 0 0" mass="0"
            rgba="0.035 0.05 0.07 1" contype="0" conaffinity="0"/>
    """,
}

MJCF = """
<motrix model="friction comparison">
  <option timestep="0.002"/>
  <visual><global fovy="14"/></visual>
  <asset>
    <texture name="coating" type="2d" builtin="dynamic" width="128" height="128" _perinstance="true"/>
    <material name="enamel" texture="coating" metallic="0.32" roughness="0.36"/>
    <material name="steel" rgba="0.72 0.8 0.9 1" metallic="0.8" roughness="0.28"/>
    <material name="dial" rgba="0.022 0.04 0.065 1" metallic="0.3" roughness="0.52"/>
  </asset>
  <worldbody>
    <light pos="0 -2 4" type="directional" dir="0.42 0.35 -1"/>
    <light type="directional" pos="2 -1 3" dir="-1 0.5 -0.5" diffuse="0.25 0.28 0.32" castshadow="false"/>
    <geom type="plane" size="0 0 0.1" rgba="0.09 0.13 0.18 1"/>
    <body name="object" pos="0 0 0.18">
      <joint type="slide" axis="0 0 1"/>
      {object}
    </body>
  </worldbody>
</motrix>
"""


def prepare(parameter):
    model = mx.load_mjcf_str(MJCF.format(object=OBJECTS[parameter]))
    data = mx.SceneData(model, batch=(4,))
    geom = model.get_geom("sample")
    # Keep traction for rolling; vary only the selected column of [slide, spin, roll].
    friction = np.tile(np.array([1.0, 0.0, 0.0], dtype=np.float32), (4, 1))
    friction[:, ("slide", "spin", "roll").index(parameter)] = COEFFICIENTS[parameter]
    geom.set_friction_override(data, friction)
    np.testing.assert_allclose(geom.get_friction_override(data), friction)
    return model, data


def run(parameter, headless=False):
    model, data = prepare(parameter)
    spin = parameter == "spin"
    joint = model.get_joint("rotation" if spin else "travel")
    dt = model.options.timestep
    steps = round(DURATION / dt)
    speed = 6.0 if spin else 0.6
    with friction_view(model, parameter, speed, headless) as view:
        while view is None or not view.render.is_closed:
            data.reset(model, reset_overrides=False)
            initial = np.full((4, 1), speed, dtype=np.float32)
            joint.set_dof_vel(data, initial)
            if parameter == "roll":
                # Start in pure rolling contact: angular speed = speed / radius.
                model.get_joint("rotation").set_dof_vel(data, initial / 0.18)
            for step in range(steps + 1):
                if step:
                    model.step(data)
                if view and step % view.sample_interval == 0:
                    if view.render.is_closed:
                        return
                    model.forward_kinematic(data)
                    view.update(data, step * dt, joint.get_dof_vel(data)[:, 0])
                if headless and step == steps // 4:
                    values = joint.get_dof_vel(data)[:, 0]
                    print(parameter, values)
                    assert np.all(np.diff(values) < 0)
            if headless:
                return


def draw_track(gizmos, x, color):
    for y in np.arange(0, 1.1, 0.1):
        for side in (-1, 1):
            edge = x + side * 0.29
            gizmos.draw_line([edge, y, 0.003], [edge + side * 0.055, y, 0.003], color)


def draw_dial(gizmos, x, color):
    for angle in np.arange(24) * np.pi / 12:
        dx, dy = np.cos(angle), np.sin(angle)
        gizmos.draw_line([x + 0.36 * dx, 0.36 * dy, 0.235], [x + 0.4 * dx, 0.4 * dy, 0.235], color)


@contextmanager
def friction_view(model, parameter, speed, headless):
    if headless:
        yield None
        return

    from motrixsim.render import RenderApp

    spin = parameter == "spin"
    labels = [f"{value:g}" for value in COEFFICIENTS[parameter]]
    title = {"slide": "Sliding", "spin": "Torsional", "roll": "Rolling"}[parameter]
    unit = "rad/s" if spin else "m/s"
    panel = MeasurementPanel(title, labels, f"Speed ({unit})", unit, DURATION, (-0.04 * speed, 1.05 * speed))
    offsets = [[i, 0, 0] for i in range(4)]
    with RenderApp(blueprint=panel.blueprint) as render:
        render.launch(model, batch=4, render_offset=offsets)
        panel.apply_coating(render)
        render.system_camera.set_view(
            lookat=[1.5, 0 if spin else 0.49, 0.12], distance=5.35, elevation=-65 if spin else -45, azimuth=90
        )
        yield ComparisonView(render, panel, offsets, draw_dial if spin else draw_track, model.options.timestep)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--parameter", choices=COEFFICIENTS, default="slide")
    parser.add_argument("--headless", action="store_true", help="Run one comparison and verify speed ordering.")
    args = parser.parse_args()
    run(args.parameter, args.headless)
