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


"""Compare six gravity vectors of equal length in enclosed chambers.

Each arrow points along the assigned gravity vector. The orange trail
records actual ball positions, including deflections after wall contact.
Reset and resample all six directions together after each drop.
"""

import numpy as np

from motrixsim import SceneData, load_mjcf_str
from motrixsim.render import Color, RenderApp

MJCF = """
<motrix>
  <option timestep="0.01" iterations="16"/>
  <visual><global fovy="12"/></visual>
  <asset>
    <material name="glass" rgba="0.19 0.49 0.83 0.085" castshadow="false"/>
    <material name="enamel" rgba="1 0.36 0.07 1" metallic="0.36" roughness="0.25"/>
  </asset>
  <worldbody>
    <light pos="-2 -4 6" dir="0.4 0.55 -1" type="directional"/>
    <light type="directional" pos="2 -1 3" dir="-1 0.5 -0.5" diffuse="0.38 0.42 0.5" castshadow="false"/>

    <!--
      Six fixed planes form a closed half-space box for collision.
      For plane geoms, size only affects the finite visual rectangle; collision remains infinite.
      Using planes avoids transparent box slab overlap and makes the container visually stable.
    -->
    <geom name="wall_x_pos" type="plane" pos="1 0 0" zaxis="-1 0 0"
          size="1 1 0.01" material="glass"
          friction="0.6 0.005 0.0001" condim="3"/>
    <geom name="wall_x_neg" type="plane" pos="-1 0 0" zaxis="1 0 0"
          size="1 1 0.01" material="glass"
          friction="0.6 0.005 0.0001" condim="3"/>
    <geom name="wall_y_pos" type="plane" pos="0 1 0" zaxis="0 -1 0"
          size="1 1 0.01" material="glass"
          friction="0.6 0.005 0.0001" condim="3"/>
    <geom name="wall_y_neg" type="plane" pos="0 -1 0" zaxis="0 1 0"
          size="1 1 0.01" material="glass"
          friction="0.6 0.005 0.0001" condim="3"/>
    <geom name="wall_z_pos" type="plane" pos="0 0 1" zaxis="0 0 -1"
          size="1 1 0.01" material="glass"
          friction="0.6 0.005 0.0001" condim="3"/>
    <geom name="wall_z_neg" type="plane" pos="0 0 -1" zaxis="0 0 1"
          size="1 1 0.01" material="glass"
          friction="0.6 0.005 0.0001" condim="3"/>

    <body name="ball" pos="0 0 0">
      <freejoint/>
      <geom name="ball_geom" type="sphere" size="0.21"
            material="enamel" friction="0.8 0.005 0.0001"
            density="1200" condim="3"/>
    </body>
  </worldbody>
</motrix>
"""

BATCH = 6
GRAVITY_MAGNITUDE = 6.0


def random_unit_vectors(rng: np.random.Generator, count: int) -> np.ndarray:
    vectors = rng.normal(size=(count, 3)).astype(np.float32)
    vectors /= np.linalg.norm(vectors, axis=1, keepdims=True)
    return vectors


def main():
    model = load_mjcf_str(MJCF)
    ball = model.get_link("ball")
    data = SceneData(model, batch=(BATCH,))
    rng = np.random.default_rng(7)
    offsets = np.array([[x, 0, z] for z in (1.55, -1.55) for x in (-3.7, 0, 3.7)], dtype=np.float32)
    edge = Color.rgb(0.43, 0.62, 0.81)
    arrow = Color.rgb(0.06, 1.0, 0.8)
    trail = Color.rgb(1.0, 0.67, 0.27)
    with RenderApp() as render:
        render.launch(model, batch=BATCH, render_offset=offsets.tolist())
        render.system_camera.set_view(lookat=[0, 0, 0], distance=33, elevation=-12, azimuth=73)
        gizmos = render.gizmos
        while not render.is_closed:
            data.reset(model)
            directions = random_unit_vectors(rng, BATCH)
            gravity = directions * GRAVITY_MAGNITUDE
            model.set_gravity_override(data, gravity)
            print(f"Gravity vectors (m/s²):\n{gravity.round(2)}")
            history = []
            for step in range(round(2.5 / model.options.timestep)):
                if render.is_closed:
                    return
                model.step(data)
                if step % 5 == 0:
                    history.append(offsets + ball.get_position(data))
                for center, direction in zip(offsets, directions):
                    gizmos.draw_cuboid([2, 2, 2], center, [0, 0, 0, 1], edge)
                    gizmos.draw_arrow(center - 0.8 * direction, center + 0.24 * direction, arrow)
                for previous, current in zip(history, history[1:]):
                    for start, end in zip(previous, current):
                        gizmos.draw_line(start, end, trail)
                render.sync(data)


if __name__ == "__main__":
    main()
