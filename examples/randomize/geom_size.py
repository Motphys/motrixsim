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


"""Drop five families of shapes side by side, from small to large.

Each column is a batched world. The five geometries sample their sizes
independently, one sample per size band. Vertical sliders keep even the
tall capsules upright, so the resting height reflects the collision size.
Each reset draws fresh sizes and updates both visuals and collisions.
"""

import numpy as np

from motrixsim import (
    GeomCapsule,
    GeomCuboid,
    GeomCylinder,
    GeomEllipsoid,
    GeomSphere,
    SceneData,
    load_mjcf_str,
)
from motrixsim.render import RenderApp

MJCF = """
<mujoco>
  <option timestep="0.01"/>
  <visual><global fovy="9"/></visual>
  <asset>
    <material name="enamel" metallic="0.32" roughness="0.28"/>
  </asset>
  <worldbody>
    <light type="directional" pos="-2 -4 6" dir="0.4 0.55 -1"/>
    <light type="directional" pos="2 -1 3" dir="-1 0.5 -0.5" diffuse="0.3 0.33 0.4" castshadow="false"/>
    <geom name="floor" type="plane" size="0 0 0.01"
          rgba="0.065 0.09 0.14 1" contype="1" conaffinity="0" priority="1"/>

    <body name="sphere_body" pos="0 -3.6 1.06">
      <joint type="slide" axis="0 0 1"/>
      <geom name="sphere" type="sphere" size="0.3" material="enamel" rgba="0.12 0.64 1 1"/>
    </body>

    <body name="capsule_body" pos="0 3.8 1.06">
      <joint type="slide" axis="0 0 1"/>
      <geom name="capsule" type="capsule" size="0.2 0.3" material="enamel" rgba="0.69 0.36 1 1"/>
    </body>

    <body name="box_body" pos="0 -0.05 1.06">
      <joint type="slide" axis="0 0 1"/>
      <geom name="box" type="box" size="0.25 0.25 0.25" material="enamel" rgba="1 0.3 0.36 1"/>
    </body>

    <body name="cyl_body" pos="0 1.9 1.06">
      <joint type="slide" axis="0 0 1"/>
      <geom name="cyl" type="cylinder" size="0.2 0.3" material="enamel" rgba="0.12 0.88 0.62 1"/>
    </body>

    <body name="ellipsoid_body" pos="0 -1.8 1.06">
      <joint type="slide" axis="0 0 1"/>
      <geom name="ellipsoid" type="ellipsoid" size="0.25 0.35 0.2" material="enamel" rgba="1 0.6 0.1 1"/>
    </body>
  </worldbody>
</mujoco>
"""

BATCH = 7


def randomize_sizes(model, data, rng):
    # Draw a scale in each non-overlapping band to keep each row ordered.
    bands = np.linspace(0.33, 1.0, BATCH + 1)
    for name, geom_type, max_size in (
        ("sphere", GeomSphere, [0.55]),
        ("capsule", GeomCapsule, [0.39, 0.44]),
        ("box", GeomCuboid, [0.52, 0.41, 0.39]),
        ("cyl", GeomCylinder, [0.5, 0.43]),
        ("ellipsoid", GeomEllipsoid, [0.73, 0.43, 0.33]),
    ):
        geom = model.get_geom(name)
        assert isinstance(geom, geom_type)
        scales = rng.uniform(bands[:-1], bands[1:])
        sizes = (scales[:, None] * max_size).astype(np.float32)
        geom.set_size_override(data, sizes)
        print(f"{name} sizes (m):\n{sizes.round(3)}")


def main():
    model = load_mjcf_str(MJCF)
    data = SceneData(model, batch=(BATCH,))
    rng = np.random.default_rng(42)
    offsets = [[(i - (BATCH - 1) / 2) * 1.9, 0, 0] for i in range(BATCH)]
    with RenderApp() as render:
        render.launch(model, batch=BATCH, render_offset=offsets)
        render.system_camera.set_view(lookat=[0, 0, 0.7], distance=49, elevation=-41, azimuth=90)
        while not render.is_closed:
            data.reset(model)
            randomize_sizes(model, data, rng)
            for _ in range(round(2.5 / model.options.timestep)):
                if render.is_closed:
                    return
                model.step(data)
                render.sync(data)


if __name__ == "__main__":
    main()
