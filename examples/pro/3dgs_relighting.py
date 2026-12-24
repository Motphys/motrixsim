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

import motrixsim as mx
from motrixsim import SceneData, run, step, ui
from motrixsim.render import RenderApp, RenderSettings

# Mouse controls:
# - Press and hold left button then drag to rotate the camera/view
# - Press and hold right button then drag to pan/translate the view


def main():
    # The scene description file
    path = "examples/pro/3dgs_relighting/scene.xml"
    # Load the scene model
    world = mx.msd.from_file(path)
    model = world.build()
    camera = model.cameras["CAM_Camera"]
    sun_elevation = model.get_actuator("sun_elevation")
    sun_azimuth = model.get_actuator("sun_azimuth")
    sun_elevation_value = 0.0
    sun_azimuth_value = 0.0

    # Sun direction limits and keyboard step size.
    sun_elevation_min, sun_elevation_max = 0.0, 1.2
    sun_azimuth_min, sun_azimuth_max = -0.7, 1.4
    sun_direction_step = 0.01
    print(
        "3DGS relighting controls:\n"
        "  Arrow Up/Down   adjust sun_elevation\n"
        "  Arrow Left/Right adjust sun_azimuth\n"
        f"  sun_elevation range: {sun_elevation_min:.2f} to {sun_elevation_max:.2f}\n"
        f"  sun_azimuth range: {sun_azimuth_min:.2f} to {sun_azimuth_max:.2f}\n"
        f"  step: {sun_direction_step:.2f}"
    )

    view = ui.Viewport(camera=ui.CameraRef(camera.index), title="3DGS")

    # Create render window for visualization
    with RenderApp(blueprint=view) as render:
        # Performance render settings, no shadows, no screen space effect.
        # performance_settings = RenderSettings.performance()
        # Quality render settings, enable shadows and screen space effect.
        # tag::ssgi[]
        render_settings = RenderSettings.quality()
        # Create the render instance of the model
        render.launch(model, render_settings=render_settings)
        # end::ssgi[]
        # Create the physics data of the model
        data = SceneData(model)

        def phys_step():
            sun_elevation.set_ctrl(data, sun_elevation_value)
            sun_azimuth.set_ctrl(data, sun_azimuth_value)
            step(model, data)

        def render_step():
            nonlocal sun_elevation_value, sun_azimuth_value

            render.sync(data)
            render_input = render.input

            if render_input.is_key_pressed("down"):
                sun_elevation_value -= sun_direction_step
                sun_elevation_value = max(sun_elevation_value, sun_elevation_min)
            if render_input.is_key_pressed("up"):
                sun_elevation_value += sun_direction_step
                sun_elevation_value = min(sun_elevation_value, sun_elevation_max)
            if render_input.is_key_pressed("left"):
                sun_azimuth_value -= sun_direction_step
                sun_azimuth_value = max(sun_azimuth_value, sun_azimuth_min)
            if render_input.is_key_pressed("right"):
                sun_azimuth_value += sun_direction_step
                sun_azimuth_value = min(sun_azimuth_value, sun_azimuth_max)

        run.render_loop(model.options.timestep, 60, phys_step, render_step)


if __name__ == "__main__":
    main()
