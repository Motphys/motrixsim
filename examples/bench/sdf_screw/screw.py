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

"""Release a free bolt and two free nuts from the upper_spin_down keyframe."""

import sys
from pathlib import Path

import motrixsim as ms
from motrixsim import run, ui

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from physics.sdf._common import ASSETS, FrameRate, ensure_render_main_thread  # noqa: E402


def main():
    ensure_render_main_thread()
    model = ms.load_model(ASSETS / "scraw" / "scene_freejoint_sdf.xml")
    data = ms.SceneData(model)
    start = next(key for key in model.keyframes if key.name == "upper_spin_down")
    fps = FrameRate()

    def restart():
        data.reset(model)
        start.apply(data)
        ms.forward_kinematic(model, data, skip_collision=True)

    restart()
    parts = [
        ("螺栓", model.get_link("a_bolt")),
        ("钢螺母", model.get_link("b_steel_nut")),
        ("黄铜螺母", model.get_link("b_brass_nut")),
    ]
    initial_heights = [float(link.get_position(data)[2]) for _, link in parts]

    def readout():
        with ui.Column():
            fps.show(model)
            with ui.Section("下移距离"):
                for (label, link), height in zip(parts, initial_heights):
                    distance = (height - float(link.get_position(data)[2])) * 1000
                    ui.Text(f"{label}   {distance:.2f} mm")

    with ui.View(title="螺纹传动") as panel:
        with ui.Column():
            ui.Button("重新加载关键帧", on_click=restart)
            telemetry = ui.Frame(build_fn=readout)

    viewport = ui.Viewport(camera=ui.CameraRef.system(), title="螺纹接触")
    layout = ui.Horizontal([viewport, panel], shares=[0.76, 0.24])
    with ms.render.RenderApp(blueprint=layout) as app:
        app.launch(model)
        app.system_camera.set_view([0, 0, 0.045], 0.32, -22, 85)

        def render():
            fps.tick()
            app.rebuild(telemetry)
            app.sync(data)

        run.render_loop(model.options.timestep, 60, lambda: ms.step(model, data), render)


if __name__ == "__main__":
    main()
