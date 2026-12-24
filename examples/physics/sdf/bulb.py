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

"""Screw a bulb into an SDF socket and switch on a warm light when seated."""

from _common import ASSETS, FrameRate, ensure_render_main_thread

import motrixsim as ms
from motrixsim import run, ui

# Measured at the socket seat, before the slide joint's 30 mm travel limit.
SEATED_DEPTH = 0.0268


class BulbDemo:
    def __init__(self):
        self.model = ms.load_model(ASSETS / "bulb" / "scene.xml")
        self.data = ms.SceneData(self.model)
        self.drive = self.model.get_actuator("act_bulb_rotate")
        self.slide = self.model.get_joint("bulb_z_slide")
        self.bulb = self.model.get_body("B_light_bulb")
        self.glow = self.model.get_body("glow").mocap
        self.restart()

    def restart(self):
        self.data.reset(self.model)
        # Park the light below the floor, outside its illumination range.
        self.glow.set_pose(self.data, [0, 0, -1, 0, 0, 0, 1])
        self.drive.set_ctrl(self.data, -2.0)
        self.lit = False
        ms.forward_kinematic(self.model, self.data)

    @property
    def depth(self):
        return -float(self.slide.get_dof_pos(self.data)[0])

    def step(self):
        ms.step(self.model, self.data)
        if not self.lit and self.depth >= SEATED_DEPTH:
            self.drive.set_ctrl(self.data, 0.0)
            self.lit = True

    def update_light(self):
        if self.lit:
            self.glow.set_pose(self.data, self.bulb.get_pose(self.data))
            ms.forward_kinematic(self.model, self.data, skip_collision=True)


def main():
    ensure_render_main_thread()
    demo = BulbDemo()
    fps = FrameRate()

    def readout():
        with ui.Column():
            ui.Text("已拧紧，灯泡亮起" if demo.lit else "正在拧入")
            ui.Text(f"下移距离   {demo.depth * 1000:.2f} mm")
            fps.show(demo.model)

    with ui.View(title="灯泡与灯座") as panel:
        with ui.Column():
            telemetry = ui.Frame(build_fn=readout)
            ui.Button("重新拧入", on_click=demo.restart)

    viewport = ui.Viewport(camera=ui.CameraRef.system(), title="螺纹接触")
    layout = ui.Horizontal([viewport, panel], shares=[0.76, 0.24])
    with ms.render.RenderApp(blueprint=layout) as app:
        app.launch(demo.model)
        app.system_camera.set_view([0, 0, 0.026], 0.233, -31, 90)

        def render():
            demo.update_light()
            fps.tick()
            app.rebuild(telemetry)
            app.sync(demo.data)

        run.render_loop(demo.model.options.timestep, 60, demo.step, render)


if __name__ == "__main__":
    main()
