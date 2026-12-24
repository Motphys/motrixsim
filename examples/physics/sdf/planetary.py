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

"""Drive any two planetary gear members and measure the free member's speed."""

from functools import partial

from _common import ASSETS, FrameRate, ensure_render_main_thread

import motrixsim as ms
from motrixsim import run, ui

MEMBERS = {"sun": "太阳轮", "ring": "内齿圈", "carrier": "行星架"}


class PlanetaryDrive:
    def __init__(self, model, data):
        self.data = data
        self.motors = {name: model.get_actuator(f"{name}_speed") for name in MEMBERS}
        self.gains = {name: float(motor.get_kv_override(data)) for name, motor in self.motors.items()}
        self.targets = {}
        self.error = ""
        for motor in self.motors.values():
            # Zero gain removes both the driving torque and the velocity servo's damping.
            motor.set_kv_override(data, 0.0)

    @property
    def output(self):
        if len(self.targets) == 2:
            return next(name for name in MEMBERS if name not in self.targets)
        return None

    def submit(self, name, text):
        if name == self.output:
            return
        motor = self.motors[name]
        self.error = ""
        if not text.strip():
            self.targets.pop(name, None)
            motor.set_kv_override(self.data, 0.0)
            motor.set_ctrl(self.data, 0.0)
            return

        lower, upper = motor.ctrl_range
        try:
            speed = float(text)
        except ValueError:
            self.error = f"{MEMBERS[name]}：请输入数字"
            return
        if not lower <= speed <= upper:
            self.error = f"{MEMBERS[name]}：请输入 {lower:g} 到 {upper:g} 之间的数值"
            return
        motor.set_ctrl(self.data, speed)
        motor.set_kv_override(self.data, self.gains[name])
        self.targets[name] = speed


def main():
    ensure_render_main_thread()
    model = ms.load_model(ASSETS / "planetary" / "scene.xml")
    data = ms.SceneData(model)
    drive = PlanetaryDrive(model, data)
    fps = FrameRate()
    joints = {name: model.get_joint(name) for name in (*MEMBERS, "spin0")}

    def build_field(name):
        label = MEMBERS[name]
        if name == drive.output:
            speed = float(joints[name].get_dof_vel(data)[0])
            ui.Text(f"{label}（随动）   {speed:+.3f} rad/s")
        else:
            lower, upper = drive.motors[name].ctrl_range
            ui.TextInput(
                f"{label} [{lower:g}, {upper:g}]",
                value=str(drive.targets.get(name, "")),
                on_submit=partial(drive.submit, name),
            )

    def readout():
        with ui.Column():
            if drive.error:
                ui.Text(drive.error)
            for name, label in MEMBERS.items():
                if name == drive.output:
                    continue
                speed = float(joints[name].get_dof_vel(data)[0])
                target = f"目标 {drive.targets[name]:g}" if name in drive.targets else "未驱动"
                ui.Text(f"{label}（{target}）实测   {speed:+.3f} rad/s")
            spin = float(joints["spin0"].get_dof_vel(data)[0])
            ui.Text(f"行星轮自转   {spin:+.3f} rad/s")
            fps.show(model)

    with ui.View(title="行星齿轮") as controls:
        with ui.Column():
            with ui.Section("目标角速度（rad/s）"):
                ui.Text("任选两项，分别按回车确认。")
                ui.Text("输入 0 保持静止，清空后按回车解除驱动。")
                fields = {name: ui.Frame(build_fn=partial(build_field, name)) for name in MEMBERS}
            with ui.Section("机构状态"):
                telemetry = ui.Frame(build_fn=readout)

    viewport = ui.Viewport(camera=ui.CameraRef.system(), title="行星齿轮")
    with ms.render.RenderApp(blueprint=ui.Horizontal([viewport, controls], shares=[0.7, 0.3])) as app:
        app.launch(model)
        app.system_camera.set_view([0, 0, 0], 0.31, -26, 76)

        previous_output = None

        def render():
            nonlocal previous_output
            fps.tick()
            # Leave editable fields intact so rendering never interrupts typing.
            output = drive.output
            if previous_output is not None and previous_output != output:
                app.rebuild(fields[previous_output])
            if output is not None:
                app.rebuild(fields[output])
            previous_output = output
            app.rebuild(telemetry)
            app.sync(data)

        run.render_loop(model.options.timestep, 60, lambda: ms.step(model, data), render)


if __name__ == "__main__":
    main()
