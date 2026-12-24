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

import os
import shutil
import sys
import threading
import time
from pathlib import Path

import motrixsim as ms
from motrixsim import run, ui

ASSETS = Path(__file__).resolve().parents[2] / "assets" / "sdf"


class FrameRate:
    """Measure render loop frequency over half-second intervals."""

    def __init__(self):
        self.start = None
        self.frames = 0
        self.value = "..."

    def tick(self):
        now = time.monotonic()
        if self.start is None:
            self.start = now
            return
        self.frames += 1
        elapsed = now - self.start
        if elapsed >= 0.5:
            self.value = f"{self.frames / elapsed:.1f}"
            self.start = now
            self.frames = 0

    def show(self, model):
        ui.Text(f"物理步长   {model.options.timestep * 1000:g} ms")
        ui.Text(f"帧率   {self.value} FPS")


def ensure_render_main_thread():
    """Re-exec through mxpython when plain ``python`` cannot render on macOS.

    winit requires the render event loop to sit on the main thread (macOS only).
    The mxpython launcher reserves the main thread for rendering and runs the
    script on a side thread, so a script running on a non-main thread is already
    launched. Windows and Linux have no such requirement.
    """
    if sys.platform != "darwin":
        return
    if threading.current_thread() is not threading.main_thread():
        return  # Already running under mxpython (or another launcher).
    # Prefer the mxpython installed next to the active interpreter (venv bin dir),
    # then fall back to PATH.
    candidates = [Path(sys.executable).with_name("mxpython"), Path(shutil.which("mxpython") or "")]
    launcher = next((p for p in candidates if p.is_file()), None)
    if launcher is None:
        raise SystemExit(
            "On macOS this demo must run through the mxpython launcher "
            f"(not found next to {sys.executable} or on PATH). "
            "Try: mxpython <script.py>"
        )
    print("re-launching through mxpython for macOS rendering", file=sys.stderr)
    os.execv(str(launcher), [str(launcher), *sys.argv])


def run_mechanism(scene, title, view, joints, *, actuator, label, unit, hint):
    """Start at the MJCF home keyframe and show measured angular velocities."""
    ensure_render_main_thread()
    model = ms.load_model(ASSETS / scene / "scene.xml")
    data = ms.SceneData(model)
    next(key for key in model.keyframes if key.name == "home").apply(data)
    fps = FrameRate()
    sensors = [(label, model.get_joint(name)) for name, label in joints.items()]

    motor = model.get_actuator(actuator)
    lower, upper = motor.ctrl_range
    error = ""

    def set_drive(text):
        nonlocal error
        try:
            value = float(text)
        except ValueError:
            error = f"请输入有效的{label}"
            return
        if not lower <= value <= upper:
            error = f"输入范围为 {lower:g} 至 {upper:g} {unit}"
            return
        motor.set_ctrl(data, value)
        error = ""

    def readout():
        with ui.Column():
            if error:
                ui.Text(error)
            ui.Text(f"当前设定   {float(motor.get_ctrl(data)):+g} {unit}")
            fps.show(model)
            for joint_label, joint in sensors:
                speed = float(joint.get_dof_vel(data)[0])
                ui.Text(f"{joint_label}角速度   {speed:+.3f} rad/s")

    with ui.View(title=title) as controls:
        with ui.Column():
            with ui.Section("驱动控制"):
                ui.TextInput(f"{label}（{unit}）", value=f"{float(motor.get_ctrl(data)):g}", on_submit=set_drive)
                ui.Text(f"范围 {lower:g} 至 {upper:g}，按回车确认。")
                ui.Text(hint)
            with ui.Section("机构状态"):
                telemetry = ui.Frame(build_fn=readout)

    viewport = ui.Viewport(camera=ui.CameraRef.system(), title=title)
    with ms.render.RenderApp(blueprint=ui.Horizontal([viewport, controls], shares=[0.76, 0.24])) as app:
        app.launch(model)
        app.system_camera.set_view(*view)

        def render():
            fps.tick()
            app.rebuild(telemetry)
            app.sync(data)

        run.render_loop(model.options.timestep, 60, lambda: ms.step(model, data), render)
