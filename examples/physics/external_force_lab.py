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

"""Compare external forces and torques on three free bodies in an interactive lab."""

import time
from pathlib import Path

import numpy as np

from motrixsim import SceneData, load_model

ASSETS = Path(__file__).resolve().parents[1] / "assets"
MODES = ("Duration", "Force and torque", "Clear and reset")
LANES = (("Temporary", "Persistent", "Combined"), ("Center", "Torque", "Offset"), ("Keep", "Clear at 6", "Clear at 3"))


class ForceLab:
    """Each frame represents one completed physics step, including its applied loads."""

    def __init__(self):
        self.model = load_model(ASSETS / "external_force_lab.xml")
        self.links = [self.model.get_link(name) for name in ("blue", "green", "purple")]
        self.data = SceneData(self.model)
        self.restart(0)

    def restart(self, mode):
        self.mode = mode
        self.index = 0
        self.data.reset(self.model, forward_kinematic=True)
        self.loads = [(0, 0, 0)] * 3

    def advance(self):
        data = self.data
        blue, green, purple = self.links
        self.index += 1
        first = self.index == 1
        # Per lane: force X, torque Z about the center, world Y offset of the force.
        if self.mode == 0:
            if first:
                for link in (green, purple):
                    link.set_external_wrench(data, [5, 0, 0, 0, 0, 0])
                for link in (blue, purple):
                    link.add_external_force(data, [5, 0, 0], local=False)
            push = 5 if first else 0
            self.loads = [(push, 0, 0), (5, 0, 0), (5 + push, 0, 0)]
        elif self.mode == 1:
            blue.add_external_force(data, [5, 0, 0], local=False)
            green.add_external_torque(data, [0, 0, 0.25], local=False)
            # Transform both world vectors into the rotating cube's frame (rotation about Z only).
            *_, z, w = purple.get_pose(data)
            c, s = 1 - 2 * z * z, 2 * z * w
            purple.add_external_force(data, [5 * c, -5 * s, 0], point=[-0.15 * s, -0.15 * c, 0], local=True)
            self.loads = [(5, 0, 0), (0, 0.25, 0), (5, 0.75, -0.15)]
        else:
            if first:
                for link in self.links:
                    link.set_external_wrench(data, [5, 0, 0, 0, 0, 0])
            if self.index == 3:
                purple.set_external_wrench(data, [0] * 6)
            if self.index == 6:
                green.set_external_wrench(data, [0] * 6)
            self.loads = [(5 if self.index < stop else 0, 0, 0) for stop in (11, 6, 3)]
            if self.index == 11:
                data.reset(self.model)
                self.loads = [(0, 0, 0)] * 3
        self.model.step(data, post_kinematics=True)


def draw_lab(app, lab):
    from motrixsim.render import Color

    g = app.gizmos
    orange, gold = Color.rgb(1, 0.32, 0.02), Color.rgb(1, 0.85, 0.06)
    ink, cyan = Color.rgb(0.18, 0.29, 0.42), Color.rgb(0.03, 0.6, 1)
    for link, (force, torque, offset) in zip(lab.links, lab.loads):
        x, y, z = link.get_pose(lab.data)[:3]
        for i in range(36):
            tick = -1.65 + i * 0.1
            g.draw_line([tick, y - 0.55, 0.03], [tick, y - (0.41 if i % 5 == 0 else 0.49), 0.03], ink)
        g.draw_line([-1.65, y, 0.035], [x, y, 0.035], cyan)
        # Project the center and force onto a plane just above the top face.
        center = np.array([x, y, z + 0.29])
        g.draw_sphere(0.045, center, gold)
        if force:
            start = center + [0, offset, 0]
            if offset:
                g.draw_line(center, start, gold)
            tip = start + [0.15 * force, 0, 0]
            g.draw_arrow(start, tip, orange)
            for side in (-1, 1):
                g.draw_line(tip, tip + [-0.13, side * 0.075, 0], orange)
        if torque:
            angles = np.linspace(0.3, 5.5, 32)
            arc = center + 0.39 * np.column_stack((np.cos(angles), np.sin(angles), np.zeros_like(angles)))
            for a, b in zip(arc, arc[1:]):
                g.draw_line(a, b, orange)
            tip = arc[-1] + [0.08, 0.12, 0]
            g.draw_arrow(arc[-2], tip, orange)
            g.draw_line(tip, tip - [0.12, 0.05, 0], orange)
            g.draw_line(tip, tip - [0, 0.13, 0], orange)


def main():
    from motrixsim import ui
    from motrixsim.render import RenderApp

    lab = ForceLab()

    def telemetry():
        with ui.Column():
            ui.Text(f"{MODES[lab.mode]}   /   Step {lab.index:02d}")
            for link, label, (force, torque, _) in zip(lab.links, LANES[lab.mode], lab.loads):
                with ui.Section(f"{link.name.title()}   /   {label}"):
                    ui.Text(f"Fx  {force:.1f} N      Tz  {torque:.2f} N m")
                    ui.Text(f"vx  {link.get_linear_velocity(lab.data)[0]:.2f} m/s")
                    ui.Text(f"wz  {link.get_angular_velocity(lab.data)[2]:.2f} rad/s")

    with ui.View(title="Force lab") as panel, ui.Column():
        with ui.Section("Experiment"):
            modes = [ui.Button(name) for name in MODES]
        with ui.Row():
            pause = ui.Checkbox("Pause")
            replay = ui.Button("Replay")
            single = ui.Button("Step")
        frame = ui.Frame(build_fn=telemetry)
        with ui.Section("Guide"):
            ui.Text("Orange   /   force and torque")
            ui.Text("Yellow   /   center of mass")
            ui.Text("Long tick   /   0.5 m")
            ui.Text("1 kg   /   0.1 s per step")

    view = ui.Viewport(title="Force lab", camera=ui.CameraRef.system(), toolbar=False)
    with RenderApp(blueprint=ui.Horizontal([view, panel], shares=[3, 1])) as app:
        app.launch(lab.model)
        app.sync(lab.data, wait=True)
        app.system_camera.set_view(lookat=[0, 0, -0.14], distance=6.05, elevation=-60, azimuth=90)
        deadline = time.monotonic() + 1
        while not app.is_closed:
            now = time.monotonic()
            selected = next((i for i, button in enumerate(modes) if button.is_clicked()), None)
            if selected is not None or replay.is_clicked():
                lab.restart(lab.mode if selected is None else selected)
                deadline = now + 0.5
                app.rebuild(frame)
            elif single.is_clicked() or (not pause.value and now >= deadline):
                if lab.index == 10 + (lab.mode == 2):
                    lab.restart(lab.mode)
                else:
                    lab.advance()
                deadline = now + (1.2 if lab.index in (1, 10, 11) else 0.4)
                app.rebuild(frame)
            draw_lab(app, lab)
            app.sync(lab.data, wait=True)
            time.sleep(0.015)


if __name__ == "__main__":
    main()
