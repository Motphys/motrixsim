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

"""Measurement panel displayed inside MotrixRender."""

import xml.etree.ElementTree as ET
from copy import deepcopy

import numpy as np
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure

import motrixsim as mx
from motrixsim import ui

if __package__:
    from . import _arm_demo as demo
    from ._grasp_scene import build, vec
else:
    import _arm_demo as demo
    from _grasp_scene import build, vec

NAMES = ("Fingertip sliding", "Fingertip spin", "Table rolling")
LABELS = ("Lift height", "Angle relative to fingers", "Travel after landing")
CYAN = "#76c4ff"
AMBER = "#ffb751"
MINT = "#65e1ba"


class Dashboard:
    def __init__(self, tracks, step, base, low):
        self.image = ui.Image(title="Panda   /   MotrixSim", toolbar=False)
        views = [
            ui.Viewport(camera=ui.CameraRef(i), title=title, toolbar=False)
            for i, title in enumerate(("01   Sliding", "02   Spinning", "03   Rolling"))
        ]
        self.blueprint = ui.Vertical([ui.Horizontal(views), self.image], shares=[64, 36])
        self.texture = None
        fig = Figure(figsize=(16, 2.65), dpi=100, facecolor="#101b2b")
        self.canvas = FigureCanvasAgg(fig)

        def text(x, y, s="", size=14, color="#dbe9ff", **kw):
            return fig.text(x, y, s, fontsize=size, color=color, va="center", **kw)

        self.phase = text(0.5, 0.066, size=12, color="#afc5db", animated=True, ha="center")
        self.plots = []
        for i, (title, dy, color) in enumerate(zip(LABELS, (75, 20, 35), (CYAN, AMBER, MINT), strict=True)):
            x = i / 3 + 0.036
            scale, unit = (1000, " mm") if i else (1, "")
            text(x - 0.018, 0.88, NAMES[i], 18, color)
            text(x + 0.276, 0.88, f"{base[i] * scale:g}  →  {low[i] * scale:g}{unit}", 15, ha="right")
            text(x - 0.018, 0.695, title, 14)
            number = text(x + 0.276, 0.695, size=18, color=color, ha="right", animated=True)
            ax = fig.add_axes([x, 0.225, 0.276, 0.36], facecolor="none")
            ax.set_xlim(0, (len(tracks) - 1) * step)
            ax.set_xticks([0, 1, 2, 3, 4], ["0", "1", "2", "3", "4 s"])
            ax.set_yticks([0, dy, 2 * dy])
            ax.set_ylim(-0.13 * dy, 2.15 * dy)
            ax.spines[:].set_visible(False)
            ax.tick_params(length=0, colors="#a3bcd8", labelsize=11, pad=3)
            ax.grid(color="#2a3c50")
            ax.plot(np.arange(len(tracks)) * step, tracks[:, 3, i], lw=2.3, color="#8ca5c2", ls="--")
            (line,) = ax.plot([], [], animated=True, lw=3, color=color, marker="o", markevery=[-1])
            self.plots.append((number, ax, line))
        self.canvas.draw()
        self.bg = self.canvas.copy_from_bbox(fig.bbox)
        self.reset()

    def reset(self):
        self.times = []
        self.values = []
        self.overlay = None

    def update(self, renderer, t, reading):
        if not self.times or self.times[-1] != t:
            self.times.append(t)
            self.values.append(reading)
        phase = next(
            label
            for end, label in [
                (0.12, "Align"),
                (0.7, "Grip"),
                (1.54, "Lift"),
                (2.24, "Tilt wrist"),
                (2.74, "Level wrist"),
                (3.08, "Lower"),
                (3.30, "Release in motion"),
                (float("inf"), "Retract"),
            ]
            if t < end
        )
        # Reuse the text layer whenever the rounded measurements have not changed.
        labels = tuple(
            f"{v if abs(v) >= 0.05 else 0:.1f}{unit}" for v, unit in zip(reading, (" mm", "°", " mm"), strict=True)
        )
        if self.overlay != (phase, labels):
            self.canvas.restore_region(self.bg)
            self.phase.set_text(f"{phase}     /     Solid: current trial      ·      Dashed: reference")
            self.canvas.figure.draw_artist(self.phase)
            for label, (number, _, _) in zip(labels, self.plots, strict=True):
                number.set_text(label)
                self.canvas.figure.draw_artist(number)
            self.overlay = (phase, labels)
            self.text_bg = self.canvas.copy_from_bbox(self.canvas.figure.bbox)
        else:
            self.canvas.restore_region(self.text_bg)
        values = np.asarray(self.values)
        for i, (_, ax, line) in enumerate(self.plots):
            line.set_data(self.times, values[:, i])
            ax.draw_artist(line)
        demo.update_texture(renderer, self)


OFFSETS = np.array([[0.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 20.0, 0.0]], np.float32)


def stage_xml():
    root = ET.fromstring(build())
    root.remove(root.find("actuator"))
    world = root.find("worldbody")
    nodes = list(world)
    world.clear()
    a, e = np.radians([133, -11])
    back = -np.array([np.cos(a) * np.cos(e), np.sin(a) * np.cos(e), np.sin(e)])
    right = np.array([np.sin(a), -np.cos(a), 0])
    for i, ofs in enumerate(OFFSETS):
        for node in nodes:
            if node.tag == "light" and i:
                continue
            obj = deepcopy(node)
            pos = np.fromstring(node.get("pos", "0 0 0"), sep=" ")
            obj.set("pos", vec(pos + ofs))
            for child in obj.iter():
                if child.get("name"):
                    child.set("name", f"{i}_{child.get('name')}")
            world.append(obj)
        pos = np.array([0.49, 0, 0.184]) + ofs + 0.59 * back
        ET.SubElement(
            world, "camera", name=f"cam{i}", pos=vec(pos), xyaxes=vec(np.r_[right, np.cross(back, right)]), fovy="28"
        )
    return ET.tostring(root, encoding="unicode")


class Stage:
    """Give each camera its own copy of the live robot, without advancing physics here."""

    def __init__(self):
        self.model = mx.load_mjcf_str(stage_xml())
        self.data = mx.SceneData(self.model, batch=(1,))

    def update(self, q):
        # The arm joints are relative. Only the free ball has an absolute translation.
        positions = q[:3].copy()
        positions[:, -7:-4] += OFFSETS
        self.data.set_dof_pos(positions.reshape(1, -1), self.model)
        self.model.forward_kinematic(self.data, skip_collision=True)
