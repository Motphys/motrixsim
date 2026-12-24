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

"""Shared live readout for the four-world randomization comparisons."""

from contextlib import contextmanager

import numpy as np


@contextmanager
def comparison_view(model, parameter, labels, duration, headless):
    """Skip all renderer and plotting imports in headless runs."""
    if headless:
        yield None
        return

    from motrixsim.render import RenderApp

    if parameter == "force":
        panel = MeasurementPanel("Torque limit", labels, "Angle (rad)", "rad", duration, (-0.01, 0.28), overlap=True)
        spacing = 1.75
        camera = dict(lookat=[2.585, 0, 1.45], distance=8.25, elevation=-4, azimuth=90)
        guides = draw_rest_directions
    elif parameter in ("armature", "damping", "frictionloss"):
        title = {"armature": "Armature", "damping": "Damping", "frictionloss": "Friction loss"}[parameter]
        panel = MeasurementPanel(title, labels, "Deflection (°)", "°", duration, (-100, 100))
        if parameter == "frictionloss":
            spacing = 2.7
            camera = dict(lookat=[4.05, 0, 1.42], distance=14.7, elevation=-3, azimuth=90)
            guides = draw_rest_directions
        else:
            spacing = 1.8
            camera = dict(lookat=[2.7, 0, 0.9], distance=9.65, elevation=-79, azimuth=90)
            guides = draw_dial
    else:
        if parameter == "response":
            title, ylim = "Time constant", (0.11, 0.26)
        else:
            title, ylim = "Impedance (d0 = dmax)", (0.19, 0.255)
        panel = MeasurementPanel(title, labels, "Height (m)", "m", duration, ylim)
        spacing = 1.0
        camera = dict(lookat=[1.5, 0, 0.22], distance=5.1, elevation=-8, azimuth=90)
        guides = draw_initial_heights

    offsets = [[i * spacing, 0, 0] for i in range(len(labels))]
    with RenderApp(blueprint=panel.blueprint) as render:
        render.launch(model, batch=len(labels), render_offset=offsets)
        panel.apply_coating(render)
        render.system_camera.set_view(**camera)
        yield ComparisonView(render, panel, offsets, guides, model.options.timestep)


def draw_rest_directions(gizmos, x, color):
    """Mark the vertical through each pendulum pivot."""
    for z in np.arange(0.68, 1.9, 0.1):
        gizmos.draw_line([x, 0, z], [x, 0, z + 0.06], color)


def draw_dial(gizmos, x, color):
    """Mark the spring's equilibrium and 15° intervals on the face."""
    for i in range(24):
        angle = i * np.pi / 12
        u, v = np.cos(angle), np.sin(angle)
        r = 0.62 if i % 3 == 0 else 0.67
        gizmos.draw_line([x + r * u, r * v, 0.855], [x + 0.7 * u, 0.7 * v, 0.855], color)
    for y in np.arange(0.12, 0.6, 0.08):
        gizmos.draw_line([x, y, 0.855], [x, y + 0.045, 0.855], color)


def draw_initial_heights(gizmos, x, color):
    """Place dashes just in front of the original top edge of each box."""
    gizmos.draw_line([x - 0.32, -0.26, 0.003], [x + 0.32, -0.26, 0.003], color)
    for dx in (-0.25, -0.15, -0.05, 0.05, 0.15):
        start = x + dx
        gizmos.draw_line([start, -0.255, 0.5], [start + 0.075, -0.255, 0.5], color)


def angle_phase(model, data, joint, view, duration, equilibrium):
    """Measure a complete phase, including its initial pose. Return False on close."""
    dt = model.options.timestep
    model.forward_kinematic(data)
    for step in range(round(duration / dt) + 1):
        if step:
            model.step(data, post_kinematics=True)
        if step % view.sample_interval == 0:
            if view.render.is_closed:
                return False
            angle = np.rad2deg(joint.get_dof_pos(data)[:, 0] - equilibrium)
            view.update(data, step * dt, angle)
    return True


class ComparisonView:
    """Sample at 50 Hz and start a fresh trace at simulation time zero."""

    def __init__(self, render, panel, offsets, draw_guides, timestep):
        self.render = render
        self.panel = panel
        self.offsets = offsets
        self.draw_guides = draw_guides
        self.sample_interval = max(1, round(0.02 / timestep))
        self.times = []
        self.measurements = []

    def update(self, data, time, values):
        if time == 0:
            self.times.clear()
            self.measurements.clear()
        self.times.append(time)
        self.measurements.append(values.copy())
        self.panel.update(self.render, self.times, self.measurements)
        for (x, _, _), color in zip(self.offsets, self.panel.colors):
            self.draw_guides(self.render.gizmos, x, color)
        self.render.sync(data)


class MeasurementPanel:
    """Keep the readouts in the same left-to-right order as the simulated worlds."""

    def __init__(self, parameter, labels, ylabel, unit, duration, ylim, *, overlap=False):
        from matplotlib.backends.backend_agg import FigureCanvasAgg
        from matplotlib.colors import to_rgb
        from matplotlib.figure import Figure

        from motrixsim import ui
        from motrixsim.render import Color

        self.unit = unit
        palette = ("#56caff", "#54dfae", "#ffbd57", "#ff829b")
        self.rgb = np.array([to_rgb(c) for c in palette])
        self.colors = [Color.rgb(*rgb) for rgb in self.rgb]
        figure = Figure(figsize=(16, 3.5), dpi=100, facecolor="#141414")
        self.canvas = FigureCanvasAgg(figure)
        axis = figure.add_axes([0.066, 0.14, 0.9, 0.55], facecolor="none")
        axis.set(xlim=(0, duration), ylim=ylim)
        tick_step = next(step for step in (0.5, 1, 2, 5) if duration <= 6 * step)
        ticks = np.arange(0, duration + 1e-6, tick_step)
        axis.set_xticks(ticks, [f"{t:g} s" for t in ticks])
        axis.tick_params(colors="#bcc6ce", labelsize=11, length=0, pad=8)
        axis.spines[:].set_visible(False)
        axis.grid(color="#363b40", linewidth=0.8)
        self.lines = []
        self.readouts = []
        self.headers = []
        for i, (label, color) in enumerate(zip(labels, palette)):
            x = (i + 0.5) / len(labels)
            header = figure.text(x, 0.91, f"{parameter}   {label}", ha="center", color=color, size=14, weight="bold")
            self.headers.append(header)
            value = figure.text(
                x, 0.775, "", ha="center", color="#eef3f7", size=17, family="DejaVu Sans Mono", animated=True
            )
            self.readouts.append(value)
            # The two largest torque limits produce identical trajectories.
            style = "--" if overlap and i == 3 else "-"
            (line,) = axis.plot(
                [], [], style, animated=True, color=color, linewidth=2.6, marker="o", markevery=[-1], markersize=6
            )
            self.lines.append(line)

        self.canvas.draw()
        self.background = self.canvas.copy_from_bbox(figure.bbox)
        self.texture = None
        self.image = ui.Image(title=ylabel, toolbar=False)
        scene = ui.Viewport(camera=ui.CameraRef.system(), toolbar=False)
        self.blueprint = ui.Vertical([scene, self.image], shares=[56, 44])

    def set_headers(self, labels):
        for header, label in zip(self.headers, labels):
            header.set_text(label)
        self.canvas.draw()
        self.background = self.canvas.copy_from_bbox(self.canvas.figure.bbox)

    def apply_coating(self, render):
        """Tint each environment with the trace color and a fine powder-coat grain."""
        grain = np.random.default_rng(0).normal(0, 4, (128, 128, 1))
        pixels = self.rgb[:, None, None, :] * 225 + grain
        render.get_texture("coating").pixels = pixels.clip(0, 255).astype(np.uint8)

    def update(self, render, times, measurements):
        self.canvas.restore_region(self.background)
        for line, text, values in zip(self.lines, self.readouts, np.asarray(measurements).T):
            line.set_data(times, values)
            text.set_text(f"{values[-1]:+.1f}°" if self.unit == "°" else f"{values[-1]:.4f} {self.unit}")
            line.axes.draw_artist(line)
            text.figure.draw_artist(text)
        pixels = np.asarray(self.canvas.buffer_rgba())
        if self.texture is None:
            self.texture = render.create_texture(pixels)
            self.image.set_image(self.texture)
        else:
            self.texture.pixels = pixels
