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

"""Tactile panel of ``sensors/gripper_tactile_grasp.py``: matplotlib figures rendered to RGBA images for
``ui.Image`` textures. ForcePlot draws the normal force of each pad against time, TactilePanel the
displacement field of each gel. Both redraw only what changes (blitting): the rest of the figure is drawn
once and restored from a copy at each update."""

from collections.abc import Sequence

import numpy as np
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure

GRID = (48, 64)  # rows, columns of a displacement field
ARROW_GAIN = 60.0  # in-plane arrows: mm drawn per mm of tangential displacement
PANEL_PX = (640, 560)  # width, height of the displacement images [pixels]
FORCE_PX = (640, 240)  # width, height of the force plot [pixels]


class TactilePanel:
    """The displacement images of the pads, one above the other: normal displacement u_z (colour, from
    ``uz_min_mm`` to 0, viridis with yellow deepest) and tangential displacement u_xy (white arrows).

    Only the images and the arrows change; the spines of each image are drawn again on top, so the
    pixels are those of a full redraw.
    """

    def __init__(self, pads: Sequence[str], sensor_size_mm: tuple[float, float], uz_min_mm: float):
        self.pads = tuple(pads)
        w_mm, h_mm = sensor_size_mm
        extent = [-w_mm / 2, w_mm / 2, -h_mm / 2, h_mm / 2]
        self.sub = 4  # one arrow per 4 x 4 cells
        xs, ys = np.linspace(-w_mm / 2, w_mm / 2, GRID[1]), np.linspace(-h_mm / 2, h_mm / 2, GRID[0])
        self.X, self.Y = np.meshgrid(xs[self.sub // 2 :: self.sub], ys[self.sub // 2 :: self.sub])

        self.figure = Figure(figsize=(PANEL_PX[0] / 100, PANEL_PX[1] / 100), dpi=100, layout="constrained")
        self.canvas = FigureCanvasAgg(self.figure)
        self.axes = self.figure.subplots(len(self.pads), 1)
        self.images, self.arrows = [], [None] * len(self.pads)
        for ax, side in zip(self.axes, self.pads):
            image = ax.imshow(
                np.zeros(GRID),
                origin="lower",
                extent=extent,
                cmap="viridis_r",
                vmin=uz_min_mm,
                vmax=0.0,
                interpolation="bilinear",
                aspect="equal",
            )
            ax.set_ylabel(f"{side.capitalize()} gel: y [mm]", fontsize=9)
            ax.tick_params(labelsize=8)
            colorbar = self.figure.colorbar(image, ax=ax, fraction=0.03, pad=0.02)
            colorbar.set_label("normal u_z [mm]", fontsize=9)
            colorbar.ax.tick_params(labelsize=8)
            self.images.append(image)
        self.axes[-1].set_xlabel("x along the finger to the tip [mm]", fontsize=9)
        self.figure.suptitle(
            f"Gel displacement: normal u_z (colour), tangential u_xy x{ARROW_GAIN:g} (arrows)", fontsize=10
        )
        # Left out of the background: the images and, drawn above them, the spines of each axes.
        self.spines = [list(ax.spines.values()) for ax in self.axes]
        for artist in [*self.images, *(spine for spines in self.spines for spine in spines)]:
            artist.set_animated(True)
        self.background, self.background_size = None, None

    def draw(self, disp: dict) -> np.ndarray:
        """RGBA pixels [PANEL_PX[1], PANEL_PX[0], 4] of the displacement fields ``disp[pad]`` [3, 48, 64] (mm)."""
        s = self.sub
        for p, side in enumerate(self.pads):
            field = np.nan_to_num(disp[side])
            self.images[p].set_data(field[2])
            if self.arrows[p] is not None:
                self.arrows[p].remove()
                self.arrows[p] = None
            ux, uy = field[0][s // 2 :: s, s // 2 :: s], field[1][s // 2 :: s, s // 2 :: s]
            moving = np.hypot(ux, uy) > 2e-3  # arrows only where the in-plane displacement is visible
            if moving.any():
                self.arrows[p] = self.axes[p].quiver(
                    self.X[moving],
                    self.Y[moving],
                    ux[moving] * ARROW_GAIN,
                    uy[moving] * ARROW_GAIN,
                    angles="xy",
                    scale_units="xy",
                    scale=1,
                    color="white",
                    width=0.0035,
                    headwidth=3.5,
                    alpha=0.9,
                    animated=True,
                )
        size = tuple(self.figure.bbox.size)
        if self.background is None or size != self.background_size:  # first update or resized: draw it all
            for _ in range(2):  # the constrained layout settles in the second draw
                self.canvas.draw()
            self.background, self.background_size = self.canvas.copy_from_bbox(self.figure.bbox), size
        else:
            self.canvas.restore_region(self.background)
        # In the order of a full redraw: image, arrows, spines.
        for image, arrows, spines in zip(self.images, self.arrows, self.spines):
            for artist in [image, *([arrows] if arrows is not None else []), *spines]:
                self.figure.draw_artist(artist)
        return np.asarray(self.canvas.buffer_rgba()).copy()


class ForcePlot:
    """Normal force of each pad against time over an episode of ``duration`` seconds: the curves grow
    from left to right, a dashed line marks the current time and the title gives the phase. The force
    axis starts at ``top_n`` newtons and is raised if a pad pushes harder.

    Only the curves, the time line, the legend and the title change.
    """

    def __init__(self, pads: Sequence[str], duration: float, top_n: float, first_phase: str):
        self.figure = Figure(figsize=(FORCE_PX[0] / 100, FORCE_PX[1] / 100), dpi=100, layout="constrained")
        self.canvas = FigureCanvasAgg(self.figure)
        self.axis = self.figure.subplots()
        self.lines = [self.axis.plot([], [], lw=1.5, label=f"{side.capitalize()} pad")[0] for side in pads]
        self.now = self.axis.axvline(0.0, color="0.4", lw=0.8, ls="--")
        self.axis.set_title(f"t = 0.00 s    phase: {first_phase}", fontsize=10)  # sizes the layout
        self.axis.set_xlim(0.0, duration)
        self.axis.set_ylim(0.0, top_n)
        self.axis.set_xlabel("Time [s]", fontsize=9)
        self.axis.set_ylabel("Pad normal force [N]", fontsize=9)
        self.axis.tick_params(labelsize=8)
        self.axis.grid(alpha=0.3)
        legend = self.axis.legend(loc="upper left", fontsize=8)
        # Left out of the background and drawn in this order at each update (the legend stays on top).
        self.moving = [*self.lines, self.now, legend, self.axis.title]
        for artist in self.moving:
            artist.set_animated(True)
        self.background = None
        self.reset()

    def reset(self) -> None:
        """Clears the curves (start of an episode)."""
        self.t, self.force = [], []

    def add(self, t: float, force) -> None:
        """Appends the normal force of each pad [N] at time t [s]."""
        self.t.append(t)
        self.force.append(force)

    def draw(self, t: float, phase: str) -> np.ndarray:
        """RGBA pixels [FORCE_PX[1], FORCE_PX[0], 4] of the curves up to time t."""
        force = np.asarray(self.force, np.float64).reshape(-1, len(self.lines))
        if force.size and force.max() > self.axis.get_ylim()[1]:  # a pad pushes harder: raise the axis
            self.axis.set_ylim(0.0, 1.25 * force.max())
            self.background = None
        if self.background is None:
            self.canvas.draw()
            self.background = self.canvas.copy_from_bbox(self.figure.bbox)
        else:
            self.canvas.restore_region(self.background)
        for p, line in enumerate(self.lines):
            line.set_data(self.t, force[:, p])
        self.now.set_xdata([t, t])
        self.axis.title.set_text(f"t = {t:.2f} s    phase: {phase}")
        for artist in self.moving:
            self.figure.draw_artist(artist)
        return np.asarray(self.canvas.buffer_rgba()).copy()
