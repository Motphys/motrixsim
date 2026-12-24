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

"""A fingertip with a gel tactile sensor reading a heading in a braille book.

The fingertip slides along each line of the heading with a light, constant push, lifts and moves on to the next
line. 50 times per simulated second, motrixsim-tactile computes the displacement field of the gel. The window
shows the open book and a tactile panel: the current normal (colour) and tangential (arrows) displacement of the
gel, and below it a map of each line put together from all the fields so far. A letter appears under the map once
the finger has passed its cell: it is looked up from the dots found in the map at the standard dot positions. The
run repeats until the window is closed.

Needs Linux x86_64 with an NVIDIA GPU. Run from the repository root::

    uv sync --extra tactile
    uv run python examples/sensors/braille_tactile_reading.py                            # reads the heading
    uv run python examples/sensors/braille_tactile_reading.py --text "Hello" "World"     # other lines, 1 to 3
    uv run python examples/sensors/braille_tactile_reading.py --headless                 # one run, prints the text

The tactile sensor uses the exact shape of the dots (a triangle mesh). For the physics the page is a flat box at
the height of the dot tops, which carries the finger: the gel does not touch the paper between the dots.
The default calibration does not fix the absolute scale of the displacements: use them for relative comparison.
"""

from __future__ import annotations

import argparse
import textwrap
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure
from matplotlib.patches import Rectangle

import motrixsim as mx
from motrixsim import ui
from motrixsim.render import RenderApp

try:
    import motrixsim_tactile as tactile
except ImportError as error:
    raise SystemExit("motrixsim-tactile is not installed: run `uv sync --extra tactile` (Linux x86_64)") from error

# -- Braille ---------------------------------------------------------------------------------------
# Dots 1-3 go down the left column of a cell, 4-6 down the right one. A capital letter is the letter after a
# cell with the capital sign, dot 6 (uncontracted English braille). Lengths in mm.
PATTERNS = (
    "1 12 14 145 15 124 1245 125 24 245 13 123 134 1345 135 1234 12345 1235 234 2345 136 1236 2456 1346 13456 1356"
)
LETTERS = dict(zip("abcdefghijklmnopqrstuvwxyz", PATTERNS.split())) | {" ": "", ",": "2", ".": "256"}
CAPITAL = "6"
DOT_PITCH, CELL_PITCH, LINE_PITCH, DOT_RADIUS, DOT_HEIGHT = 2.5, 6.0, 10.0, 0.75, 0.5
SPHERE_RADIUS = (DOT_RADIUS**2 + DOT_HEIGHT**2) / (2 * DOT_HEIGHT)  # a dot is a cap of this sphere


def cells(line: str) -> list[str]:
    """The dots of each braille cell of a line of text."""
    return [dots for c in line for dots in ([CAPITAL] if c.isupper() else []) + [LETTERS[c.lower()]]]


def dot_position(cell: int, dot: str) -> tuple[float, float]:
    """Centre of a dot in its line; x along the text from the first dot column, y up from the middle row."""
    column, row = divmod(int(dot) - 1, 3)
    return cell * CELL_PITCH + column * DOT_PITCH, (1 - row) * DOT_PITCH


def dot_positions(lines: list[str]) -> np.ndarray:
    """Centres [N, 2] of all dots on the page; the first line is at y = 0, the next ones below it."""
    return np.array(
        [
            np.add(dot_position(i, dot), (0.0, -row * LINE_PITCH))
            for row, line in enumerate(lines)
            for i, dots in enumerate(cells(line))
            for dot in dots
        ]
    )


# -- Scene: the book is fixed; the fingertip moves along a line (x), between lines (y) and up and down (z) --

DT = 0.002  # [s] physics timestep
TACTILE_STEPS = 10  # physics steps per tactile step and per drawn frame: 50 Hz
GEL = (16.0, 12.0, 2.0)  # [mm] gel length (along the text), width and thickness
SPEED, PUSH, LIFT = 25.0, 1.0, 0.25  # [mm/s] reading speed, [N] push on the page and pull to lift off it
MARGIN = 6.0  # [mm] from the text to where the gel centre starts and stops
PRESS_TIME, LIFT_TIME, MOVE_TIME = 0.7, 0.3, 0.7  # [s] coming down on a line, lifting off, moving to the next
END_TIME = 1.0  # [s] pause at the end, with the whole text on the panel
MAX_CELLS = 27  # per line
PAGE_WIDTH, PAGE_HEIGHT, PAGE_TOP = 206.0, 165.0, 70.0  # [mm] a page; its upper edge is PAGE_TOP above line 1
GUTTER = -28.0  # [mm] x of the fold between the pages
SHEETS, SHEET_THICKNESS = 7, 1.3  # the visible layers of paper of each half of the book
COVER_THICKNESS = 2.5  # [mm]
GROUND_TEXTURE = Path(__file__).resolve().parents[1] / "assets" / "common" / "motphys-ground.png"


# The text around the heading, for display: the finger does not touch it.
LEFT_PAGE = (
    "A machine can learn from a picture of the world. But a picture has no weight, no warmth and no edge. "
    "To know a thing, reach out and touch it. Every contact is a small talk between hand and matter. "
    "The skin bends, the surface answers, and a shape appears in the dark. Listen closely. "
    "There is more to read than the eye can find."
)
ABOVE = "The next chapter begins where the rules we know come to rest. Read it slowly, one dot at a time."
BELOW = (
    "We start with laws that never bend. Then we let the hand explore, fail and try again, until it finds a way. "
    "What it learns is not written in any law. It is written in touch."
)
BODY_CELLS, FIRST_ROW, LAST_ROW = MAX_CELLS, -5, 8  # cells per line; rows of text on a page, row 0 is the heading
LEFT_X = GUTTER - PAGE_WIDTH + 15.0  # [mm] x of the first dot column on the left page


def body_dots(lines: list[str]) -> np.ndarray:
    """Centres [N, 2] of the dots of the text around the heading."""

    def wrap(text: str) -> list[str]:
        # Mark the capital signs first: they take a cell of the line.
        marked = "".join("^" + c if c.isupper() else c for c in text)
        return [line.replace("^", "") for line in textwrap.wrap(marked, BODY_CELLS)]

    above, below = wrap(ABOVE), wrap(BELOW)
    blocks = [
        (LEFT_X, FIRST_ROW, wrap(LEFT_PAGE)),
        (0.0, -1 - len(above), above),
        (0.0, len(lines) + 1, below),
    ]
    dots = []
    for x, first, block in blocks:
        for row, line in enumerate(block, first):
            if FIRST_ROW <= row <= LAST_ROW:
                dots.append(dot_positions([line]) + [x, -row * LINE_PITCH])
    return np.concatenate(dots)


def dots_mesh(centers: np.ndarray, rings: int = 4, segments: int = 14) -> str:
    """MJCF mesh (for display) of the embossed dots at ``centers``: one spherical cap each."""
    angle = np.arange(segments) * 2 * np.pi / segments
    radius = DOT_RADIUS * np.arange(rings, 0, -1) / rings
    height = np.sqrt(SPHERE_RADIUS**2 - radius**2) - (SPHERE_RADIUS - DOT_HEIGHT)
    cap = [(q * np.cos(a), q * np.sin(a), h) for q, h in zip(radius, height) for a in angle] + [(0, 0, DOT_HEIGHT)]
    faces = []
    for i in range(segments):
        j = (i + 1) % segments
        for k in range(rings - 1):
            a, b, c, d = k * segments + i, k * segments + j, (k + 1) * segments + j, (k + 1) * segments + i
            faces += [(a, b, c), (a, c, d)]
        faces.append(((rings - 1) * segments + i, (rings - 1) * segments + j, rings * segments))
    offsets = np.concatenate([centers, np.zeros((len(centers), 1))], axis=1)
    vertices = (np.array(cap)[None] + offsets[:, None]).reshape(-1, 3) / 1e3
    triangles = np.array(faces)[None] + (np.arange(len(centers)) * len(cap))[:, None, None]
    return (
        f'<mesh name="dots" vertex="{" ".join(f"{v:.6f}" for v in vertices.ravel())}" '
        f'face="{" ".join(map(str, triangles.ravel()))}"/>'
    )


def line_length(line: str) -> float:
    return (len(cells(line)) - 1) * CELL_PITCH + DOT_PITCH


def page_box(lines: list[str]) -> tuple[np.ndarray, np.ndarray]:
    """Centre and half extents [mm] of the box used for the page's physics: its top is at the dot tops."""
    low = np.array([-MARGIN - GEL[0] / 2 - 1.0, -(len(lines) - 1) * LINE_PITCH - GEL[1] / 2 - 2.0, -1.5])
    high = np.array([max(map(line_length, lines)) + MARGIN + GEL[0] / 2 + 1.0, GEL[1] / 2 + 2.0, DOT_HEIGHT])
    return (low + high) / 2, (high - low) / 2


def sheet_mesh(name: str, side: int, layer: int) -> str:
    """MJCF mesh (for display) of a layer of paper of the right (side 1) or left (-1) half of the open book:
    flat, and curving down into the fold."""
    x = np.concatenate([np.linspace(0.0, 14.0, 15), [PAGE_WIDTH + 0.35 * layer]])
    z = -6.0 * np.clip(1.0 - x / 14.0, 0.0, 1.0) ** 2 * (1.0 - layer / SHEETS) - layer * SHEET_THICKNESS
    x = GUTTER + side * x
    section = np.concatenate([np.stack([x, z], 1), np.stack([x, z - 0.8 * SHEET_THICKNESS], 1)[::-1]])
    n, y = len(section), (PAGE_TOP, PAGE_TOP - PAGE_HEIGHT)
    vertices = np.array([[px, py, pz] for py in y for px, pz in section]) / 1e3
    faces = []
    for i in range(n):
        j = (i + 1) % n
        faces += [(i, j, n + j), (i, n + j, n + i)]
    for i in range(n // 2 - 1):  # the two ends, between the upper and the lower curve
        a, b, c, d = i, i + 1, n - 2 - i, n - 1 - i
        faces += [(a, b, c), (a, c, d), (n + a, n + c, n + b), (n + a, n + d, n + c)]
    faces = np.array(faces)[:, ::side]
    corners = vertices[faces].reshape(-1, 3)  # separate corners: flat shading, sharp edges
    return (
        f'<mesh name="{name}" vertex="{" ".join(f"{v:.6f}" for v in corners.ravel())}" '
        f'face="{" ".join(map(str, range(len(corners))))}"/>'
    )


def load_scene(lines: list[str]) -> mx.SceneModel:
    center, half = page_box(lines)

    def vec(*values) -> str:
        return " ".join(f"{v / 1e3:.7f}" for v in values)

    dots = dots_mesh(np.concatenate([dot_positions(lines), body_dots(lines)]))
    sheets = [(f"sheet_{side}_{layer}", side, layer) for side in (1, -1) for layer in range(SHEETS)]
    meshes = "\n".join(sheet_mesh(*sheet) for sheet in sheets)
    pages = "\n".join(f'<geom class="paper" type="mesh" mesh="{name}"/>' for name, *_ in sheets)
    cover_z = -SHEETS * SHEET_THICKNESS - COVER_THICKNESS / 2
    page_y = PAGE_TOP - PAGE_HEIGHT / 2
    cover = (PAGE_WIDTH + 6.0, PAGE_HEIGHT / 2 + 4.0, COVER_THICKNESS / 2)
    gel = np.array(GEL) / 2
    return mx.load_mjcf_str(f"""
<mujoco model="braille_tactile_reading">
  <option timestep="{DT}"/>
  <visual>
    <headlight diffuse="0.6 0.6 0.6" ambient="0.3 0.3 0.3" specular="0 0 0"/>
    <rgba haze="0.15 0.25 0.35 1"/>
  </visual>
  <default>
    <default class="look">
      <geom contype="0" conaffinity="0" mass="0"/>
      <default class="paper"><geom rgba="0.93 0.89 0.79 1"/></default>
    </default>
  </default>
  <asset>
    <texture type="skybox" builtin="gradient" rgb1="0.4314 0.5294 0.6431" rgb2="0 0 0" width="512" height="512"/>
    <texture name="motphys-ground" type="2d" file="{GROUND_TEXTURE}"/>
    <material name="motphys-ground" texture="motphys-ground" texuniform="true" texrepeat="0.4 0.4"/>
    {meshes}
    {dots}
  </asset>
  <worldbody>
    <light pos="0 0 1.5" dir="0.75 -0.25 -0.6" directional="true"/>
    <geom name="floor" type="plane" size="0 0 0.05" pos="-0.25 -0.35 {vec(cover_z - COVER_THICKNESS / 2)}"
          material="motphys-ground"/>
    <geom class="look" type="box" size="{vec(*cover)}" pos="{vec(GUTTER, page_y, cover_z)}" rgba="0.10 0.17 0.33 1"/>
    {pages}
    <geom class="paper" type="mesh" mesh="dots" rgba="0.96 0.92 0.83 1"/>
    <geom name="page" type="box" size="{vec(*half)}" pos="{vec(*center)}" rgba="0 0 0 0"/>
    <body name="finger" pos="{vec(-MARGIN, 0, DOT_HEIGHT + gel[2] + 1.0)}" gravcomp="1">
      <joint name="along" type="slide" axis="1 0 0"/>
      <joint name="across" type="slide" axis="0 1 0"/>
      <joint name="press" type="slide" axis="0 0 1" damping="20" limited="true" range="-0.01 0.004"/>
      <geom name="gel" type="box" size="{vec(*gel)}" quat="0 1 0 0" mass="0.1" friction="0.3"
            priority="1" solref="0.03 1" solimp="0.9 0.9 0.001" rgba="0.85 0.55 0.45 1"/>
      <geom class="look" type="box" size="{vec(gel[0], gel[1], 2)}" pos="0 0 0.003" rgba="0.2 0.2 0.22 1"/>
      <geom class="look" type="capsule" size="0.0065" fromto="0 0 0.0095 0 0.018 0.032" rgba="0.82 0.82 0.82 1"/>
      <geom class="look" type="capsule" size="0.0075" fromto="0 0.018 0.032 0 0.05 0.22" rgba="0.49 0.678 0.8 1"/>
    </body>
  </worldbody>
  <actuator>
    <position name="along" joint="along" kp="2000" kv="60"/>
    <position name="across" joint="across" kp="2000" kv="60"/>
    <motor name="press" joint="press"/>
  </actuator>
  <sensor>
    <contact name="gel_contact" geom1="gel" geom2="page"
             data="found force torque dist pos normal tangent" num="4" reduce="none"/>
  </sensor>
</mujoco>""")


def page_mesh(lines: list[str], spacing: float = 0.15) -> tuple[np.ndarray, np.ndarray]:
    """Closed triangle mesh of the paper around the lines with its dots, in the frame of the "page" geom [m]."""
    center, half = page_box(lines)
    nx, ny = (int(np.ceil(2 * h / spacing)) + 1 for h in half[:2])
    x, y = np.linspace(-half[0], half[0], nx), np.linspace(-half[1], half[1], ny)
    X, Y = np.meshgrid(x, y)
    Z = np.zeros_like(X)
    for px, py in dot_positions(lines) - center[:2]:
        near = np.ix_(np.abs(y - py) < DOT_RADIUS, np.abs(x - px) < DOT_RADIUS)
        r2 = (X[near] - px) ** 2 + (Y[near] - py) ** 2
        Z[near] = np.maximum(Z[near], np.sqrt(np.maximum(SPHERE_RADIUS**2 - r2, 0)) - (SPHERE_RADIUS - DOT_HEIGHT))
    top = np.stack([X, Y, Z - center[2]], axis=-1).reshape(-1, 3)
    bottom = np.stack([X, Y, np.full_like(X, -half[2])], axis=-1).reshape(-1, 3)
    n, index = len(top), np.arange(nx * ny).reshape(ny, nx)
    a, b, c, d = index[:-1, :-1].ravel(), index[:-1, 1:].ravel(), index[1:, 1:].ravel(), index[1:, :-1].ravel()
    rim = np.concatenate([index[0, :], index[1:, -1], index[-1, -2::-1], index[-2:0:-1, 0]])
    after = np.roll(rim, -1)
    faces = [(a, b, c), (a, c, d), (n + a, n + c, n + b), (n + a, n + d, n + c)]  # top, bottom
    faces += [(rim, n + rim, n + after), (rim, n + after, after)]  # sides
    vertices = np.concatenate([top, bottom]) / 1e3
    return vertices.astype(np.float32), np.concatenate([np.stack(f, axis=1) for f in faces]).astype(np.int32)


# -- Reading ---------------------------------------------------------------------------------------


class LineMap:
    """Normal displacement along a line put together from the gel fields, and the text found in it."""

    CELL = GEL[0] / 64  # [mm] map resolution along x: about one column of the field
    DOT_DEPTH = 0.05  # [mm] a dot is there if the gel was pressed in this deep at its position

    def __init__(self, line: str):
        self.cells = len(cells(line))
        self.x0, self.x1 = -MARGIN - GEL[0] / 2, line_length(line) + MARGIN + GEL[0] / 2
        self.gel_x = np.linspace(-GEL[0] / 2, GEL[0] / 2, 64)
        self.y = np.linspace(-GEL[1] / 2, GEL[1] / 2, 48)
        self.columns = self.x0 + (np.arange(int((self.x1 - self.x0) / self.CELL)) + 0.5) * self.CELL
        self.depth = np.zeros((48, len(self.columns)))  # [mm] deepest so far; rows along +y
        self.found = []  # what each cell read so far says
        self.capital = False  # the last cell read is a capital sign

    def add(self, x: float, uz: np.ndarray) -> None:
        """Adds a field uz [48, 64] (mm, rows along +y) taken with the gel centre at x [mm]."""
        inside = np.abs(self.columns - x) < GEL[0] / 2 - 1.0
        where = np.clip(np.rint((self.columns[inside] - x - self.gel_x[0]) / self.CELL).astype(int), 0, 63)
        self.depth[:, inside] = np.maximum(self.depth[:, inside], -uz[:, where])

    def read(self, x: float) -> list[str]:
        """What each cell the gel centre has passed says: a character, "" for the capital sign or "?"."""
        while len(self.found) < self.cells and x >= len(self.found) * CELL_PITCH + DOT_PITCH + 1.0:
            dots = ""
            for dot in "123456":
                px, py = dot_position(len(self.found), dot)
                near = np.ix_(np.abs(self.y - py) < 0.5, np.abs(self.columns - px) < 0.5)
                dots += dot if self.depth[near].max() > self.DOT_DEPTH else ""
            character = next((c for c, pattern in LETTERS.items() if pattern == dots), "?")
            self.found.append("" if dots == CAPITAL else character.upper() if self.capital else character)
            self.capital = dots == CAPITAL
        return list(self.found)


def finger_path(lines: list[str]):
    """Finger targets at every physics step: line, x and y [mm], push [N], and whether it is reading."""
    x, y, path = -MARGIN, 0.0, []

    def move(duration, row, to, push, reading=False, blend=False):
        nonlocal x, y
        n = round(duration / DT)
        for s in np.arange(1, n + 1) / n:
            b = s * s * (3.0 - 2.0 * s) if blend else s
            path.append((row, x + b * (to[0] - x), y + b * (to[1] - y), push(s), reading))
        x, y = to

    for row, line in enumerate(lines):
        start, end = (-MARGIN, -row * LINE_PITCH), (line_length(line) + MARGIN, -row * LINE_PITCH)
        if row:
            move(MOVE_TIME, row - 1, start, lambda s: LIFT, blend=True)
        move(PRESS_TIME, row, start, lambda s: -PUSH * min(1.5 * s, 1.0))
        move((end[0] - start[0]) / SPEED, row, end, lambda s: -PUSH, reading=True)
        move(LIFT_TIME, row, end, lambda s: LIFT)
    move(END_TIME, row, end, lambda s: LIFT)
    return path


STATUS = {name: int(getattr(tactile.EnvStatus, name)) for name in ("OK", "NO_CONTACT", "PATCH_TOO_LARGE")}


def run(model, sensor, inputs, lines: list[str], on_frame=None) -> dict:
    """Reads the lines once. ``on_frame(data, frame)`` is called after every tactile step.

    The summary gives the real-time factor of the computation (physics, tactile sensor and reading, without
    ``on_frame``): simulated time over computing time, and the longest computation of a 20 ms tactile step.
    """
    data = mx.SceneData(model)
    mx.forward_kinematic(model, data)
    sensor.reset()
    maps, finger = [LineMap(line) for line in lines], model.get_link("finger")
    text = [[] for _ in lines]
    status, forces, depths, compute_s = [], [], [], []
    path = finger_path(lines)
    begin = time.perf_counter()
    for n, (row, x, y, push, reading) in enumerate(path):
        data.actuator_ctrls = np.array([(x + MARGIN) / 1e3, y / 1e3, push], np.float32)
        mx.step(model, data)
        if n % TACTILE_STEPS:
            continue
        arrays = inputs.read(data)
        result = sensor.step(*arrays)
        # The gel faces down: its y axis is the page's -y, so flip the rows to look at it along +y.
        field = np.nan_to_num(result.to_host()[0])[:, ::-1] * np.array([1.0, -1.0, 1.0])[:, None, None]
        gel_x = float(finger.get_pose(data)[0]) * 1e3
        status.append(int(result.status[0]))
        if reading:
            maps[row].add(gel_x, field[2])
            text[row] = maps[row].read(gel_x)
            contacts = arrays[0][0, 1:].reshape(4, 16)[: int(arrays[0][0, 0])]
            forces.append(float(np.abs(contacts[:, 0]).sum()))
            depths.append(float(-field[2].min()))
        compute_s.append(time.perf_counter() - begin)
        if on_frame is not None:
            frame = dict(t=n * DT, row=row, x=gel_x, field=field, text=[list(t) for t in text])
            on_frame(data, frame | dict(depth=[m.depth.copy() for m in maps], compute_s=float(np.mean(compute_s))))
        begin = time.perf_counter()
    return dict(
        text=lines,
        read=["".join(t) for t in text],
        status={name: status.count(value) for name, value in STATUS.items() if value in status},
        force_N=float(np.mean(forces)),
        max_depth_mm=float(np.max(depths)),
        compute_rtf=round(TACTILE_STEPS * DT / float(np.mean(compute_s)), 1),
        max_compute_ms=round(float(np.max(compute_s)) * 1e3, 1),
    )


# -- Window ----------------------------------------------------------------------------------------

PANEL_PX = (720, 760)  # pixels of the panel image
PANEL_SIZE = (540, 570)  # its size in the window [logical pixels]
DEPTH_MM = 0.15  # top of the colour scales
CAMERA = dict(lookat=[0.045, -0.018, 0.0], distance=0.335, elevation=-42.0, azimuth=82.0)
ARROW_GAIN = 150.0  # mm drawn per mm of tangential displacement


class Panel:
    """The current field of the gel above the map of each line, drawn with matplotlib blitting."""

    def __init__(self, lines: list[str]):
        self.figure = Figure(figsize=(PANEL_PX[0] / 100, PANEL_PX[1] / 100), dpi=100, layout="constrained")
        self.canvas = FigureCanvasAgg(self.figure)
        axes = self.figure.subplots(1 + len(lines), 1, height_ratios=[2.6] + [1.0] * len(lines))
        self.gel_axis, half = axes[0], (GEL[0] / 2, GEL[1] / 2)
        colours = dict(origin="lower", cmap="viridis", vmin=0.0, vmax=DEPTH_MM, interpolation="bilinear")
        self.gel = axes[0].imshow(np.zeros((48, 64)), extent=[-half[0], half[0], -half[1], half[1]], **colours)
        self.speed = axes[0].text(0.012, 0.975, "", transform=axes[0].transAxes, va="top", color="w", fontsize=10)
        self.speed.set_bbox(dict(facecolor="0.15", edgecolor="none", pad=3.0))
        self.maps, self.windows, self.letters = [], [], []
        x1 = max(LineMap(line).x1 for line in lines)
        for axis, line in zip(axes[1:], lines):
            m = LineMap(line)
            self.maps.append(axis.imshow(m.depth, extent=[m.x0, m.x1, -half[1], half[1]], **colours))
            self.windows.append(axis.add_patch(Rectangle((0, -half[1]), *GEL[:2], fill=False, ec="w", lw=1.5)))
            axis.set_xlim(m.x0, x1)
            axis.set_ylim(-half[1] - 10.0, half[1])
            axis.set_yticks([])
            place = dict(ha="center", va="center", fontsize=17, animated=True)
            self.letters.append(
                [axis.text(i * CELL_PITCH + DOT_PITCH / 2, -half[1] - 5.0, "", **place) for i in range(m.cells)]
            )
        self.X, self.Y = np.meshgrid(m.gel_x[2::4], m.y[2::4])
        axes[0].set_title("Gel now: normal displacement (colour), tangential (arrows)", fontsize=11)
        axes[0].set_xlabel("x along the text [mm]", fontsize=9)
        axes[0].set_ylabel("y [mm]", fontsize=9)
        axes[1].set_title("What the finger has felt so far, and the text read", fontsize=11)
        axes[-1].set_xlabel("x along the text [mm]", fontsize=9)
        for axis in axes:
            axis.tick_params(labelsize=8)
        self.figure.colorbar(self.gel, ax=axes[0], fraction=0.04, pad=0.02).set_label("pressed in [mm]", fontsize=9)
        for artist in (self.gel, self.speed, *self.maps, *self.windows):
            artist.set_animated(True)
        for _ in range(2):  # the constrained layout settles in the second draw
            self.canvas.draw()
        self.background = self.canvas.copy_from_bbox(self.figure.bbox)

    def draw(self, frame: dict | None) -> np.ndarray:
        self.canvas.restore_region(self.background)
        if frame is not None:
            ux, uy, uz = frame["field"]
            self.gel.set_data(-uz)
            arrows = self.gel_axis.quiver(
                self.X, self.Y, ux[2::4, 2::4] * ARROW_GAIN, uy[2::4, 2::4] * ARROW_GAIN,
                angles="xy", scale_units="xy", scale=1, color="white", width=0.003, alpha=0.8, animated=True,
            )  # fmt: skip
            step_s = TACTILE_STEPS * DT
            self.speed.set_text(
                f"computing {frame['compute_s'] * 1e3:.1f} ms per {step_s * 1e3:.0f} ms simulated: "
                f"{step_s / frame['compute_s']:.1f}x real time"
            )
            artists = [self.gel, arrows, self.speed]
            for row, (image, window, letters) in enumerate(zip(self.maps, self.windows, self.letters)):
                image.set_data(frame["depth"][row])
                window.set_x(frame["x"] - GEL[0] / 2)
                for i, character in enumerate(frame["text"][row]):
                    letters[i].set_text(character)
                artists += [image, *([window] if row == frame["row"] else []), *letters[: len(frame["text"][row])]]
            for artist in artists:
                self.figure.draw_artist(artist)
            arrows.remove()
        return np.asarray(self.canvas.buffer_rgba()).copy()


class ReadingWindow:
    """Scene viewport (left) and the tactile panel (right). The panel is drawn by a background thread."""

    def __init__(self, lines: list[str]):
        self.panel, self.painter, self.drawing = Panel(lines), ThreadPoolExecutor(1), None
        self.render, self.texture, self.start = None, None, 0.0
        with ui.View(title="Gel tactile sensor") as view:
            self.image = ui.Image(width=PANEL_SIZE[0], height=PANEL_SIZE[1])
        self.blueprint = ui.Horizontal([ui.Viewport(camera=ui.CameraRef.system(), title="Scene"), view], shares=[1, 1])

    def __call__(self, data, frame) -> None:
        if self.texture is None:
            self.render.sync(data, wait=True)
            self.render.system_camera.set_view(**CAMERA)
            self.texture = self.render.create_texture(self.panel.draw(None))
            self.image.set_image(self.texture)
            for _ in range(30):  # the first frames take longer (the renderer is still setting up): draw them now
                self.texture.pixels = self.panel.draw(frame)
                self.render.sync(data)
        if frame["t"] == 0.0:
            self.start = time.perf_counter()
        if self.drawing is None or self.drawing.done():
            if self.drawing is not None:
                self.texture.pixels = self.drawing.result()
            self.drawing = self.painter.submit(self.panel.draw, frame)
        self.render.sync(data)  # raises RenderClosedError once the window is closed
        ahead = frame["t"] - (time.perf_counter() - self.start)  # real-time pacing
        if ahead > 0:
            time.sleep(ahead)
        elif ahead < -0.1:  # too slow for real time: go on from here instead of hurrying to catch up
            self.start -= ahead


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument(
        "--text", nargs="+", default=["Evolution Beyond Physics"], metavar="LINE", help="1 to 3 lines to read"
    )
    ap.add_argument("--headless", action="store_true", help="read the text once without a window")
    a = ap.parse_args()
    if len(a.text) > 3 or not all(
        line.strip() and set(line.lower()) <= set(LETTERS) and len(cells(line)) <= MAX_CELLS for line in a.text
    ):
        ap.error(
            f"--text takes 1 to 3 lines of up to {MAX_CELLS} braille cells: letters, spaces, commas and full stops"
        )
    if not tactile.is_available():
        raise SystemExit(f"tactile sensor unavailable: {tactile.unavailable_reason()}")

    model = load_scene(a.text)
    with tactile.TactileSensor(
        1,
        tactile_timestep_s=DT * TACTILE_STEPS,
        sensor_size_m=(GEL[0] / 1e3, GEL[1] / 1e3),
        gel_box_thickness_m=GEL[2] / 1e3,
    ) as sensor:
        inputs = tactile.SceneInputs(model, sensor, gel_geom="gel", object_geom="page", contact_sensor="gel_contact")
        sensor.set_object_mesh(*page_mesh(a.text))
        if a.headless:
            print(run(model, sensor, inputs, a.text))
            return
        window = ReadingWindow(a.text)
        # Closing the window raises RenderClosedError in render.sync(); the with block ends quietly on it.
        with RenderApp(blueprint=window.blueprint) as render:
            window.render = render
            render.launch(model)
            while True:
                print(run(model, sensor, inputs, a.text, window), flush=True)


if __name__ == "__main__":
    main()
