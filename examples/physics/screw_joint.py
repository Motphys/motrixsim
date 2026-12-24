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

"""Interactive CPU three-screw test bench demonstrating Screw Joint kinematics and self-locking.

Run from the repository root:
    uv run python examples/physics/screw_joint.py
    uv run python examples/physics/screw_joint.py --headless

Stations:
    - A Bolt: M24x3 single-start right-hand bolt (lead +3 mm/rev, self-locking) seating onto a compliant washer.
    - B Steel: M20x1.5 single-start steel nut (lead +1.5 mm/rev, self-locking) on a vertical leadscrew.
    - B Brass: Ø22 four-start brass nut (lead +12 mm/rev, backdrivable) on a vertical leadscrew.

Controls:
    - Left / Right arrows (or Active selector): cycle the active screw station.
    - Hold Up / Down arrows: drive the selected screw up or down; release to remove motor torque.
    - Right panel: switch modes, drive by target turns, apply an axial push load, toggle thread friction
      or helix gizmos, and inspect the live axial-travel chart and telemetry table.
"""

import argparse
import math
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np

import motrixsim as mx
from motrixsim import run, ui, viewer
from motrixsim.render import Color, RenderApp, RenderClosedError

SCENE_PATH = Path(__file__).resolve().parent.parent / "assets" / "screw_assembly" / "scene.xml"

TORQUE, TARGET, COMPARE, PUSH = MODES = (
    "Torque Drive",
    "Target Turns",
    "Gravity Self-Lock Compare",
    "Axial Push Test",
)
MODE_ALIASES = {
    "torque": TORQUE,
    "target": TARGET,
    "compare": COMPARE,
    "push": PUSH,
}
STATIONS = ("a_bolt", "b_steel", "b_brass")
STATION_LABELS = ("A: Bolt", "B: Steel", "B: Brass")
STATION_COLORS = ("#e2e8f0", "#38bdf8", "#f59e0b")

BOLT_RELEASE_STEP = 5000
RELEASE_STEP = 6000
END_TRAVEL_M = -0.050
RAMP_STEPS = 500
BRAKE_STEP = 3500
HOLD_STEP = BRAKE_STEP + RAMP_STEPS
_FEED_RAD_S = -0.7 * math.tau
NUT_HOLD_TORQUES = (0.00015, 0.002)

SAMPLE_EVERY = 20  # 20 ms per plot sample at dt = 1 ms
MAX_HISTORY = 600  # keep up to 12 s of recent history

GIZMO_SELECTED_COLOR = Color.rgb(1.0, 0.72, 0.15)
GIZMO_IDLE_COLOR = Color.rgb(0.25, 0.78, 0.95)
GIZMO_AXIS_COLOR = Color.rgb(0.95, 0.95, 0.95)


@dataclass(frozen=True)
class ScrewSpec:
    """Static screw joint parameters read from the MSD scene description."""

    pitch: float
    thread_friction: float
    thread_radius: float
    thread_angle: float

    @property
    def lead_mm(self) -> float:
        return math.tau * self.pitch * 1000.0

    @property
    def mu_eff(self) -> float:
        return self.thread_friction / math.cos(self.thread_angle)

    @property
    def tan_psi(self) -> float:
        return abs(self.pitch) / self.thread_radius if self.thread_radius > 0.0 else float("inf")

    @property
    def is_self_locking(self) -> bool:
        return (
            self.pitch != 0.0 and self.thread_friction > 0.0 and self.thread_radius > 0.0 and self.mu_eff > self.tan_psi
        )


def load_screw_specs(world: mx.msd.World) -> dict[str, ScrewSpec]:
    """Collect ScrewJoint parameters from an MSD scene hierarchy."""
    specs: dict[str, ScrewSpec] = {}

    def walk(link) -> None:
        for joint in link.joints:
            if joint.type_ == mx.msd.JointType.Screw and joint.name is not None:
                specs[joint.name] = ScrewSpec(
                    pitch=float(joint.pitch),
                    thread_friction=float(joint.screw_thread_friction),
                    thread_radius=float(joint.screw_thread_radius),
                    thread_angle=float(joint.screw_thread_angle),
                )
        for child in link.children:
            walk(child)

    for body in world.hierarchy.bodies:
        walk(body.link)
    return specs


class ScrewDrive:
    """Motor command sequence for the 1 ms three-screw self-lock comparison."""

    def __init__(self, model: mx.SceneModel):
        self._dt = model.options.timestep
        if not math.isclose(self._dt, 0.001, rel_tol=1e-6):
            raise ValueError("The screw assembly sequence requires a 1 ms timestep")
        self._joints = [model.get_joint(name) for name in ("b_steel_screw", "b_brass_screw")]
        self._limits = [model.get_actuator(name).ctrl_range for name in ("b_steel_torque", "b_brass_torque")]
        self._integrals = [0.0, 0.0]

    def controls(self, data: mx.SceneData, step: int) -> tuple[float, float, float]:
        """Return (bolt, steel_nut, brass_nut) torques in N·m for the given 1 ms step."""
        bolt = -0.0072 if step < BOLT_RELEASE_STEP else 0.0
        if step >= RELEASE_STEP:
            return bolt, 0.0, 0.0
        if step >= HOLD_STEP:
            return bolt, *NUT_HOLD_TORQUES
        target = _FEED_RAD_S * min(step / RAMP_STEPS, 1.0, (HOLD_STEP - step) / RAMP_STEPS)
        torques = []
        for i, joint in enumerate(self._joints):
            error = target - float(joint.get_dof_vel(data)[0])
            lo, hi = self._limits[i]
            torque = 0.004 * error + self._integrals[i]
            if lo < torque < hi or (torque >= hi and error < 0) or (torque <= lo and error > 0):
                self._integrals[i] += 0.04 * error * self._dt
            torques.append(min(hi, max(lo, torque)))
        return bolt, torques[0], torques[1]


class Bench:
    """Simulation state and control modes for the three-screw test bench."""

    def __init__(self, initial_mode: str = COMPARE):
        world = mx.msd.from_file(str(SCENE_PATH))
        specs_by_name = load_screw_specs(world)
        self.specs = []
        for station in STATIONS:
            joint_name = f"{station}_screw"
            if joint_name not in specs_by_name:
                raise KeyError(f"Expected screw joint {joint_name!r} in {SCENE_PATH}")
            self.specs.append(specs_by_name[joint_name])

        # The three screws and washer have zero base frictionloss in scene.xml.
        # Disabling frictionloss turns off dry-friction rows including load-dependent thread friction.
        world_no_friction = mx.msd.from_file(str(SCENE_PATH))
        world_no_friction.simulate_option.disable_frictionloss = True
        self.models = {True: world.build(), False: world_no_friction.build()}

        self.mode = initial_mode
        self.selected = 0
        self.turn_increment = 1.0
        self.gizmo = True
        self.friction = True
        self.dirty = True
        self.reset()

    def reset(self) -> None:
        self.model = self.models[self.friction]
        self.model.reports.contact_forces = True
        self.data = mx.SceneData(self.model)
        mx.forward_kinematic(self.model, self.data)
        self.dt = self.model.options.timestep
        self.joints = [self.model.get_joint(f"{name}_screw") for name in STATIONS]
        self.motors = [self.model.get_actuator(f"{name}_torque") for name in STATIONS]
        self.z0 = [float(j.link.get_position(self.data)[2]) for j in self.joints]
        self.q0 = [float(j.get_dof_pos(self.data)[0]) for j in self.joints]
        self.washer = self.model.get_link("a_washer")
        self.washer_z0 = float(self.washer.get_position(self.data)[2])
        self.steps = 0
        self.keyboard_driving = False
        self.torques = (0.0, 0.0, 0.0)
        self.target = None
        self.push_end = 0
        self.controller = ScrewDrive(self.model)
        self.sequence = self.mode == COMPARE
        self.finished = False
        self.running = self.sequence
        self.status = "Equal-speed feed" if self.sequence else "Ready · friction " + ("on" if self.friction else "off")
        self.history_t = [0.0]
        self.history_z = [[0.0], [0.0], [0.0]]
        self.dirty = True

    def set_mode(self, mode: str) -> None:
        self.mode = mode
        if mode == COMPARE:
            self.reset()
        else:
            self.release()
            self.status = mode
            self.dirty = True

    def set_running(self, enabled: bool) -> None:
        if enabled and self.sequence and self.finished:
            self.reset()
            return
        self.running = enabled
        self.dirty = True

    def set_friction(self, enabled: bool) -> None:
        self.friction = enabled
        self.reset()

    def set_selected(self, index: int) -> None:
        index = index % len(self.joints)
        if index == self.selected:
            return
        self.selected = index
        if not self.sequence:
            self.release()
        self.dirty = True

    def select(self, delta: int) -> None:
        self.set_selected((self.selected + delta) % len(self.joints))

    def drive(self, direction: int, *, keyboard: bool = False) -> None:
        self.keyboard_driving = keyboard
        self.sequence = False
        self.push_end = 0
        if self.selected == 0:
            torque = 0.012 if direction > 0 else -0.0072
        else:
            torque = direction * 0.004
        self.torques = tuple(torque if i == self.selected else 0.0 for i in range(len(self.motors)))
        self.target = None
        self.running = True
        if self.mode == TARGET and not keyboard:
            joint = self.joints[self.selected]
            q = float(joint.get_dof_pos(self.data)[0])
            lo, hi = joint.range[0]
            self.target = float(np.clip(q + direction * self.turn_increment * math.tau, lo, hi))
            self.status = f"Target {(self.target - self.q0[self.selected]) / math.tau:+.2f} rev"
        else:
            self.status = f"{STATION_LABELS[self.selected]} {self.torques[self.selected]:+.4f} N·m"
        self.dirty = True

    def release(self) -> None:
        self.keyboard_driving = False
        self.sequence = False
        self.torques = (0.0, 0.0, 0.0)
        self.target = None
        self.push_end = 0
        self.status = "All torques released"
        self.dirty = True

    def push(self) -> None:
        self.release()
        self.running = True
        self.push_end = self.steps + round(0.5 / self.dt)
        self.status = f"Axial push {STATION_LABELS[self.selected]}: -8 N"
        self.dirty = True

    def _record_sample(self) -> None:
        self.history_t.append(self.steps * self.dt)
        for i in range(3):
            z_mm = (float(self.joints[i].link.get_position(self.data)[2]) - self.z0[i]) * 1000.0
            self.history_z[i].append(z_mm)
        if len(self.history_t) > MAX_HISTORY:
            del self.history_t[:-MAX_HISTORY]
            for series in self.history_z:
                del series[:-MAX_HISTORY]

    def step(self) -> None:
        if self.sequence:
            self.torques = self.controller.controls(self.data, self.steps)
            if self.steps >= RELEASE_STEP:
                self.status = "Released · self-lock vs backdrive"
            elif self.steps >= HOLD_STEP:
                self.status = "Holding nuts · bolt torque off at 5 s"
            elif self.steps >= BRAKE_STEP:
                self.status = "Braking nuts to rest"
            else:
                self.status = "Equal-speed feed (1:8 lead ratio)"
        elif self.target is not None:
            joint = self.joints[self.selected]
            q = float(joint.get_dof_pos(self.data)[0])
            omega = float(joint.get_dof_vel(self.data)[0])
            torque = np.clip(0.3 * (self.target - q) - 0.005 * omega, *self.motors[self.selected].ctrl_range)
            self.torques = tuple(float(torque) if i == self.selected else 0.0 for i in range(len(self.motors)))

        for motor, torque in zip(self.motors, self.torques, strict=True):
            motor.set_ctrl(self.data, torque)
        if self.steps < self.push_end:
            self.joints[self.selected].link.add_external_force(self.data, [0.0, 0.0, -8.0], local=False)
        elif self.push_end:
            self.push_end = 0
            self.status = "Axial push complete"

        mx.step(self.model, self.data, post_kinematics=True)
        self.steps += 1
        self.dirty = True

        if self.steps % SAMPLE_EVERY == 0:
            self._record_sample()

        if self.sequence and float(self.joints[2].link.get_position(self.data)[2]) - self.z0[2] <= END_TRAVEL_M:
            if self.steps % SAMPLE_EVERY != 0:
                self._record_sample()
            self.running = False
            self.finished = True
            self.status = "Compare complete · click Reset to replay"

    def station(self, index: int) -> tuple[float, float, float, float, float]:
        joint = self.joints[index]
        spec = self.specs[index]
        q = float(joint.get_dof_pos(self.data)[0]) - self.q0[index]
        # All three fixed parent frames align the screw axis with world +Z.
        s = float(joint.link.get_position(self.data)[2]) - self.z0[index]
        v = float(joint.link.get_linear_velocity(self.data)[2])
        omega = float(joint.get_dof_vel(self.data)[0])
        return q, s, omega, v, abs(s - spec.pitch * q)

    def clamp(self) -> tuple[float, float, float]:
        bolt = self.joints[0].link
        z = float(self.washer.get_position(self.data)[2])
        gap = float(bolt.get_position(self.data)[2]) - z
        force = self.model.get_link_net_contact_forces(self.data, [bolt.index])[0, 2] if self.steps else 0.0
        return self.washer_z0 - z, float(force), gap


class LiveDashboard:
    """Dark-themed live axial-travel chart and structured telemetry card rendered into a retained ui.Image."""

    BG_FIG = "#14161a"
    BG_CARD = "#1b1e25"
    BG_SELECT = "#252c3b"
    BORDER = "#2d3340"
    GRID = "#272c37"
    FG_MAIN = "#e6edf3"
    FG_MUTED = "#8b949e"
    BADGE_LOCK_BG = "#143526"
    BADGE_LOCK_FG = "#3fb950"
    BADGE_FREE_BG = "#3b2610"
    BADGE_FREE_FG = "#f59e0b"

    def __init__(self, width: int = 500, height: int = 325):
        from matplotlib.backends.backend_agg import FigureCanvasAgg
        from matplotlib.figure import Figure
        from matplotlib.patches import FancyBboxPatch

        self._FancyBboxPatch = FancyBboxPatch
        self.width = width
        self.height = height
        self.texture = None
        self.slot = ui.Image(width=width, height=height)

        self.fig = Figure(figsize=(width / 100.0, height / 100.0), dpi=150, facecolor=self.BG_FIG)
        self.canvas = FigureCanvasAgg(self.fig)

        # Upper plot: axial displacement z(t) in mm
        self.ax = self.fig.add_axes([0.125, 0.495, 0.845, 0.405], facecolor=self.BG_CARD)
        self.ax.set_ylabel("Axial z (mm)", color=self.FG_MUTED, fontsize=8, labelpad=4)
        self.ax.set_xlabel("Time (s)", color=self.FG_MUTED, fontsize=8, labelpad=2)
        self.ax.tick_params(colors=self.FG_MUTED, labelsize=7.5, length=2)
        for spine in self.ax.spines.values():
            spine.set_color(self.BORDER)
            spine.set_linewidth(0.8)
        self.ax.grid(True, color=self.GRID, linewidth=0.6, alpha=0.9)

        self.lines = [
            self.ax.plot([], [], color=STATION_COLORS[0], linewidth=1.7, label="A Bolt (+3 mm/rev)")[0],
            self.ax.plot([], [], color=STATION_COLORS[1], linewidth=1.7, label="B Steel (+1.5 mm/rev)")[0],
            self.ax.plot([], [], color=STATION_COLORS[2], linewidth=1.9, label="B Brass (+12 mm/rev)")[0],
        ]
        self.bolt_line = self.ax.axvline(5.0, color="#e2e8f0", linestyle="--", linewidth=0.9, alpha=0.5)
        self.release_line = self.ax.axvline(6.0, color="#f59e0b", linestyle="--", linewidth=0.9, alpha=0.65)
        self.bolt_tag = self.ax.text(
            4.88, -16.0, "Bolt off", color="#e2e8f0", fontsize=6.4, alpha=0.85, va="top", ha="right"
        )
        self.release_tag = self.ax.text(
            6.12, -16.0, "Nuts off", color="#f59e0b", fontsize=6.4, alpha=0.9, va="top", ha="left"
        )
        legend = self.ax.legend(
            loc="lower left",
            fontsize=6.8,
            frameon=True,
            facecolor="#161920",
            edgecolor=self.BORDER,
            labelcolor=self.FG_MAIN,
            handlelength=1.4,
            borderpad=0.35,
            labelspacing=0.25,
        )
        legend.get_frame().set_linewidth(0.7)

        # Header overlay strip
        self.hdr_ax = self.fig.add_axes([0.02, 0.915, 0.96, 0.068], facecolor=self.BG_FIG)
        self.hdr_ax.axis("off")

        # Lower telemetry card overlay
        self.tbl_ax = self.fig.add_axes([0.02, 0.015, 0.96, 0.375], facecolor=self.BG_FIG)
        self.tbl_ax.axis("off")

    def render(self, renderer: RenderApp, bench: Bench) -> None:
        t = bench.history_t
        t_now = bench.steps * bench.dt

        for i, line in enumerate(self.lines):
            line.set_data(t, bench.history_z[i])

        x_hi = max(8.5, t_now + 0.25)
        x_lo = max(0.0, x_hi - 12.0)
        self.ax.set_xlim(x_lo, x_hi)
        z_min = min(min(series) for series in bench.history_z)
        z_max = max(max(series) for series in bench.history_z)
        self.ax.set_ylim(min(-55.0, z_min - 3.0), max(4.0, z_max + 3.0))

        show_markers = bench.mode == COMPARE and x_lo <= 6.0
        for artist in (self.bolt_line, self.release_line, self.bolt_tag, self.release_tag):
            artist.set_visible(show_markers)

        # Header bar
        self.hdr_ax.clear()
        self.hdr_ax.axis("off")
        self.hdr_ax.set_xlim(0.0, 1.0)
        self.hdr_ax.set_ylim(0.0, 1.0)
        dot_color = self.BADGE_LOCK_FG if bench.running else self.BADGE_FREE_FG
        state_word = "RUNNING" if bench.running else "PAUSED"
        self.hdr_ax.text(0.01, 0.5, "●", color=dot_color, fontsize=9, va="center", ha="left")
        self.hdr_ax.text(
            0.045,
            0.5,
            f"{state_word}   {t_now:.3f} s",
            color=self.FG_MAIN,
            fontsize=8.2,
            fontweight="bold",
            family="monospace",
            va="center",
            ha="left",
        )
        self.hdr_ax.text(
            0.99,
            0.5,
            bench.status,
            color=self.FG_MUTED,
            fontsize=7.6,
            va="center",
            ha="right",
        )

        # Telemetry card
        self.tbl_ax.clear()
        self.tbl_ax.axis("off")
        self.tbl_ax.set_xlim(0.0, 1.0)
        self.tbl_ax.set_ylim(0.0, 1.0)

        card = self._FancyBboxPatch(
            (0.005, 0.02),
            0.99,
            0.95,
            boxstyle="round,pad=0.01,rounding_size=0.025",
            facecolor=self.BG_CARD,
            edgecolor=self.BORDER,
            linewidth=0.9,
        )
        self.tbl_ax.add_patch(card)

        # Column positions
        cols = (0.03, 0.21, 0.36, 0.57, 0.72, 0.87)
        headers = ("STATION", "LEAD", "μ′ / tan ψ", "z (mm)", "vz (mm/s)", "STATE")
        for x, title in zip(cols, headers, strict=True):
            self.tbl_ax.text(x, 0.86, title, color=self.FG_MUTED, fontsize=6.8, fontweight="bold", va="center")
        self.tbl_ax.plot([0.02, 0.98], [0.77, 0.77], color=self.BORDER, linewidth=0.7)

        row_ys = (0.65, 0.48, 0.31)
        selected_err_nm = 0.0
        for i, (label, spec, y) in enumerate(zip(STATION_LABELS, bench.specs, row_ys, strict=True)):
            _, s, _, v, err = bench.station(i)
            is_sel = i == bench.selected
            if is_sel:
                selected_err_nm = err * 1e9
                hl = self._FancyBboxPatch(
                    (0.018, y - 0.072),
                    0.964,
                    0.145,
                    boxstyle="round,pad=0.004,rounding_size=0.018",
                    facecolor=self.BG_SELECT,
                    edgecolor="#3b4760",
                    linewidth=0.7,
                )
                self.tbl_ax.add_patch(hl)

            prefix = "▸ " if is_sel else "  "
            self.tbl_ax.text(
                cols[0],
                y,
                f"{prefix}{label}",
                color=STATION_COLORS[i],
                fontsize=7.6,
                fontweight="bold",
                family="monospace",
                va="center",
            )
            self.tbl_ax.text(
                cols[1],
                y,
                f"{spec.lead_mm:+.1f} mm",
                color=self.FG_MAIN,
                fontsize=7.4,
                family="monospace",
                va="center",
            )
            mu = spec.mu_eff if bench.friction else 0.0
            self.tbl_ax.text(
                cols[2],
                y,
                f"{mu:.3f} / {spec.tan_psi:.3f}",
                color=self.FG_MAIN,
                fontsize=7.4,
                family="monospace",
                va="center",
            )
            self.tbl_ax.text(
                cols[3],
                y,
                f"{s * 1000.0:+6.2f}",
                color=self.FG_MAIN,
                fontsize=7.4,
                family="monospace",
                va="center",
            )
            self.tbl_ax.text(
                cols[4],
                y,
                f"{v * 1000.0:+6.2f}",
                color=self.FG_MAIN,
                fontsize=7.4,
                family="monospace",
                va="center",
            )

            locked = bench.friction and spec.is_self_locking
            badge_bg = self.BADGE_LOCK_BG if locked else self.BADGE_FREE_BG
            badge_fg = self.BADGE_LOCK_FG if locked else self.BADGE_FREE_FG
            badge_txt = "LOCK" if locked else "FREE"
            pill = self._FancyBboxPatch(
                (cols[5] - 0.005, y - 0.052),
                0.105,
                0.104,
                boxstyle="round,pad=0.004,rounding_size=0.018",
                facecolor=badge_bg,
                edgecolor=badge_fg,
                linewidth=0.6,
            )
            self.tbl_ax.add_patch(pill)
            self.tbl_ax.text(
                cols[5] + 0.047,
                y,
                badge_txt,
                color=badge_fg,
                fontsize=6.8,
                fontweight="bold",
                family="monospace",
                va="center",
                ha="center",
            )

        # Bottom summary strip (Station A clamp + rigid coupling check)
        self.tbl_ax.plot([0.02, 0.98], [0.20, 0.20], color=self.BORDER, linewidth=0.7)
        compression, force, gap = bench.clamp()
        gap_str = f"{gap * 1000.0:.2f} mm" if abs(gap) >= 1e-3 else f"{gap * 1e6:.1f} µm"
        summary = (
            f"Bolt {force:5.2f} N  ·  "
            f"Washer Δz {compression * 1000.0:.3f} mm  ·  "
            f"Gap {gap_str}  ·  "
            f"|z−hθ| {selected_err_nm:.2f} nm"
        )
        self.tbl_ax.text(
            0.5,
            0.105,
            summary,
            color=self.FG_MUTED,
            fontsize=6.6,
            family="monospace",
            va="center",
            ha="center",
        )

        self.canvas.draw()
        pixels = np.asarray(self.canvas.buffer_rgba())
        if self.texture is None:
            self.texture = renderer.create_texture(pixels.copy())
            self.slot.set_image(self.texture)
        else:
            self.texture.pixels = pixels.copy()


def draw_helix_gizmos(renderer: RenderApp, bench: Bench) -> None:
    """Draw a compact helix and axis arrow above each screw joint."""
    gizmos = renderer.gizmos
    for i, (joint, spec) in enumerate(zip(bench.joints, bench.specs, strict=True)):
        pos = joint.link.get_position(bench.data)
        x0, y0, z0 = float(pos[0]), float(pos[1]), float(pos[2])
        q = float(joint.get_dof_pos(bench.data)[0])
        is_selected = i == bench.selected
        color = GIZMO_SELECTED_COLOR if is_selected else GIZMO_IDLE_COLOR

        base_z = z0 + 0.022
        gizmos.draw_arrow([x0, y0, base_z], [x0, y0, base_z + 0.022], GIZMO_AXIS_COLOR if is_selected else color)

        radius = spec.thread_radius + 0.008
        turns = 1.5
        steps = 24
        visual_pitch = math.copysign(max(abs(spec.pitch) * 2.5, 0.0008), spec.pitch)
        prev = None
        for k in range(steps + 1):
            theta = q + turns * math.tau * (k / steps)
            dz = visual_pitch * (turns * math.tau * (k / steps))
            pt = [x0 + radius * math.cos(theta), y0 + radius * math.sin(theta), base_z + dz]
            if prev is not None:
                gizmos.draw_line(prev, pt, color)
            prev = pt


def run_headless(max_steps: int = 9000) -> dict[str, float]:
    """Run the automatic self-lock comparison headless and print verification metrics."""
    bench = Bench(initial_mode=COMPARE)
    feed_steel_vz = 0.0
    feed_brass_vz = 0.0
    steel_z_release = 0.0
    brass_z_release = 0.0

    for _ in range(max_steps):
        bench.step()
        if bench.steps == 2000:
            _, _, _, feed_steel_vz, _ = bench.station(1)
            _, _, _, feed_brass_vz, _ = bench.station(2)
        if bench.steps == RELEASE_STEP:
            _, steel_z_release, _, _, _ = bench.station(1)
            _, brass_z_release, _, _, _ = bench.station(2)
        if bench.finished:
            break

    bolt_q, bolt_z, bolt_w, _, bolt_err = bench.station(0)
    _, steel_z_end, steel_w_end, _, steel_err = bench.station(1)
    _, brass_z_end, brass_w_end, _, brass_err = bench.station(2)
    compression, contact_force, gap = bench.clamp()

    ratio = feed_brass_vz / feed_steel_vz if feed_steel_vz != 0.0 else 0.0
    steel_drift_mm = (steel_z_end - steel_z_release) * 1000.0
    brass_drop_mm = (brass_z_end - brass_z_release) * 1000.0

    print("=== Screw Joint Self-Lock Comparison (Headless) ===")
    print(f"Finished at step {bench.steps} (t = {bench.steps * bench.dt:.3f} s), status: {bench.status}")
    print(
        f"Station A (M24x3 Bolt, self-locking): "
        f"z={bolt_z * 1000:+.4f} mm, q={bolt_q / math.tau:+.3f} rev, ω={bolt_w:+.5f} rad/s, "
        f"washer compression={compression * 1000:.4f} mm, contact={contact_force:.3f} N, gap={gap * 1e6:.1f} µm"
    )
    print(
        f"Station B equal-speed feed (t=2.0 s): "
        f"steel vz={feed_steel_vz * 1000:+.3f} mm/s, brass vz={feed_brass_vz * 1000:+.3f} mm/s, ratio={ratio:.3f}x"
    )
    print(
        f"Station B after release (t=6.0 s -> {bench.steps * bench.dt:.3f} s): "
        f"steel drift={steel_drift_mm:+.6f} mm (ω={steel_w_end:+.5f} rad/s), "
        f"brass drop={brass_drop_mm:+.3f} mm (total z={brass_z_end * 1000:+.3f} mm, ω={brass_w_end:+.4f} rad/s)"
    )
    print(
        f"Coupling check |z - hθ|: bolt={bolt_err * 1e9:.2f} nm, "
        f"steel={steel_err * 1e9:.2f} nm, brass={brass_err * 1e9:.2f} nm"
    )

    return {
        "steps": float(bench.steps),
        "feed_ratio": ratio,
        "bolt_contact_force_n": contact_force,
        "washer_compression_mm": compression * 1000.0,
        "bolt_omega_end": bolt_w,
        "steel_drift_mm": steel_drift_mm,
        "brass_drop_mm": brass_drop_mm,
        "brass_z_end_mm": brass_z_end * 1000.0,
        "max_coupling_err_m": max(bolt_err, steel_err, brass_err),
    }


def show_controls(initial_mode: str = COMPARE) -> None:
    bench = Bench(initial_mode=initial_mode)
    with ui.View(title="Screw Bench") as controls:
        with ui.Column():
            with ui.Section("Simulation"):
                ui.Select("Mode", options=list(MODES), value=bench.mode, on_change=bench.set_mode)
                with ui.Row():
                    run_toggle = ui.Frame(
                        build_fn=lambda: ui.Checkbox("Run", value=bench.running, on_change=bench.set_running)
                    )
                    ui.Button("Reset", on_click=bench.reset)
                    ui.Button("Release All", on_click=bench.release)
                with ui.Row():
                    ui.Checkbox("Self-Lock Friction", value=bench.friction, on_change=bench.set_friction)
                    ui.Checkbox(
                        "Helix Gizmo", value=bench.gizmo, on_change=lambda value: setattr(bench, "gizmo", value)
                    )
            with ui.Section("Station Control  (←/→ Select · ↑/↓ Drive)"):
                station_radio = ui.RadioGroup(
                    "Active",
                    options=list(STATION_LABELS),
                    value=STATION_LABELS[bench.selected],
                    direction="horizontal",
                    on_change=lambda label: bench.set_selected(STATION_LABELS.index(label)),
                )
                with ui.Row():
                    ui.Button("Tighten (↓)", on_click=lambda: bench.drive(-1))
                    ui.Button("Loosen (↑)", on_click=lambda: bench.drive(1))
                    ui.Button("Push −8 N", on_click=bench.push)
                ui.Select(
                    "Target Turns (rev)",
                    options=["0.25", "1.0", "3.25"],
                    value="1.0",
                    on_change=lambda value: setattr(bench, "turn_increment", float(value)),
                )
            with ui.Section("Live Telemetry"):
                dashboard = LiveDashboard(width=500, height=325)

    layout = ui.Horizontal(
        [
            ui.Viewport(camera=ui.CameraRef.system(), title="Viewport"),
            ui.Tabs([controls, ui.Options()]),
        ],
        shares=[11, 8],
    )
    with RenderApp(blueprint=layout) as renderer:
        renderer.launch(bench.model)
        renderer.system_camera.set_view([0.0, 0.0, 0.042], 0.34, -20, 92)
        renderer.gizmos.line_width = 2.0
        last_draw = 0.0
        displayed_running = bench.running
        displayed_selected = bench.selected

        def physics() -> None:
            if bench.running:
                bench.step()

        def draw() -> None:
            nonlocal last_draw, displayed_running, displayed_selected
            if displayed_running != bench.running:
                renderer.rebuild(run_toggle)
                displayed_running = bench.running
            if displayed_selected != bench.selected:
                station_radio.set_value(STATION_LABELS[bench.selected])
                displayed_selected = bench.selected

            now = time.monotonic()
            if bench.dirty and (dashboard.texture is None or now - last_draw >= 0.1):
                dashboard.render(renderer, bench)
                bench.dirty = False
                last_draw = now

            # Both compiled models share the exact same visual layout.
            renderer.sync(bench.data)
            if bench.gizmo:
                draw_helix_gizmos(renderer, bench)
            keys = renderer.input
            selection = int(keys.is_key_just_pressed("right")) - int(keys.is_key_just_pressed("left"))
            if selection:
                bench.select(selection)
            direction = int(keys.is_key_pressed("up")) - int(keys.is_key_pressed("down"))
            direction_pressed = keys.is_key_just_pressed("up") if direction > 0 else keys.is_key_just_pressed("down")
            if direction and (direction_pressed or selection):
                bench.drive(direction, keyboard=True)
            elif not direction and bench.keyboard_driving:
                bench.release()

        try:
            run.render_loop(bench.dt, 60, physics, draw)
        except RenderClosedError:
            pass


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--mode",
        choices=tuple(MODE_ALIASES),
        default="compare",
        help="Initial control mode (default: compare)",
    )
    parser.add_argument(
        "--headless",
        action="store_true",
        help="Run the automatic Gravity Self-Lock Compare sequence without opening a window",
    )
    parser.add_argument(
        "--native",
        action="store_true",
        help="Open the scene directly in the managed native viewer",
    )
    args = parser.parse_args()
    if args.headless:
        run_headless()
    elif args.native:
        model = mx.load_model(str(SCENE_PATH))
        viewer.launch(model, mx.SceneData(model))
    else:
        show_controls(initial_mode=MODE_ALIASES[args.mode])


if __name__ == "__main__":
    main()
