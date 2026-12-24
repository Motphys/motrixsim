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

"""MJCF defines the contact physics; Python drives the shaft, steps, and displays.

Free cargos travel without pose control. Yellow arrows show surface targets;
cyan arrows show actual cargo velocity, including slip under physical loads.
"""

import argparse
import math
import time
from pathlib import Path

import numpy as np

import motrixsim as mx

ASSET_DIR = Path(__file__).resolve().parents[1] / "assets" / "conveyor"
DT = 0.002
HALF_LENGTH = 3.0
RADIUS = 1.5
SPEED = 0.65
LOW_SPEED = 1.15
LOW_START, LOW_END = -0.5, HALF_LENGTH
LOW_SAMPLE_MARGIN = 0.2
ROLLER_RADIUS = 0.065
ROLLER_COUNT = 46
DRIVE_RATIO = 0.1
GIVEN_STATION_X, COUPLED_STATION_X = -1.0, 1.0
STATION_HALF_WIDTH = 0.4
STRAIGHT_SIDE_Y = 1.0
LOADED_LIFT = 0.015
FRAME_STEPS = 8


def rubber_tread():
    """Deterministic albedo markings, not displaced collision geometry."""
    rng = np.random.default_rng(2509)
    y, x = np.mgrid[:128, :512]
    grain = rng.normal(0, 3, (128, 512))
    value = 145 + grain - 17 * ((x % 12) < 2) - 24 * ((y < 6) | (y > 121))
    value -= 35 * ((x % 512) < 5)
    value += 8 * (((x + y // 3) % 31) == 0)
    # Chevron apex points along +X, matching outbound texture travel.
    value = np.where(((x + np.abs(y - 64)) % 128) < 10, 235, value)
    return np.repeat(np.clip(value, 0, 255).astype(np.uint8)[..., None], 3, axis=2)


def require_native_surfaces(mx):
    """Refuse runtimes that silently ignore native surface XML declarations."""
    geometry_type = getattr(mx.msd, "Geometry", None)
    if (
        geometry_type is None
        or not hasattr(geometry_type(), "surface_velocity")
        or not hasattr(mx.msd, "SurfaceTransmission")
    ):
        raise RuntimeError("This conveyor requires native surfacevel and surface transmission support.")


class RollerVisuals:
    """Render-only cylinders follow shaft displacement, including stalls and reversals."""

    def __init__(self, model, data):
        bodies = [model.get_body(f"return_roller_{i}") for i in range(ROLLER_COUNT)]
        self.mocaps = [body.mocap for body in bodies]
        self.poses = np.stack([body.get_pose(data) for body in bodies])
        self.drive_pos = model.joint_dof_pos_indices[model.joint_names.index("drive_joint")]

    def update(self, data):
        # Rotation about world -Y gives the top of each roller a -X velocity.
        half_angle = -0.5 * float(data.dof_pos[self.drive_pos]) * DRIVE_RATIO / ROLLER_RADIUS
        self.poses[:, 3:] = (0, math.sin(half_angle), 0, math.cos(half_angle))
        for mocap, pose in zip(self.mocaps, self.poses):
            mocap.set_pose(data, pose)


class ConveyorDemo:
    def __init__(self):
        require_native_surfaces(mx)
        self.model = mx.load_model(ASSET_DIR / "closed_loop.xml")
        self.data = mx.SceneData(self.model)
        mx.forward_kinematic(self.model, self.data)
        self.cargos = [self.model.get_link(f"cargo_{i}") for i in range(4)]
        self.time = 0.0
        self.drive_index = self.model.joint_dof_vel_indices[self.model.joint_names.index("drive_joint")]
        self.given_lift = self.model.joint_dof_pos_indices[self.model.joint_names.index("given_lift")]
        self.coupled_lift = self.model.joint_dof_pos_indices[self.model.joint_names.index("coupled_lift")]

    def advance(self):
        self.data.actuator_ctrls = [SPEED / DRIVE_RATIO]
        mx.step(self.model, self.data)
        self.time += DT

    def return_speed(self):
        """Surface speed along the -X return direction."""
        return DRIVE_RATIO * float(self.data.dof_vel[self.drive_index])

    def metrics(self):
        """Read instantaneous telemetry only; empty cargo regions report NaN."""
        given, coupled, low = [], [], []
        for cargo in self.cargos:
            x, y = cargo.get_pose(self.data)[:2]
            vx = float(cargo.get_linear_velocity(self.data)[0])
            if y < -STRAIGHT_SIDE_Y:
                if abs(x - GIVEN_STATION_X) < STATION_HALF_WIDTH:
                    given.append(vx)
                if LOW_START + LOW_SAMPLE_MARGIN < x < LOW_END - LOW_SAMPLE_MARGIN:
                    low.append(vx)
            elif y > STRAIGHT_SIDE_Y and abs(x - COUPLED_STATION_X) < STATION_HALF_WIDTH:
                coupled.append(-vx)
        low_cargo = float(np.mean(low)) if low else float("nan")
        return {
            "time_s": self.time,
            "main_speed": SPEED,
            "low_speed": LOW_SPEED,
            "return_speed": self.return_speed(),
            "shaft_speed": float(self.data.dof_vel[self.drive_index]),
            "given_cargo_speed": float(np.mean(given)) if given else float("nan"),
            "driven_cargo_speed": float(np.mean(coupled)) if coupled else float("nan"),
            "low_cargo_speed": low_cargo,
            "low_slip": LOW_SPEED - low_cargo,
            "given_loaded": bool(given) and float(self.data.dof_pos[self.given_lift]) > LOADED_LIFT,
            "coupled_loaded": bool(coupled) and float(self.data.dof_pos[self.coupled_lift]) > LOADED_LIFT,
        }

    def draw_velocity_comparison(self, app):
        """Reference and measured arrows are display-only; neither applies force."""
        from motrixsim.render import Color

        for cargo in self.cargos:
            pose = np.asarray(cargo.get_pose(self.data))
            velocity = np.asarray(cargo.get_linear_velocity(self.data))
            x, y = pose[:2]
            if abs(x) > HALF_LENGTH:
                radial = pose[:2] - [math.copysign(HALF_LENGTH, x), 0]
                reference = np.array([-radial[1], radial[0], 0]) * SPEED / RADIUS
            elif y < 0:
                reference = np.array([LOW_SPEED if LOW_START < x < LOW_END else SPEED, 0, 0])
            else:
                reference = np.array([-SPEED, 0, 0])
            start = pose[:3] + [0, 0, 0.24]
            app.gizmos.draw_arrow(start, start + reference * 0.7, Color.rgb(1, 0.8, 0.15))
            start = pose[:3] + [0, 0, 0.34]
            app.gizmos.draw_arrow(start, start + velocity * 0.7, Color.rgb(0.2, 1, 0.9))

    def update_tread(self, textures, tread):
        for name, speed, length in (
            ("outbound", SPEED, LOW_START + HALF_LENGTH),
            ("low", LOW_SPEED, LOW_END - LOW_START),
        ):
            shift = round(speed * self.time / length * tread.shape[1]) % tread.shape[1]
            textures[name].pixels = np.ascontiguousarray(np.roll(tread, shift, axis=1))


class _ConveyorHUD:
    def __init__(self):
        from motrixsim import ui
        from motrixsim.render import RenderApp

        self._lines = ("Waiting for simulation...",)
        with ui.View(title="Conveyor | live telemetry") as panel:
            with ui.Column():
                ui.Text("Yellow = surface target; cyan = cargo")
                ui.Text("Blue = prescribed belt; purple = shaft-driven surface")
                self._frame = ui.Frame(build_fn=self._build)
        self.app = RenderApp(
            blueprint=ui.Horizontal(
                [ui.Viewport(title="Physical conveyor loop", camera=ui.CameraRef.system()), panel],
                shares=[3, 1],
            )
        )

    def update(self, metrics):
        m = metrics
        self._lines = (
            f"Simulation time: {m['time_s']:.2f} s",
            f"Main / low belt: {m['main_speed']:.3f} / {m['low_speed']:.3f} m/s",
            f"Blue station cargo: {m['given_cargo_speed']:.3f} m/s",
            f"Low-friction cargo: {m['low_cargo_speed']:.3f} m/s",
            f"Low-friction slip: {m['low_slip']:.3f} m/s",
            f"Return surface: {m['return_speed']:.3f} m/s",
            f"Purple station cargo: {m['driven_cargo_speed']:.3f} m/s",
            f"Drive shaft: {m['shaft_speed']:.3f} rad/s",
            f"Loaded (raised + cargo): blue {m['given_loaded']}, purple {m['coupled_loaded']}",
        )
        self.app.rebuild(self._frame)

    def _build(self):
        from motrixsim import ui

        with ui.Column():
            for line in self._lines:
                ui.Text(line)


def create_loop_app(headless=False):
    """Return an unlaunched app and optional HUD; the caller owns their lifetime."""
    from motrixsim.render import RenderApp

    if headless:
        return RenderApp(headless=True), None
    hud = _ConveyorHUD()
    return hud.app, hud


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=0, help="simulated seconds; 0 = continuous window")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--screenshot", type=Path, help="capture the final camera image in finite window mode")
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds < 0:
        parser.error("--seconds must be finite and nonnegative")
    if args.headless and args.seconds <= 0:
        parser.error("--headless requires positive --seconds")
    if args.screenshot and (args.headless or args.seconds <= 0):
        parser.error("--screenshot requires positive --seconds without --headless")
    demo = ConveyorDemo()
    rollers = RollerVisuals(demo.model, demo.data)
    render_app, hud = create_loop_app(headless=args.headless)
    with render_app as app:
        app.launch(demo.model)
        app.sync(demo.data, wait=True)
        # Set the camera after the blueprint viewport materializes.
        app.system_camera.set_view(lookat=[0, 0, 0], distance=11, elevation=-48, azimuth=65)
        app.sync(demo.data, wait=True)
        textures = {name: app.get_texture(name + "_tread") for name in ("outbound", "low")}
        tread = rubber_tread()
        while not app.is_closed and (args.seconds == 0 or demo.time < args.seconds):
            start = time.monotonic()
            for _ in range(FRAME_STEPS):
                demo.advance()
            # Mocap writes invalidate the last step's transmission report.
            if hud is not None:
                hud.update(demo.metrics())
            rollers.update(demo.data)
            demo.update_tread(textures, tread)
            demo.draw_velocity_comparison(app)
            app.sync(demo.data, wait=True)
            if not args.headless:
                time.sleep(max(0, FRAME_STEPS * DT - (time.monotonic() - start)))
        if args.screenshot and not app.is_closed:
            task = app.system_camera.capture()
            deadline = time.monotonic() + 20
            while task.state == "pending" and time.monotonic() < deadline:
                app.sync(demo.data, wait=True)
            if task.state != "done":
                raise RuntimeError(f"Capture failed: {task.state}")
            image = task.take_image()
            if image is None:
                raise RuntimeError("Missing captured image")
            image.save_to_disk(str(args.screenshot.resolve()))


if __name__ == "__main__":
    main()
