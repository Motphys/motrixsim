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

"""UR5e + Robotiq 2F-85 picking up a 5 cm ball (or a 7 cm block) with a gel tactile sensor on each finger pad.

The arm grasps the object, lifts it, holds it and puts it down. 25 times per simulated second, motrixsim-tactile
turns the gel/object contact that MotrixSim reports into the displacement field of each gel surface. Both pads
are solved in parallel in the background while the physics (250 Hz) goes on. The window shows the scene and a
tactile panel: the normal force of each pad against time, and the normal (colour) and tangential (arrows)
displacement of each gel. The episode restarts until the window is closed.

Needs Linux x86_64 with an NVIDIA GPU. Run from the repository root::

    uv sync --extra tactile
    uv run python examples/sensors/gripper_tactile_grasp.py                  # the ball, in a window
    uv run python examples/sensors/gripper_tactile_grasp.py --object block   # the block
    uv run python examples/sensors/gripper_tactile_grasp.py --headless       # one episode, prints a summary

Expected for the ball: about 19.6 N per pad while held and a deepest normal displacement of about -0.70 mm
(block: about 20.2 N and -0.42 mm). Coupling is one-way (the tactile sensor does not act back on the
physics), and the default calibration does not fix the absolute scale of the displacements: use them for
relative comparison.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from utils.tactile_panel import ForcePlot, TactilePanel
from utils.ur5e_path import HOME, ArmPath, smoothstep

import motrixsim as mx
from motrixsim import ui
from motrixsim.render import RenderApp

try:
    import motrixsim_tactile as tactile
except ImportError as error:
    raise SystemExit("motrixsim-tactile is not installed: run `uv sync --extra tactile` (Linux x86_64)") from error

ASSET_DIR = Path(__file__).resolve().parents[1] / "assets" / "gripper_tactile_grasp"

# -- Gel -------------------------------------------------------------------------------------------
# The gel geoms ({side}_gel) and their contact sensors ({side}_gel_contact) are defined in ur5e_2f85.xml.
# Tactile frame of each gel: x along the finger to the tip (output columns), y across the pad (rows), z
# out of the contact face; the displacement field is [3, 48, 64] in mm.
PAD_LENGTH, PAD_WIDTH = 0.0375, 0.022  # [m] the gel's contact face (the pad's): tactile width x height
SENSOR_SIZE = (PAD_LENGTH, PAD_WIDTH)  # sensor_size_m of each TactileSensor
GEL_THICKNESS = 0.002  # [m] thickness of the gel boxes, which SceneInputs checks
PADS = ("left", "right")
STATUS = {
    int(getattr(tactile.EnvStatus, name)): name
    for name in ("BATCH_ERROR", "OK", "NO_CONTACT", "PATCH_TOO_LARGE", "INVALID_INPUT", "NUMERICAL_FAILURE")
}


@dataclass(frozen=True)
class Target:
    name: str  # scene_<name>.xml
    kind: str  # tactile primitive
    size: tuple  # sphere radius / box half extents [m]
    pad_center_height: float  # pad centres above the object centre when grasped [m]
    force_per_torque: float  # pad normal force per driver torque at its width [N/(N m)]


BLOCK_HALF, BALL_RADIUS = 0.035, 0.025  # [m] as the object geoms of scene_block.xml and scene_ball.xml
TARGETS = {
    "block": Target("block", "box", (BLOCK_HALF,) * 3, BLOCK_HALF - 0.002 - PAD_LENGTH / 2, 12.6),
    "ball": Target("ball", "sphere", (BALL_RADIUS,), 0.0049, 11.1),
}

# -- Gripper controller and arm path ---------------------------------------------------------------
DT = 0.004  # [s] physics timestep
TACTILE_STEPS = 10  # physics steps per tactile step: 25 Hz, the rate of the tactile panel
TCP_OFFSET = [0.0, 0.0, 0.135, 0.0, 0.0, 0.0, 1.0]
GRIP_FORCE = 20.0  # [N] per pad
OPEN_TORQUE, APPROACH_SPEED, CONTACT_SPEED, SLOW_DISTANCE = -1.0, 0.015, 0.001, 0.003
MAX_APPROACH_SPEED, PAD_TRAVEL_PER_RAD, SPEED_GAIN, MAX_CLOSE_TORQUE = 0.04, 0.05, 2.0, 1.0
# The light push also seats a flat object against the gels: shallow, tilted contacts are the slowest to solve.
TOUCH_TORQUE, TOUCH_DETECTION, SQUEEZE_TIME = 0.3, 0.2, 0.4
ABOVE_HEIGHT, LIFT_HEIGHT, PLACE_HEIGHT = 0.08, 0.45, 0.004
# name, duration [s], TCP height above the grasp point (None: stay), gripper mode. The gripper closes
# with a speed loop until both pads touch, then pushes lightly ("close"), and the grip ramps up to
# GRIP_FORCE ("squeeze"). The episode lasts 10.5 s, 2625 steps of DT.
PHASES = [
    ("settle", 0.3, None, "open"),
    ("approach", 1.0, ABOVE_HEIGHT, "open"),
    ("descend", 0.8, 0.0, "open"),
    ("steady", 0.6, None, "open"),
    ("close", 1.0, None, "close"),
    ("squeeze", 0.5, None, "squeeze"),
    ("lift", 2.0, LIFT_HEIGHT, "grip"),
    ("hold", 1.0, None, "grip"),
    ("lower", 1.8, PLACE_HEIGHT, "grip"),
    ("place", 0.5, None, "grip"),
    ("release", 0.4, None, "open"),
    ("retreat", 0.6, ABOVE_HEIGHT, "open"),
]
SQUEEZE_START = sum(p[1] for p in PHASES[:5])
EPISODE_TIME = sum(p[1] for p in PHASES)  # [s]


def phase_at(t: float) -> tuple[str, str]:
    start = 0.0
    for name, duration, _, mode in PHASES:
        if t < start + duration:
            return name, mode
        start += duration
    return PHASES[-1][0], PHASES[-1][3]


# -- Scene -----------------------------------------------------------------------------------------


def load_scene(object_name: str = "ball"):
    """The scene model for ``object_name``: assets/gripper_tactile_grasp/scene_<object_name>.xml."""
    model = mx.load_model(str(ASSET_DIR / f"scene_{object_name}.xml"))
    if abs(model.options.timestep - DT) > 1e-9:
        raise RuntimeError(f"scene timestep {model.options.timestep} != {DT}")
    # The tactile sensor and the gripper speed loop use TARGETS: it must describe the scene's object geom.
    target = TARGETS[object_name]
    kind, size = tactile.primitive_from_geom(model.get_geom("object"))
    if kind != target.kind or not np.allclose(size, target.size):
        raise RuntimeError(
            f"scene object is {kind} {np.round(size, 6).tolist()}, "
            f"TARGETS[{object_name!r}] expects {target.kind} {list(target.size)}"
        )
    return model


# -- Geometry helpers (gripper speed loop) ---------------------------------------------------------


def object_distance(target: Target, points: np.ndarray, pose: np.ndarray) -> np.ndarray:
    """Signed distance of world points to the object (negative inside)."""
    local = Rotation.from_quat(pose[3:]).inv().apply(points - pose[:3])
    if target.kind == "sphere":
        return np.linalg.norm(local, axis=1) - target.size[0]
    q = np.abs(local) - np.asarray(target.size)
    return np.linalg.norm(np.maximum(q, 0.0), axis=1) + np.minimum(q.max(axis=1), 0.0)


def surface_points(gel_pose: np.ndarray, gel_half: float, rows: int, cols: int) -> np.ndarray:
    """World positions of a rows x cols grid on a gel's contact surface."""
    x = (np.arange(cols) / (cols - 1) - 0.5) * SENSOR_SIZE[0]
    y = (np.arange(rows) / (rows - 1) - 0.5) * SENSOR_SIZE[1]
    X, Y = np.meshgrid(x, y)
    local = np.column_stack([X.ravel(), Y.ravel(), np.full(X.size, gel_half)])
    return gel_pose[:3] + Rotation.from_quat(gel_pose[3:]).apply(local)


def pad_force(payload_row: np.ndarray) -> float:
    """Normal force reported by a pad's contact sensor (contact-frame normal components)."""
    n = int(payload_row[0])
    return float(abs(payload_row[1 : 1 + 16 * n].reshape(n, 16)[:, 0].sum())) if n else 0.0


def penetration_mm(payload_row: np.ndarray) -> float:
    n = int(payload_row[0])
    return float(-payload_row[1 : 1 + 16 * n].reshape(n, 16)[:, 6].min() * 1e3) if n else 0.0


# -- Run -------------------------------------------------------------------------------------------


def plan_arm(model, object_name: str = "ball") -> ArmPath:
    """The arm path of an episode, planned before it starts (takes about a second): every episode uses the same."""
    data = mx.SceneData(model)
    mx.forward_kinematic(model, data)
    grasp_point = model.get_link("object").get_pose(data)[:3].astype(np.float64)
    grasp_point[2] += TARGETS[object_name].pad_center_height
    return ArmPath(model, grasp_point, DT, PHASES, TCP_OFFSET)


def run(model, object_name: str = "ball", on_step=None, path: ArmPath | None = None) -> dict:
    """Runs one pick-and-place episode on a model from load_scene(); returns its summary.

    ``path`` is the arm path from plan_arm(), planned here if omitted.

    ``on_step(model, data, frame)`` is called after every step with the step's ``frame`` (step, time,
    phase, pad forces and, on the steps where a tactile result arrives, the displacement of both pads; None
    on the other steps). A result arrives one tactile step (40 ms) after the contact it was computed from.
    ``frame["compute_s"]`` is the mean computing time of a tactile step so far.

    The summary gives the real-time factor of the computation: simulated time over computing time, which is that
    of control, physics and the slower of the two pads' tactile solves, without ``on_step``.
    """
    target = TARGETS[object_name]
    path = path or plan_arm(model, object_name)

    # One sensor per pad (batch 1): gel size of the pad and thickness of the gel box,
    # large-contact support on (the default).
    sensors = {
        side: tactile.TactileSensor(
            1, tactile_timestep_s=DT * TACTILE_STEPS, sensor_size_m=SENSOR_SIZE, gel_box_thickness_m=GEL_THICKNESS
        )
        for side in PADS
    }
    try:
        inputs = {
            side: tactile.SceneInputs(
                model, sensors[side], gel_geom=f"{side}_gel", object_geom="object", contact_sensor=f"{side}_gel_contact"
            )
            for side in PADS
        }
        for sensor in sensors.values():
            sensor.set_object_primitive(target.kind, target.size)
        # step() waits for the GPU without holding the interpreter lock: one thread per pad solves both at once.
        with ThreadPoolExecutor(len(PADS)) as pool:
            return _episode(model, target, sensors, inputs, pool, path, on_step)
    finally:
        for sensor in sensors.values():
            sensor.close()


def solve(sensor, arrays) -> tuple[int, np.ndarray, float]:
    """One tactile step of one pad: its status, displacement [3, 48, 64] (mm) and computing time [s]."""
    begin = time.perf_counter()
    result = sensor.step(*arrays)
    return int(result.status[0]), result.to_host()[0], time.perf_counter() - begin


def _episode(model, target: Target, sensors: dict, inputs: dict, pool, path: ArmPath, on_step) -> dict:
    data = mx.SceneData(model)
    q = np.array(data.dof_pos)
    q[:6] = HOME
    data.set_dof_pos(q.astype(np.float32), model)
    mx.forward_kinematic(model, data)
    gels = {side: model.get_geom(f"{side}_gel") for side in PADS}
    obj_link, obj_geom = model.get_link("object"), model.get_geom("object")
    driver = model.get_joint("right_driver_joint").dof_vel_index

    def clearance() -> float:
        """Smallest distance between the gel surfaces and the object (gripper speed loop)."""
        op = np.asarray(obj_geom.get_pose(data), np.float64)
        return min(
            float(
                object_distance(
                    target, surface_points(np.asarray(gels[s].get_pose(data), np.float64), GEL_THICKNESS / 2, 6, 8), op
                ).min()
            )
            for s in PADS
        )

    touch_time = None
    ctrl = np.zeros(model.num_actuators, np.float32)
    ctrl[:6] = HOME
    steps = round(EPISODE_TIME / DT)
    rec = {k: [] for k in ("pad_force_N", "penetration_mm", "object_z")}  # every step
    tac = {k: [] for k in ("status", "min_uz_mm", "max_uxy_mm", "compute_s")}  # every tactile step
    phases, tactile_phases = [], []
    start_z = float(obj_link.get_pose(data)[2])
    pending, prev_phase = None, None  # pending: the tactile step being solved, and its phase
    loop_s = 0.0  # computing time of this loop since the last tactile step, without waiting for the solves
    for n in range(steps):
        begin, waited = time.perf_counter(), 0.0
        t = n * DT
        phase, mode = phase_at(t)
        if phase != prev_phase:
            prev_phase = phase
            print(f"t={t:5.2f}s phase {phase}", flush=True)
        ctrl[:6] = path(n)
        # Gripper: speed loop until both pads touch, then a light push, then the squeeze ramp.
        payload_now = [np.asarray(model.get_sensor_value(f"{s}_gel_contact", data)).reshape(-1) for s in PADS]
        if mode == "open":
            touch_time, torque = None, OPEN_TORQUE
        else:
            if touch_time is None and all(pad_force(p) > TOUCH_DETECTION for p in payload_now):
                touch_time = t
            if touch_time is None:
                closeness = max(clearance(), 0.0) / SLOW_DISTANCE
                speed = min(CONTACT_SPEED + (APPROACH_SPEED - CONTACT_SPEED) * closeness, MAX_APPROACH_SPEED)
                error = speed / PAD_TRAVEL_PER_RAD - float(data.dof_vel[driver])
                torque = float(np.clip(SPEED_GAIN * error, -MAX_CLOSE_TORQUE, MAX_CLOSE_TORQUE))
            elif mode == "close":
                torque = TOUCH_TORQUE
            else:
                ramp = smoothstep(float(np.clip((t - max(touch_time, SQUEEZE_START)) / SQUEEZE_TIME, 0.0, 1.0)))
                torque = TOUCH_TORQUE + ramp * (GRIP_FORCE / target.force_per_torque - TOUCH_TORQUE)
        ctrl[6] = torque
        data.actuator_ctrls = ctrl
        mx.step(model, data)

        # Tactile step of each pad: collect the previous one, then start the next from the current contact.
        disp = None
        if n % TACTILE_STEPS == 0:
            if pending is not None:
                wait = time.perf_counter()
                disp = _collect(*pending, loop_s, tac, tactile_phases)
                waited, loop_s = time.perf_counter() - wait, 0.0
            arrays = {side: inputs[side].read(data) for side in PADS}
            pending = {side: pool.submit(solve, sensors[side], arrays[side]) for side in PADS}, phase

        payload = [np.asarray(model.get_sensor_value(f"{s}_gel_contact", data)).reshape(-1) for s in PADS]
        phases.append(phase)
        rec["pad_force_N"].append([pad_force(p) for p in payload])
        rec["penetration_mm"].append([penetration_mm(p) for p in payload])
        rec["object_z"].append(float(obj_link.get_pose(data)[2]))
        loop_s += time.perf_counter() - begin - waited
        if on_step is not None:
            frame = dict(step=n, t=t + DT, phase=phase, force=rec["pad_force_N"][-1], disp=disp)
            on_step(model, data, frame | dict(compute_s=float(np.mean(tac["compute_s"] or [0.0]))))
        if n % 50 == 0 and tac["status"]:
            st, f = tac["status"][-1], rec["pad_force_N"][-1]
            print(
                f"  t={t + DT:5.2f} [{phase:8s}] status L/R={STATUS[st[0]]}/{STATUS[st[1]]}"
                f" F L/R={f[0]:5.2f}/{f[1]:5.2f}N pen={max(rec['penetration_mm'][-1]):.3f}mm"
                f" u_z min L/R={tac['min_uz_mm'][-1][0]:.4f}/{tac['min_uz_mm'][-1][1]:.4f}mm"
                f" z={rec['object_z'][-1] * 1e3:6.1f}mm",
                flush=True,
            )

    _collect(*pending, loop_s, tac, tactile_phases)
    arr = {k: np.asarray(v) for k, v in [*rec.items(), *tac.items()]}
    arr["phase"], arr["tactile_phase"] = np.asarray(phases), np.asarray(tactile_phases)
    st, hold = arr["status"], arr["phase"] == "hold"
    by_phase = {}
    for name, *_ in PHASES:
        m = arr["tactile_phase"] == name
        if m.any():
            by_phase[name] = {STATUS[k]: int((st[m] == k).sum()) for k in np.unique(st[m])}
    summary = dict(
        object=target.name,
        lifted=bool(arr["object_z"][hold].min() - start_z > 0.8 * LIFT_HEIGHT) if hold.any() else False,
        status_by_phase=by_phase,
        hold_pad_force_N={
            s: float(arr["pad_force_N"][hold, i].mean()) if hold.any() else None for i, s in enumerate(PADS)
        },
        max_penetration_mm=float(arr["penetration_mm"].max()),
        min_uz_mm=float(np.nanmin(arr["min_uz_mm"])),
        max_uxy_mm=float(np.nanmax(arr["max_uxy_mm"])),
        compute_rtf=round(DT * TACTILE_STEPS / float(arr["compute_s"].mean()), 1),
        max_compute_ms=round(1e3 * float(arr["compute_s"].max()), 1),
    )
    return summary


def _collect(solves: dict, phase: str, loop_s: float, tac: dict, phases: list) -> dict:
    """Waits for a tactile step, records it and returns the displacement of each pad."""
    results = {side: solves[side].result() for side in PADS}
    phases.append(phase)
    tac["status"].append([results[s][0] for s in PADS])
    tac["min_uz_mm"].append([float(np.nanmin(results[s][1][2])) for s in PADS])
    tac["max_uxy_mm"].append([float(np.nanmax(np.hypot(*results[s][1][:2]))) for s in PADS])
    tac["compute_s"].append(loop_s + max(results[s][2] for s in PADS))
    return {side: results[side][1] for side in PADS}


# -- Window: scene viewport and a tactile panel ----------------------------------------------------

# colour scale of the normal displacement, 0 to this per object: the ball sinks deeper (about -0.70 mm,
# the block about -0.42 mm)
UZ_MIN_MM = {"block": -0.45, "ball": -0.75}
PANEL_SIZE = (480, 420)  # size of the displacement images in the window [logical pixels]
FORCE_SIZE = (480, 180)  # size of the force plot in the window [logical pixels]
FORCE_TOP_N = 1.25 * GRIP_FORCE  # top of the force axis, raised if a pad pushes harder
STEPS_PER_FRAME = 5  # the scene is drawn every 20 ms of simulated time (50 fps)


class GraspWindow:
    """Scene viewport (left) and the tactile panel (right): force plot above the displacement images,
    updated while the episode runs. The panel is drawn by a background thread, so the scene stays smooth."""

    def __init__(self, object_name: str):
        sensor_size_mm = (SENSOR_SIZE[0] * 1e3, SENSOR_SIZE[1] * 1e3)
        self.panel = TactilePanel(PADS, sensor_size_mm, UZ_MIN_MM[object_name])
        self.forces = ForcePlot(PADS, EPISODE_TIME, FORCE_TOP_N, PHASES[0][0])
        self.render, self.textures, self.start = None, None, 0.0
        self.painter, self.drawing, self.samples = ThreadPoolExecutor(1), None, []
        with ui.View(title="Gel tactile sensors") as self.view:
            with ui.Column():
                self.slots = [
                    ui.Image(width=FORCE_SIZE[0], height=FORCE_SIZE[1]),
                    ui.Image(width=PANEL_SIZE[0], height=PANEL_SIZE[1]),
                ]
        self.blueprint = ui.Horizontal(
            [ui.Viewport(camera=ui.CameraRef.system(), title="Scene"), self.view], shares=[3, 2]
        )

    def _draw(self, samples, frame) -> list[np.ndarray]:
        """The images of the panel (painter thread)."""
        for step, t, force in samples:
            if step == 0:  # a new episode: the curves start again
                self.forces.reset()
            self.forces.add(t, force)
        speed = f"    computing: {DT * TACTILE_STEPS / frame['compute_s']:.1f}x real time" if frame["compute_s"] else ""
        return [self.forces.draw(frame["t"], frame["phase"] + speed), self.panel.draw(frame["disp"])]

    def _show(self) -> None:
        for texture, pixels in zip(self.textures, self.drawing.result()):
            texture.pixels = pixels
        self.drawing = None

    def __call__(self, model, data, frame) -> None:
        self.samples.append((frame["step"], frame["t"], frame["force"]))
        if self.textures is None:  # first frame: show the scene, then frame it
            blank = {side: np.zeros((3, 48, 64), np.float32) for side in PADS}
            self.render.sync(data, wait=True)
            self.render.system_camera.set_view(lookat=[0.35, 0.0, 0.3], distance=1.5, elevation=-20.0, azimuth=120.0)
            self.textures = [self.render.create_texture(pixels) for pixels in self._draw([], {**frame, "disp": blank})]
            for slot, texture in zip(self.slots, self.textures):
                slot.set_image(texture)
            for _ in range(30):  # the first frames take longer (the renderer is still setting up): draw them now
                for texture, pixels in zip(self.textures, self._draw([], {**frame, "disp": blank})):
                    texture.pixels = pixels
                self.render.sync(data)
        if frame["step"] == 0:
            self.start = time.perf_counter()
        if frame["disp"] is not None:  # a tactile result: show the previous images, draw the next
            if self.drawing is not None:
                self._show()
            self.drawing, self.samples = self.painter.submit(self._draw, self.samples, frame), []
        if frame["step"] % STEPS_PER_FRAME:
            return
        if self.drawing is not None and self.drawing.done():
            self._show()
        self.render.sync(data)  # raises RenderClosedError once the window is closed
        ahead = frame["t"] - (time.perf_counter() - self.start)  # real-time pacing
        if ahead > 0:
            time.sleep(ahead)
        elif ahead < -0.1:  # too slow for real time: go on from here instead of hurrying to catch up
            self.start -= ahead


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--object", choices=sorted(TARGETS), default="ball", help="object to grasp (default: ball)")
    ap.add_argument("--headless", action="store_true", help="run one episode without a window")
    a = ap.parse_args()

    if not tactile.is_available():
        raise SystemExit(f"tactile sensor unavailable: {tactile.unavailable_reason()}")
    model = load_scene(a.object)

    if a.headless:
        summary = run(model, a.object)
        print(json.dumps(summary, indent=1))
        return

    window, path = GraspWindow(a.object), plan_arm(model, a.object)
    # Closing the window raises RenderClosedError in render.sync(); the with block ends quietly on it.
    with RenderApp(blueprint=window.blueprint) as render:
        window.render = render
        render.launch(model)
        # Repeat the episode until the window is closed.
        while True:
            run(model, a.object, on_step=window, path=path)
            print("Restarting the episode", flush=True)


if __name__ == "__main__":
    main()
