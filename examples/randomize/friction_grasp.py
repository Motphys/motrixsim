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

"""Compare three friction channels during the same Panda pick-and-place.

The left sphere slips during lift. The middle sphere lags the turning
fingers. Forward motion at release lets the right sphere roll farther.
The dashed curves come from a fourth, unmodified scene.
"""

from functools import lru_cache

import numpy as np
from scipy.spatial.transform import Rotation

import motrixsim as mx

if __package__:
    from . import _arm_demo as demo
    from ._grasp_scene import DT, LAND, LIFT, R, X, Z, build, path
else:
    import _arm_demo as demo
    from _grasp_scene import DT, LAND, LIFT, R, X, Z, build, path

TRIALS = ("slide", "spin", "roll", "stable")
BASE = (1.1, 0.004, 0.013)
LOW = (0.0568, 0.000003, 0.0004)


def materials():
    rows = np.tile(np.array(BASE, np.float32), (4, 1))
    np.fill_diagonal(rows, LOW)
    return rows


COUNT = 460
RELEASE = 320  # Start opening the fingers.
ROLL_START = 330  # Sample after the short drop and the transition to rolling.
STRIDE = 10
STEP = DT * STRIDE


def ramp(t, start, duration):
    u = np.clip((t - start) / duration, 0, 1)
    return u * u * (3 - 2 * u)


@lru_cache
def commands():
    t = np.arange(COUNT + 1) * STEP
    # Tilt about the pinch axis, then level the hand. The ball is free to
    # lag behind the fingers when their spin friction is low.
    pitch = np.deg2rad(-45) * (ramp(t, 1.54, 0.50) - ramp(t, 2.24, 0.50))
    z = Z + LIFT * ramp(t, 0.70, 0.80) - (LIFT - 0.004) * ramp(t, 2.30, 0.65) + 0.09 * ramp(t, 3.40, 0.55)

    # Sweep 45 mm across the pad while opening. Only the actuators move
    # the hand. The sphere picks up its speed through fingertip contact.
    sweep = 0.045
    duration = 1.5 * sweep / 0.20  # Smoothstep peaks at 0.20 m/s.
    x = X + (LAND - X - sweep / 2) * ramp(t, 1.60, 0.78)
    x += sweep * ramp(t, RELEASE * STEP + 0.055 - duration / 2, duration)
    knots = t[::4]
    waypoints = path(np.column_stack((x, z, pitch))[::4])
    arm = np.column_stack([np.interp(t, knots, q) for q in waypoints.T])
    gap = 0.039 - 0.016 * (ramp(t, 0.12, 0.40) - ramp(t, RELEASE * STEP, 0.10))
    return np.column_stack((arm, gap, gap)).astype(np.float32)


def initial_state(q, op):
    q[:, :9] = op[0]
    return q


def surfaces(rows):
    fingers = rows.copy()
    fingers[:, 2] = BASE[2]
    table = rows.copy()
    table[:, :2] = BASE[:2]
    return (("rubber1", fingers), ("rubber2", fingers), ("landing", table))


def reset(model, data, rows):
    data.reset(model)
    op = commands()
    q = initial_state(demo.host(data.dof_pos).copy(), op)
    if isinstance(data, mx.SceneData):
        data.set_dof_pos(q, model)
    else:
        data.set_dof_pos(q)
    if not isinstance(data, mx.SceneData):
        shape = np.shape(demo.host(model.get_geom("rubber1").get_friction_override(data)))
        if shape != rows.shape:
            raise RuntimeError(
                "This GPU build only overrides sliding friction. Use a GPU build supporting "
                "(batch, 3) friction overrides or omit --gpu to run all three channels on CPU."
            )
    for name, material in surfaces(rows):
        geom = model.get_geom(name)
        geom.set_friction_override(data, material)
        np.testing.assert_allclose(demo.host(geom.get_friction_override(data)), material)
    demo.forward(model, data)
    return np.repeat(op[:, None, :], len(rows), axis=1)


def simulate(model, data, rows):
    ctl = reset(model, data, rows)
    history = [demo.host(data.dof_pos).copy()]
    for ctrl in ctl[1:]:
        demo.drive(model, data, ctrl, STRIDE)
        history.append(demo.host(data.dof_pos).copy())
    return np.array(history)


def reading(q, release=None, landed=None):
    height = (q[..., -5] - Z) * 1000
    # For this planar motion the pinch axis is Y. Compare ball and hand
    # in the same frame, freezing the relative angle when opening begins.
    held = q if release is None else release
    ball = 2 * np.arctan2(held[..., -3], held[..., -1])
    wrist = held[..., 1] - held[..., 3] - held[..., 5]
    angle = np.abs(np.degrees(ball - wrist))
    distance = 0 if landed is None else (q[..., -7] - landed[..., -7]) * 1000
    return np.stack(np.broadcast_arrays(height, angle, distance), axis=-1)


def metrics(states):
    return np.concatenate(
        (
            reading(states[:RELEASE]),
            reading(states[RELEASE:ROLL_START], states[RELEASE]),
            reading(states[ROLL_START:], states[RELEASE], states[ROLL_START]),
        )
    )


def check(model, data):
    rows = materials()
    np.testing.assert_array_equal(rows[:3] != rows[3], np.eye(3, dtype=bool))
    states = simulate(model, data, rows)
    if not np.isfinite(states).all() or states.shape[-1] != 16 or commands().shape[1] != 9:
        raise ValueError("Expected seven arm joints, two fingers and a free sphere")
    tracks = metrics(states)
    for name, trace in zip(TRIALS, tracks.transpose(1, 0, 2), strict=True):
        print(name, "peak", trace.max(axis=0), "final", trace[-1], flush=True)
    slide, spin, roll, stable = tracks.transpose(1, 0, 2)
    if not (slide[:, 0].max() > 20 and abs(slide[160, 0]) < 2 and (tracks[160, 1:, 0] > 130).all()):
        raise ValueError("Missing slip contrast")
    if not (spin[:, 1].max() > 25 and abs(stable[:, 1]).max() < 2 and abs(roll[:, 1]).max() < 2):
        raise ValueError("Missing in-hand spin contrast")
    if not (roll[:, 2].max() > 40 and abs(stable[:, 2]).max() < 1):
        raise ValueError("Missing rolling contrast on landing")
    # All held balls travel forward before touching the pad. The two
    # rolling trials must start with the same pose and release speed.
    speed = (states[RELEASE, 1:, -7] - states[RELEASE - 1, 1:, -7]) / STEP
    if not np.all((speed > 0.1) & (speed < 0.3)):
        raise ValueError("Expected forward motion at release")
    np.testing.assert_allclose(states[ROLL_START, 1:, -7], LAND, atol=0.005)
    np.testing.assert_allclose(states[ROLL_START, 1:, -5], Z, atol=0.002)
    np.testing.assert_allclose(states[: RELEASE + 1, 2], states[: RELEASE + 1, 3], atol=1e-5)
    for i in (2, 3):
        q = states[ROLL_START:, i]
        theta = Rotation.from_quat(q[:, -4:]).as_rotvec()[:, 1]
        error = (q[:, -7] - q[0, -7]) - R * (theta - theta[0])
        peak = np.max(np.abs(error))
        print(TRIALS[i], "peak rolling residual (mm)", peak * 1000)
        if peak > 0.0005:
            raise ValueError("Excess landing slip")
    return tracks


def show(model, data, tracks, args):
    from motrixsim.render import RenderApp, RenderSettings

    if __package__:
        from ._grasp_view import Dashboard, Stage
    else:
        from _grasp_view import Dashboard, Stage

    panel = Dashboard(tracks, STEP, BASE, LOW)
    stage = Stage()
    step = 0
    release = landed = None
    controls = None
    last_plot = -1
    with RenderApp(blueprint=panel.blueprint) as render:
        render.launch(stage.model, render_settings=RenderSettings.performance())

        def draw(trial, elapsed, restart):
            nonlocal step, controls, release, landed, last_plot
            if restart:
                print("Panda: sliding, spinning and rolling", flush=True)
                controls = reset(model, data, materials())
                panel.reset()
                step = 0
                release = landed = None
                last_plot = -1
            stop = round(np.clip((elapsed - 0.44) / STEP, 0, COUNT))
            if not restart and stop == step:
                return
            while step < stop:
                step += 1
                demo.drive(model, data, controls[step], STRIDE)
                if step == RELEASE:
                    release = demo.host(data.dof_pos).copy()
                if step == ROLL_START:
                    landed = demo.host(data.dof_pos).copy()
            q = demo.host(data.dof_pos)
            stage.update(q)
            if args.record or elapsed - last_plot >= 1 / 24 or step == COUNT:
                values = reading(q, release, landed)
                panel.update(render, step * STEP, np.diag(values[:3]))
                last_plot = elapsed
                if step == COUNT:
                    np.testing.assert_allclose(values, tracks[-1], atol=0.2)

        demo.play(render, args, 1, 6, 50, draw, lambda **kw: render.sync(stage.data, **kw))


def main():
    args = demo.options(__doc__)
    with demo.simulation(build(False), 4, args.gpu) as (model, data):
        tracks = check(model, data)
        if not args.headless:
            show(model, data, tracks, args)


if __name__ == "__main__":
    main()
