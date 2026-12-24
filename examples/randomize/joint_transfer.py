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

"""Move a fixed load through 90 degrees with a UR5e.

Compare the reference trajectory with less damping, higher armature
and greater joint friction loss. Press N to advance to the next trial.
"""

import numpy as np

from motrixsim import ui

if __package__:
    from . import _arm_demo as demo
    from ._transfer_scene import DT, GOAL, JOINT, build
else:
    import _arm_demo as demo
    from _transfer_scene import DT, GOAL, JOINT, build

# Damping [N m s/rad], added inertia [kg m²], dry friction [N m].
TRIALS = [
    ("Reference transfer", "Move the load from blue to green.", (18, 0.1, 0)),
    ("Lower damping", "The arm oscillates past the target.", (3, 0.1, 0)),
    ("Higher armature", "The arm starts slowly, then overshoots.", (18, 7, 0)),
    ("Higher friction loss", "The load stops short of the target.", (18, 0.1, 13)),
]
STEP = 0.02
COUNT = 200
DURATION = STEP * COUNT
SUBSTEPS = round(STEP / DT)
TIMES = np.arange(COUNT + 1) * STEP
U = np.minimum(1, TIMES / 0.95)
COMMAND = GOAL * U**2 * (3 - 2 * U)


def start(model, data, index):
    data.reset(model)
    joint = model.get_joint(JOINT)
    damping, inertia, friction = TRIALS[index][2]
    joint.set_damping_override(data, damping)
    joint.set_armature_override(data, inertia)
    joint.set_frictionloss_override(data, friction)
    actual = [
        joint.get_damping_override(data),
        joint.get_armature_override(data),
        joint.get_frictionloss_override(data),
    ]
    np.testing.assert_allclose([demo.host(v).item() for v in actual], TRIALS[index][2])
    demo.forward(model, data)


def advance(model, data, trace, step, stop):
    for i in range(step + 1, stop + 1):
        demo.drive(model, data, np.array([[COMMAND[i]]], dtype=np.float32), SUBSTEPS)
        trace[i] = np.rad2deg(demo.host(data.dof_pos)[0, 0])


def error_mm(model, data, target):
    xy = demo.host(model.get_geom("workpiece").get_pose(data))[0, :2]
    return float(1000 * np.linalg.norm(xy - target))


def measure(model, data, target):
    traces = []
    for i, (label, _, _) in enumerate(TRIALS):
        start(model, data, i)
        trace = np.zeros(COUNT + 1)
        advance(model, data, trace, 0, COUNT)
        error = error_mm(model, data, target)
        np.testing.assert_allclose(
            error, 2000 * np.linalg.norm(target) * abs(np.sin(np.deg2rad(trace[-1] - 90) / 2)), atol=0.02
        )
        print(f"{label}: 0.8s={trace[40]:.2f} deg, peak={trace.max():.2f} deg, 4s={trace[-1]:.2f} deg / {error:.2f} mm")
        traces.append(trace)
    base, low, heavy, loss = traces
    if not (abs(base[-1] - 90) < 0.05 and low.max() > base.max() + 10 and heavy[40] < base[40] - 10 and loss[-1] < 85):
        raise RuntimeError("Expected transfer responses not observed")
    return traces


class Dashboard:
    def __init__(self, reference):
        from matplotlib.backends.backend_agg import FigureCanvasAgg
        from matplotlib.figure import Figure

        self.image = ui.Image(title="UR5e   /   Joint dynamics", toolbar=False)
        self.blueprint = ui.Vertical(
            [ui.Viewport(camera=ui.CameraRef.system(), toolbar=False), self.image], shares=[64, 36]
        )
        fig = Figure(figsize=(16, 3.1), dpi=100, facecolor="#101b2b")
        self.canvas = FigureCanvasAgg(fig)
        self.texture = None

        def text(x, y, s, size, color="#dbe9ff", **kw):
            return fig.text(x, y, s, color=color, fontsize=size, va="center", **kw)

        self.title = text(0.028, 0.845, "", 21, "#ffffff", weight="bold")
        self.note = text(0.028, 0.665, "", 14, "#b6cbe1")
        self.settings = text(0.028, 0.494, "", 13, "#7fceff")
        text(0.028, 0.31, "Base angle", 13, "#abbfd6")
        text(0.191, 0.31, "Position error", 13, "#abbfd6")
        self.angle = text(0.028, 0.147, "", 25, "#ffbc56", animated=True)
        self.distance = text(0.191, 0.147, "", 25, "#61e1bd", animated=True)
        axis = fig.add_axes([0.39, 0.17, 0.585, 0.6], facecolor="none")
        axis.set(xlim=(0, DURATION), ylim=(-3, 120))
        axis.set_xticks(range(5), [f"{s} s" for s in range(5)])
        axis.set_yticks([0, 30, 60, 90, 120], [f"{s}°" for s in range(0, 121, 30)])
        axis.tick_params(colors="#afc1d9", length=0, labelsize=12, pad=7)
        axis.spines[:].set_visible(False)
        axis.grid(color="#28394d")
        axis.axhline(90, color="#60dcb1", lw=1.5, linestyle="--")
        axis.plot(TIMES, reference, color="#82b9f1", lw=2.2)
        (self.line,) = axis.plot([], [], animated=True, color="#ffbc56", lw=3, marker="o", markevery=[-1])
        self.axis = axis
        text(0.39, 0.91, "●  Angle", 14, "#ffbc56")
        text(0.5, 0.91, "●  Reference", 14, "#82b9f1")
        text(0.61, 0.91, "--  Target 90°", 14, "#60dcb1")
        text(0.975, 0.91, "UR5e   /   1 kg   /   MotrixSim", 13, "#a1b7d1", ha="right")

    def reset(self, i):
        name, note, (b, a, f) = TRIALS[i]
        self.title.set_text(f"0{i + 1}    {name}")
        self.note.set_text(note)
        self.settings.set_text(f"b = {b} N·m·s/rad    J = {a} kg·m²    f = {f} N·m")
        self.canvas.draw()
        self.bg = self.canvas.copy_from_bbox(self.canvas.figure.bbox)

    def show(self, render, trace, k, error):
        self.canvas.restore_region(self.bg)
        self.angle.set_text(f"{trace[k]:.1f}°")
        self.distance.set_text(f"{error:.1f} mm")
        self.line.set_data(TIMES[: k + 1], trace[: k + 1])
        self.axis.draw_artist(self.line)
        for text in [self.angle, self.distance]:
            self.canvas.figure.draw_artist(text)
        demo.update_texture(render, self)


def show(model, data, target, reference, args):
    if args.gpu:
        from motrixsim.gpu.render import RenderApp, RenderSettings
    else:
        from motrixsim.render import RenderApp, RenderSettings
    panel = Dashboard(reference)
    trace = np.zeros(COUNT + 1)
    step = 0
    with RenderApp(blueprint=panel.blueprint) as render:
        render.launch(model, render_settings=RenderSettings.performance())
        render.system_camera.set_view([0, -0.26, 0.18], 2.33, -39, 90)

        def draw(trial, elapsed, restart):
            nonlocal step
            if restart:
                start(model, data, trial)
                panel.reset(trial)
                print(TRIALS[trial][0], flush=True)
                step = 0
            stop = round(min(DURATION, max(0, elapsed - 0.48)) / STEP)
            if restart or stop > step:
                advance(model, data, trace, step, stop)
                step = stop
                panel.show(render, trace, step, error_mm(model, data, target))

        demo.play(render, args, len(TRIALS), 5, 25, draw, lambda **kw: render.sync(data, **kw))


def main():
    args = demo.options(__doc__)
    xml, radius = build()
    target = radius / np.sqrt(2) * np.array([1, -1])
    with demo.simulation(xml, 1, args.gpu) as (model, data):
        traces = measure(model, data, target)
        if not args.headless:
            show(model, data, target, traces[0], args)


if __name__ == "__main__":
    main()
