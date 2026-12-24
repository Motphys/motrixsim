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

"""Compare scalar or Green-strain tensor relaxation in synchronized toast drops.

Run from the repository root with a compatible GPU build.
    uv run --extra gpu python examples/gpu/mpm_scalar_relaxation.py
    uv run --extra gpu python examples/gpu/mpm_scalar_relaxation.py --headless --output /tmp/toast-drop.json
    uv run --extra gpu python examples/gpu/mpm_scalar_relaxation.py --height 0 --duration 2
    uv run --extra gpu python examples/gpu/mpm_scalar_relaxation.py --branch scalar

Defaults show pure FC, scalar volume relaxation and tensor SLS at E=30 kPa,
with 8 material points per grid cell. Both branches share bulk ratio 64 and
time 0.3 ms; tensor SLS adds shear ratio 64 and time 0.3 ms.
The first loaf uses pure Fixed Corotated. The remaining loaves pair --ratios
with --relaxation-times. All runs share geometry, mass, elastic parameters,
initial height and contact. Simulation traces are computed before playback.
"""

import argparse
import json
from dataclasses import dataclass
from pathlib import Path
from time import perf_counter

import _mpm_toast as toast
import numpy as np
import warp as wp
from _mpm_points import add_material_points

from motrixsim import load_mjcf_str, msd, ui
from motrixsim.gpu.build import _ExperimentalBuildInputs
from motrixsim.gpu.mpm import (
    MPM_STATUS_FAILURE_MASK,
    FixedCorotatedParameters,
    ScalarVolumetricRelaxation,
    TensorSLSBranch,
)
from motrixsim.gpu.render import Color, RenderApp
from motrixsim.gpu.simulator import SceneData, SceneModel

_DIMENSIONS = np.array(toast.DIMENSIONS)
_COLORS = ((0.25, 0.6, 1.0), (1.0, 0.65, 0.15), (0.25, 0.8, 0.45), (0.85, 0.4, 0.85))
_COLOR_NAMES = ("Blue", "Orange", "Green", "Purple")


@dataclass
class DropTrace:
    """Recorded physical positions and metrics for one independent drop."""

    result: dict
    frames: np.ndarray


def _branch(args, ratio, relaxation_time, shear_ratio, shear_time):
    if args.branch == "scalar":
        return ScalarVolumetricRelaxation(ratio, relaxation_time) if ratio > 0.0 else None
    if ratio == 0.0 and shear_ratio == 0.0:
        return None
    mu = args.youngs_modulus / (2.0 * (1.0 + args.poisson_ratio))
    bulk = args.youngs_modulus / (3.0 * (1.0 - 2.0 * args.poisson_ratio))
    return TensorSLSBranch(shear_ratio * mu, ratio * bulk, shear_time, relaxation_time)


def _build(args, ratio, relaxation_time, shear_ratio=0.0, shear_time=0.03):
    points = toast.sample_points(args.spacing, args.particles_per_cell)
    world = msd.from_str(
        f'<mujoco><option timestep="{args.timestep}" gravity="0 0 -9.81"/>'
        f'<worldbody><geom type="plane" size="2 2 0.02" friction="{toast.FRICTION_COEFFICIENT} 0.005 0.0001"/>'
        "</worldbody></mujoco>"
    )
    world.mpm_options = msd.MpmBuildOptions(
        msd.MpmSimulationDomain((-0.2, -0.2, -0.05), (0.2, 0.2, args.height + 0.4)), args.spacing
    )
    add_material_points(
        world,
        "toast",
        points,
        density=toast.DENSITY,
        volume=toast.VOLUME / len(points),
        constitutive=msd.ConstitutiveModel.fixed_corotated(args.youngs_modulus, args.poisson_ratio),
        friction=toast.FRICTION_COEFFICIENT,
        priority=1,
    )
    branch = _branch(args, ratio, relaxation_time, shear_ratio, shear_time)
    if branch is None:
        model = SceneModel.from_world(world)
    else:
        model = SceneModel._from_cmodel_experimental(
            world.build(), _ExperimentalBuildInputs(viscoelastic={"toast": branch})
        )
    data = SceneData(model, batch=1)
    points[:, 2] += args.height
    data.low.domains["particle"].position.assign(points[None])
    model.capture_step(data)
    return model, data


def _check_status(data, time):
    mpm = data.low.domains.get("mpm")
    status = mpm.status.numpy()
    contact = mpm.contact_status.numpy()
    outside = mpm.out_of_grid_status.numpy()
    if np.any(status & MPM_STATUS_FAILURE_MASK) or np.any(contact) or np.any(outside):
        raise RuntimeError(f"drop failed at {time:.4f}s: material={status}, contact={contact}, outside={outside}")
    return int(np.bitwise_or.reduce(status.ravel()))


def _branch_observables(state, deformation, jacobian):
    if state is None:
        return 0.0, 0.0
    history = state.history.numpy()[0]
    coefficients = state.compiled.branch.coefficients
    if history.dtype.names is None:
        density = 0.5 * coefficients.bulk_stiffness * (jacobian - 1.0 - history) ** 2
        return float(history.mean()), float(density.mean() * toast.VOLUME)
    # Reference-frame symmetric traceless history uses five independent components.
    shear_history = np.zeros_like(deformation)
    shear_history[:, 0, 0] = history["xx"]
    shear_history[:, 1, 1] = history["yy"]
    shear_history[:, 2, 2] = -history["xx"] - history["yy"]
    for name, i, j in (("xy", 0, 1), ("xz", 0, 2), ("yz", 1, 2)):
        shear_history[:, i, j] = history[name]
        shear_history[:, j, i] = history[name]
    green = 0.5 * (deformation.swapaxes(1, 2) @ deformation - np.eye(3))
    deviatoric = green - np.trace(green, axis1=1, axis2=2)[:, None, None] / 3.0 * np.eye(3)
    density = coefficients.shear_stiffness * np.sum((deviatoric - shear_history) ** 2, axis=(1, 2))
    density += 0.5 * coefficients.bulk_stiffness * (jacobian - 1.0 - history["volume"]) ** 2
    return float(history["volume"].mean()), float(density.mean() * toast.VOLUME)


def _sample(data, time, velocities):
    mpm = data.low.domains.get("mpm")
    positions = data.low.domains["particle"].position.numpy()[0]
    deformation = mpm.deformation_gradient.numpy()[0]
    jacobian = np.linalg.det(deformation)
    if not all(np.isfinite(values).all() for values in (positions, velocities, deformation)):
        raise RuntimeError(f"nonfinite particle state at {time:.4f}s")
    history_mean, branch_energy = _branch_observables(mpm.material_states[0], deformation, jacobian)
    sample = {
        "time": time,
        "center_of_mass": positions.mean(axis=0).tolist(),
        "mean_velocity": velocities.mean(axis=0).tolist(),
        "particle_span_z": float(np.ptp(positions[:, 2])),
        "particle_spans": np.ptp(positions, axis=0).tolist(),
        "particle_min_z": float(positions[:, 2].min()),
        "jacobian_min": float(jacobian.min()),
        "jacobian_mean": float(jacobian.mean()),
        "history_mean": history_mean,
        "branch_energy": branch_energy,
        "contact_count": int(mpm.contact_counts.numpy().sum()),
        "material_status": int(np.bitwise_or.reduce(mpm.status.numpy().ravel())),
    }
    return sample, positions


def _run(args, ratio, relaxation_time, shear_ratio=0.0, shear_time=0.03):
    model, data = _build(args, ratio, relaxation_time, shear_ratio, shear_time)
    group = model.low.mpm.execution_groups[0]
    initial = _sample(data, 0.0, data.low.domains["particle"].velocity.numpy()[0])
    samples, frames = [initial[0]], [initial[1]]
    contact_time = None
    upward_speed = 0.0
    material_status = 0
    sample_stride = max(1, round(args.sample_interval / args.timestep))
    steps = round(args.duration / args.timestep)
    start = perf_counter()
    for step in range(1, steps + 1):
        model.step(data)
        time = step * args.timestep
        material_status |= _check_status(data, time)
        velocities = data.low.domains["particle"].velocity.numpy()[0]
        if not np.isfinite(velocities).all():
            raise RuntimeError(f"nonfinite velocity at {time:.4f}s")
        if contact_time is None and np.any(data.low.domains.get("mpm").contact_counts.numpy()):
            contact_time = time
        if contact_time is not None:
            upward_speed = max(upward_speed, float(velocities[:, 2].mean()))
        if step % sample_stride == 0 or step == steps:
            sample, positions = _sample(data, time, velocities)
            samples.append(sample)
            frames.append(positions)
    rebound_energy = 0.5 * toast.MASS * upward_speed**2
    initial_spans = np.asarray(samples[0]["particle_spans"])
    potential_energy = toast.MASS * 9.81 * args.height
    after_contact = [sample for sample in samples if contact_time is not None and sample["time"] >= contact_time]
    result = {
        "branch": args.branch if data.low.domains.get("mpm").material_states[0] is not None else "none",
        "relaxation_ratio": ratio,
        "relaxation_time": relaxation_time if ratio > 0.0 else None,
        "shear_ratio": shear_ratio if args.branch == "tensor" else 0.0,
        "shear_relaxation_time": shear_time if args.branch == "tensor" and shear_ratio > 0.0 else None,
        "branch_state_bytes": (
            data.low.domains.get("mpm").material_states[0].workspace_bytes
            if data.low.domains.get("mpm").material_states[0] is not None
            else 0
        ),
        "youngs_modulus": args.youngs_modulus,
        "poisson_ratio": args.poisson_ratio,
        "dimensions": _DIMENSIONS.tolist(),
        "mass": toast.MASS,
        "density": toast.DENSITY,
        "grid_spacing": args.spacing,
        "scene_timestep": args.timestep,
        "substeps": group.fixed_substep_count,
        "particles": model.low.mpm.particle_count,
        "particles_per_cell": args.particles_per_cell,
        "mpm_workspace_bytes": data.low.domains.get("mpm").workspace_bytes,
        "compiled_friction_mu": model.low.mpm_contact_response_plan.entries[0].friction_mu,
        "material_status": material_status,
        "device": wp.get_device().name,
        "mean_step_seconds_with_readback": (perf_counter() - start) / steps,
        "drop_clearance": args.height,
        "initial_particle_spans": initial_spans.tolist(),
        "drop_potential_energy": potential_energy,
        "first_contact_time": contact_time,
        "max_upward_com_speed_after_contact": upward_speed,
        "max_upward_com_kinetic_energy": rebound_energy,
        "upward_com_energy_fraction": rebound_energy / potential_energy if potential_energy > 0 else None,
        "min_sampled_height_ratio": min(sample["particle_span_z"] for sample in samples) / initial_spans[2],
        "final_span_ratios": (np.asarray(samples[-1]["particle_spans"]) / initial_spans).tolist(),
        "final_height_change_mm": (samples[-1]["particle_span_z"] - initial_spans[2]) * 1000,
        "max_sampled_bottom_after_contact": max((sample["particle_min_z"] for sample in after_contact), default=None),
        "samples": samples,
    }
    print(json.dumps({key: value for key, value in result.items() if key != "samples"}), flush=True)
    return DropTrace(result, np.asarray(frames))


class DropPlayback:
    """Synchronized replay and comparison panel for precomputed drops."""

    def __init__(self, traces, args):
        self.traces = traces
        self.args = args
        self.time = 0.0
        self.paused = False
        self.speed = 0.25
        self.last_clock = perf_counter()
        self.times = np.array([s["time"] for s in traces[0].result["samples"]])
        self.frame = 0
        self.metrics_frame = None
        self.renderer = None
        points = toast.sample_points(args.spacing, args.particles_per_cell)
        self.surface = np.any((points == points.min(axis=0)) | (points == points.max(axis=0)), axis=1)

    def restart(self):
        self.time = 0.0
        self.last_clock = perf_counter()

    def build_metrics(self):
        with ui.Column():
            ui.Text(f"Time: {self.times[self.frame]:.3f} s")
            for index, trace in enumerate(self.traces):
                result = trace.result
                sample = result["samples"][self.frame]
                with ui.Section(f"{index + 1}. {_COLOR_NAMES[index % len(_COLORS)]} / left to right"):
                    ratio, tau = result["relaxation_ratio"], result["relaxation_time"]
                    if result["branch"] == "none":
                        ui.Text("Fixed Corotated")
                    elif result["branch"] == "scalar":
                        ui.Text(f"FC + scalar: ratio={ratio:g}, tau={tau:g} s")
                    else:
                        ui.Text(f"FC + tensor: bulk ratio={ratio:g}, tau={tau} s")
                        ui.Text(f"Shear ratio={result['shear_ratio']:g}, tau={result['shear_relaxation_time']} s")
                    ui.Text(f"COM z={sample['center_of_mass'][2]:.3f} m; vz={sample['mean_velocity'][2]:+.2f} m/s")
                    ui.Text(
                        f"Mean J={sample['jacobian_mean']:.3f}; branch stored energy={sample['branch_energy']:.3f} J"
                    )
                    ui.Text(
                        f"Min H/H0={result['min_sampled_height_ratio']:.3f}; "
                        f"final H/H0={result['final_span_ratios'][2]:.3f}"
                    )
                    ui.Text(f"Final height change: {result['final_height_change_mm']:+.2f} mm (point span)")
                    ui.Text(f"Peak upward COM speed: {result['max_upward_com_speed_after_contact']:.2f} m/s")
                    fraction = result["upward_com_energy_fraction"]
                    fraction_text = f"{fraction:.1%} of mgh" if fraction is not None else "resting scene"
                    ui.Text(
                        f"Peak upward COM energy: {result['max_upward_com_kinetic_energy']:.3f} J ({fraction_text})"
                    )
                    ui.Text(f"Substeps: {result['substeps']}; friction: {result['compiled_friction_mu']:.2f}")

    def build_ui(self):
        with ui.View(title="Drop comparison") as panel:
            with ui.Column():
                ui.Text(f"Same height: {self.args.height:g} m; mass: 450 g; E={self.args.youngs_modulus / 1000:g} kPa")
                ui.Text("Peak metrics cover the full recorded run. COM energy measures vertical rebound.")
                with ui.Row():
                    ui.Button("Replay", on_click=self.restart)
                    ui.Checkbox("Pause", on_change=lambda value: setattr(self, "paused", value))
                ui.Select(
                    "Playback speed",
                    options=["0.1", "0.25", "0.5", "1"],
                    value="0.25",
                    on_change=lambda value: setattr(self, "speed", float(value)),
                )
                with ui.ScrollArea(max_height=520):
                    self.metrics_frame = ui.Frame(build_fn=self.build_metrics)
        title = "Toast resting check" if self.args.height == 0 else "Same-height toast drops"
        viewport = ui.Viewport(camera=ui.CameraRef.system(), title=title)
        return ui.Horizontal([viewport, panel], shares=[0.72, 0.28])

    def draw(self):
        now = perf_counter()
        if not self.paused:
            self.time = min(self.times[-1], self.time + min(now - self.last_clock, 0.1) * self.speed)
        self.last_clock = now
        frame = max(0, int(np.searchsorted(self.times, self.time, side="right")) - 1)
        if frame != self.frame:
            self.frame = frame
            self.renderer.rebuild(self.metrics_frame)
        for index, trace in enumerate(self.traces):
            offset = np.array([(index - (len(self.traces) - 1) / 2) * 0.4, 0.0, 0.0])
            color = Color.rgb(*_COLORS[index % len(_COLORS)])
            radius = self.args.spacing * 0.55 / (2 if self.args.particles_per_cell == 8 else 1)
            for position in trace.frames[self.frame, self.surface] + offset:
                self.renderer.gizmos.draw_sphere(radius, position, color=color)
            self.renderer.gizmos.draw_line(
                offset + [-0.14, 0.0, self.args.height],
                offset + [0.14, 0.0, self.args.height],
                color=color,
            )


def _show(traces, args):
    playback = DropPlayback(traces, args)
    renderer = RenderApp(blueprint=playback.build_ui())
    playback.renderer = renderer
    boards = "".join(
        f'<geom type="box" size="0.18 0.15 0.0125" '
        f'pos="{(index - (len(traces) - 1) / 2) * 0.4} 0 -0.0125" rgba="0.5 0.3 0.15 1"/>'
        for index in range(len(traces))
    )
    render_model = SceneModel.from_cmodel(
        load_mjcf_str(
            '<mujoco><option timestep="0.0166666667" gravity="0 0 0"/><worldbody>'
            f'<light pos="0 -1 3" dir="0 0 -1"/>{boards}</worldbody></mujoco>'
        )
    )
    render_data = SceneData(render_model, batch=1)
    renderer.launch(render_model)
    renderer.system_camera.set_view(
        lookat=(0.0, 0.0, (args.height + _DIMENSIONS[2]) / 2),
        distance=max(1.3, len(traces) * 0.5, args.height * 2.5),
        elevation=-12.0,
        azimuth=90.0,
    )
    playback.last_clock = perf_counter()

    def render_step(_loop_index, _n_step):
        playback.draw()
        return render_data

    renderer.render_loop(render_step)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--branch", choices=("both", "scalar", "tensor"), default="both")
    parser.add_argument("--ratios", type=float, nargs="+", default=[toast.RELAXATION_RATIO])
    parser.add_argument("--relaxation-times", type=float, nargs="+", default=[toast.RELAXATION_TIME])
    parser.add_argument(
        "--shear-ratios", type=float, nargs="+", help="Tensor shear modulus / base mu; defaults to ratios."
    )
    parser.add_argument(
        "--shear-relaxation-times", type=float, nargs="+", help="Tensor shear times; defaults to bulk times."
    )
    parser.add_argument("--youngs-modulus", type=float, default=toast.YOUNGS_MODULUS)
    parser.add_argument("--poisson-ratio", type=float, default=toast.POISSON_RATIO)
    parser.add_argument(
        "--height", type=float, default=0.5, help="Bottom clearance in meters; 0 checks resting height."
    )
    parser.add_argument("--spacing", type=float, default=toast.GRID_SPACING)
    parser.add_argument(
        "--particles-per-cell",
        type=int,
        choices=(1, 8),
        default=toast.PARTICLES_PER_CELL,
        help="Target material-point density.",
    )
    parser.add_argument("--timestep", type=float, default=toast.SCENE_TIMESTEP)
    parser.add_argument("--duration", type=float, default=1.2)
    parser.add_argument("--sample-interval", type=float, default=0.01)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    for name in ("spacing", "timestep", "duration", "sample_interval"):
        if not np.isfinite(getattr(args, name)) or getattr(args, name) <= 0.0:
            parser.error(f"{name} must be finite and positive")
    if not np.isfinite(args.height) or args.height < 0.0:
        parser.error("height must be finite and nonnegative")
    if args.duration < args.timestep:
        parser.error("duration must cover at least one timestep")
    if len(args.ratios) != len(args.relaxation_times):
        parser.error("--ratios and --relaxation-times must have equal lengths")
    FixedCorotatedParameters(args.youngs_modulus, args.poisson_ratio)
    shear_ratios = args.shear_ratios if args.shear_ratios is not None else args.ratios
    shear_times = args.shear_relaxation_times if args.shear_relaxation_times is not None else args.relaxation_times
    if args.branch == "scalar" and (args.shear_ratios is not None or args.shear_relaxation_times is not None):
        parser.error("shear options require --branch tensor or both")
    if len(shear_ratios) != len(args.ratios) or len(shear_times) != len(args.ratios):
        parser.error("tensor shear options must have one value per branch case")
    kinds = ("scalar", "tensor") if args.branch == "both" else (args.branch,)
    configurations = []
    for kind in kinds:
        case_args = argparse.Namespace(**vars(args))
        case_args.branch = kind
        if not configurations:
            configurations.append((case_args, 0.0, 0.03, 0.0, 0.03))
        for ratio, tau, shear_ratio, shear_time in zip(
            args.ratios, args.relaxation_times, shear_ratios, shear_times, strict=True
        ):
            ScalarVolumetricRelaxation(ratio, tau)
            _branch(case_args, ratio, tau, shear_ratio, shear_time)
            configurations.append((case_args, ratio, tau, shear_ratio, shear_time))
    traces = [_run(*configuration) for configuration in configurations]
    if args.output is not None:
        args.output.write_text(json.dumps([trace.result for trace in traces], indent=2) + "\n")
    if not args.headless:
        _show(traces, args)


if __name__ == "__main__":
    main()
