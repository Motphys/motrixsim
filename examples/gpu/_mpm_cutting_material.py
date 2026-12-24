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

"""Shared material options and headless diagnostics for cutting examples."""

import argparse
import json
from pathlib import Path
from time import perf_counter

import numpy as np
import warp as wp
from _mpm_toast import (
    DENSITY,
    DIMENSIONS,
    FRICTION_COEFFICIENT,
    GRID_SPACING,
    PARTICLES_PER_CELL,
    POISSON_RATIO,
    RELAXATION_RATIO,
    RELAXATION_TIME,
    YOUNGS_MODULUS,
)

from motrixsim.gpu.mpm import (
    TensorSLSBranch,
)


def parse_material_options():
    parser = argparse.ArgumentParser(description="MLS-MPM cutting with tensor SLS relaxation")
    material = parser.add_mutually_exclusive_group()
    material.add_argument(
        "--relaxation-ratio",
        type=float,
        default=RELAXATION_RATIO,
        help=f"Added bulk stiffness / FC bulk modulus (default: {RELAXATION_RATIO:g})",
    )
    material.add_argument("--pure-fc", dest="relaxation_ratio", action="store_const", const=None, help="Use pure FC")
    parser.add_argument(
        "--relaxation-time", type=float, default=RELAXATION_TIME, help="Bulk relaxation time in seconds"
    )
    parser.add_argument(
        "--shear-ratio", type=float, help="Added shear stiffness / FC shear modulus; defaults to bulk ratio"
    )
    parser.add_argument(
        "--shear-relaxation-time", type=float, help="Shear relaxation time in seconds; defaults to bulk time"
    )
    parser.add_argument("--headless-steps", type=int, default=0)
    parser.add_argument("--playback-speed", type=float, default=0.25, help="Simulation seconds per display second")
    parser.add_argument("--output", type=Path)
    options = parser.parse_args()
    if options.headless_steps < 0:
        parser.error("--headless-steps must be nonnegative")
    if not np.isfinite(options.playback_speed) or options.playback_speed <= 0:
        parser.error("--playback-speed must be finite and positive")
    if options.output is not None and options.headless_steps == 0:
        parser.error("--output requires --headless-steps")
    if options.relaxation_ratio is None:
        if options.shear_ratio is not None or options.shear_relaxation_time is not None:
            parser.error("--pure-fc cannot be combined with shear relaxation options")
    else:
        if options.shear_ratio is None:
            options.shear_ratio = options.relaxation_ratio
        if options.shear_relaxation_time is None:
            options.shear_relaxation_time = options.relaxation_time
    return options


def cutting_branch(ratio, relaxation_time, *, shear_ratio=None, shear_relaxation_time=None):
    if ratio is None:
        return None
    shear_ratio = ratio if shear_ratio is None else shear_ratio
    shear_relaxation_time = relaxation_time if shear_relaxation_time is None else shear_relaxation_time
    shear = YOUNGS_MODULUS / (2.0 * (1.0 + POISSON_RATIO))
    bulk = YOUNGS_MODULUS / (3.0 * (1.0 - 2.0 * POISSON_RATIO))
    return TensorSLSBranch(shear_ratio * shear, ratio * bulk, shear_relaxation_time, relaxation_time)


def _distribution(values):
    if values.size == 0:
        return None
    return dict(zip(("min", "p01", "median", "p99", "max"), np.quantile(values, [0, 0.01, 0.5, 0.99, 1]).tolist()))


def run_headless(demo, options, timestep):
    records = []
    started = perf_counter()
    for step in range(options.headless_steps):
        demo.step()
        data = demo.data
        statuses = [
            data.status.numpy(),
            data.out_of_grid_status.numpy(),
            data.contact_status.numpy(),
            demo.cutting.cutting_data.cut_status.numpy(),
        ]
        if any(array.any() for array in statuses):
            raise RuntimeError(f"cutting diagnostic at step {step + 1}: {[a.tolist() for a in statuses]}")
        if (step + 1) % 10 and step + 1 != options.headless_steps:
            continue
        F = data.deformation_gradient.numpy()[0]
        J = np.linalg.det(F)
        sides = demo.cutting.cutting_data.p_side.numpy()[0]
        material = data.material_states[0]
        history = None if material is None else material.history.numpy()[0]
        records.append(
            {
                "step": step + 1,
                "J": _distribution(J),
                "cut_J": _distribution(J[sides != 0]),
                "uncut_J": _distribution(J[sides == 0]),
                "q": None if history is None else _distribution(history["volume"]),
                "Qs": None
                if history is None
                else {name: _distribution(history[name]) for name in ("xx", "yy", "xy", "xz", "yz")},
                "side_counts": {str(int(side)): int(np.count_nonzero(sides == side)) for side in np.unique(sides)},
            }
        )
    wp.synchronize_device(demo.data.device)
    elapsed = perf_counter() - started
    result = {
        "device": str(demo.data.device),
        "particles": demo.model.particle_count,
        "dimensions": list(DIMENSIONS),
        "mass": float(demo.model.mass.numpy().sum()),
        "density": DENSITY,
        "youngs_modulus": YOUNGS_MODULUS,
        "poisson_ratio": POISSON_RATIO,
        "friction": FRICTION_COEFFICIENT,
        "spacing": GRID_SPACING,
        "particles_per_cell": PARTICLES_PER_CELL,
        "worlds": demo.data.num_worlds,
        "steps": options.headless_steps,
        "timestep": timestep,
        "relaxation_ratio": options.relaxation_ratio,
        "relaxation_time": options.relaxation_time,
        "branch": "fc" if options.relaxation_ratio is None else "tensor_sls",
        "shear_ratio": options.shear_ratio,
        "shear_relaxation_time": options.shear_relaxation_time,
        "substeps": demo.model.execution_groups[0].fixed_substep_count,
        "substep_dt": demo.model.execution_groups[0].substep_dt,
        "history_bytes": sum(m.workspace_bytes for m in demo.data.material_states if m is not None),
        "wall_seconds_including_readback": elapsed,
        "records": records,
    }
    text = json.dumps(result, indent=2, allow_nan=False)
    if options.output is not None:
        options.output.write_text(text + "\n")
    print(text)
