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
"""Parallel GPU SDF collision demo: 128 randomized four-stage meshing gear trains (512 gears)."""

import argparse
import math
import time
from pathlib import Path

import numpy as np
import warp as wp

from motrixsim import run
from motrixsim.gpu import SceneData, load_model
from motrixsim.render import RenderApp, RenderSettings

ASSET_PATH = Path(__file__).resolve().parents[1] / "assets" / "sdf" / "gear_sdf" / "M2_Z20_train.xml"


@wp.kernel
def randomize_drive_targets(
    ctrls: wp.array2d(dtype=float),
    speed_scale: float,
    direction: float,
    seed: int,
):
    world = wp.tid()
    rng = wp.rand_init(seed, world)
    sign = direction if wp.randf(rng) < 0.5 else -direction
    # Independent per-world angular velocity target in [0.45, 1.25] * speed_scale.
    magnitude = speed_scale * (0.45 + 0.80 * wp.randf(rng))
    ctrls[world, 0] = sign * magnitude


def parse_args():
    parser = argparse.ArgumentParser(description="GPU parallel 4-stage SDF gear train demo")
    parser.add_argument("--num-worlds", type=int, default=128, help="Number of parallel environments (default: 128)")
    parser.add_argument("--speed", type=float, default=3.5, help="Base angular velocity scale in rad/s (default: 3.5)")
    parser.add_argument("--seed", type=int, default=42, help="Random seed for per-world targets (default: 42)")
    parser.add_argument("--headless", action="store_true", help="Run without render window and print benchmark stats")
    parser.add_argument("--steps", type=int, default=200, help="Number of steps in headless mode (default: 200)")
    return parser.parse_args()


def build_grid_offsets(num_worlds: int):
    # Pick a clean rectangular grid (e.g. 16 x 8 for 128 worlds).
    rows = max(1, int(math.sqrt(num_worlds * 0.5)))
    cols = math.ceil(num_worlds / rows)
    spacing_x = 18.0
    spacing_y = 6.5
    offsets = []
    for idx in range(num_worlds):
        r = idx // cols
        c = idx % cols
        x = (c - 0.5 * (cols - 1)) * spacing_x
        y = (r - 0.5 * (rows - 1)) * spacing_y
        offsets.append([x, y, 0.0])
    return offsets


def run_headless(model, data, num_worlds: int, speed: float, seed: int, steps: int):
    wp.launch(randomize_drive_targets, dim=num_worlds, inputs=[data.actuator_ctrls, speed, 1.0, seed])
    for _ in range(30):
        model.step(data)
    wp.synchronize()

    t0 = time.perf_counter()
    for _ in range(steps):
        model.step(data)
    wp.synchronize()
    elapsed = time.perf_counter() - t0
    ms_per_step = elapsed * 1000.0 / steps
    env_steps_per_sec = num_worlds * steps / elapsed
    qvel = data.dof_vel.numpy()
    print(
        f"[GPU SDF Gear Train] {num_worlds} randomized worlds ({num_worlds * 4} gears, {num_worlds * 3} SDF pairs): "
        f"{ms_per_step:.3f} ms/step | {env_steps_per_sec:,.0f} env-steps/s"
    )
    print(f"  World 0 gear angular velocities (rad/s): {np.round(qvel[0], 3)}")
    print(f"  World 1 gear angular velocities (rad/s): {np.round(qvel[min(1, num_worlds - 1)], 3)}")


def main():
    args = parse_args()
    num_worlds = args.num_worlds
    offsets = build_grid_offsets(num_worlds)

    model = load_model(str(ASSET_PATH))
    data = SceneData(model, batch=(num_worlds,))
    model.capture_step(data)

    if args.headless:
        run_headless(model, data, num_worlds, args.speed, args.seed, args.steps)
        return

    with RenderApp() as render:
        render.launch(
            model,
            batch=num_worlds,
            render_offset=offsets,
            render_settings=RenderSettings.performance(),
        )

        direction = 1.0
        speed = args.speed
        seed = args.seed
        wp.launch(randomize_drive_targets, dim=num_worlds, inputs=[data.actuator_ctrls, speed, direction, seed])

        print(f"Running {num_worlds} randomized 4-stage SDF gear trains ({num_worlds * 4} gears total).")
        print("Press 'r' to reset all worlds")
        print("Press 'a' to re-randomize drive speeds and directions")
        print("Press 'space' to reverse rotation direction")
        print("Press 'up' / 'down' to increase / decrease drive speed")

        def physics_step():
            model.step(data)

        def render_step():
            nonlocal direction, speed, seed
            render.sync(data)
            inp = render.input
            if inp.is_key_just_pressed("r"):
                data.reset(model)
            if inp.is_key_just_pressed("a"):
                seed += 1
                wp.launch(
                    randomize_drive_targets,
                    dim=num_worlds,
                    inputs=[data.actuator_ctrls, speed, direction, seed],
                )
            if inp.is_key_just_pressed("space"):
                direction = -direction
                wp.launch(
                    randomize_drive_targets,
                    dim=num_worlds,
                    inputs=[data.actuator_ctrls, speed, direction, seed],
                )
            if inp.is_key_just_pressed("up"):
                speed = min(20.0, speed + 2.0)
                wp.launch(
                    randomize_drive_targets,
                    dim=num_worlds,
                    inputs=[data.actuator_ctrls, speed, direction, seed],
                )
            if inp.is_key_just_pressed("down"):
                speed = max(1.0, speed - 2.0)
                wp.launch(
                    randomize_drive_targets,
                    dim=num_worlds,
                    inputs=[data.actuator_ctrls, speed, direction, seed],
                )

        run.render_loop(
            1.0 / 60.0,
            60.0,
            physics_step,
            render_step,
        )


if __name__ == "__main__":
    main()
