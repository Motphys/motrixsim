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

"""CPU/GPU data access and real-time playback shared by the two arm comparisons."""

import argparse
import time
from contextlib import contextmanager
from pathlib import Path

import numpy as np

import motrixsim as mx


def options(description):
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument("--gpu", action="store_true", help="Run physics on the GPU (requires CUDA).")
    group = parser.add_mutually_exclusive_group()
    group.add_argument(
        "--headless", action="store_true", help="Run the comparisons and check the results without a window."
    )
    group.add_argument("--record", type=Path, help="Save one cycle of native window frames in a new directory.")
    args = parser.parse_args()
    if args.record:
        args.record = args.record.resolve()
        args.record.mkdir(parents=True)
    return args


@contextmanager
def simulation(xml, count, use_gpu):
    if use_gpu:
        from motrixsim import gpu

        model = gpu.load_mjcf_str(xml)
        data = gpu.SceneData(model, count)
        try:
            yield model, data
        finally:
            data.close()
    else:
        model = mx.load_mjcf_str(xml)
        yield model, mx.SceneData(model, batch=(count,))


def host(values):
    return values if isinstance(values, np.ndarray) else values.numpy()


def forward(model, data):
    model.forward_kinematic(data)
    if not isinstance(data, mx.SceneData):
        model.compute_high_level_data(data)


def drive(model, data, controls, steps):
    if isinstance(data, mx.SceneData):
        data.actuator_ctrls = controls
    else:
        data.set_actuator_ctrls(controls)
    model.step_n(data, steps, post_kinematics=True)


def update_texture(render, panel):
    pixels = np.asarray(panel.canvas.buffer_rgba())
    if panel.texture is None:
        panel.texture = render.create_texture(pixels)
        panel.image.set_image(panel.texture)
    else:
        panel.texture.pixels = pixels


def play(render, args, trials, seconds, fps, draw, sync):
    """Advance the same simulation by wall time or by fixed recording intervals."""
    trial = 0
    while not render.is_closed:
        paused = False
        elapsed = 0
        previous = time.perf_counter()
        frame = 0
        while not render.is_closed and elapsed < seconds:
            now = time.perf_counter()
            if not args.record:
                if render.input.is_key_just_pressed("space"):
                    paused = not paused
                if render.input.is_key_just_pressed("r"):
                    break
                if trials > 1 and render.input.is_key_just_pressed("n"):
                    trial = (trial + 1) % trials
                    break
                if not paused and frame:
                    elapsed += min(0.12, now - previous)
            previous = now
            if not paused or not frame:
                draw(trial, elapsed, frame == 0)
            if args.record and frame == 0 and trial == 0:
                # Wait for meshes, cameras and the panel texture before the first capture.
                for _ in range(20):
                    if render.is_closed:
                        return
                    sync(wait=True)
            sync()
            if args.record:
                task = render.system_camera.capture()
                while task.state == "pending" and not render.is_closed:
                    sync(wait=True)
                if render.is_closed:
                    return
                index = trial * round(seconds * fps) + frame
                task.take_image().save_to_disk(str(args.record / f"{index:04d}.png"))
                elapsed = (frame + 1) / fps
            else:
                time.sleep(max(0, 1 / 60 - (time.perf_counter() - now)))
            frame += 1
        else:
            trial = (trial + 1) % trials
            if args.record and trial == 0:
                return
