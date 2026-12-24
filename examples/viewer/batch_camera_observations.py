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

"""Collect per-instance camera observations from a batched headless render.

Run from the repository root::

    uv run python examples/viewer/batch_camera_observations.py

The Franka Emika Panda arm from ``examples/assets/franka_emika_panda/scene.xml`` is launched as a
batch of worlds. Every world starts with a different ``joint1`` angle, and the following frames
keep updating the joint values on all seven arm joints per instance so the arm moves with varied
poses. The scene file has no scene camera, so the example adds one before building the model. Two
capture paths are shown:

* ``RenderCamera.capture()`` returns one CPU atlas image containing every instance's picture. The
  atlas is checked for non-zero pixels and saved as a PNG preview.
* ``RenderCamera.capture_buffer()`` returns the scene camera's GPU export buffer as a zero-copy
  tensor of shape ``(batch, 3, height, width)``. The buffer is requested once and then holds the
  latest rendered frame after each ``renderer.sync(...)``.

If PyTorch and a CUDA runtime are available, the tensor is handed over through DLPack and
per-instance statistics are printed for the following frames. Missing optional dependencies only
skip that consumer; the batch render and the CPU preview still run.
"""

import argparse
import math
import sys
from pathlib import Path

import numpy as np

import motrixsim as mx
from motrixsim.render import CaptureTask, Image, RenderApp

CAMERA_INDEX = 0
CAMERA_FOVY = 42.0
CAMERA_POSITION = np.array([1.6, 0.0, 1.05], dtype=np.float32)
# Quaternion (x, y, z, w) looking from CAMERA_POSITION toward (0.2, 0.0, 0.45).
CAMERA_ORIENTATION = np.array([0.38925593, 0.38925593, 0.5903218, 0.5903218], dtype=np.float32)
# 45 degrees downward, coming from the camera's front-right side.
LIGHT_DIRECTION = np.array([-0.5, -0.5, -0.70710678], dtype=np.float32)
JOINT_AMPLITUDE = 0.6
MAX_SYNC_ATTEMPTS = 32
DEFAULT_BATCH = 16
DEFAULT_RESOLUTION = 128
DEFAULT_WARMUP_FRAMES = 120
DEFAULT_FRAMES = 5
DEFAULT_SEED = 0
DEFAULT_OUTPUT = "shot/batch_camera_observations.png"
SCENE_PATH = "examples/assets/franka_emika_panda/scene.xml"
JOINT_NAME = "joint1"
ACTUATOR_NAME = "actuator1"
JOINT_MOTION_RANGES = {
    "joint1": ((0.20, 0.48), (0.06, 0.18)),
    "joint2": ((0.06, 0.15), (0.04, 0.10)),
    "joint3": ((0.15, 0.35), (0.05, 0.12)),
    "joint4": ((0.06, 0.15), (0.04, 0.10)),
    "joint5": ((0.15, 0.35), (0.05, 0.12)),
    "joint6": ((0.06, 0.15), (0.04, 0.10)),
    "joint7": ((0.20, 0.45), (0.05, 0.12)),
}
# Home configuration from the scene keyframe. The gripper target uses the actuator's 0..0.04 range.
HOME_QPOS = np.array([0.0, 0.0, 0.0, -1.57079, 0.0, 1.57079, -0.7853, 0.04, 0.04], dtype=np.float32)
HOME_CTRL = np.array([0.0, 0.0, 0.0, -1.57079, 0.0, 1.57079, -0.7853, 0.04], dtype=np.float32)


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Collect per-instance scene camera observations from a batched headless render."
    )
    parser.add_argument(
        "--batch",
        type=int,
        default=DEFAULT_BATCH,
        help=f"number of worlds; must be > 1 (default: {DEFAULT_BATCH})",
    )
    parser.add_argument(
        "--resolution",
        type=int,
        default=DEFAULT_RESOLUTION,
        help=f"square camera resolution in pixels (default: {DEFAULT_RESOLUTION})",
    )
    parser.add_argument(
        "--warmup-frames",
        type=int,
        default=DEFAULT_WARMUP_FRAMES,
        help=f"physics/render frames to wait before capturing (default: {DEFAULT_WARMUP_FRAMES})",
    )
    parser.add_argument(
        "--frames",
        type=int,
        default=DEFAULT_FRAMES,
        help=f"frames to step after the export buffer is ready (default: {DEFAULT_FRAMES})",
    )
    parser.add_argument(
        "--seed",
        type=int,
        default=DEFAULT_SEED,
        help=f"random seed for the joint motion (default: {DEFAULT_SEED})",
    )
    parser.add_argument(
        "--output",
        default=DEFAULT_OUTPUT,
        help=f"path of the CPU atlas preview PNG (default: {DEFAULT_OUTPUT})",
    )
    args = parser.parse_args(argv)
    if args.batch <= 1:
        parser.error("--batch must be greater than 1: a single-world launch has no export buffer")
    if args.resolution <= 0:
        parser.error("--resolution must be positive")
    if args.warmup_frames < 0:
        parser.error("--warmup-frames must be non-negative")
    if args.frames < 0:
        parser.error("--frames must be non-negative")
    if args.seed < 0:
        parser.error("--seed must be non-negative")
    return args


def sample_joint_motions(rng: np.random.Generator, batch: int) -> list[tuple[str, np.ndarray, np.ndarray, np.ndarray]]:
    """Sample an independent amplitude, frequency, and phase for each instance and joint."""
    motions = []
    for joint_name, (amplitude_range, frequency_range) in JOINT_MOTION_RANGES.items():
        amplitudes = rng.uniform(*amplitude_range, size=batch)
        frequencies = rng.uniform(*frequency_range, size=batch)
        phases = rng.uniform(0.0, 2.0 * np.pi, size=batch)
        motions.append((joint_name, amplitudes, frequencies, phases))
    return motions


def joint_home_positions(model: mx.SceneModel) -> dict[str, float]:
    return {
        joint_name: float(HOME_QPOS[model.get_joint(joint_name).dof_pos_index]) for joint_name in JOINT_MOTION_RANGES
    }


def joint_targets_for_frame(
    motions: list[tuple[str, np.ndarray, np.ndarray, np.ndarray]],
    home_positions: dict[str, float],
    frame: int,
) -> dict[str, np.ndarray]:
    return {
        joint_name: home_positions[joint_name] + amplitudes * np.sin(phases + frequencies * frame)
        for joint_name, amplitudes, frequencies, phases in motions
    }


def make_grid_offsets(batch: int) -> list[list[float]]:
    """Place the worlds on a grid for viewing; offsets do not change their physics coordinates."""
    grid = math.ceil(math.sqrt(batch))
    return [[float(i % grid) * 2.0, float(i // grid) * 2.0, 0.0] for i in range(batch)]


def wait_for_capture(renderer: RenderApp, data: mx.SceneData, task: CaptureTask) -> None:
    """Drive renderer syncs until the capture task is done or the attempt budget is exhausted."""
    for _ in range(MAX_SYNC_ATTEMPTS):
        renderer.sync(data, wait=True)
        if task.state == "done":
            return
        if task.state == "closed":
            raise RuntimeError("capture task was closed before it returned a result")
    raise RuntimeError(f"capture task did not finish after {MAX_SYNC_ATTEMPTS} syncs (state={task.state!r})")


def take_capture(renderer: RenderApp, data: mx.SceneData, task: CaptureTask) -> Image:
    """Wait for a capture task and return its image."""
    wait_for_capture(renderer, data, task)
    image = task.take_image()
    if image is None:
        raise RuntimeError(f"capture task returned no image (state={task.state!r})")
    return image


def set_arm_pose(
    data: mx.SceneData,
    model: mx.SceneModel,
    joint_index: int,
    actuator_index: int,
    joint_targets: np.ndarray,
) -> None:
    """Set one arm joint and its matching actuator target for every instance.

    ``data.dof_pos`` returns an array copy, so the positions are written back with
    ``set_dof_pos`` instead of being modified in place. Keeping the position actuator target equal
    to the configured joint value makes the arm hold the requested pose.
    """
    batch = joint_targets.size
    dof_pos = np.tile(HOME_QPOS, (batch, 1))
    dof_pos[:, joint_index] = joint_targets
    data.set_dof_pos(dof_pos, model)

    controls = np.tile(HOME_CTRL, (batch, 1))
    controls[:, actuator_index] = joint_targets
    data.actuator_ctrls = controls


def set_arm_joint_targets(
    data: mx.SceneData,
    model: mx.SceneModel,
    joint_targets: dict[str, np.ndarray],
) -> None:
    """Set multiple named arm joints and their matching actuator targets for every instance."""
    batch = next(iter(joint_targets.values())).size
    dof_pos = np.tile(HOME_QPOS, (batch, 1))
    controls = np.tile(HOME_CTRL, (batch, 1))
    for joint_name, targets in joint_targets.items():
        joint = model.get_joint(joint_name)
        actuator = model.get_actuator(f"actuator{joint_name.removeprefix('joint')}")
        dof_pos[:, joint.dof_pos_index] = targets
        controls[:, actuator.index] = targets
    data.set_dof_pos(dof_pos, model)
    data.set_dof_vel(np.zeros_like(data.dof_vel))
    data.actuator_ctrls = controls


def initialize_instance_poses(data: mx.SceneData, model: mx.SceneModel, batch: int) -> None:
    """Give every world a different robot pose before the first render."""
    joint_index = model.get_joint(JOINT_NAME).dof_pos_index
    actuator_index = model.get_actuator(ACTUATOR_NAME).index
    set_arm_pose(data, model, joint_index, actuator_index, JOINT_AMPLITUDE * np.linspace(-1.0, 1.0, batch))


def configure_scene(world: mx.msd.World, resolution: int) -> None:
    """Add the scene camera and set all scene lights to a 45-degree downward direction."""
    # The Panda scene has no scene camera, so add one before building the immutable model.
    world.hierarchy.cameras.append(
        mx.msd.Camera(
            name="batch_camera",
            position=CAMERA_POSITION.copy(),
            orientation=CAMERA_ORIENTATION.copy(),
            fovy=CAMERA_FOVY,
            resolution=[resolution, resolution],
            render_target=mx.msd.RenderTarget.Image,
        )
    )
    for light in world.hierarchy.lights:
        light.direction = LIGHT_DIRECTION.copy()


def try_torch_view(tensor):
    """Hand the export buffer to PyTorch through DLPack, if the optional dependencies exist."""
    try:
        import torch
    except Exception as error:
        print(f"optional DLPack/torch path skipped: cannot import torch ({error})")
        return None
    try:
        capsule = tensor.to_dlpack()
        images = torch.from_dlpack(capsule)
    except Exception as error:
        print(f"optional DLPack/torch path skipped: {error}")
        return None

    if list(images.shape) != list(tensor.shape):
        raise RuntimeError(f"torch view shape {list(images.shape)} does not match export shape {list(tensor.shape)}")
    print(f"torch view: shape={tuple(images.shape)} dtype={images.dtype} device={images.device}")
    return images


def format_values(values: list[float], limit: int = 8) -> str:
    shown = ", ".join(f"{value:.4f}" for value in values[:limit])
    suffix = f", ... ({len(values)} instances)" if len(values) > limit else ""
    return f"[{shown}{suffix}]"


def run_capture(renderer: RenderApp, data: mx.SceneData, model: mx.SceneModel, args: argparse.Namespace) -> None:
    camera = renderer.get_camera(CAMERA_INDEX)
    if camera is None:
        raise RuntimeError(f"scene camera {CAMERA_INDEX} is not available")
    joint_index = model.get_joint(JOINT_NAME).dof_pos_index
    rng = np.random.default_rng(args.seed)
    motions = sample_joint_motions(rng, args.batch)
    home_positions = joint_home_positions(model)

    # Let the render pipeline finish loading before capturing: an immediate capture can be black.
    for _ in range(args.warmup_frames):
        mx.step(model, data)
        renderer.sync(data, wait=True)
    print(f"{JOINT_NAME} positions: {format_values(data.dof_pos[:, joint_index].tolist())}")

    preview_task = camera.capture()
    preview = take_capture(renderer, data, preview_task)
    pixels = np.asarray(preview.pixels)
    if not np.any(pixels):
        raise RuntimeError("capture() returned an all-zero image; increase --warmup-frames")

    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    preview.save_to_disk(str(output))
    print(f"CPU atlas preview: shape={pixels.shape} format={preview.format!r} saved to {output}")

    # Request the export buffer once; this tensor is a zero-copy view of the latest frame.
    buffer_image = take_capture(renderer, data, camera.capture_buffer())
    if buffer_image.is_cpu:
        raise RuntimeError(
            "capture_buffer returned CPU pixels; the GPU export buffer is not available in this environment"
        )
    tensor = buffer_image.to_tensor()
    if tensor is None:
        raise RuntimeError("image.to_tensor() returned None: the image has no zero-copy tensor view")

    expected_shape = [args.batch, 3, args.resolution, args.resolution]
    if list(tensor.shape) != expected_shape:
        raise RuntimeError(f"unexpected tensor shape {list(tensor.shape)}, expected {expected_shape}")
    if tensor.dtype != "float32":
        raise RuntimeError(f"unexpected tensor dtype {tensor.dtype!r}, expected 'float32'")
    print(f"export buffer: shape={tensor.shape} dtype={tensor.dtype} device={tensor.device} stride={tensor.stride()}")

    torch_images = try_torch_view(tensor)

    # Update all arm joints every frame so the same buffer view shows the arm moving.
    for frame in range(args.frames):
        targets = joint_targets_for_frame(motions, home_positions, frame)
        set_arm_joint_targets(data, model, targets)
        mx.step(model, data)
        renderer.sync(data, wait=True)
        print(
            f"frame {frame}: updated {len(targets)} arm joints; "
            f"{JOINT_NAME} target = {format_values(targets[JOINT_NAME].tolist())}"
        )
        if torch_images is not None:
            means = torch_images.mean(dim=(1, 2, 3)).detach().cpu().tolist()
            print(f"frame {frame}: per-instance mean = {format_values(means)}")


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    batch = args.batch

    world = mx.msd.from_file(SCENE_PATH)
    configure_scene(world, args.resolution)
    model = world.build()

    data = mx.SceneData(model, batch=(batch,))
    initialize_instance_poses(data, model, batch)
    print(f"batch={batch} resolution={args.resolution}x{args.resolution} warmup={args.warmup_frames} seed={args.seed}")

    with RenderApp(headless=True) as renderer:
        renderer.launch(model, batch=batch, render_offset=make_grid_offsets(batch))
        try:
            run_capture(renderer, data, model, args)
        except RuntimeError as error:
            print(f"error: {error}", file=sys.stderr)
            return 1

    return 0


if __name__ == "__main__":
    sys.exit(main())
