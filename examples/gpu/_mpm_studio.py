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

"""GPU skinning and native PBR rendering shared by the two MPM studios."""

from __future__ import annotations

import math
import time
from pathlib import Path

import numpy as np
import warp as wp

from motrixsim import msd, ui
from motrixsim.gpu import SceneData
from motrixsim.gpu.mpm.surface.bind import bind_gpu
from motrixsim.gpu.mpm.surface.skin import skin_kernel
from motrixsim.gpu.render import DeformableGeometryGroup, RenderApp

ASSETS = Path(__file__).resolve().parents[1] / "assets" / "mpm"
FPS = 60
_WIDTH, _HEIGHT = 1920, 1080


class MlsSkin:
    """Bind once in rest space. Evaluate only when the viewer needs a new surface."""

    _NEIGHBORS = 16

    def __init__(self, vertices: np.ndarray, particles: np.ndarray, radius: float):
        self.vertices = wp.array(vertices, dtype=wp.vec3)
        self.rest = wp.array(particles, dtype=wp.vec3)
        self.indices, self.weights = bind_gpu(vertices, particles, K=self._NEIGHBORS, radius=radius, chunk=32)
        self.particle_sides = wp.zeros(len(particles), dtype=wp.int32)
        self.sides = wp.zeros(len(vertices), dtype=wp.int32)
        self.positions = wp.empty(len(vertices), dtype=wp.vec3)

    def evaluate(self, data: SceneData) -> np.ndarray:
        domains = data.low.domains
        wp.launch(
            skin_kernel,
            dim=len(self.vertices),
            inputs=[
                self.positions,
                self.vertices,
                self.indices,
                self.weights,
                domains["particle"].position[0],
                self.rest,
                domains["mpm"].deformation_gradient[0],
                self.particle_sides,
                self.sides,
                self.sides,
                0,
                len(self.vertices),
                self._NEIGHBORS,
            ],
        )
        return self.positions.numpy()


def unit(vectors: np.ndarray) -> np.ndarray:
    return vectors / np.maximum(1.0e-9, np.linalg.norm(vectors, axis=-1, keepdims=True))


def textures(*names: str) -> str:
    return "".join(
        f'<texture type="2d" name="{name}-{role}" colorspace="{space}" file="{name}-{role}.jpg"/>'
        for name in names
        for role, space in (("rgb", "sRGB"), ("orm", "linear"), ("normal", "linear"))
    )


def material(
    name: str,
    reflectance: float,
    texture: str | None = None,
    color: str = "1 1 1",
    roughness: float = 1.0,
    metallic: float = 1.0,
) -> str:
    source = texture or name
    return f"""<material name="{name}" rgba="{color} 1" reflectance="{reflectance}"
                  roughness="{roughness}" metallic="{metallic}">
      <layer texture="{source}-rgb" role="rgb"/>
      <layer texture="{source}-orm" role="orm"/>
      <layer texture="{source}-normal" role="normal"/>
    </material>"""


def setup_camera(world, window: bool, fovy: float, near: float, far: float) -> None:
    camera = world.system_camera
    camera.render_target = msd.RenderTarget.Window if window else msd.RenderTarget.Image
    camera.resolution = [_WIDTH, _HEIGHT]
    camera.znear, camera.zfar, camera.fovy = near, far, fovy


def setup_surfaces(world, vertex_count, materials, counts) -> list[DeformableGeometryGroup]:
    config = msd.DeformableRenderConfig()
    config.vertex_capacity = vertex_count
    groups, surfaces = [], []
    offset = 0
    for name, count in zip(materials, counts, strict=True):
        surface = msd.DeformableSurfaceSpec()
        surface.name = surface.material = name
        surfaces.append(surface)
        groups.append(DeformableGeometryGroup(name, offset, count))
        offset += count
    config.index_capacity = offset
    config.surfaces = surfaces
    world.visual.deformable_render = config
    return groups


def camera_frames(demo, track: np.ndarray, dt: float):
    """Bracket each exposure with two live physics states, reusing them during slow motion."""
    previous = -1
    for seconds, *view in track:
        tick = seconds / dt
        lower = int(tick)
        if lower != previous:
            demo.step(lower - demo.step_index)
            before = demo.snapshot()
            if lower < demo.total_steps:
                demo.step()
                after = demo.snapshot()
            else:
                after = before
            previous = lower
        yield view, before, after, np.float32(tick - lower)


def set_view(camera, stage, view) -> None:
    x, y, z, width, elevation, azimuth = view
    distance = stage.scale * width * _HEIGHT / (2 * _WIDTH * math.tan(math.radians(stage.fovy / 2)))
    camera.set_view(lookat=stage.scale * np.array([x, y, z]), distance=distance, elevation=-elevation, azimuth=azimuth)


def show(demo, stage, track: np.ndarray, dt: float) -> None:
    """Keep physics at its fixed timestep and pace the camera at the film frame rate."""
    viewport = ui.Viewport(camera=ui.CameraRef.system(), toolbar=False)
    with RenderApp(blueprint=viewport) as renderer:
        stage.launch(renderer)
        first = True
        while True:
            start = time.monotonic()
            for view, before, after, fraction in camera_frames(demo, track, dt):
                if renderer.is_closed:
                    return
                set_view(renderer.system_camera, stage, view)
                stage.draw(renderer, before, after, fraction)
                if first:
                    # Hold the first pose while the renderer compiles shaders and prefilters the HDR environment.
                    for _ in range(45):
                        renderer.sync(None, wait=True)
                    first = False
                remaining = start + 1 / FPS - time.monotonic()
                if remaining > 0:
                    time.sleep(remaining)
                start = time.monotonic()
            demo.reset()
