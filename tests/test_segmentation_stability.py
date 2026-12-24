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

from pathlib import Path

import numpy as np
from PIL import Image as PILImage

from motrixsim import SceneData, msd, step
from motrixsim.render import RenderApp, RenderSettings

ASSET_PATH = Path(__file__).resolve().parents[1] / "examples" / "assets" / "batch_world_render.xml"
RESOLUTION = [64, 64]
FRAME_COUNT = 5
HIGH_ID_OFFSCREEN_GEOMS = 260


def quality_settings(*, ssao: bool = True, ssgi: bool = True) -> RenderSettings:
    settings = RenderSettings.quality()
    settings.enable_ssao = ssao
    settings.enable_ssgi = ssgi
    return settings


def high_id_world():
    offscreen = "\n".join(
        f'<geom name="off_{i}" type="box" size="0.01 0.01 0.01" pos="{50 + i * 0.01} 0 0" contype="0" conaffinity="0"/>'
        for i in range(HIGH_ID_OFFSCREEN_GEOMS)
    )
    xml = f"""<mujoco>
  <worldbody>
    <camera name="cam" pos="0 -4 3" xyaxes="1 0 0 0 0.2 0.8" resolution="64 64"/>
    {offscreen}
    <geom name="target" type="box" size="0.5 0.5 0.5" pos="0 0 0.5" rgba="1 0 0 1"/>
  </worldbody>
</mujoco>"""
    return msd.from_str(xml, file_path="high_id.xml")


def capture_frames(*, segmentation, settings=None, depth_only=False, frames=FRAME_COUNT, world_factory=None):
    settings = quality_settings() if settings is None else settings
    world_factory = world_factory or (lambda: msd.from_file(str(ASSET_PATH)))
    with RenderApp(headless=True) as render:
        world = world_factory()
        camera = world.hierarchy.cameras[0]
        camera.render_target = msd.RenderTarget.Image
        camera.resolution = RESOLUTION
        camera.depth_only = depth_only
        camera.segmentation = segmentation
        model = world.build()
        render.launch(model, render_settings=settings)
        data = SceneData(model)
        for _ in range(100):
            step(model, data)
            render.sync(data)

        def capture():
            task = render.get_camera(0).capture()
            render.sync(data, wait=True)
            image = task.take_image()
            assert image is not None
            return image

        # Wait until the renderer produces a fully rendered stable frame. The
        # first captures after launch can be empty, depending on startup timing.
        previous = np.array(capture().pixels, copy=True)
        for _ in range(30):
            first_image = capture()
            current = np.array(first_image.pixels, copy=True)
            if np.any(current) and np.array_equal(previous, current):
                break
            previous = current
        else:
            raise AssertionError("renderer did not produce a stable non-empty frame")

        images = [np.array(first_image.pixels, copy=True)]
        images.extend(np.array(capture().pixels, copy=True) for _ in range(frames - 1))
        return model, images, first_image


def test_id_frames_are_stable_with_rgb_post_processing():
    model, images, _ = capture_frames(segmentation=msd.Segmentation.Id)
    first = images[0]
    assert first.shape == (RESOLUTION[1], RESOLUTION[0])
    assert first.dtype == np.uint32
    for frame in images[1:]:
        np.testing.assert_array_equal(first, frame)

    ids = set(np.unique(first).tolist())
    assert ids <= {0} | {geom.index + 1 for geom in model.geoms}
    assert 0 in ids


def test_id_output_ignores_rgb_screen_space_settings():
    _, on, _ = capture_frames(segmentation=msd.Segmentation.Id, settings=quality_settings(ssao=True, ssgi=True))
    _, off, _ = capture_frames(segmentation=msd.Segmentation.Id, settings=quality_settings(ssao=False, ssgi=False))
    np.testing.assert_array_equal(on[0], off[0])


def test_colorful_frames_are_stable_with_rgb_post_processing():
    _, images, image = capture_frames(segmentation=msd.Segmentation.Colorful)
    assert image.format == "rgb8"
    for frame in images[1:]:
        np.testing.assert_array_equal(images[0], frame)


def test_depth_only_takes_precedence_over_segmentation():
    _, images, image = capture_frames(segmentation=msd.Segmentation.Id, depth_only=True)
    assert image.format == "r32float"
    assert images[0].shape == (RESOLUTION[1], RESOLUTION[0])
    assert images[0].dtype == np.float32


def test_id_above_255_is_exact_and_stable(tmp_path):
    model, images, image = capture_frames(segmentation=msd.Segmentation.Id, world_factory=high_id_world)
    target_id = next(geom.index for geom in model.geoms if geom.name == "target") + 1
    assert target_id > 255

    first = images[0]
    assert image.format == "r32uint"
    assert first.dtype == np.uint32
    assert first.shape == (RESOLUTION[1], RESOLUTION[0])
    assert int(first.max()) == target_id
    assert (first == target_id).any()
    assert (first == 0).any()
    for frame in images[1:]:
        np.testing.assert_array_equal(first, frame)

    # Raw ID data stays exact; the PNG written by save_to_disk() is only an
    # 8-bit visualisation and clamps IDs above 255.
    raw_path = tmp_path / "id_map.npy"
    np.save(raw_path, first)
    np.testing.assert_array_equal(np.load(raw_path), first)

    png_path = tmp_path / "id_preview.png"
    image.save_to_disk(str(png_path))
    preview = np.array(PILImage.open(png_path))
    if preview.ndim == 3:
        preview = preview[..., 0]
    assert preview.dtype == np.uint8
    assert np.all(preview[first == target_id] == 255)
    assert np.all(preview[first == 0] == 0)
