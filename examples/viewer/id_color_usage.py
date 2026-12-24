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

import numpy as np

from motrixsim import SceneData, msd, step
from motrixsim.render import RenderApp, RenderSettings


def check_geometry(geom):
    index = geom.index
    name = geom.name
    shape = geom.shape
    print(f"geom index :{index}, name :{name}, shape : {shape}")


def capture_id_image(render, data):
    task = render.get_camera(0).capture()
    render.sync(data, wait=True)
    image = task.take_image()
    assert image is not None
    return np.array(image.pixels, copy=True)


def wait_for_stable_id_image(render, data):
    # The renderer may return an empty frame right after launch; wait for two
    # identical non-empty frames before checking frame-to-frame stability.
    previous = capture_id_image(render, data)
    for _ in range(10):
        current = capture_id_image(render, data)
        if np.any(current) and np.array_equal(previous, current):
            return current
        previous = current
    raise RuntimeError("renderer did not produce a stable ID image with visible geometry")


def main():

    # Create render window for visualization
    with RenderApp(headless=True) as render:
        # The scene description file
        path = "examples/assets/batch_world_render.xml"
        # Load the scene world and configure the camera before building the immutable model
        world = msd.from_file(path)
        scene_cam = world.hierarchy.cameras[0]
        # tag: camera render target
        scene_cam.render_target = msd.RenderTarget.Image
        scene_cam.resolution = [64, 64]
        # endtag

        # tag: segmentation camera
        scene_cam.segmentation = msd.Segmentation.Id
        # endtag

        model = world.build()
        # Keep RGB screen-space effects enabled to verify they do not affect ID output.
        settings = RenderSettings.quality()
        settings.enable_ssao = True
        settings.enable_ssgi = True
        render.launch(model, render_settings=settings)
        data = SceneData(model)

        for _ in range(100):
            step(model, data)
            render.sync(data)

        # Compare consecutive frames while the scene state stays unchanged. RGB
        # post-processing must not cause ID flicker.
        first_frame = wait_for_stable_id_image(render, data)
        frames = [first_frame] + [capture_id_image(render, data) for _ in range(4)]
        for frame in frames[1:]:
            assert np.array_equal(first_frame, frame), "ID image changed between frames of a static scene"
        print("id frames stable across 5 consecutive captures")

        linear_pixels = frames[0]
        print(f"image shape : {linear_pixels.shape}")
        print(f"image data count :{linear_pixels.size}")

        floor_id = int(linear_pixels[60][2])
        bar_id = int(linear_pixels[43][32])
        cube_id = int(linear_pixels[60][32])

        print(f"floor_id is {floor_id}, bar_id is {bar_id}, cube_id is {cube_id}, ")

        # 0 is the background; every geom is rendered as id = geom_index + 1.
        unique_ids = set(np.unique(linear_pixels).tolist())
        valid_ids = {0} | {geom.index + 1 for geom in model.geoms}
        assert unique_ids <= valid_ids, f"unexpected ids: {sorted(unique_ids - valid_ids)}"
        assert 0 in unique_ids, "background id 0 is missing"

        # geom_index = rendered id - 1
        floor_geom = model.geoms[floor_id - 1]
        assert floor_geom.name == "floor"
        print(f"floor_id : {floor_id}, geom :")
        check_geometry(floor_geom)

        bar_geom = model.geoms[bar_id - 1]
        assert bar_geom.name == "bar"
        print(f"bar_id : {bar_id}, geom :")
        check_geometry(bar_geom)

        cube_geom = model.geoms[cube_id - 1]
        assert cube_geom.name == "cube_A"
        print(f"cube_id : {cube_id}, geom :")
        check_geometry(cube_geom)


if __name__ == "__main__":
    main()
