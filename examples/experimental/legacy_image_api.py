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

"""Compatibility gate for the pre-refactor image API.

The rendering refactor renamed ``create_image`` to ``create_texture`` and
``get_texture_image`` to ``get_texture``, and made an ``Image`` a pixel container that
has to be uploaded with ``Image.to_texture(app)``. Old call sites keep working through
deprecated aliases; this example exercises every legacy entry point and asserts that it
still behaves like the current API, so a regression fails here loudly instead of
disappearing into user code.

Checked here:

- ``create_image(pixels)`` returns the same ``Texture`` content as ``create_texture`` and warns.
- ``get_texture_image(name)`` returns the same texture as ``get_texture`` and warns.
- ``create_image_widget(image=...)`` still accepts the legacy keyword.
- ``ImageWidget.image`` still reads back the bound texture and warns.
- A texture made through the legacy entry point binds to ``ui.Image`` / ``ImageWidget``.

It also pins the deliberate strictness of the current signatures: the current
``texture=`` parameter (and the positional slot) only accepts a ``Texture``. A captured
``render.Image`` is pixel data and must be converted first; the deprecated ``image=``
keyword is the only path that accepts both, converting an ``Image`` for you.
"""

import warnings

import numpy as np

import motrixsim as mx
from motrixsim import ui
from motrixsim.render import Layout, RenderApp, Texture

TEX_W, TEX_H = 32, 32

SCENE_MJCF = f"""
<mujoco>
  <asset>
    <material name="screen_mat" texture="screen_tex"/>
    <texture name="screen_tex" type="2d" builtin="dynamic" width="{TEX_W}" height="{TEX_H}"/>
  </asset>
  <worldbody>
    <light pos="0 0 5" directional="true"/>
    <geom type="plane" size="5 5 0.1"/>
    <geom type="box" size="0.5 0.4 0.005" pos="0 0 0.3"
          material="screen_mat" contype="0" conaffinity="0"/>
  </worldbody>
</mujoco>
"""


def call_expecting_deprecation(fn, *args, **kwargs):
    """Call a legacy entry point and return its result plus the DeprecationWarnings it raised."""
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        result = fn(*args, **kwargs)
    messages = [str(item.message) for item in caught if issubclass(item.category, DeprecationWarning)]
    return result, messages


def expect_type_error(label, fn):
    """The current signatures are strongly typed: pixel Images must go through the image= keyword."""
    try:
        fn()
    except TypeError:
        return
    raise AssertionError(f"{label}: expected a TypeError, the current signature accepted a pixel Image")


def main():
    pixels = (np.arange(TEX_H * TEX_W * 3, dtype=np.uint8) % 251).reshape(TEX_H, TEX_W, 3)

    scene = mx.msd.from_str(SCENE_MJCF)
    model = scene.build()

    with ui.View(title="Legacy image API") as compat_panel:
        with ui.Column():
            slot = ui.Image(width=160, height=120)
    blueprint = ui.Tabs([ui.Viewport(camera=ui.CameraRef.system(), title="Scene"), compat_panel])

    with RenderApp(blueprint=blueprint) as render:
        missing = [name for name in ("create_image", "get_texture_image") if not hasattr(render, name)]
        if missing:
            raise SystemExit(
                f"this SDK build has no legacy image aliases ({', '.join(missing)}); "
                "run it against a build that keeps create_image/get_texture_image, e.g. >= 1.0.1.dev140172"
            )

        render.launch(model)
        data = mx.SceneData(model)

        # 1. create_image is the deprecated spelling of create_texture.
        legacy_tex, legacy_warnings = call_expecting_deprecation(render.create_image, pixels)
        current_tex = render.create_texture(pixels)
        assert isinstance(legacy_tex, Texture), f"create_image returned {type(legacy_tex)!r}"
        assert isinstance(current_tex, Texture), f"create_texture returned {type(current_tex)!r}"
        np.testing.assert_array_equal(np.asarray(legacy_tex.pixels), pixels)
        np.testing.assert_array_equal(
            np.asarray(legacy_tex.pixels), np.asarray(current_tex.pixels), err_msg="legacy and current uploads differ"
        )

        # 2. get_texture_image is the deprecated spelling of get_texture.
        legacy_scene_tex, scene_warnings = call_expecting_deprecation(render.get_texture_image, "screen_tex")
        current_scene_tex = render.get_texture("screen_tex")
        assert isinstance(legacy_scene_tex, Texture), f"get_texture_image returned {type(legacy_scene_tex)!r}"
        np.testing.assert_array_equal(
            np.asarray(legacy_scene_tex.pixels),
            np.asarray(current_scene_tex.pixels),
            err_msg="legacy and current texture lookups differ",
        )

        # 3. The legacy widget keyword still binds a texture, and the current keyword works on it.
        widget, widget_warnings = call_expecting_deprecation(
            render.widgets.create_image_widget,
            image=legacy_tex,
            layout=Layout(left=10, top=10, width=160, height=120),
            target_camera=model.cameras.system_camera,
        )
        widget.update(texture=current_tex, layout=Layout(left=180, top=10, width=160, height=120))

        # 4. Contract: the current signatures stay strongly typed, image= is the only bridge.
        pixel_image = legacy_tex.download()  # Image = pixel data only, not a texture
        slot.set_image(current_tex)  # current signature, Texture

        expect_type_error("ui.Image.set_image(<Image>)", lambda: slot.set_image(pixel_image))
        expect_type_error("ui.Image.set_image(texture=<Image>)", lambda: slot.set_image(texture=pixel_image))
        expect_type_error("create_image_widget(<Image>)", lambda: render.widgets.create_image_widget(pixel_image))
        expect_type_error(
            "create_image_widget(texture=<Image>)",
            lambda: render.widgets.create_image_widget(texture=pixel_image),
        )
        expect_type_error("ImageWidget.update(texture=<Image>)", lambda: widget.update(texture=pixel_image))

        # The deprecated keywords accept a pixel Image and convert it for you, and every one of
        # them reports its deprecation.
        _, set_warnings = call_expecting_deprecation(slot.set_image, image=pixel_image)
        _, update_warnings = call_expecting_deprecation(widget.update, image=pixel_image)

        # ImageWidget.image is kept as a deprecated read-only alias of ImageWidget.texture.
        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter("always")
            legacy_attr = widget.image
        legacy_attr_warnings = [str(item.message) for item in caught if issubclass(item.category, DeprecationWarning)]
        assert legacy_attr is widget.texture, "ImageWidget.image no longer resolves to ImageWidget.texture"

        messages = legacy_warnings + scene_warnings + widget_warnings + set_warnings + update_warnings
        assert legacy_warnings, "create_image no longer reports its deprecation"
        assert scene_warnings, "get_texture_image no longer reports its deprecation"
        assert widget_warnings, "create_image_widget(image=...) no longer reports its deprecation"
        assert set_warnings, "ui.Image.set_image(image=...) no longer reports its deprecation"
        assert update_warnings, "ImageWidget.update(image=...) no longer reports its deprecation"
        assert legacy_attr_warnings, "ImageWidget.image no longer reports its deprecation"
        messages += legacy_attr_warnings
        for message in messages:
            print(f"  deprecation: {message}", flush=True)
        print(
            "Legacy image API OK: create_image / get_texture_image / create_image_widget(image=) / "
            "set_image(image=) still behave like the current API.",
            flush=True,
        )
        print(
            "Contract pinned: texture= and the positional slot stay Texture-only; "
            "a pixel Image is rejected with TypeError unless it goes through image=.",
            flush=True,
        )
        print("Close the window to exit.", flush=True)

        while True:
            mx.step(model, data)
            render.sync(data)


if __name__ == "__main__":
    main()
