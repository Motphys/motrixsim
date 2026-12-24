# 🖼️ ImageWidget

This guide uses the viewport camera API. Use an SDK build that provides `target_camera` and the viewport camera setters described in [Camera](camera.md#switching-a-viewport-camera).

`target_camera` selects the model camera on whose output the widget is composed. Pass `model.cameras.system_camera` for the system camera or `model.cameras["back"]` for a scene camera. Omitting it or passing `None` selects the system camera. This binding does not follow the active viewport: switching a viewport to another camera does not move the widget to that camera. `render.system_camera` is a runtime controller and cannot be passed as the target.

Call `render.launch(model)` before creating runtime widgets. When using a custom blueprint, include a `ui.Viewport` bound to the target camera to display its output.

## Overview

ImageWidget allows you to display custom images within the rendering window, which is very useful for visualizing sensor data, displaying debug information, creating custom UIs, and other scenarios.

### Key Features

-   **Custom Image Display**: Supports image data in numpy array format
-   **Flexible Layout**: Supports three layout formats: pixels, percentage, and auto
-   **Dynamic Updates**: Real-time updates of image content and layout properties

## Creating Images

Before using ImageWidget, you need to create a `Texture` object. Use `render.create_texture()` to create a texture from a numpy array; `render.create_image()` is its deprecated alias and behaves the same:

```python
import numpy as np

render.launch(model)

# Create a random RGB texture
pixels = np.random.randint(0, 256, (240, 320, 3), dtype=np.uint8)
texture = render.create_texture(pixels)
```

**Parameter Description**:

-   **pixels**: numpy array with shape `(height, width, 3)` and dtype `uint8`
-   **Return Value**: Returns a `Texture` object, owned by the creating `RenderApp`

**Image Format Requirements**:

-   **Color Space**: RGB format, each channel value range is 0-255
-   **Data Type**: Must be `np.uint8`
-   **Shape**: `(height, width, 3)`, where 3 represents the RGB three channels

```{note}
The image shape is (height, width, 3), not (width, height, 3). The first dimension is height (number of rows), and the second dimension is width (number of columns).
```

```{note}
`render.create_image()` is the deprecated alias of `render.create_texture()`, so old code keeps working. A camera capture returns a `render.Image`, which is **not** a texture: upload it with `image.to_texture(render)` before passing it to `set_image()` or `create_image_widget()`. The legacy API stays covered by `examples/experimental/legacy_image_api.py`.
```

```{note}
**The signatures stay strongly typed**: the `texture=` parameter (including the first positional
argument) accepts a `Texture` only. Passing a captured `Image` there raises
`TypeError: argument 'texture': 'Image' object cannot be converted to 'Texture'`.

`ui.Image.set_image`, `ImageWidget.update` and `create_image_widget` each keep a deprecated
`image=` keyword that accepts both `Texture` and `Image`: a `Texture` is used as-is, an `Image` is
converted with `Image.to_texture(app)`, and all four legacy entries (including the
`ui.Image(image=)` constructor) report a `DeprecationWarning`. That keyword is the only
compatibility path - converting explicitly with `image.to_texture(app)` and then using `texture=`
stays the recommended form.

At the attribute level, `ImageWidget.image` survives as a deprecated read-only alias (it warns and
returns the same object as `texture`), while `Image.pixels` is now read-only - `create_texture()` /
`create_image()` return a `Texture` whose `pixels` stays writable, so only an `Image` produced by a
camera capture or by `Texture.download()` cannot be written to.
```

## Creating ImageWidget

Use the `render.widgets.create_image_widget()` method to create an image widget:

```python
widget = render.widgets.create_image_widget(
    texture=texture,
    target_camera=model.cameras.system_camera,
    layout=Layout(left=10, top=10, width=320, height=240)
)
```

**Parameter Description**:

-   **texture**: `Texture` object (required, or pass it positionally); it may only be omitted when the deprecated `image=` is used instead - pass one of them, not both
-   **target_camera**: Keyword-only model camera on whose output the widget is composed; omitted or `None` selects the system camera.
-   **layout**: Layout configuration (optional, defaults to the top-left corner with automatic width and height).

**Return Value**: Returns an `ImageWidget` object.

## Creating Multiple ImageWidgets

You can create multiple ImageWidgets in the same window, each displaying different images:

```{literalinclude} ../../../../examples/viewer/image_widget.py
:language: python
:dedent:
:start-after: "# Widget 1: Top-left"
:end-before: "# Store initial layouts"
```

This code creates three ImageWidgets:

-   **widget1**: Top-left corner, using pixel layout, displaying random noise image
-   **widget2**: Top-right corner, using percentage layout, displaying gradient image
-   **widget3**: Bottom-left corner, using mixed layout, displaying checkerboard image

![image widget](/_static/images/examples/image_widget.jpg)

## ImageWidget Dynamic Updates

After creating an ImageWidget, you can dynamically update its displayed content and layout in various ways.

### Updating Image Content

ImageWidget provides two methods to update image content:

#### Method 1: Directly Update the Texture's pixels Property (Recommended)

This is the most efficient method as it reuses the existing Texture object:

```python
# Create new pixel data
new_pixels = np.random.randint(0, 256, (240, 320, 3), dtype=np.uint8)

# Directly update the texture content
texture.pixels = new_pixels
```

#### Method 2: Create a New Texture and Update the Widget

If you need to completely replace the texture object:

```python
# Create a new texture
new_texture = render.create_texture(new_pixels)

# Update the widget to use the new texture
widget.update(texture=new_texture)
```

```{note}
Method 1 (directly updating pixels) is more efficient as it avoids creating new Texture objects. For scenarios that require frequent image content updates (such as real-time sensor data display), it is recommended to use Method 1.
```

### Updating Layout

Like CameraViewport, you can update ImageWidget's layout using the `update()` method:

```python
widget.update(layout=Layout(left=20, top=20, width=400, height=300))
```

### Combined Updates

You can update both image and layout simultaneously:

```python
widget.update(
    texture=new_texture,
    layout=Layout(left=50, top=50, width=320, height=240)
)
```

## Interactive Control Examples

The following example shows how to control ImageWidget through keyboard interactions:

### Switching Image Content

```{literalinclude} ../../../../examples/viewer/image_widget.py
:language: python
:dedent:
:start-after: "# Change widget1 pattern type"
:end-before: "# Move widget1 (10 pixels per keypress)"
```

Press 1/2/3 keys to switch the image type displayed by widget1 (random noise/gradient/checkerboard).

### Moving ImageWidget Position

```{literalinclude} ../../../../examples/viewer/image_widget.py
:language: python
:dedent:
:start-after: "# Move widget1 (10 pixels per keypress)"
:end-before: "# Resize widget1 (20 pixels per keypress)"
```

Press w/a/s/d keys to move the position of widget1.

### Resizing ImageWidget

```{literalinclude} ../../../../examples/viewer/image_widget.py
:language: python
:dedent:
:start-after: "# Resize widget1 (20 pixels per keypress)"
:end-before: "# Reset all layouts"
```

Press +/- keys to adjust the size of widget1.

## Removing ImageWidget

If you no longer need an ImageWidget, you can use the `remove()` method to completely remove it from the rendering window:

```python
widget.remove()
```

```{warning}
After calling the `remove()` method, the widget will be permanently removed. Subsequent calls to the `update()` method on this widget object will result in an error. If you need to redisplay it, you must recreate the widget.
```

## Complete Example

The following is a complete ImageWidget interaction example showing how to dynamically generate and update images:

```{literalinclude} ../../../../examples/viewer/image_widget.py
:language: python
:dedent:
:start-after: "# Copyright (C)"
:end-before: 'if __name__ == "__main__"'
```

**ImageWidget Control Instructions**:

-   **SPACE**: Regenerate all images
-   **1/2/3**: Switch widget1 image type (random noise/gradient/checkerboard)
-   **w/a/s/d**: Move widget1 position (up/left/down/right)
-   **+/-**: Adjust widget1 size
-   **r**: Reset all layouts

## Performance Optimization Recommendations

1. **Image Update Frequency**:

    - For real-time sensor data, recommend using `texture.pixels = new_pixels` method
    - Avoid creating new Texture objects in high-frequency loops
    - Set reasonable update frequency to avoid exceeding rendering frame rate

2. **Image Size Optimization**:

    - Use appropriate image resolution, avoid unnecessarily large images
    - For small-sized widgets, using smaller images can improve performance
    - Consider using image pyramids or multi-resolution display

3. **Memory Management**:
    - Reuse Texture objects instead of frequently creating new ones
    - Promptly remove widgets that are no longer needed
    - Pay attention to numpy array memory management to avoid memory leaks

## Related API Links

-   [`Layout`]
-   [`ImageWidget`]
-   [`Texture`]
-   [`Image`]
-   [`RenderWidgets.create_image_widget()`]
-   [`RenderApp.create_texture()`]
-   [`ImageWidget.update()`]
-   [`ImageWidget.remove()`]

[`Layout`]: motrixsim.render.Layout
[`ImageWidget`]: motrixsim.render.widgets.ImageWidget
[`Texture`]: motrixsim.render.Texture
[`Image`]: motrixsim.render.Image
[`RenderWidgets.create_image_widget()`]: motrixsim.render.RenderWidgets.create_image_widget
[`RenderApp.create_texture()`]: motrixsim.render.RenderApp.create_texture
[`ImageWidget.update()`]: motrixsim.render.widgets.ImageWidget.update
[`ImageWidget.remove()`]: motrixsim.render.widgets.ImageWidget.remove
