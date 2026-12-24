# 📷 Camera

## System Camera

When you use the renderer feature, MotrixSim automatically creates a system camera. The system camera accepts user mouse operations to enable movement, zooming, and other functions.

```{video} /_static/videos/store_motrixsim.mp4
:poster: /_static/images/poster/store_motrixsim.jpg
:caption: System camera operation effects
:nocontrols:
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

Operation Instructions:

-   Press and drag left mouse button: Rotate camera around focal point
-   Press and drag right mouse button: Move focal point (red circle indicates current focal point)
-   Mouse wheel: Zoom in/out (cannot zoom in further when reaching focal point)

The system camera supports partial configurations from [mjcf/visual/global](https://mujoco.readthedocs.io/en/stable/XMLreference.html#visual-global), such as:

-   orthographic: Whether to use orthographic projection
-   fovy: Camera field of view
-   azimuth: Initial azimuth angle (rotation around z-axis) of system camera
-   elevation: Initial elevation angle (pitch) of system camera

The system camera can be enabled/disabled.

```
system_camera = render.system_camera # get system camera
system_camera.active = True # enable camera
system_camera.active = False # disable camera
```

After `render.launch(...)`, you can set the system camera view with orbit/look-at
parameters. This controls the renderer's system camera, not a model-defined MJCF
camera. `azimuth` and `elevation` are in degrees.

```python
render.system_camera.set_view(
    lookat=[0.0, 0.0, 0.75],
    distance=6.0,
    elevation=-20.0,
    azimuth=90.0,
)
```

### Near/Far Planes and Output Modes

The system camera is configured on the MSD layer before `build()` through
`world.system_camera`; the built model is immutable. Explicit clipping planes must be
configured in pairs and satisfy `znear > 0` and `zfar > znear`; by default both planes
are derived automatically from the scene extent.

```python
sys_cam.znear = near
sys_cam.zfar = far
```

The system camera also supports depth-only and segmentation output, following the
same semantics as scene cameras. The mode takes effect on the `"image"` render
target used for offscreen capture; a windowed system camera starts in the
configured mode and can still be switched at runtime from the viewport toolbar.

```python
if mode == "depth":
    sys_cam.depth_only = True
elif mode == "seg-colorful":
    sys_cam.segmentation = mx.msd.Segmentation.Colorful
elif mode == "seg-id":
    sys_cam.segmentation = mx.msd.Segmentation.Id
```

## Scene Camera

In addition to the system camera, you can configure additional Camera tags in MJCF files. We refer to these as scene cameras. Scene cameras can provide additional viewing angles for visualization.

### Custom Additional Cameras

Taking [go1.xml](../../../../examples/assets/go1/go1_mjx_fullcollisions.xml) as an example, we define cameras in MJCF as follows:

```xml
<body name="trunk" pos="0 0 0.445" childclass="go1">
    <camera name="track" pos="0.846 -1.3 0.316" xyaxes="0.866 0.500 0.000 -0.171 0.296 0.940" mode="track"/>
    <camera name="top" pos="-1 0 1" xyaxes="0 -1 0 0.7 0 0.7" mode="track"/>
    <camera name="side" pos="0 -2 1" xyaxes="1 0 0 0 1 2" mode="track"/>
    <camera name="back" pos="-2.4 0 0.8" target="trunk" mode="targetbody"/>
</body>
```

This means we've defined 4 additional cameras on the go1's trunk. The camera position and orientation are specified by pos and xyaxes, while mode specifies the camera's movement mode.

Similarly, the scene camera can also be enabled/disabled.

```
camera_index = 0 # The first scene camera index
scene_camera = render.get_camera(camera_index) # get scene camera
scene_camera.active = True # enable camera
scene_camera.active = False # disable camera
```

### Switching a viewport camera

Each `ui.Viewport` has its own camera binding. Declare the initial camera in the layout blueprint; use `ui.CameraRef.system()` for the system camera or `ui.CameraRef(camera.index)` for a scene camera. The following snippet assumes that `model` and its `SceneData` instance `data` have already been created and that the model contains the Go1 cameras shown above.

```python
from motrixsim import ui
from motrixsim.render import RenderApp

view = ui.Viewport(camera=ui.CameraRef(model.cameras["back"].index), title="Robot")
with RenderApp(blueprint=view) as render:
    render.launch(model)
    render.set_viewport_camera(view, model.cameras["side"])
    render.sync(data)
```

Use the same `view` object that was included in this RenderApp's blueprint. `set_viewport_camera(view, camera)` changes that specific viewport; a hidden, live viewport can also be changed. An invalid or closed target is not redirected to another viewport.

For keyboard shortcuts, use `render.set_active_viewport_camera(camera)` to change the viewport that last received input. Click the intended viewport before pressing the shortcut. The target is resolved when the renderer executes the queued command; an unavailable target produces an Editor log error instead of selecting another viewport.

Both setters accept `None` to select the system camera. Continue calling `render.sync(data)` in the render loop to deliver queued changes. Use blueprint bindings for startup rather than relying on a prior viewport interaction.

| Task | API |
| --- | --- |
| Choose the initial camera | `ui.Viewport(camera=ui.CameraRef(...))` |
| Change a specific viewport | `render.set_viewport_camera(view, camera)` |
| Change the last interacted viewport | `render.set_active_viewport_camera(camera)` |
| Return to the system camera | Pass `None` to either setter |

The complete [two-viewport example](../../../../examples/viewer/viewport_camera_targets.py) demonstrates both switching methods. Camera overlays remain attached to their target camera; see [CameraViewport](camera_viewport.md).

```python
cameras = model.cameras # Get all cameras (note: system camera not included here)
preview_cameras = [None,*cameras] # None indicates system camera
```

Switch cameras using keyboard events:

```{literalinclude} ../../../../examples/control/go1.py
:language: python
:dedent:
:start-after: "# tag: switch camera"
:end-before:  "# endtag"

```

```{video} /_static/videos/switch_camera.mp4
:caption: Switch the interactive viewport camera using left/right arrow keys
:nocontrols:
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

### RGBD Sensors

MotrixSim supports converting scene cameras into RGBD vision sensors, allowing you to obtain both RGB images and depth images. You can use the following interface to render a scene camera to an offline image:

```{literalinclude} ../../../../examples/control/go1.py
:language: python
:dedent:
:start-after: "# tag: camera render target"
:end-before:  "# endtag"

```

By default, the camera uses RGB rendering mode. If you want the camera to only render depth images, you can set the camera's depth_only property to True:

```{literalinclude} ../../../../examples/control/go1.py
:language: python
:dedent:
:start-after: "# tag: depth camera"
:end-before:  "# endtag"

```

```{note}
Depth images are returned in `image.pixels` as a `(height, width)` `float32` array (`image.format` is `"r32float"`) in world units (metres). Each value is the **optical-axis depth**: the distance from the camera to that point along the camera's optical axis, that is the view-space z coordinate. It is not NDC depth and needs no conversion.

-   Pixels that miss all geometry are `inf`.
-   `znear` / `zfar` only clip: depth starts at the camera position, so it is not the distance to the near plane.
-   `image.save_to_disk()` only visualises depth (normalised by the frame maximum into 8-bit greyscale); read `image.pixels` for the actual values.
```

The real-time effects of the RGBD camera will be displayed in the Camera panel on the left:

```{video} /_static/videos/rgbd_camera.mp4
:caption: The top-right corner displays real-time RGB and depth camera effects
:nocontrols:
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

### Segmentation

MotrixSim supports converting scene cameras into Segmentation vision sensors, allowing you to obtain a semantic segmentation map of geometric objects in the scene. Similarly, we need to configure the camera's output image:

```{literalinclude} ../../../../examples/viewer/capture_segmentation.py
:language: python
:dedent:
:start-after: "# tag: camera render target"
:end-before:  "# endtag"

```

By default, the camera uses RGB rendering mode. If you want the camera to render only the segmentation map, you can set the camera's segmentation property to colorful:

```{literalinclude} ../../../../examples/viewer/capture_segmentation.py
:language: python
:dedent:
:start-after: "# tag: segmentation camera"
:end-before:  "# endtag"

```

The output image in this mode is similar to:

```{figure} /_static/images/capture_segmentation.png
:width: 100%
```

Colorful captures use the RGB8 format: `image.format` is `"rgb8"` and `image.pixels` is a `(height, width, 3)` `uint8` array.

If you want to obtain the ID image of the geometric objects, you can set the camera's segmentation property to id:

```{literalinclude} ../../../../examples/viewer/capture_segmentation.py
:language: python
:dedent:
:start-after: "# tag: id color camera"
:end-before:  "# endtag"

```

The output image in this mode is similar to:

```{figure} /_static/images/capture_id_color.png
:width: 100%
```

ID images use the single-channel R32Uint format: `image.format` is `"r32uint"` and `image.pixels` is a `(height, width)` `uint32` array. 0 is the background; a geometry's ID is `geom_index + 1` (geometry index 0 renders as ID 1). IDs are exact integers and are not limited to 255; for example, geometry index 260 yields ID 261.

Segmentation output modes (`Segmentation.Colorful` and `Segmentation.Id`) use a dedicated output pipeline and do not enable the RGB camera's screen-space post-processing (such as TAA, SSAO/SSGI, Bloom, tone mapping, and fog). Enabling SSAO/SSGI in `RenderSettings` therefore does not affect segmentation output; you do not need to disable these options for a segmentation camera, and consecutive frames stay identical while the scene is unchanged.

The camera's default `segmentation` mode is `Disable`, which still renders in RGB mode with the post-processing above. If `depth_only=True` is also set, depth output takes precedence.

```{note}

To output images in a special format, you must set the camera's render target to an image before building the model, for example `camera.render_target = msd.RenderTarget.Image` together with `camera.resolution = [320, 240]`.

ID captures use the R32Uint format rather than an sRGB image; values in `image.pixels` are exact IDs and are not truncated above 255. To save exact ID data, read `image.pixels` and store it in a raw data format, for example `np.save("id_map.npy", image.pixels)`. The PNG written by `image.save_to_disk()` is for visualisation only and clamps IDs to the 8-bit range (for example, ID 261 is written as 255).

```

### Reading Camera Image Data

To read camera image data, you need to obtain the RenderCamera object from RenderApp and then perform a capture operation.

```{literalinclude} ../../../../examples/control/go1.py
:language: python
:dedent:
:start-after: "# tag: camera capture"
:end-before:  "# endtag"
```

Note that our capture operation is asynchronous, so the [`RenderCamera.capture`] method will return a CaptureTask object. You need to keep this CaptureTask object and continuously check its status until it is complete. Once finished, you can obtain the image data through the task.take_image() method.

You can refer to the API documentation for more details:

-   [`RenderCamera`]
-   [`CaptureTask`]
-   [`Image`]

(camera-capture-buffer)=

### Exporting GPU Image Buffers

[`RenderCamera.capture_buffer`] exports a scene camera's GPU export buffer, for example to hand batched renders to a GPU pipeline as DLPack tensors. It differs from `capture()` as follows:

| Item | `capture()` | `capture_buffer()` |
| --- | --- | --- |
| Result | CPU image; read `image.pixels` or call `image.save_to_disk()` | GPU image (`image.format == "gpu"`, `image.is_cpu == False`); only `image.to_tensor()` can read it |
| Batched scene camera | Returns one CPU image: the per-instance camera images are tiled into an atlas grid (`ceil(sqrt(batch))` × `ceil(sqrt(batch))` square tiles sized by the smaller configured resolution side) | Returns one GPU tensor of shape `(batch, 3, height, width)`: dimension 0 is the batch dimension, one layer per instance, and each layer is one `(3, height, width)` image from that instance's scene camera; nothing is tiled (`height == width` for a batched launch, sized by the smaller configured resolution side) |
| System camera | For the interactive window; unavailable in headless mode with a batched launch (`batch > 1`), do not use `system_camera.capture()` | The system camera has no `capture_buffer()` |
| Export buffer | Not required; also works for a single world | Exists only for a batched launch (`batch > 1`); a single-world scene has no export buffer |

In headless mode with a batched launch (`batch > 1`), use scene cameras for capture: `capture()` returns a CPU image and `capture_buffer()` returns a GPU tensor. The system camera is for the interactive window, is unavailable in headless mode with a batched launch, and has no `capture_buffer()`.

In the shape `(batch, 3, height, width)` returned by `capture_buffer()`, dimension 0 is the batch dimension: each of the `batch` world instances renders one `(3, height, width)` image with its own scene camera, and these images stack along dimension 0 rather than being tiled into one image. For example, with `batch=4` and a 200×200 scene camera, the result has shape `[4, 3, 200, 200]`: the 4 instances each have one 3-channel (RGB) 200×200 image. After handing the tensor to another framework through DLPack (for example `torch.from_dlpack(capsule)`), `images[i]` is the image of instance `i` with shape `(3, 200, 200)`; `capture()`, by contrast, tiles the same four images into one 400×400 atlas image.

`capture_buffer()` is asynchronous as well and returns a [`CaptureTask`]. Each `renderer.sync(data, wait=True)` advances the renderer; `task.state` is `"pending"` while the request is in flight, `"done"` when the result is available, and `"closed"` after `take_image()` has taken the result. The snippet below assumes `renderer` and `data` (from a `batch > 1` launch) were created as above and that `camera` is a scene camera obtained from `renderer`:

```python
task = camera.capture_buffer()
for _ in range(32):
    renderer.sync(data, wait=True)
    if task.state == "done":
        break
else:
    raise RuntimeError(f"capture_buffer did not finish: state={task.state!r}")

image = task.take_image()  # a single-world scene has no export buffer
if image is None:
    raise RuntimeError("capture task returned no image")

if image.is_cpu:
    raise RuntimeError("capture_buffer returned CPU pixels; no GPU export buffer is available")

tensor = image.to_tensor()
if tensor is None:
    raise RuntimeError("image.to_tensor() returned None; the export buffer is unavailable")

print(tensor.shape, tensor.dtype, tensor.device, tensor.stride())
```

How to tell the export succeeded:

-   `image.format == "gpu"` and `image.is_cpu == False`;
-   `tensor` is not `None`, its `shape` is `[batch, 3, height, width]`, and its `dtype` is `"float32"`;
-   `device` is a GPU device (for example `cuda:0`). The tensor's logical layout is NCHW and its physical layout is NHWC (visible from `tensor.stride()`: the last dimension has stride 3);
-   Tensor elements are **linear-space** float32 RGB (not sRGB-encoded), while the uint8 image from `capture()` is sRGB-encoded. After encoding the exported values with the sRGB transfer function, they match the corresponding instance of the `capture()` atlas (maximum difference: 1/255); displaying the values directly as 8-bit looks too dark;
-   To hand the data to another framework, call `tensor.to_dlpack()` for a DLPack capsule (object name `"dltensor"`), which a consumer such as `torch.from_dlpack(capsule)` can take over.

Environment and lifetime constraints:

-   This path is for batched launches only (`batch > 1`); a single-world scene has no export buffer.
-   In headless mode the render pipeline needs time to become ready after `launch()`: requesting `capture_buffer()` immediately can return an all-zero tensor, and an early `capture()` can return an all-black image. Before capturing, warm up by stepping and syncing several frames (the examples warm up for 120 frames by default). Check for non-zero pixels after receiving the data, and keep adding warm-up frames if the result is still black or all zero.
-   `tensor.to_dlpack()` requires a CUDA runtime library that the current environment can load (for example a CUDA-enabled PyTorch installation, or the CUDA runtime libraries on the search path). Without it the call raises (on Windows it reports `could not load CUDA Runtime library: LoadLibraryExW failed`).
-   For a GPU image, `pixels`, `width`, `height` and `save_to_disk()` are unavailable; use `capture()` when you need an image file.
-   The tensor and capsule are zero-copy views of the renderer's export buffer. Per the API contract, `capture_buffer()` only needs to be requested once; the buffer then always holds the latest rendered frame. Do not keep using the tensor or capsule after the `RenderApp` is closed.

The complete example is [`examples/viewer/batch_camera_observations.py`](../../../../examples/viewer/batch_camera_observations.py). Run it from the repository root:

```bash
uv run python examples/viewer/batch_camera_observations.py
```

By default the script uses `batch=16` and 128×128 resolution, warms up for 120 frames, and uses a Franka Emika Panda arm. Each instance starts with a different `joint1` angle, and the following frames update all seven arm joints with seeded random amplitudes, frequencies, and phases; a fixed `--seed` reproduces the same motion. The script then saves a CPU atlas preview and requests the GPU export buffer once. It prints the exported tensor's shape, dtype, device and stride, then keeps stepping and syncing to show that the same tensor holds the latest rendered frame. When PyTorch and a CUDA runtime are available, it also consumes the tensor through DLPack and prints per-instance statistics. Missing torch or a CUDA runtime only skips that optional path; the script still exits with status 0. `--batch`, `--resolution`, `--warmup-frames`, `--frames`, `--seed` and `--output` adjust the number of instances, the camera resolution, the warm-up frames, the frames stepped after the export, the random seed, and the preview image path.

```{video} /_static/videos/batch_camera_observations.mp4
:poster: /_static/images/examples/thumbs/batch_camera_observations.jpg
:caption: Per-frame batched scene-camera rendering with the arm moving
:nocontrols:
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

[`RenderCamera`]: motrixsim.render.RenderCamera
[`CaptureTask`]: motrixsim.render.CaptureTask
[`Image`]: motrixsim.render.Image
[`RenderCamera.capture`]: motrixsim.render.RenderCamera.capture
[`RenderCamera.capture_buffer`]: motrixsim.render.RenderCamera.capture_buffer
