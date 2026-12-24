# 📷 相机

## 系统相机

当您使用渲染器功能时，MotrixSim 会自动创建一个系统相机。 系统相机可以接受用户的鼠标操作，实现移动、缩放等等。

```{video} /_static/videos/store_motrixsim.mp4
:poster: /_static/images/poster/store_motrixsim.jpg
:caption: 系统相机操作效果
:nocontrols:
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

操作说明：

-   鼠标左键按下并拖动：绕着焦点旋转摄像头
-   鼠标右键按下并拖动：移动焦点（此时显示红圈为焦点）
-   鼠标滚轮：缩放（到焦点位置不可再放大）

系统相机支持[mjcf/visual/global](https://mujoco.readthedocs.io/en/stable/XMLreference.html#visual-global)中的部分配置，例如:

-   orthographic： 是否采用正交投影
-   fovy： 相机视野
-   azimuth： 初始化下，系统相机绕 z 轴的方位角
-   elevation： 初始化下，系统相机的俯仰角

系统相机可以被开启/关闭：

```
system_camera = render.system_camera # 获取系统相机
system_camera.active = True # 开启相机
system_camera.active = False # 关闭相机
```

在 `render.launch(...)` 之后，可以用 orbit/look-at 参数设置系统相机视角。
该 API 操作的是渲染器的系统相机，不是模型内定义的 MJCF camera。
`azimuth` 和 `elevation` 的单位是度。

```python
render.system_camera.set_view(
    lookat=[0.0, 0.0, 0.75],
    distance=6.0,
    elevation=-20.0,
    azimuth=90.0,
)
```

### 近/远平面与输出模式

系统相机在 `build()` 之前通过 MSD 层的 `world.system_camera` 配置；构建后的 model 不可变。
显式裁剪平面必须成对配置且满足 `znear > 0`、`zfar > znear`；默认情况下两个平面都根据场景范围自动推导。

```python
sys_cam.znear = near
sys_cam.zfar = far
```

系统相机同样支持深度与分割输出，语义与场景相机一致。该配置作用于离屏采集使用的
`"image"` 渲染目标；窗口模式下的系统相机会以配置的模式启动，并且仍可在运行期通过视口工具栏切换。

```python
if mode == "depth":
    sys_cam.depth_only = True
elif mode == "seg-colorful":
    sys_cam.segmentation = mx.msd.Segmentation.Colorful
elif mode == "seg-id":
    sys_cam.segmentation = mx.msd.Segmentation.Id
```

## 场景相机

除了系统相机之外，您可以在 MJCF 文件中配置额外的 Camera 标签。 我们把这种相机称为场景相机。场景相机可以为可视化提供额外的视角

### 自定义额外相机

以[go1.xml](../../../../examples/assets/go1/go1_mjx_fullcollisions.xml)为例，我们在 mjcf 中定义通过如下方式定义了相机:

```xml
<body name="trunk" pos="0 0 0.445" childclass="go1">
    <camera name="track" pos="0.846 -1.3 0.316" xyaxes="0.866 0.500 0.000 -0.171 0.296 0.940" mode="track"/>
    <camera name="top" pos="-1 0 1" xyaxes="0 -1 0 0.7 0 0.7" mode="track"/>
    <camera name="side" pos="0 -2 1" xyaxes="1 0 0 0 1 2" mode="track"/>
    <camera name="back" pos="-2.4 0 0.8" target="trunk" mode="targetbody"/>
</body>
```

这意味着我们在 go1 的 trunk 上定义了 4 个额外的相机。 相机的位置和朝向由 pos 和 xyaxes 指定，mode 指定了相机的运动模式。

同样的，场景相机也可以开启/关闭：

```
camera_index = 0 # 第一个场景相机的索引
scene_camera = render.get_camera(camera_index) # 获取场景相机
scene_camera.active = True # 开启相机
scene_camera.active = False # 关闭相机
```

### 切换视口相机

每个 `ui.Viewport` 都有独立的相机绑定。在布局 blueprint 中声明初始相机：系统相机使用 `ui.CameraRef.system()`，场景相机使用 `ui.CameraRef(camera.index)`。以下片段假设已经创建 `model` 及对应的 `SceneData` 实例 `data`，模型包含上文的 Go1 相机。

```python
from motrixsim import ui
from motrixsim.render import RenderApp

view = ui.Viewport(camera=ui.CameraRef(model.cameras["back"].index), title="Robot")
with RenderApp(blueprint=view) as render:
    render.launch(model)
    render.set_viewport_camera(view, model.cameras["side"])
    render.sync(data)
```

保留并使用加入当前 RenderApp blueprint 的同一个 `view` 对象。`set_viewport_camera(view, camera)` 只修改指定视口，也可修改隐藏但仍存活的视口。目标无效或已关闭时，不会改为操作其他视口。

键盘快捷键使用 `render.set_active_viewport_camera(camera)`，修改最近接收输入的视口。按快捷键前先点击目标视口。渲染器执行排队命令时才确定目标；目标不可用时会在 Editor 日志中报错，不会选择其他视口。

两个 setter 都接受 `None`，表示切回系统相机。在渲染循环中持续调用 `render.sync(data)` 以传递排队的修改。启动时使用 blueprint 绑定，不依赖此前是否与视口交互。

| 操作 | 接口 |
| --- | --- |
| 设置初始相机 | `ui.Viewport(camera=ui.CameraRef(...))` |
| 切换指定视口 | `render.set_viewport_camera(view, camera)` |
| 切换最近交互的视口 | `render.set_active_viewport_camera(camera)` |
| 切回系统相机 | 向任一 setter 传入 `None` |

完整的[双视口样例](../../../../examples/viewer/viewport_camera_targets.py) 演示了两种切换方式。相机叠加控件始终绑定到目标相机，详见 [CameraViewport](camera_viewport.md)。

```python
cameras = model.cameras # 获取所有相机(注意这里不包括系统相机)
preview_cameras = [None,*cameras] # None表示系统相机
```

通过键盘事件切换相机：

```{literalinclude} ../../../../examples/control/go1.py
:language: python
:dedent:
:start-after: "# tag: switch camera"
:end-before:  "# endtag"

```

```{video} /_static/videos/switch_camera.mp4
:caption: 通过左右按键切换交互视口的相机
:nocontrols:
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

### RGBD 传感器

MotrixSim 支持将场景相机转变为 RGBD 视觉传感器，从而允许您获取相机的 RGB 图像和深度图像。 您可以通过以下接口来让一个场景相机渲染到一个离线图片上:

```{literalinclude} ../../../../examples/control/go1.py
:language: python
:dedent:
:start-after: "# tag: camera render target"
:end-before:  "# endtag"

```

默认情况下，相机采用 RGB 渲染模式。 如果您想让相机只渲染深度图像，可以设置相机的 depth_only 属性为 True:

```{literalinclude} ../../../../examples/control/go1.py
:language: python
:dedent:
:start-after: "# tag: depth camera"
:end-before:  "# endtag"

```

```{note}
深度图保存在 `image.pixels` 中：形状为 `(height, width)`、`dtype` 为 `float32`（`image.format` 为 `"r32float"`），单位与场景一致（米）。每个像素的数值是**光轴深度**——该空间点沿相机光轴、从相机位置起算的距离，也就是相机空间下的 z 坐标。它不是 NDC 归一化深度，不需要任何反算。

-   未命中任何几何体的像素为 `inf`。
-   `znear` / `zfar` 只起裁剪作用：深度以相机位置为起点，不是“到近平面的距离”。
-   `image.save_to_disk()` 保存深度图只是可视化（按当前帧最大值归一化到 8 位灰度）；需要真实数值请直接读 `image.pixels`。
```

RGBD 相机的实时效果会在左侧的 Camera 面板中显示：

```{video} /_static/videos/rgbd_camera.mp4
:caption: 右上角展示RGB相机和深度相机实时效果
:nocontrols:
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

### Segmentation

MotrixSim 支持将场景相机转变为 Segmentation 视觉传感器，从而允许您获取场景中几何物体的语义分割图（Semantic Segmentation Map）。 同样的，我们需要配置相机的输出图片：

```{literalinclude} ../../../../examples/viewer/capture_segmentation.py
:language: python
:dedent:
:start-after: "# tag: camera render target"
:end-before:  "# endtag"

```

默认情况下，相机采用 RGB 渲染模式。 如果您想让相机渲染着色分割图，可以设置相机的 segmentation 属性为 colorful:

```{literalinclude} ../../../../examples/viewer/capture_segmentation.py
:language: python
:dedent:
:start-after: "# tag: segmentation camera"
:end-before:  "# endtag"

```

此模式的输出图像类似于：

```{figure} /_static/images/capture_segmentation.png
:width: 100%
```

Colorful 捕获为 RGB8 图像：`image.format` 为 `"rgb8"`，`image.pixels` 为形状 `(height, width, 3)` 的 `uint8` 数组。

如果您想获得几何体的 ID 图像，可以设置相机的 segmentation 属性为 id:

```{literalinclude} ../../../../examples/viewer/capture_segmentation.py
:language: python
:dedent:
:start-after: "# tag: id color camera"
:end-before:  "# endtag"

```

此模式的输出图像类似于：

```{figure} /_static/images/capture_id_color.png
:width: 100%
```

ID 图像是单通道的 R32Uint 格式：`image.format` 为 `"r32uint"`，`image.pixels` 为形状 `(height, width)` 的 `uint32` 数组。0 表示背景；几何体的 ID 为 `geom_index + 1`（几何体索引为 0 时渲染 ID 为 1）。ID 是精确整数，不限于 255，例如索引为 260 的几何体得到 ID 261。

分割输出模式（`Segmentation.Colorful` 和 `Segmentation.Id`）使用独立的输出管线，不会启用 RGB 相机的屏幕空间后处理（例如 TAA、SSAO/SSGI、Bloom、色调映射和雾效）。即使 `RenderSettings` 中开启了 SSAO/SSGI，分割结果也不受影响，无需为分割相机单独关闭这些选项；场景不变时，连续帧的分割结果保持一致。

相机默认的 `segmentation` 模式为 `Disable`，此时仍按 RGB 模式渲染并启用上述后处理。如果同时设置 `depth_only=True`，以深度输出为准。

```{note}

特殊格式的图像输出，必须在构建模型前把相机的渲染目标设置为图片，例如 `camera.render_target = msd.RenderTarget.Image` 并配合 `camera.resolution = [320, 240]`。

ID 捕获使用 R32Uint 格式，不是 sRGB 图像；`image.pixels` 中的 ID 为精确值，超过 255 也不会截断。需要保存精确 ID 数据时，请直接读取 `image.pixels` 并按原始数据格式保存，例如 `np.save("id_map.npy", image.pixels)`；`image.save_to_disk()` 保存的 PNG 仅用于可视化，会把 ID 截断到 8 位范围（例如 ID 261 会写成 255）。

```

### 读取相机图像数据

要读取相机图像数据，您需要从 RenderApp 上获取 RenderCamera 对象，然后执行 capture 操作。

```{literalinclude} ../../../../examples/control/go1.py
:language: python
:dedent:
:start-after: "# tag: camera capture"
:end-before:  "# endtag"
```

注意到，我们的 capture 操作是异步的，因此[`RenderCamera.capture`]方法会返回一个 CaptureTask 对象，您需要保存这个 CaptureTask 对象，并持续去检查它的状态，直到它完成。完成后，您可以通过 task.take_image()方法获取图像数据。

您可以看 Api 文档来获取更多细节:

-   [`RenderCamera`]
-   [`CaptureTask`]
-   [`Image`]

(camera-capture-buffer)=

### 批量导出 GPU 图像缓冲

[`RenderCamera.capture_buffer`] 用于把场景相机的 GPU 导出缓冲区（export buffer）交给 GPU 上的处理流程，例如以 DLPack 张量的形式直接用于训练。它与 `capture()` 的区别如下：

| 项目 | `capture()` | `capture_buffer()` |
| --- | --- | --- |
| 返回结果 | CPU 图像，可读取 `image.pixels`、调用 `image.save_to_disk()` | GPU 图像（`image.format == "gpu"`、`image.is_cpu == False`），只能用 `image.to_tensor()` 读取 |
| 多实例场景相机 | 返回一张 CPU 图像：把各实例的相机画面平铺成 atlas 方阵（`ceil(sqrt(batch))` × `ceil(sqrt(batch))` 个正方形块，边长取配置分辨率的较小值） | 返回一个 GPU 张量，形状为 `(batch, 3, height, width)`：第 0 维（batch 维）每个实例占一层，每层是该实例场景相机的一张 `(3, height, width)` 图像；不做平铺（多实例下 `height == width`，取配置分辨率的较小边） |
| 系统相机 | 用于交互式窗口；headless 且多实例（`batch > 1`）下不可用，不要使用 `system_camera.capture()` | 系统相机没有 `capture_buffer()` |
| 导出缓冲区 | 不需要；单世界场景也可用 | 只在 `batch > 1` 的多实例加载中存在；单世界场景没有导出缓冲区 |

headless 且多实例（`batch > 1`）时请使用场景相机完成相机捕获：`capture()` 返回 CPU 图像，`capture_buffer()` 返回 GPU 张量。系统相机用于交互式窗口，在 headless 且多实例加载时不可用，且没有 `capture_buffer()`。

`capture_buffer()` 返回的形状 `(batch, 3, height, width)` 中，第 0 维就是 batch 维：`batch` 个 world 实例各自用自己那份场景相机渲染出一张 `(3, height, width)` 图像，这些图像按实例叠放在第 0 维上，并不是拼成一张图。例如 `batch=4`、场景相机分辨率 200×200 时，返回形状为 `[4, 3, 200, 200]` 的张量，表示 4 个实例各有一张 3 通道（RGB）的 200×200 图像。通过 DLPack 交给其他框架后（例如 `torch.from_dlpack(capsule)`），`images[i]` 就是第 i 个实例的图像，形状为 `(3, 200, 200)`；而 `capture()` 会把这 4 张图平铺成一张 400×400 的 atlas 图像。

`capture_buffer()` 同样是异步接口，返回 [`CaptureTask`]。每次 `renderer.sync(data, wait=True)` 推进渲染器，`task.state` 为 `"pending"` 表示仍在处理，`"done"` 表示结果可取，`take_image()` 取出结果后变为 `"closed"`。下面的片段假设已按上文创建 `renderer`、`data`（`batch > 1` 的多实例加载），并从 `renderer` 取得场景相机 `camera`：

```python
task = camera.capture_buffer()
for _ in range(32):
    renderer.sync(data, wait=True)
    if task.state == "done":
        break
else:
    raise RuntimeError(f"capture_buffer did not finish: state={task.state!r}")

image = task.take_image()  # 单世界场景没有导出缓冲区
if image is None:
    raise RuntimeError("capture task returned no image")

if image.is_cpu:
    raise RuntimeError("capture_buffer returned CPU pixels; no GPU export buffer is available")

tensor = image.to_tensor()
if tensor is None:
    raise RuntimeError("image.to_tensor() returned None; the export buffer is unavailable")

print(tensor.shape, tensor.dtype, tensor.device, tensor.stride())
```

判断导出是否成功：

-   `image.format == "gpu"` 且 `image.is_cpu == False`；
-   `tensor` 不为 `None`，`shape` 为 `[batch, 3, height, width]`，`dtype` 为 `"float32"`；
-   `device` 为 GPU 设备（例如 `cuda:0`）。张量逻辑布局为 NCHW，物理存储为 NHWC（可以从 `tensor.stride()` 观察，最后一维步长为 3）；
-   张量元素是**线性空间**的 float32 RGB（未做 sRGB 编码）；`capture()` 返回的 uint8 图像是 sRGB 编码。把导出值按 sRGB 传递函数编码后，与 `capture()` 的 atlas 中对应实例的图像一致（最大差 1/255）；直接按 8 位显示会偏暗；
-   需要交给其他框架时调用 `tensor.to_dlpack()` 取得 DLPack capsule（对象名 `"dltensor"`），消费端可用 `torch.from_dlpack(capsule)` 之类的接口接收。

环境与生命周期约束：

-   该路径只适用于多实例加载（`batch > 1`）：单世界场景没有导出缓冲区。
-   headless 模式下渲染管线在 `launch()` 后需要时间就绪：立即请求 `capture_buffer()` 可能得到全 0 张量，过早调用 `capture()` 也可能得到全黑图像。捕获前先步进并同步若干帧预热（示例默认预热 120 帧）；拿到数据后检查非零像素，若仍为全黑或全 0，继续增加预热帧。
-   `tensor.to_dlpack()` 要求当前环境能够加载 CUDA 运行时库（例如安装了带 CUDA 的 PyTorch，或把 CUDA 运行时的库文件加入搜索路径）。缺少时调用会抛出异常（Windows 上会报 `could not load CUDA Runtime library: LoadLibraryExW failed`）。
-   GPU 图像的 `pixels`、`width`、`height` 以及 `save_to_disk()` 不可用；需要保存成图片文件时请改用 `capture()`。
-   张量和 capsule 是对渲染器导出缓冲区的零拷贝视图。按 API 约定，`capture_buffer()` 只需在开始时请求一次，之后缓冲区始终保存最新渲染帧；`RenderApp` 关闭后不要再继续使用张量或 capsule。

完整示例见 [`examples/viewer/batch_camera_observations.py`](../../../../examples/viewer/batch_camera_observations.py)，在仓库根目录运行：

```bash
uv run python examples/viewer/batch_camera_observations.py
```

脚本默认以 `batch=16`、128×128 分辨率预热 120 帧，以 Franka Emika Panda 机械臂为例，为各实例设置不同的 `joint1` 初始角度，并在后续帧为 7 个机械臂关节分别更新带随机幅度、频率与相位的运动；固定 `--seed` 后可复现同一组动作。随后保存一张 CPU atlas 预览，并请求一次 GPU 导出缓冲区。终端会打印导出张量的 shape、dtype、device 与 stride，并在后续帧继续步进、同步，展示同一张量随渲染刷新；若环境具备 PyTorch 与 CUDA 运行时，还会通过 DLPack 消费张量并打印逐实例统计。缺少 torch 或 CUDA 运行时只会跳过该可选路径，脚本仍以 0 退出。`--batch`、`--resolution`、`--warmup-frames`、`--frames`、`--seed` 和 `--output` 可分别调整实例数、相机分辨率、预热帧数、导出后的步进帧数、随机种子与预览图路径。

```{video} /_static/videos/batch_camera_observations.mp4
:poster: /_static/images/examples/thumbs/batch_camera_observations.jpg
:caption: 批量场景相机逐帧渲染与机械臂运动示例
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
