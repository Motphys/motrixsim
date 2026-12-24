# 🖼️ ImageWidget

本教程使用视口相机接口，需要 SDK 提供 `target_camera` 和[相机教程](camera.md)中的视口相机切换方法。

`target_camera` 指定控件合成到哪个模型相机的输出上。系统相机传 `model.cameras.system_camera`，场景相机可传 `model.cameras["back"]`。省略或传 `None` 固定使用系统相机。该绑定不会跟随当前交互视口：视口切换到其他相机时，控件不会一起移动到新相机上。`render.system_camera` 是运行期控制器，不能作为目标参数。

创建运行期控件前必须调用 `render.launch(model)`。使用自定义 blueprint 时，应包含一个绑定目标相机的 `ui.Viewport` 来显示其输出。

## 概述

ImageWidget 允许您在渲染窗口中显示自定义图像，这对于可视化传感器数据、显示调试信息、创建自定义 UI 等场景非常有用。

### 主要特性

-   **自定义图像显示**: 支持 numpy 数组格式的图像数据
-   **灵活布局**: 支持像素、百分比和自动三种布局格式
-   **动态更新**: 实时更新图像内容和布局属性

## 创建图像

在使用 ImageWidget 之前，需要先创建一个 `Texture` 对象。使用 `render.create_texture()` 从 numpy 数组创建纹理；`render.create_image()` 是它的弃用别名，两者等价：

```python
import numpy as np

render.launch(model)

# 创建一个随机 RGB 纹理
pixels = np.random.randint(0, 256, (240, 320, 3), dtype=np.uint8)
texture = render.create_texture(pixels)
```

**参数说明**：

-   **pixels**: numpy 数组，shape 必须为 `(height, width, 3)`，dtype 为 `uint8`
-   **返回值**: 返回一个 `Texture` 对象，由创建它的 `RenderApp` 持有

**图像格式要求**：

-   **颜色空间**: RGB 格式，每个通道值范围为 0-255
-   **数据类型**: 必须是 `np.uint8`
-   **形状**: `(height, width, 3)`，其中 3 表示 RGB 三个通道

```{note}
图像的形状是 (height, width, 3)，而不是 (width, height, 3)。第一个维度是高度（行数），第二个维度是宽度（列数）。
```

```{note}
`render.create_image()` 是 `render.create_texture()` 的弃用别名，旧代码无需修改。相机捕获得到的 `render.Image` **不是**纹理，需要先用 `image.to_texture(render)` 上传，再交给 `set_image()` 或 `create_image_widget()`。旧 API 的兼容性由 `examples/experimental/legacy_image_api.py` 持续验证。
```

```{note}
**类型是严格的**：`texture=` 参数（包括按位置传入的第一个参数）只接受 `Texture`。把捕获得到的 `Image` 直接传进去会抛 `TypeError: argument 'texture': 'Image' object cannot be converted to 'Texture'`。

`ui.Image.set_image`、`ImageWidget.update`、`create_image_widget` 三处都保留了已弃用的 `image=` 关键字，它同时接受 `Texture` 与 `Image`：传 `Texture` 直接用，传 `Image` 时自动调用 `Image.to_texture(app)`；这四种旧入口（含构造 `ui.Image(image=)`）都会发 `DeprecationWarning`。这是唯一的兼容入口，推荐写法仍然是显式 `image.to_texture(app)` 后再用 `texture=`。

属性层面：`ImageWidget.image` 保留为已弃用的只读别名（发告警，返回值与 `texture` 相同）；`Image.pixels` 变为只读——`create_texture()` / `create_image()` 返回的是 `Texture`，它的 `pixels` 仍然可写，只有相机捕获或 `Texture.download()` 得到的 `Image` 不能写入。
```

## 创建 ImageWidget

使用 `render.widgets.create_image_widget()` 方法创建图像 widget：

```python
widget = render.widgets.create_image_widget(
    texture=texture,
    target_camera=model.cameras.system_camera,
    layout=Layout(left=10, top=10, width=320, height=240)
)
```

**参数说明**：

-   **texture**: `Texture` 对象（必填，也可按位置传入）；仅在改用已弃用的 `image=` 时可省略，两者只能给一个
-   **target_camera**: 仅关键字参数，指定控件合成到哪个模型相机的输出上；省略或传 `None` 使用系统相机。
-   **layout**: 布局配置（可选，默认位于左上角，宽高自动）。

**返回值**：返回一个 `ImageWidget` 对象。

## 创建多个 ImageWidget

您可以在同一窗口中创建多个 ImageWidget，每个显示不同的图像：

```{literalinclude} ../../../../examples/viewer/image_widget.py
:language: python
:dedent:
:start-after: "# Widget 1: Top-left"
:end-before: "# Store initial layouts"
```

这段代码创建了三个 ImageWidget：

-   **widget1**: 左上角，使用像素布局，显示随机噪声图像
-   **widget2**: 右上角，使用百分比布局，显示渐变图像
-   **widget3**: 左下角，使用混合布局，显示棋盘格图像

![image widget](/_static/images/examples/image_widget.jpg)

## ImageWidget 动态更新

创建 ImageWidget 后，可以通过多种方式动态更新其显示的内容和布局。

### 更新图像内容

ImageWidget 提供了两种更新图像内容的方法：

#### 方法 1：直接更新 Texture 的 pixels 属性（推荐）

这是最高效的方法，因为它复用了已有的 Texture 对象：

```python
# 创建新的像素数据
new_pixels = np.random.randint(0, 256, (240, 320, 3), dtype=np.uint8)

# 直接更新纹理内容
texture.pixels = new_pixels
```

#### 方法 2：创建新 Texture 并更新 Widget

如果需要完全替换纹理对象：

```python
# 创建新纹理
new_texture = render.create_texture(new_pixels)

# 更新 widget 以使用新纹理
widget.update(texture=new_texture)
```

```{note}
方法1（直接更新 pixels）更高效，因为它避免了创建新的 Texture 对象。在需要频繁更新图像内容的场景（如实时传感器数据显示）中，建议使用方法1。
```

### 更新布局

与 CameraViewport 一样，可以使用 `update()` 方法更新 ImageWidget 的布局：

```python
widget.update(layout=Layout(left=20, top=20, width=400, height=300))
```

### 组合更新

可以同时更新图像和布局：

```python
widget.update(
    texture=new_texture,
    layout=Layout(left=50, top=50, width=320, height=240)
)
```

## 交互式控制示例

以下示例展示了如何通过键盘交互来控制 ImageWidget：

### 切换图像内容

```{literalinclude} ../../../../examples/viewer/image_widget.py
:language: python
:dedent:
:start-after: "# Change widget1 pattern type"
:end-before: "# Move widget1 (10 pixels per keypress)"
```

按 1/2/3 键可以切换 widget1 显示的图像类型（随机噪声/渐变/棋盘格）。

### 移动 ImageWidget 位置

```{literalinclude} ../../../../examples/viewer/image_widget.py
:language: python
:dedent:
:start-after: "# Move widget1 (10 pixels per keypress)"
:end-before: "# Resize widget1 (20 pixels per keypress)"
```

按 w/a/s/d 键可以移动 widget1 的位置。

### 调整 ImageWidget 大小

```{literalinclude} ../../../../examples/viewer/image_widget.py
:language: python
:dedent:
:start-after: "# Resize widget1 (20 pixels per keypress)"
:end-before: "# Reset all layouts"
```

按 +/- 键可以调整 widget1 的大小。

## 移除 ImageWidget

如果不再需要某个 ImageWidget，可以使用 `remove()` 方法将其完全从渲染窗口中移除：

```python
widget.remove()
```

```{warning}
调用 `remove()` 方法后，该 widget 将被永久移除。后续对该 widget 对象调用 `update()` 方法将导致错误。如果需要重新显示，必须重新创建 widget。
```

## 完整示例

以下是一个完整的 ImageWidget 交互示例，展示如何动态生成和更新图像：

```{literalinclude} ../../../../examples/viewer/image_widget.py
:language: python
:dedent:
:start-after: "# Copyright (C)"
:end-before: 'if __name__ == "__main__"'
```

**ImageWidget 控制说明**：

-   **SPACE**: 重新生成所有图像
-   **1/2/3**: 切换 widget1 的图像类型（随机噪声/渐变/棋盘格）
-   **w/a/s/d**: 移动 widget1 位置（上/左/下/右）
-   **+/-**: 调整 widget1 大小
-   **r**: 重置所有布局

## 性能优化建议

1. **图像更新频率**:

    - 对于实时传感器数据，建议使用 `texture.pixels = new_pixels` 方法
    - 避免在高频循环中创建新的 Texture 对象
    - 合理设置更新频率，避免超过渲染帧率

2. **图像尺寸优化**:

    - 使用合适的图像分辨率，避免不必要的过大的图像
    - 对于小尺寸 widget，使用较小的图像可以提高性能
    - 考虑使用图像金字塔或多分辨率显示

3. **内存管理**:
    - 复用 Texture 对象，而不是频繁创建新的
    - 及时移除不再需要的 widget
    - 注意 numpy 数组的内存管理，避免内存泄漏

## 相关 API 链接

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
