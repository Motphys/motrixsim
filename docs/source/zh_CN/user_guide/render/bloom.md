# ✨ Bloom 辉光

## 概述

Bloom（辉光）是一种屏幕空间后处理效果：提取画面中亮度超过阈值的高亮区域，将其向外散射形成柔和光晕，用于表现强光源、发光材质和 HDR 高动态场景。MotrixSim 通过 MJCF 扩展元素 `visual/bloom` 在场景级声明该效果。

```{video} /_static/videos/bloom_compare.mp4
:caption: Bloom 关闭（左）与开启（右）。转盘同步旋转一周，观察球体边缘外的彩色光晕。
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

## 开启 Bloom

在 MJCF 的 `<visual>` 元素下声明 `<bloom>` 子元素即可启用，节点不存在则不开启：

```xml
<motrix model="bloom demo">
  <visual>
    <tonemapping method="aces"/>
    <bloom threshold="1" thresholdsoftness="0.2" intensity="0.35"/>
  </visual>
  ...
</motrix>
```

`bloom` 是 MotrixSim 扩展（MPEX）元素，必须写在 `<motrix>` 根标签下才会生效；放在 `<mujoco>` 根标签下时会在加载时收到 deprecation 告警并在未来版本被拒绝。两种根标签的区别见 {ref}`MJCF 参考 · 根标签 <mujoco>`。

## 属性说明

| 属性 | 类型 | 默认值 | 说明 |
| :--- | :--- | :--- | :--- |
| `threshold` | `real` | `1` | 亮部提取阈值。亮度高于该值的像素参与辉光散射，配合 HDR emissive 材质使用 |
| `thresholdsoftness` | `real` | `0` | 阈值软过渡，取值 `[0, 1]`。`0` 为硬阈值，值越大亮暗过渡越平滑 |
| `intensity` | `real` | `0.15` | 辉光散射强度。energy-conserving 模式下建议取值 `[0, 1]` |

## 使用要点

- **发光靠材质，不靠 Bloom**：Bloom 只负责把高亮像素散射成光晕。物体是否"发光"由材质的 `emission` / `emissionintensity`（HDR 自发光）决定，参考 [材质文档](./lighting_materials.md)。
- **建议搭配 tonemapping**：Bloom 依赖 HDR 渲染，建议同时设置 `<tonemapping method="aces"/>` 获得正确的高光压缩；Bloom 在 tonemapping 之前执行。
- **仅作用于普通 RGB 相机**：深度图、语义分割、batch 渲染等数据输出不受 Bloom 影响。
- **场景级配置**：`visual/bloom` 作用于场景内所有普通 RGB 相机，不支持逐相机覆盖。

## 示例

在仓库根目录运行旋转辉光示例。窗口打开后自动播放，三个高自发光球体组成的转盘持续旋转，光晕随之扫过画面：

```bash
uv run python examples/viewer/bloom_3d.py
```

### 效果对比

要复现左图，移除场景中 `<visual>` 下的 `<bloom>` 元素，再运行示例。保持自发光材质和点光源不变。

| 关闭 Bloom | 开启 Bloom |
| :---: | :---: |
| ![关闭辉光，发光球轮廓清晰](/_static/images/render/bloom_off.jpg) | ![开启辉光，球体周围出现彩色光晕](/_static/images/render/bloom_on.jpg) |

两图中球体本身都很亮，随球体移动的点光源在台面上形成彩色高光。开启 Bloom 后，球体的亮部向轮廓外扩散，形成柔和的光晕。
