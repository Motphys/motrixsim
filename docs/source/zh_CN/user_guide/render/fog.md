# 🌫️ 大气雾

大气雾根据物体到相机的距离衰减颜色，并让方向光朝光源方向产生散射光晕，用于表现雾天、黄昏等氛围场景。雾在 MJCF 的 `<visual><fog>` 元素中配置，`mode="atmospheric"` 启用大气模式。

```{video} /_static/videos/fog_compare.mp4
:caption: 大气雾关闭（左）与开启（右）。镜头沿长廊往返时，观察远处石柱的轮廓如何随距离变化。
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

## XML 配置

```xml
<motrix>
  <visual>
    <fog mode="atmospheric" color="0.48 0.53 0.66 1" visibility="110"
         extinction="0.35 0.5 0.66" inscattering="0.92 0.87 0.91"
         directionallightcolor="1 0.86 0.66 0.6" directionallightexponent="30"/>
  </visual>
</motrix>
```

## 属性说明

| 属性 | 类型 | 说明 |
| --- | --- | --- |
| `mode` | 枚举 | 雾模型。`atmospheric` 为彩色消光加散射的大气模式；省略该元素或使用旧版 `map` 的 `fogstart`/`fogend` 时为线性雾 |
| `color` | `real(4)` | sRGB 雾颜色和不透明度，各分量范围 `[0, 1]` |
| `visibility` | `real` | 可视距离（世界长度单位），按 5% 对比度约定：物体在此距离处约保留 5% 的原始对比度 |
| `extinction` | `real(3)` | 消光颜色，控制不同波段被雾吸收的程度，产生远处的色调偏移 |
| `inscattering` | `real(3)` | 散射颜色，控制雾从环境光中接收的颜色 |
| `directionallightcolor` | `real(4)` | 方向光的染色和贡献强度（RGB 与 alpha），alpha 为 0 时关闭散射光晕 |
| `directionallightexponent` | `real` | 控制散射光晕的角度集中程度，非负有限值，越大光晕越集中在光源方向 |

```{note}
雾只影响 RGB 相机画面，不影响深度图和分割图输出。距离使用世界长度单位，不再按模型 extent 缩放。
```

## 运行示例

示例场景是一处日落时分的古典建筑遗迹。沿石板路望向两座拱门，比较近处断柱、远处拱门和山脊的对比度。在仓库根目录运行：

```bash
uv run python examples/viewer/atmospheric_fog.py
```

```{figure} /_static/images/render/atmospheric_fog_compare.jpg
:alt: 同一黄昏遗迹场景的对比：左侧为关闭雾的原始场景，右侧开启大气雾后远处的拱门与山脊逐渐淡入雾中
:width: 100%

左图关闭大气雾，右图开启大气雾。右图中，近处石柱的纹理仍然清晰，远处拱门和山脊的轮廓逐渐变淡，朝向落日的石柱边缘呈现暖色散射光。
```

加 `--clear` 参数加载移除雾后的同一场景，用于对比效果：

```bash
uv run python examples/viewer/atmospheric_fog.py --clear
```

日盘和周围的霞光来自天空盒。相机沿步道平移时，日盘方向保持不变。对比雾效时，重点观察远处的拱门和山脊。

完整场景描述见 [atmospheric_fog.xml](../../../../examples/assets/atmospheric_fog.xml)，示例代码见 [atmospheric_fog.py](../../../../examples/viewer/atmospheric_fog.py)。
