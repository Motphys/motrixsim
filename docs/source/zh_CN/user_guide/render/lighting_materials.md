# 💡 灯光与材质

前面介绍了全局光照，那么想达到更加真实的渲染效果还需要合理的灯光和材质配置。

## 灯光与阴影

万物皆有影，没有阴影场景就会显得比较平。阴影开启/关闭对比：

|                    开启阴影                     |                  关闭阴影                  |
| :---------------------------------------------: | :----------------------------------------: |
| ![](/_static/images/render/correct_shading.png) | ![](/_static/images/render/shadow_off.png) |

如果没有阴影需检查`render_settings.enable_shadow`设置是否为 true，mjcf 文件灯光标签里`castshadow`是否为 true

```{attention}
- 过多的灯光和阴影会导致性能下降严重，不适合在多世界仿真训练模拟里采用大量的独立聚光灯和点光源。使用全局方向光替代。
```

## 材质质感

为了正确的还原真实物体的材质质感需要正确的配置材质参数`reflectance`、`roughness`、`metallic`：

```xml
<asset>
  <material name="mat_sample_m_0_r_0" rgba="0.8 0.8 0.8 1.0"
    reflectance="0.5"
    roughness="0.0"
    metallic="0.0"
  />
</asset>
```

### 核心概念

-   **reflectance（反射率）**: 0 - 1 控制材质的反射率，调整反射的强弱（只影响非金属）, 一般默认 0.5
-   **roughness（粗糙度）**: 0 - 1 控制表面的粗糙程度
-   **metallic（金属性）**: 0 或 1 确定非金属或金属（一般不用中间值，除非要表达 NPR 质感）

### 核心参数质感示例

```{figure} /_static/images/render/metallic0_roughness0-1.png
:alt: reflectance = 0.5，metallic = 0.0， roughness 0.0 - 1.0 从左到右
:width: 100%

**reflectance = 0.5，metallic = 0.0， roughness 0.0 - 1.0 从左到右**
```

```{figure} /_static/images/render/metallic1_roughness0-1.png
:alt: reflectance = 0.5，metallic = 1.0， roughness 0.0 - 1.0 从左到右
:width: 100%

**reflectance = 0.5，metallic = 1.0， roughness 0.0 - 1.0 从左到右**
```

以[go2.xml](../../../../examples/assets/go2/go2_mjx.xml)材质配置为例，正确的材质参数呈现真实的表面质感：

| ![](/_static/images/render/correct_shading.png) | ![](/_static/images/render/incorrect_shading.png) |
| :---------------------------------------------: | :-----------------------------------------------: |
|                 正确的材质参数                  |                  错误的材质参数                   |

### 自发光（emission）

`emission` 和 `emissionintensity` 让材质自身发光（HDR 自发光），用于灯罩、发光球体等光源类物体。注意这两个属性属于 MotrixSim 扩展（MPEX）条目，需要将模型根标签写为 `<motrix>` 才能启用，详见 {ref}`MJCF 参考 · 根标签 <mujoco>`。

```xml
<asset>
  <!-- 自发光颜色为暖橙色，亮度 30；配合 Bloom 后处理会产生辉光 -->
  <material name="glow-warm" rgba="1 0.45 0.1 1"
    emission="1 0.35 0.05 1" emissionintensity="30"/>
</asset>
```

| 属性 | 类型 | 默认值 | 说明 |
| :--- | :--- | :--- | :--- |
| `emission` | `real(4)` | `0 0 0 0` | 自发光颜色（RGBA）。实际发光贡献 = 该颜色 × `emissionintensity` |
| `emissionintensity` | `real` | `0.0` | 发光强度乘数（MPEX 扩展属性） |

`emission` 只决定发光的颜色，亮度由 `emissionintensity` 控制；仅设置 `emission` 而强度为默认 0 时物体不会发光。两者都开启后，物体表面会以 HDR 亮度渲染，画面中的高亮区域配合 [Bloom](./bloom.md) 后处理即可产生辉光效果。

## 场景过暗或过曝


mjcf 文件标签里设置类似下面的效果且没开启 SSGI 将会导致渲染效果较暗：

```xml
<visual>
    <headlight diffuse="0.0 0.0 0.0" ambient="0.0 0.0 0.0" specular="0 0 0"/>
    <map envmapintensity="0.0"/>
</visual>
```

类似下图效果：

![](/_static/images/render/direct_only.png)

如果出现类似下图效果，则说明灯光强度过高，导致渲染画面过曝，颜色失真，需要检查并降低相应的灯光强度和`envmapintensity`强度。

![](/_static/images/render/bright.png)
