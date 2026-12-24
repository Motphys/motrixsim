# 💡 Lighting and Materials

After global illumination, realistic rendering also requires appropriate lighting and material configuration.

## Lighting and Shadows

Everything has shadows. Without shadows, a scene looks flat. Shadow on/off comparison:

|                   Shadows On                    |                Shadows Off                 |
| :---------------------------------------------: | :----------------------------------------: |
| ![](/_static/images/render/correct_shading.png) | ![](/_static/images/render/shadow_off.png) |

If there are no shadows, check whether `render_settings.enable_shadow` is set to true and whether `castshadow` is set to true in the MJCF light tag.

```{attention}
- Too many lights and shadows can cause severe performance degradation. In multi-world simulation training, avoid using many independent spotlights and point lights. Use a global directional light instead.
```

## Material Appearance

To correctly reproduce the appearance of real materials, configure the material parameters `reflectance`, `roughness`, and `metallic` correctly:

```xml
<asset>
  <material name="mat_sample_m_0_r_0" rgba="0.8 0.8 0.8 1.0"
    reflectance="0.5"
    roughness="0.0"
    metallic="0.0"
  />
</asset>
```

### Core Concepts

-   **reflectance**: Controls material reflectance from 0 to 1 and adjusts reflection strength (non-metallic materials only). The general default is 0.5
-   **roughness**: Controls surface roughness from 0 to 1
-   **metallic**: Uses 0 or 1 to determine whether the material is non-metallic or metallic. Intermediate values are generally not used unless an NPR appearance is desired

### Core Parameter Appearance Examples

```{figure} /_static/images/render/metallic0_roughness0-1.png
:alt: reflectance = 0.5, metallic = 0.0, roughness 0.0 - 1.0 from left to right
:width: 100%

**reflectance = 0.5, metallic = 0.0, roughness 0.0 - 1.0 from left to right**
```

```{figure} /_static/images/render/metallic1_roughness0-1.png
:alt: reflectance = 0.5, metallic = 1.0, roughness 0.0 - 1.0 from left to right
:width: 100%

**reflectance = 0.5, metallic = 1.0, roughness 0.0 - 1.0 from left to right**
```

Using the material configuration in [go2.xml](../../../../examples/assets/go2/go2_mjx.xml) as an example, correct material parameters produce a realistic surface appearance:

| ![](/_static/images/render/correct_shading.png) | ![](/_static/images/render/incorrect_shading.png) |
| :---------------------------------------------: | :-----------------------------------------------: |
|           Correct material parameters           |           Incorrect material parameters           |

### Emissive Materials (emission)

`emission` and `emissionintensity` make a material glow on its own (HDR emissive), for light-like objects such as lamp shades or glowing spheres. Both attributes are MotrixSim extension (MPEX) entries: set the model root tag to `<motrix>` to enable them, see {ref}`Root Tags in the MJCF Reference <mujoco>`.

```xml
<asset>
  <!-- Warm orange emissive color at intensity 30; pairs with the Bloom post-processing for halos -->
  <material name="glow-warm" rgba="1 0.45 0.1 1"
    emission="1 0.35 0.05 1" emissionintensity="30"/>
</asset>
```

| Attribute | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `emission` | `real(4)` | `0 0 0 0` | Emissive color (RGBA). The emissive contribution is this color scaled by `emissionintensity` |
| `emissionintensity` | `real` | `0.0` | Emission intensity multiplier (MPEX extension attribute) |

`emission` only defines the glow color; brightness is controlled by `emissionintensity`. With `emissionintensity` left at the default 0, the material does not glow even when `emission` is set. Once both are enabled, the surface renders with HDR brightness, and the bright regions produce halos when paired with the [Bloom](./bloom.md) post-processing effect.

## Scene Is Too Dark or Overexposed

If the MJCF tags are configured like the following and SSGI is not enabled, the rendering result will be dark:

```xml
<visual>
    <headlight diffuse="0.0 0.0 0.0" ambient="0.0 0.0 0.0" specular="0 0 0"/>
    <map envmapintensity="0.0"/>
</visual>
```

Example result:

![](/_static/images/render/direct_only.png)

If the rendering looks like the image below, the light intensity is too high, causing overexposure and color distortion. Check and reduce the corresponding light intensity and `envmapintensity`.

![](/_static/images/render/bright.png)
