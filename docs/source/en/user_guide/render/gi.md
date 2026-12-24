# 🌅 Global Illumination (SSGI)

High-quality rendering uses physically correct lighting as the energy source, physically based materials to define interaction rules, and global illumination to simulate the full energy propagation path in the scene. Together, these components create photorealistic results.

Global illumination (GI) is a rendering technique that simulates how light propagates through a 3D scene. It calculates not only the direct illumination from light sources to object surfaces, but also indirect illumination where light reaches the camera after one or more reflections or refractions from other objects, such as color bleeding, soft shadows, and caustics. Its physical basis is described by the rendering equation, and its main challenge is the high computational cost.

## SSGI

Motrix-Sim integrates SSGI (Screen Space Global Illumination), a screen-space lighting technique. Under limited conditions, it improves rendering quality and makes images look more realistic.

SSGI rendering effect:

```{video} /_static/videos/ssgi.mp4
:poster: /_static/images/poster/ssgi.png
:caption: SSGI rendering effect
:nocontrols:
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%

```

### Main Features

-   **Screen-space indirect lighting**: Simulates multiple light bounces in the rendered image
-   **Screen-space reflection**: Simulates surface reflections in the rendered image

### GI Effect Comparison

| ![](/_static/images/render/direct_only.png) | ![](/_static/images/render/direct_env.png) |
| :-----------------------------------------: | :----------------------------------------: |
|            **Direct Light Only**            |         **Direct Light + Env IBL**         |

| ![](/_static/images/render/ssao_env.png) | ![](/_static/images/render/ssgi_env.png) |
| :--------------------------------------: | :--------------------------------------: |
|    **Direct Light + Env IBL + SSAO**     |    **Direct Light + Env IBL + SSGI**     |

```{note}
GI is a core technique for high-realism rendering. SSGI is a cost-effective choice for real-time dynamic GI: it trades screen-space limitations for high-performance indirect lighting that requires no precomputation, is fully dynamic, and is decoupled from scene complexity. It also does not require a specific GPU vendor.

It is best suited for indoor or close-range real-time previews where dynamic lighting is important and physically approximate results are acceptable. It is not suitable for scenes that require off-screen information, physical accuracy, or deployment on low-power or high-frame-rate platforms.

```

### How to Enable

#### XML Configuration

In an MJCF file, use the `<ssgi>` tag to configure rendering parameters:

```xml
<motrix>
  <visual>
    <ssgi
      active="true"
      resolutionscale="2"
      raycount="2"
      stepcount="8"
      thickness="0.25"
      intensity="1.0"
      gidenoiseoffset="3"
      rraycount="64"
      rdenoiseoffset="3"
    />
  </visual>
</motrix>
```

#### Tag Description

-   **active**: Enables or disables SSGI. The default is false
-   **resolutionscale**: Controls the quality of fast global illumination. A higher resolution scale uses less memory (buffer size = 1 / resolution scale). Valid input values are 1, 2, or 4. Other values default to 2
-   **raycount**: Number of global illumination rays traced per pixel. Range: 1 - 16. Increasing the ray count increases performance cost
-   **stepcount**: Number of screen samples for each global illumination ray. Range: 1 - 64. Increasing the sample count increases performance cost
-   **thickness**: Surface geometry thickness used when calculating fast GI, reflections, and AO. It reduces light leaking and missing contact occlusion
-   **intensity**: GI intensity
-   **gidenoiseoffset**: Indirect lighting denoise offset range. A value of 0 disables denoising
-   **rraycount**: Number of screen samples for each reflection ray. Range: 32 - 512. Increasing the sample count increases performance cost
-   **rdenoiseoffset**: Reflection denoise offset range. A value of 0 disables denoising

Example code:

```{literalinclude} ../../../../examples/viewer/ssgi.py
:language: python
:dedent:
:start-after: "# tag: ssgi on"
:end-before:  "# endtag"

```

```{attention}
- The final effect appears only when both the global configuration is enabled and the SSGI rendering option is enabled in the scene description file (MJCF/MSD)

- When SSGI and SSAO are enabled at the same time, SSAO is ignored. SSGI provides an SSAO effect for free and with higher accuracy

- The Python API currently supports only enabling or disabling SSGI rendering. It does not yet support configuring rendering parameters
```

_[Complete example scene](https://github.com/Motphys/motrixsim-docs/tree/main/examples/assets/ssgi)_
_[Complete example code](https://github.com/Motphys/motrixsim-docs/blob/main/examples/viewer/ssgi.py)_

Hardware and software configuration used for the example video and images:

| Software/Hardware |           Model            |
| :---------------: | :------------------------: |
|        OS         |     Ubuntu 24.04.4 LTS     |
|     Processor     |  Intel CoreTM i5-14600KF   |
|      Memory       |          32.0 GiB          |
|     Graphics      | NVIDIA GeForce RTX 5060 Ti |

On this configuration, SSGI costs about 1-2 ms in scenes with different complexity. A higher resolution scale (`resolutionscale`) can significantly improve rendering performance.

```{attention}
- SSGI requires hardware support for compute shaders. Integrated GPUs are not recommended for SSGI.
```

## GI Has No Effect

Possible reasons why GI has no effect:

-   The MJCF file sets `<ssgi active="true"/>` and the Python script sets `render_settings.enable_ssgi = True`, but `intensity` is set to 0
-   The MJCF file sets `<ssgi active="true"/>`, but the Python script does not set `render_settings.enable_ssgi = True`
-   The MJCF file does not set `<ssgi active="true"/>`, but the Python script sets `render_settings.enable_ssgi = True`
-   The MJCF file reference is incorrect: the MJCF file uses `attach`, while the SSGI tag is set in the attached model file. `attach` ignores global `visual` tag settings

## Significant Performance Drop

If performance drops significantly, first disable SSGI and test how much disabling SSGI affects the frame rate:

-   SSGI off/on has little impact on frame rate:
    -   Check the multibody assets, including textures, models, collision, and multibody configuration
    -   Check policy synchronization and simulation status
-   SSGI off/on has a large impact on frame rate:
    -   Reduce the quality of fast global illumination. Use a higher resolution scale to reduce GI computation
    -   If the hardware configuration is too low, disable SSGI and enable it only for offline video or static image output
    -   Check the hardware configuration and update the hardware

```{attention}
- Currently, only Windows, Linux, and Mac platforms support SSGI. Web and mobile platforms do not support it yet
```

## Related API Links

-   [`render.launch(model)`]

[`render.launch(model)`]: motrixsim.render.RenderApp.launch
