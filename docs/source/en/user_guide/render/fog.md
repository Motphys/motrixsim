# 🌫️ Atmospheric Fog

Atmospheric fog attenuates colors with the distance to the camera and adds an in-scattering glow toward the directional light, useful for foggy or dusk-like scenes. Fog is configured in the MJCF `<visual><fog>` element; `mode="atmospheric"` enables the atmospheric mode.

```{video} /_static/videos/fog_compare.mp4
:caption: Atmospheric fog off (left) and on (right). As the camera moves along the walkway and back, watch how the outlines of distant pillars change.
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

## XML Configuration

```xml
<motrix>
  <visual>
    <fog mode="atmospheric" color="0.48 0.53 0.66 1" visibility="110"
         extinction="0.35 0.5 0.66" inscattering="0.92 0.87 0.91"
         directionallightcolor="1 0.86 0.66 0.6" directionallightexponent="30"/>
  </visual>
</motrix>
```

## Attribute Description

| Attribute | Type | Description |
| --- | --- | --- |
| `mode` | enum | Fog model. `atmospheric` uses colored extinction plus in-scattering; legacy linear fog comes from `fogstart`/`fogend` on `map` |
| `color` | `real(4)` | sRGB fog color and opacity, each component in `[0, 1]` |
| `visibility` | `real` | Visibility distance in world length units, following the 5% contrast convention: an object at this distance retains about 5% of its original contrast |
| `extinction` | `real(3)` | Extinction color, controlling how much each band is absorbed, producing a color shift in the distance |
| `inscattering` | `real(3)` | In-scattering color, controlling the color the fog picks up from ambient light |
| `directionallightcolor` | `real(4)` | Directional light tint and contribution (RGB with alpha); an alpha of 0 disables the glow |
| `directionallightexponent` | `real` | Angular spread of the glow, a finite nonnegative value; larger values concentrate it toward the light direction |

```{note}
Fog only affects RGB camera images, not depth or segmentation outputs. Distances use world length units and are no longer scaled by the model extent.
```

## Running the Example

The example shows classical ruins at sunset. Look down the paved path and compare the contrast of the broken columns, the two arches and the distant ridges. Run from the repository root:

```bash
uv run python examples/viewer/atmospheric_fog.py
```

```{figure} /_static/images/render/atmospheric_fog_compare.jpg
:alt: Comparison of the same ruins at sunset: the raw scene without fog on the left, and with atmospheric fog enabled on the right, pillars and ground fading into a warm glow
:width: 100%

Fog off (left) and on (right). With fog enabled, the texture of nearby columns remains visible while the arches and ridges fade into the haze. Warm light scatters along the edges of the columns near the sun.
```

Add `--clear` to load the same scene with the fog removed for comparison:

```bash
uv run python examples/viewer/atmospheric_fog.py --clear
```

The skybox contains the sun and its surrounding glow. The sun stays in the same direction as the camera moves along the path. Compare the distant arches and ridges to isolate the effect of fog.

Full scene description: [atmospheric_fog.xml](../../../../examples/assets/atmospheric_fog.xml). Example code: [atmospheric_fog.py](../../../../examples/viewer/atmospheric_fog.py).
