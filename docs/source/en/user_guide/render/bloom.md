# ✨ Bloom

## Overview

Bloom is a screen-space post-processing effect: it extracts bright regions above a
threshold and scatters them outward as soft halos, used to convey strong light
sources, emissive materials, and high-dynamic-range scenes. MotrixSim exposes it as
a scene-level MJCF extension element, `visual/bloom`.

```{video} /_static/videos/bloom_compare.mp4
:caption: Bloom off (left) and on (right). Watch the colored halos beyond the edges of the spheres as the two carousels complete one turn in sync.
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

## Enabling Bloom

Declare a `<bloom>` child under the MJCF `<visual>` element. Without the node,
bloom stays off:

```xml
<motrix model="bloom demo">
  <visual>
    <tonemapping method="aces"/>
    <bloom threshold="1" thresholdsoftness="0.2" intensity="0.35"/>
  </visual>
  ...
</motrix>
```

`bloom` is a MotrixSim extension (MPEX) element and only takes effect under the
`<motrix>` root tag. Under a `<mujoco>` root it produces a deprecation warning at
load time and will be rejected in a future release. See {ref}`Root Tags in the MJCF Reference <mujoco>`
for the differences between the two roots.

## Attributes

| Attribute | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `threshold` | `real` | `1` | Brightness threshold. Only pixels brighter than this participate in the scatter; pair with HDR emissive materials |
| `thresholdsoftness` | `real` | `0` | Soft knee of the threshold, in `[0, 1]`. `0` is a hard cut; larger values smooth the bright/dark transition |
| `intensity` | `real` | `0.15` | Scatter strength. Values in `[0, 1]` are recommended in the default energy-conserving mode |

## Usage Notes

- **Emission comes from materials, not from Bloom**: Bloom only scatters already-bright
  pixels. Whether an object "glows" is decided by the material's `emission` /
  `emissionintensity` (HDR emissive), see [Materials](./lighting_materials.md).
- **Pair with tonemapping**: Bloom renders in HDR; set
  `<tonemapping method="aces"/>` for a proper highlight roll-off. Bloom runs before
  tonemapping.
- **Ordinary RGB cameras only**: depth, segmentation, and batch-render outputs are
  unaffected by bloom.
- **Scene-level setting**: `visual/bloom` applies to every ordinary RGB camera in the
  scene; per-camera overrides are not supported.

## Example

Run the bundled rotating-bloom example from the repository root. The viewer starts
playing automatically: a carousel of high-emissive spheres spins continuously while
its halos sweep through the frame:

```bash
uv run python examples/viewer/bloom_3d.py
```

### Effect comparison

To reproduce the left image, remove `<bloom>` from `<visual>` in the scene and run the example again. Leave the emissive materials and point lights unchanged.

| Bloom off | Bloom on |
| :---: | :---: |
| ![Sharp sphere edges with bloom off](/_static/images/render/bloom_off.jpg) | ![Colored halos around the spheres with bloom on](/_static/images/render/bloom_on.jpg) |

In both images, the spheres are bright and the moving point lights create colored highlights on the platform. With bloom enabled, light spreads beyond the outlines of the spheres to form soft halos.
