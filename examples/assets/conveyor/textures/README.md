# Conveyor textures

## Real warehouse HDRI (default loop environment)

- Asset: [Empty Warehouse 01](https://polyhaven.com/a/empty_warehouse_01)
- Author: Sergej Majboroda / Poly Haven.
- License: [CC0](https://polyhaven.com/license); redistribution permitted.
- Original unmodified 2K Radiance HDR: `empty_warehouse_01_2k.hdr`.
- Source: https://dl.polyhaven.org/file/ph-assets/HDRIs/hdr/2k/empty_warehouse_01_2k.hdr
- SHA-256: `9734d30c83fe480a2a7c7521b7bdb816d869c2468d45d3794bde729d6181f830`.
- The runtime prefilters this `envhdr` into diffuse/specular environment maps.
  A visible skybox is separate and is not required for IBL.

`loop_studio.hdr` is the older synthetic environment retained for comparison;
its current contents must not be described as the Cycles-rendered warehouse.

`metal_orm.png` is locally generated data, not photography. Its Blender noise
pattern is not evidence of UV-correct physically anisotropic shading; use a
UV-mapped material study when evaluating brushing direction and strength.
