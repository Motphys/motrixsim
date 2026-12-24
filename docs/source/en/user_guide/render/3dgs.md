# ✨ 3DGS Support

MotrixSim can load 3D Gaussian Splatting point-cloud assets in MJCF scenes and bind point-cloud instances to the world or a specific body in the standard transparent rendering path. This is useful for bringing scanned real-world environments, object appearances, or background scenes in as a high-fidelity visual layer, used alongside MotrixSim's rigid bodies, joints, collision shapes, and sensors.

3DGS point clouds and traditional meshes are rendered together in the same frame, forming a **hybrid rendering pipeline**: the scanned real environment provides a photorealistic background and appearance as 3DGS, while objects that must participate in physics simulation (robots, manipulated objects, etc.) are still represented by mesh `geom`, kept consistent with the real environment's lighting through IBL. This pipeline has direct value for robotics tasks:

-   **Narrowing the sim-to-real gap**: camera sensors see imagery close to real footage rather than a hand-built synthetic scene, which helps train and validate vision policies, VLA, and other models that depend on image input.
-   **Building diverse scenes at low cost**: scanning a real scene is enough to obtain a usable simulation background, removing the need for per-object modeling and material tuning, and making it easy to batch-generate training environments for navigation and manipulation.
-   **Decoupling physics from visuals**: high-fidelity appearance is handled by 3DGS while collision and dynamics still use simplified geometry, preserving rendering realism without sacrificing simulation performance or controllability.

## Demo Video

```{video} /_static/videos/g1-3dgs-mix.mp4
:caption: G1 combined with a 3DGS scene in hybrid rendering
:nocontrols:
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

## Supported Capabilities

-   Declare reusable 3DGS point-cloud assets in `<asset>`.
-   Create 3DGS instances under `<worldbody>` or any `<body>`.
-   Support `.ply` and `.gcloud` point-cloud files.
-   Support position, rotation, scale, opacity, splat-size multiplier, and visibility group.
-   When a 3DGS instance is attached under a moving body, its render pose updates together with that body.
-   Support displaying 3DGS content through camera rendering and the regular `RenderApp` synchronization flow.

These point-cloud assets, instances, and the standard transparent rendering path do not require PRO authorization. Relighting, 3DGS shadows, and the High, Low, and Proxy paths are described below.

3DGS only provides a visual representation; it does not automatically generate collision shapes or inertia. Objects that must participate in physics simulation should still use regular `geom`, `body/inertial`, and the related collision configuration.

## MJCF Usage

First define a `gsplat` asset in `<asset>`, then reference it via `asset` under `<worldbody>` or a `<body>`:

```xml
<motrix model="gsplat_scene">
    <asset>
        <gsplat name="office_scan" file="assets/office_scan.ply"/>
    </asset>

    <worldbody>
        <gsplat
            name="static_office"
            asset="office_scan"
            pos="0 0 0"
            quat="1 0 0 0"
            scale="1 1 1"
            opacity="1"
            splatscale="1"
            group="0"/>

        <body name="tracked_object" pos="0 0 0.5">
            <freejoint/>
            <geom type="box" size="0.2 0.2 0.2" mass="1"/>
            <gsplat name="object_visual" asset="office_scan" scale="0.2 0.2 0.2"/>
        </body>
    </worldbody>
</motrix>
```

`asset/gsplat` defines the point-cloud file:

| Attribute      | Description                                                |
| :------------- | :--------------------------------------------------------- |
| `name`         | Asset name of the point cloud, referenced by `body/gsplat` |
| `file`         | Path to a `.ply` or `.gcloud` file                         |
| `max_sh_degree` | Spherical-harmonic degree limit. Choose `0` through `3` or `auto`. The default is `0` |
| `content_type` | Optional media-type override                               |

`body/gsplat` creates an instance:

| Attribute                                           | Description                                           |
| :-------------------------------------------------- | :---------------------------------------------------- |
| `name`                                              | Optional instance name                                |
| `asset`                                             | Name of the referenced `asset/gsplat`                 |
| `pos`                                               | Instance position in the local frame, default `0 0 0` |
| `quat` / `euler` / `axisangle` / `xyaxes` / `zaxis` | Instance rotation in the local frame                  |
| `scale`                                             | Per-axis scale, default `1 1 1`                       |
| `opacity`                                           | Global opacity multiplier, default `1`                |
| `splatscale`                                        | Gaussian covariance scale multiplier, default `1`     |
| `group`                                             | Visibility group, default `0`                         |

## IBL Baking

To let rigid bodies placed inside a 3DGS point cloud (robots, objects, etc.) blend into the scanned scene's real lighting, MotrixSim provides the `mx-ibl-bake` command: it captures environment maps from a 3DGS `.ply` or `.gcloud` point cloud and bakes them into the KTX2 textures required for Image-Based Lighting (IBL). The baked diffuse / specular maps are then referenced as environment maps in MJCF, providing PBR materials with ambient light and reflections consistent with the point cloud.

The image below compares the rendered result of the same scene with environment lighting off versus on: with it off (top), only the built-in headlight remains, so the robot is dark and visually disconnected from the background point cloud's lighting; with it on (bottom), the robot receives the point-cloud environment's diffuse and specular contributions, and its metallic materials show reflections and brightness consistent with the room.

```{figure} /_static/images/pro/env_light_compare.jpg
:width: 80%
:align: center

Render comparison with IBL environment lighting off (top) and on (bottom)
```

Using this tool requires installing the `gs-ibl` extra:

```bash
uv add "motrixsim[gs-ibl]"
```

### Baking Command

Basic usage:

```bash
uv run mx-ibl-bake \
    --ply assets/office_scan.ply \
    --out assets/office_ibl \
    --auto-center bounds \
    --resolution 1024
```

Common options:

| Option                 | Description                                                   |
| :--------------------- | :------------------------------------------------------------ |
| `--ply`                | Path to the input `.ply` or `.gcloud` point cloud             |
| `--out`                | Output directory                                              |
| `--center X Y Z`       | Manually specify the probe position                           |
| `--auto-center mean`   | Use the point-cloud mean as the probe position                |
| `--auto-center bounds` | Use the point-cloud bounding-box center as the probe position |
| `--resolution`         | Capture resolution                                            |
| `--near` / `--far`     | Near/far clipping planes of the capture camera                |
| `--debug`              | Keep the six cube faces and `environment.png`                 |

By default, baking keeps only two KTX2 files:

```text
assets/office_ibl/
├── diffuse.ktx2    # diffuse irradiance environment map
└── specular.ktx2   # prefiltered specular environment map
```

Use `--debug` to keep the six cube faces under `capture/` and the composited `environment.png` when you need to inspect capture quality.

### Using the Baked Result in MJCF

The baked `diffuse.ktx2` and `specular.ktx2` are referenced in MJCF via `texture` elements under `<asset>`, using `type="envdiff"` (diffuse environment map) and `type="envspec"` (specular environment map) respectively. File paths are relative to the `compiler` `texturedir`:

```xml
<motrix model="gsplat_scene_ibl">
    <!-- Layer IBL on top of an existing 3DGS scene; include lets you reuse it -->
    <include file="scene.xml"/>

    <compiler texturedir="."/>

    <asset>
        <texture name="env_diff" type="envdiff" file="office_ibl/diffuse.ktx2"/>
        <texture name="env_spec" type="envspec" file="office_ibl/specular.ktx2"/>
    </asset>

    <visual>
        <!-- With IBL present, usually dim the built-in headlight to avoid double lighting -->
        <headlight diffuse="0.2 0.2 0.2" ambient="0.05 0.05 0.05" specular="0 0 0"/>
        <!-- Controls the overall lighting intensity of the environment map -->
        <map envmapintensity="1000"/>
        <!-- HDR environment maps are best paired with tonemapping -->
        <tonemapping method="aces"/>
    </visual>
</motrix>
```

Key points:

-   As long as the `envdiff` / `envspec` textures are declared in `<asset>`, the renderer automatically uses them as the scene's IBL ambient light, with no manual binding on `geom` required; diffuse and specular should be provided as a pair.
-   The environment map only affects the lighting of regular `geom` using PBR materials. It does not change the appearance of the 3DGS point cloud itself (the cloud already carries its own baked colors). Its purpose is to keep rigid bodies added to the scene lit consistently with the point cloud.
-   `envmapintensity` controls the overall intensity of the environment map and should match the exposure used at bake time; if the result is too dark or too bright, adjust this value first before re-baking.
-   KTX2 maps are HDR; pair them with `<tonemapping>` to map the high dynamic range into the display range. Optionally layer screen-space global illumination such as `<ssgi>` for added realism.

For a basic IBL scene, see `examples/assets/nav_scene_1/scene_ibl.xml` in the repository. It uses only the
standard 3DGS and environment-lighting configuration, so it is a suitable starting point for checking IBL
texture paths and material response.

For a complete PRO example, see `examples/pro/3dgs_relighting/scene.xml` in the repository. It combines
3DGS, a proxy mesh, IBL, SSGI, relighting, and per-light projection. The corresponding runner is
`examples/pro/3dgs_relighting.py`. Running this example requires a MotrixSim SDK with the PRO 3DGS extension.
The standard SDK ignores PRO MJCF attributes and falls back to the base 3DGS path. Run it from the repository root:

```bash
uv run python examples/pro/3dgs_relighting.py
```

## Relighting and Shadows

<p class="motphys-pro-license-note">🔒 The PRO 3DGS extension described in this section requires a commercial or academic license. <a class="pro-license-btn">Contact Motphys</a></p>

The MotrixSim Pro 3DGS extension can use scene PBR lights to recompute point-cloud brightness and include
the point cloud in light shadow maps. With `relighting="false"`, the point cloud keeps its captured color
and can still receive shadows cast by non-3DGS scene objects such as regular meshes. With `relighting="true"`, surface lighting
is computed from the scene lights. Set `selfshadow="true"` to enable Gaussian self-shadowing when relighting is enabled.
Both `relighting` and `selfshadow` default to `false`. Set them to `true` explicitly to enable the corresponding features.

Relighting quality depends on the quality of the Gaussian reconstruction. Accurate point positions, orientations (normals), and related attributes produce more reliable lighting, shadow, and occlusion results. Reconstruction errors appear directly as deviations in light direction, shadow boundaries, and shading details.

The comparison below shows the same scene with `relighting` disabled and enabled:

| `relighting="false"` | `relighting="true"` |
| :---: | :---: |
| ![G1 3DGS with relighting disabled](/_static/images/pro/g1-3dgs-relight-off.png) | ![G1 3DGS with relighting enabled](/_static/images/pro/g1-3dgs-relight-on.png) |

High, Low, Proxy, relighting, 3DGS shadows, and the related culling settings under `<visual><gsplat>` belong
to the PRO rendering path. The asset-level `normal`, `surface`, and `proxymesh` attributes also take effect
only in the PRO path. When authorization ends, the running scene falls back to standard transparent 3DGS,
while point-cloud geometry and color remain available.

```{video} /_static/videos/g1-3dgs-relight.mp4
:caption: G1 3DGS relighting and shadow effects
:poster: /_static/images/pro/g1-3dgs-relight-on.png
:nocontrols:
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

### Choose a rendering path

Add `<gsplat>` under `<visual>` to choose the rendering path and lighting options for all 3DGS instances in
the scene:

| Attribute | Description | Default |
| :--- | :--- | :--- |
| `quality` | `high` uses compute projection and tiled blending. `low` rasterizes depth, normals, and color. `proxy` uses point-cloud color and takes depth, normals, and shadows from a proxy mesh | `high` |
| `relighting` | Compute point-cloud surface lighting from scene PBR lights. When disabled, keep captured color and receive shadows from non-3DGS scene objects | `false` |
| `selfshadow` | Enable Gaussian self-shadowing when relighting is enabled | `false` |
| `cast3dgsshadow` | Allow point clouds and proxy meshes to write to 3DGS shadow maps | `true` |
| `brightnessmultiplier` | Linear RGB multiplier during relighting. The value must be finite and non-negative | `1.0` |
| `opacitycull` | Cull splats whose effective opacity is below this threshold in High, Low, and Proxy paths. The range is `[0, 1]` | `0` |
| `nearcull` | Near-plane culling distance for High and Low paths. Set it to `0` to disable culling | `0.2` |
| `occlusioncull` | Use historical depth to cull occluded splats from the High main camera | `false` |

The `proxy` path can use a proxy mesh declared under `<asset><gsplat>`. The proxy mesh supplies rendering
depth, normals, and shadows. It does not change physics collision shapes. Without a proxy mesh, the point
cloud can still draw its color, but it has no proxy-provided depth, normals, or shadows.
`nearcull` is a scene-level `<visual><gsplat>` setting that applies to every 3DGS instance in the scene.
`<worldbody><gsplat>` instances do not provide an instance-level `nearcull` override.

### Control per-light projection

Set `cast3dgsshadow` on `<light>` to control 3DGS projection for an individual light. Its default is `true`.
The scene-level and per-light switches must both be `true` before point clouds and proxy meshes write to that
light's shadow map. `castshadow` continues to control projection from regular meshes:

```xml
<visual>
    <gsplat
        quality="high"
        relighting="true"
        selfshadow="true"
        cast3dgsshadow="true"
        brightnessmultiplier="0.8"
        opacitycull="0.02"/>
</visual>

<worldbody>
    <light
        name="key_light"
        type="directional"
        castshadow="true"
        cast3dgsshadow="true"
        dir="-0.4 -0.5 -1"
        diffuse="1 1 1"/>
</worldbody>
```

Setting `<visual><gsplat cast3dgsshadow="false"/>` disables 3DGS projection for the whole scene. Setting
`cast3dgsshadow="false"` on one light disables 3DGS projection for that light only. Neither setting changes
`castshadow` for regular meshes.

### Prepare a point-cloud asset for relighting

`<asset><gsplat>` supports the following relighting-related attributes:

| Attribute | Description |
| :--- | :--- |
| `normal` | Normal source for High and Low paths. Choose `file`, `smooth`, or `shortest_axis`. The default is `file` |
| `surface` | Set to `true` to read `f_sm`, `f_sr`, and `f_st` from the PLY for per-splat metallic, roughness, and opacity |
| `proxymesh` | Proxy mesh asset name for depth, normals, and shadows in the Proxy path |

The following configuration enables High relighting, self-shadowing, and per-light 3DGS projection, while
preparing a proxy mesh for the Proxy path:

```xml
<motrix model="relit_gs_scene">
    <asset>
        <mesh name="room_proxy" file="assets/room_proxy.obj"/>
        <gsplat
            name="room_cloud"
            file="assets/room.ply"
            normal="smooth"
            surface="true"
            proxymesh="room_proxy"
            max_sh_degree="auto"/>
    </asset>

    <visual>
        <gsplat
            quality="high"
            relighting="true"
            selfshadow="true"
            cast3dgsshadow="true"/>
    </visual>

    <worldbody>
        <light name="sun" type="directional" castshadow="true" cast3dgsshadow="true"/>
        <gsplat name="room_instance" asset="room_cloud"/>
    </worldbody>
</motrix>
```

The repository example `examples/pro/3dgs_relighting/scene.xml` combines a point cloud, proxy mesh,
relighting, SSGI, and per-light projection switches. The runner `examples/pro/3dgs_relighting.py`
launches the renderer and lets you adjust the light direction with the arrow keys.


## Related References

-   {doc}`../main_function/render`
-   {doc}`../render/camera`
-   {doc}`../getting_started/mjcf_reference`
