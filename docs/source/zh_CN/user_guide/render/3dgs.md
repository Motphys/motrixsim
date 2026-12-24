# ✨ 3DGS 支持

MotrixSim 支持在 MJCF 场景中加载 3D Gaussian Splatting 点云资产，并在标准透明渲染路径中把点云实例绑定到 world 或指定 body 上。该能力适合把扫描得到的真实环境、物体外观或背景场景作为高保真视觉层，与 MotrixSim 的刚体、关节、碰撞体和传感器一起使用。

3DGS 点云与传统网格在同一帧中被一起渲染，构成一条**混合渲染管线**：扫描得到的真实环境以 3DGS
形式提供逼真的背景与外观，机器人、操作物体等需要参与物理仿真的对象仍由网格 `geom` 表示，并通过
IBL 与真实环境的光照保持一致。这条管线对机器人任务有直接意义：

-   **缩小 sim-to-real 差距**：相机传感器看到的是接近真实拍摄的画面，而非手工搭建的合成场景，
    有利于训练和验证视觉策略、VLA 等依赖图像输入的模型。
-   **低成本构建多样化场景**：只需扫描真实场景即可得到可用的仿真背景，省去逐物体建模与材质调校，
    便于批量生成用于导航、操作的训练环境。
-   **物理与视觉解耦**：高保真外观由 3DGS 承担，碰撞与动力学仍使用简化几何，既保证渲染真实度，
    又不牺牲仿真性能与可控性。

## 演示视频

```{video} /_static/videos/g1-3dgs-mix.mp4
:caption: G1 与 3DGS 场景混合渲染效果
:nocontrols:
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

## 支持范围

-   在 `<asset>` 中声明可复用的 3DGS 点云资产。
-   在 `<worldbody>` 或任意 `<body>` 下创建 3DGS 实例。
-   支持 `.ply` 和 `.gcloud` 点云文件。
-   支持位置、旋转、缩放、透明度、splat 尺寸倍率和可见性 group。
-   当 3DGS 实例挂在运动 body 下时，渲染位姿会随该 body 同步更新。
-   支持通过相机渲染和常规 `RenderApp` 同步流程显示 3DGS 内容。

上述点云资产、实例和标准透明渲染路径无需 PRO 授权。重光照、3DGS 阴影和 High、Low、Proxy 等扩展路径见下文。

3DGS 只提供视觉表示，不会自动生成碰撞形状或惯量。需要参与物理仿真的物体仍应使用常规 `geom`、`body/inertial` 和碰撞相关配置。

## MJCF 写法

首先在 `<asset>` 中定义一个 `gsplat` 资产，然后在 `<worldbody>` 或某个 `<body>` 下通过 `asset` 引用它：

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

`asset/gsplat` 用于定义点云文件：

| 属性           | 说明                              |
| :------------- | :-------------------------------- |
| `name`         | 点云资产名，供 `body/gsplat` 引用 |
| `file`         | `.ply` 或 `.gcloud` 文件路径      |
| `max_sh_degree` | 球谐阶数上限，可选 `0` 至 `3` 或 `auto`，默认 `0` |
| `content_type` | 可选的媒体类型覆盖                |

`body/gsplat` 用于创建实例：

| 属性                                                | 说明                                   |
| :-------------------------------------------------- | :------------------------------------- |
| `name`                                              | 可选实例名                             |
| `asset`                                             | 引用的 `asset/gsplat` 名称             |
| `pos`                                               | 点云实例局部坐标系位置，默认 `0 0 0`   |
| `quat` / `euler` / `axisangle` / `xyaxes` / `zaxis` | 点云实例局部坐标系旋转                 |
| `scale`                                             | 三轴缩放，默认 `1 1 1`                 |
| `opacity`                                           | 全局透明度倍率，默认 `1`               |
| `splatscale`                                        | Gaussian covariance 缩放倍率，默认 `1` |
| `group`                                             | 可见性分组，默认 `0`                   |

## IBL 烘焙

为了让 3DGS 点云中放置的刚体（机器人、物体等）能融入扫描场景的真实光照，MotrixSim 提供
`mx-ibl-bake` 命令：它从 3DGS `.ply` 或 `.gcloud` 点云捕获环境贴图，并烘焙为基于图像的光照
（Image-Based Lighting, IBL）所需的 KTX2 贴图。烘焙出的 diffuse / specular 贴图随后在 MJCF
里以环境贴图的形式引用，为 PBR 材质提供与点云一致的环境光与反射。

下图对比了同一场景中关闭与开启环境光照的渲染效果：关闭时（上）只剩内置 headlight，机器人偏暗
且与背景点云的光照割裂；开启后（下），机器人受到点云环境的漫反射与高光影响，金属材质呈现出与
房间一致的反射与亮度。

```{figure} /_static/images/pro/env_light_compare.jpg
:width: 80%
:align: center

关闭（上）与开启（下）IBL 环境光照的渲染对比
```

使用该工具需要安装 `gs-ibl` extra：

```bash
uv add "motrixsim[gs-ibl]"
```

### 烘焙命令

基础用法：

```bash
uv run mx-ibl-bake \
    --ply assets/office_scan.ply \
    --out assets/office_ibl \
    --auto-center bounds \
    --resolution 1024
```

常用参数：

| 参数                   | 说明                               |
| :--------------------- | :--------------------------------- |
| `--ply`                | 输入 `.ply` 或 `.gcloud` 点云路径  |
| `--out`                | 输出目录                           |
| `--center X Y Z`       | 手动指定 probe 位置                |
| `--auto-center mean`   | 使用点云均值作为 probe 位置        |
| `--auto-center bounds` | 使用点云包围盒中心作为 probe 位置  |
| `--resolution`         | 捕获分辨率                         |
| `--near` / `--far`     | 捕获相机近远裁剪面                 |
| `--debug`              | 保留六面捕获图和 `environment.png` |

默认烘焙完成后只保留两个 KTX2 文件：

```text
assets/office_ibl/
├── diffuse.ktx2    # 漫反射辐照度（irradiance）环境贴图
└── specular.ktx2   # 高光预过滤（prefiltered）环境贴图
```

需要检查捕获质量时再使用 `--debug` 保留 `capture/` 下的六面图和合成的 `environment.png`。

### 在 MJCF 中使用烘焙结果

烘焙出的 `diffuse.ktx2` 和 `specular.ktx2` 在 MJCF 中通过 `<asset>` 下的 `texture` 元素引用：
分别使用 `type="envdiff"`（漫反射环境贴图）和 `type="envspec"`（高光环境贴图）。文件路径相对于
`compiler` 的 `texturedir`：

```xml
<motrix model="gsplat_scene_ibl">
    <!-- 在已有的 3DGS 场景基础上叠加 IBL，可以用 include 复用 -->
    <include file="scene.xml"/>

    <compiler texturedir="."/>

    <asset>
        <texture name="env_diff" type="envdiff" file="office_ibl/diffuse.ktx2"/>
        <texture name="env_spec" type="envspec" file="office_ibl/specular.ktx2"/>
    </asset>

    <visual>
        <!-- 已有 IBL 时通常调暗内置 headlight，避免双重打光 -->
        <headlight diffuse="0.2 0.2 0.2" ambient="0.05 0.05 0.05" specular="0 0 0"/>
        <!-- 控制环境贴图对场景的整体光照强度 -->
        <map envmapintensity="1000"/>
        <!-- HDR 环境贴图建议配合 tonemapping 一起使用 -->
        <tonemapping method="aces"/>
    </visual>
</motrix>
```

关键点：

-   只要 `<asset>` 中声明了 `envdiff` / `envspec` 两个 texture，渲染器就会自动把它们作为场景的
    IBL 环境光，无需在 `geom` 上手动绑定；diffuse 与 specular 应成对提供。
-   环境贴图只影响使用 PBR 材质的常规 `geom` 的受光，不会改变 3DGS 点云本身的外观（点云已包含
    其自身的烘焙颜色）。其作用是让放进场景的刚体与点云环境光照一致。
-   `envmapintensity` 控制环境贴图的整体强度，需要与烘焙时的曝光相匹配；偏暗或偏亮时优先调节
    该值，再考虑重新烘焙。
-   KTX2 为 HDR 贴图，建议搭配 `<tonemapping>` 把高动态范围映射到显示范围；可选地再叠加
    `<ssgi>` 等屏幕空间全局光照以增强真实感。

基础 IBL 场景可参考仓库中的 `examples/assets/nav_scene_1/scene_ibl.xml`。它只使用标准 3DGS 和
环境光照配置，适合先验证 IBL 贴图路径与材质效果。

完整 PRO 示例可参考仓库中的 `examples/pro/3dgs_relighting/scene.xml`，它组合了 3DGS、代理网格、
IBL、SSGI、重光照和逐灯投影配置。对应的运行脚本是 `examples/pro/3dgs_relighting.py`。运行该示例
需要带 PRO 3DGS 扩展的 MotrixSim SDK，标准 SDK 会忽略 PRO MJCF 属性并回退到基础 3DGS 路径。可从仓库根目录执行：

```bash
uv run python examples/pro/3dgs_relighting.py
```

## 重光照与阴影

<p class="motphys-pro-license-note">🔒 本节介绍的 PRO 3DGS 扩展需要商业或学术授权（license），<a class="pro-license-btn">联系 Motphys 获取授权</a></p>

MotrixSim Pro 的 3DGS 扩展可以使用场景中的 PBR 光源重新计算点云亮度，并把点云加入光源的阴影图。
`relighting="false"` 时，点云保留采集颜色，同时可以接受场景中非 3DGS 对象（例如普通网格）投射的阴影。
`relighting="true"` 时，点云根据场景光源计算表面光照。设置 `selfshadow="true"` 可启用高斯自阴影，
且仅在重光照开启时生效。
`relighting` 和 `selfshadow` 默认均为 `false`，需要显式设为 `true` 才会启用对应功能。

重光照质量取决于高斯重建质量。点云位置、朝向（法线）等属性越准确，光照、阴影和遮挡结果越可靠；重建误差会直接表现为光照方向、阴影边界和明暗细节的偏差。

下面的对比图展示同一场景在关闭和开启 `relighting` 时的效果：

| `relighting="false"` | `relighting="true"` |
| :---: | :---: |
| ![关闭重光照时的 G1 3DGS 效果](/_static/images/pro/g1-3dgs-relight-off.png) | ![开启重光照时的 G1 3DGS 效果](/_static/images/pro/g1-3dgs-relight-on.png) |

`<visual><gsplat>` 下的 High、Low、Proxy、重光照、3DGS 阴影和相关剔除设置属于 PRO 渲染路径。
资产级的 `normal`、`surface` 和 `proxymesh` 也只在 PRO 路径中生效。授权失效后，运行中的场景会
回退到标准透明 3DGS，点云的几何和颜色继续可用。

```{video} /_static/videos/g1-3dgs-relight.mp4
:caption: G1 3DGS 重光照与阴影效果
:poster: /_static/images/pro/g1-3dgs-relight-on.png
:nocontrols:
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

### 选择渲染路径

在 `<visual>` 下添加 `<gsplat>`，为场景中的所有 3DGS 实例选择渲染路径和光照选项：

| 属性 | 说明 | 默认值 |
| :--- | :--- | :--- |
| `quality` | `high` 使用计算投影和分块混合；`low` 使用光栅化深度、法线和颜色；`proxy` 使用点云颜色，并使用代理网格提供深度、法线和阴影 | `high` |
| `relighting` | 根据场景 PBR 光源计算点云表面光照；关闭时保留采集颜色，并接受非 3DGS 对象投射的阴影 | `false` |
| `selfshadow` | 在重光照开启时启用高斯点云自阴影 | `false` |
| `cast3dgsshadow` | 允许点云和代理网格写入光源的 3DGS 阴影图 | `true` |
| `brightnessmultiplier` | 重光照时的线性 RGB 倍率，必须是非负有限数 | `1.0` |
| `opacitycull` | 有效不透明度低于该阈值的 splat 会从 High、Low 和 Proxy 路径中剔除，取值范围为 `[0, 1]` | `0` |
| `nearcull` | High 和 Low 路径的近裁面剔除距离，设为 `0` 可关闭 | `0.2` |
| `occlusioncull` | High 主相机使用历史深度剔除被遮挡的 splat | `false` |

`proxy` 路径可以在 `<asset><gsplat>` 中提供代理网格。代理网格只参与渲染深度、法线和阴影，
不会改变物理碰撞体。未提供代理网格时，点云仍可绘制颜色，但没有代理网格提供的深度、法线和阴影。
`nearcull` 是场景级 `<visual><gsplat>` 设置，会作用于场景中的所有 3DGS 实例。`<worldbody><gsplat>`
实例没有单独的 `nearcull` 覆盖项。

### 控制逐灯投影

在 `<light>` 上设置 `cast3dgsshadow`，可以单独控制该光源是否接收 3DGS 投影。该属性默认值为 `true`。
场景级和逐灯开关必须同时为 `true`，点云和代理网格才会写入该光源的阴影图。`castshadow` 仍然控制普通网格的投影：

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

将 `<visual><gsplat cast3dgsshadow="false"/>` 设为 `false` 会关闭整个场景的 3DGS 投影；将某个
光源的 `cast3dgsshadow` 设为 `false` 只会关闭该光源的 3DGS 投影。两种设置都不影响普通网格的
`castshadow`。

### 为重光照准备点云资产

`<asset><gsplat>` 支持以下与重光照相关的属性：

| 属性 | 说明 |
| :--- | :--- |
| `normal` | High 和 Low 路径的法线来源。可选 `file`、`smooth` 或 `shortest_axis`，默认 `file` |
| `surface` | 设为 `true` 后读取 PLY 中的 `f_sm`、`f_sr` 和 `f_st` 通道，用于逐 splat 的金属度、粗糙度和透明度 |
| `proxymesh` | 代理网格资产名，用于 Proxy 路径的深度、法线和阴影 |

下面的配置启用 High 重光照、自阴影和逐灯 3DGS 投影，并为 Proxy 路径准备代理网格：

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

仓库中的 `examples/pro/3dgs_relighting/scene.xml` 展示了点云、代理网格、重光照、SSGI 和逐灯投影
开关的组合用法，`examples/pro/3dgs_relighting.py` 负责启动渲染并通过方向键调整光照方向。


## 相关参考

-   {doc}`../main_function/render`
-   {doc}`../render/camera`
-   {doc}`../getting_started/mjcf_reference`
