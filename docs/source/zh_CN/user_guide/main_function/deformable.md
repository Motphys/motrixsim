# 🧽 柔性体仿真

{bdg-danger-line}`CPU 不支持` {bdg-success-line}`GPU 支持`

MotrixSim 支持模拟柔性体的弹性形变、塑性形变以及柔性体与刚体之间的相互作用。使用 [MSD](model_building.md) 可以定义柔性体的几何形状和材料属性，并设置刚柔耦合方式。

(deformable-example)=
```{figure} /_static/images/deformable/cushion.jpg
:alt: 五个方箱压在软垫上，左侧软垫压缩得更多
:width: 760px
:align: center
```

(deformable-modeling)=
## 使用 MSD 构建柔性体

下面以一个方箱和一块软垫为例，用物质点法（MPM）模拟软垫的形变。将五段代码依次保存到同一个 `cushion.py` 文件，运行后可在终端查看方箱中心的高度。

### 1. 创建地面和自由落体方箱

用 `msd.from_str` 把 MJCF 字符串读入可编辑的 `msd.World`。方箱边长 0.18 m，质量 1 kg，中心初始高度 0.65 m。`freejoint` 允许它自由平移和转动。

```python
import numpy as np

from motrixsim import msd
from motrixsim.gpu import SceneData, SceneModel

world = msd.from_str("""
<mujoco>
  <option timestep="0.004" gravity="0 0 -9.81"/>
  <worldbody>
    <geom type="plane" size="2 2 0.02" friction="0.6 0 0"/>
    <body name="box" pos="0 0 0.65">
      <freejoint/>
      <geom type="box" size="0.09 0.09 0.09" mass="1" friction="0.6 0 0"/>
    </body>
  </worldbody>
</mujoco>
""")
```

### 2. 配置仿真域和耦合方式

在同一个 `world` 中配置物质点法的背景网格。仿真域用世界坐标表示，网格间距为 0.04 m。启用双向耦合，让软垫的反作用力影响方箱。

```python
world.mpm_options = msd.MpmBuildOptions(
    msd.MpmSimulationDomain((-0.6, -0.6, -0.12), (0.6, 0.6, 1.0)),
    spacing=0.04,
)
world.simulate_option.coupling_method = msd.CouplingMethod.Staggered
```

### 3. 用材料点定义软垫形状

把 0.4 m × 0.4 m × 0.2 m 的软垫划分为 20 × 20 × 10 个小立方体，每个中心放一个材料点。第一层点的高度为 `dx / 2`，对应的材料体积从地面开始。

```python
dx = 0.02
xy = (np.arange(20) - 9.5) * dx
z = (np.arange(10) + 0.5) * dx
points = np.stack(np.meshgrid(xy, xy, z, indexing="ij"), axis=-1).reshape(-1, 3)
indices = np.arange(len(points), dtype=np.uint32)
world.assets.flexes["cushion"] = msd.Flex(points, 0, indices)
```

`msd.Flex` 保存可复用的几何。第二个参数 `0` 表示点元素，每个元素只引用一个顶点。`indices` 从零开始，按 `points` 的顺序引用全部 4,000 个点。

### 4. 赋予材料并创建实例

用 `msd.DeformableMaterial` 设置本构模型、密度和摩擦。每个点代表的初始体积是 `dx**3`，因此总质量为 `4000 × 300 × 0.02³ = 9.6 kg`。

```python
material = msd.DeformableMaterial(
    msd.ConstitutiveModel.fixed_corotated(youngs_modulus=5000, poisson_ratio=0.25),
    density=300,
    friction=[0.6, 0, 0],
)
properties = msd.MpmMaterialPointOptions(msd.MpmRestVolume.uniform(dx**3))
world.hierarchy.deformable_bodies.append(
    msd.DeformableBody(
        "cushion",
        material,
        name="cushion",
        priority=2,
        mpm=msd.MpmBodyOptions(material_points=properties),
    )
)
```

`DeformableBody` 的第一个参数引用 `world.assets.flexes` 中的几何资源，`name` 标识场景中的实例。把实例加入 `world.hierarchy.deformable_bodies` 后，模型才包含这块软垫。`priority` 用于选择接触材料参数。

### 5. 构建 GPU 模型并推进仿真

`SceneModel.from_world` 将场景构建为 GPU 模型，`SceneData` 保存可变状态。每步推进 0.004 s。读取位姿时，`[0, 2]` 取第一个仿真实例的 z 坐标。

```python
model = SceneModel.from_world(world)
data = SceneData(model)
box = model.get_body("box")
print(f"Material points: {len(points)}")
for step in range(1, 151):
    model.step(data)
    if step in (1, 80, 100, 150):
        height = box.get_pose(data).numpy()[0, 2]
        print(f"Step {step:3d}   box center z = {height:.4f} m")
```

按[安装指南](../getting_started/installation.md#install-from-repository)配置好 GPU 环境后，在文件所在目录运行 `uv run --extra gpu python cushion.py`。

```{figure} /_static/images/deformable/cushion-result.jpg
:alt: 终端输出显示软垫包含 4,000 个材料点，方箱中心高度先降后升
:width: 560px

方箱中心高度先降后升，表明方箱落到软垫上后弹起。
```

检查材料点数是否为 4,000。不同 GPU 上的高度读数可能略有差异。要改变回弹幅度，可保持材料点的位置和密度不变，调整[材料模型](#deformable-materials)中的杨氏模量。

(deformable-materials)=
## 选择材料模型

[软垫教程](#deformable-modeling)中的 `msd.DeformableMaterial` 把本构模型、密度和接触摩擦组合在一起。本构模型决定材料受力时如何变形、卸载后能恢复多少。先根据期望的现象选择模型，再调参数。

### 比较材料响应

下面两个示例分别用 `msd.ConstitutiveModel` 构造弹性体和橡皮泥。两种材料以相同的初速度撞向同一障碍物。观察撞击后哪些形变会保留下来。

| 实际仿真 | 模型与示例 | 观察重点 |
| --- | --- | --- |
| ![弹性块回弹](/_static/images/examples/thumbs/mpm_elastomer_box_impact.jpg) | [弹性体](../../../../examples/gpu/mpm_elastomer_box_impact.py) · `fixed_corotated` | 观察压缩后形状如何恢复。`youngs_modulus` 控制刚度，单位为 Pa。 |
| ![橡皮泥在边缘变形](/_static/images/examples/thumbs/mpm_plasticine_box_impact.jpg) | [橡皮泥](../../../../examples/gpu/mpm_plasticine_box_impact.py) · `plasticine` | 观察卸载后留下的形变。`yield_strain` 控制开始发生塑性形变的应变阈值。 |

在 [mpm_materials_comparison.py](../../../../examples/gpu/mpm_materials_comparison.py) 中，同一三肋压头同步压下并抬起两只同造型软体小鸭：左侧 Stable Neo-Hookean 超弹性样本回弹复原，右侧 Plasticine 橡皮泥保留三条永久压痕。

```bash
uv run --extra gpu python examples/gpu/mpm_materials_comparison.py
```

```{video} /_static/videos/mpm_materials_comparison.mp4
:poster: /_static/images/examples/thumbs/mpm_materials_comparison.jpg
:preload: none
:caption: 同一压头下 Stable Neo-Hookean 超弹性样本（左）与 Plasticine 橡皮泥（右）的形变与恢复对比
:playsinline:
:muted:
:width: 100%
```

### 杨氏模量对比

在 [mpm_youngs_comparison.py](../../../../examples/gpu/mpm_youngs_comparison.py) 中，五块软垫的尺寸、密度和泊松比相同，杨氏模量从左到右分别为 3、5、8、12 和 30 kPa。

```{figure} /_static/images/examples/thumbs/mpm_youngs_comparison.jpg
:alt: 五个相同的刚性方箱分别落向不同刚度的软垫
:width: 560px

在相同的冲击下，杨氏模量越小，软垫压缩得越多。
```

在[软垫教程](#deformable-modeling)中，将 `youngs_modulus` 从 `5000` 改为 `10000`，保持其他参数不变，重新运行脚本，观察软垫变硬后方箱高度的变化。

(deformable-grid)=
## 仿真域与背景网格

**材料点**随柔性体运动，携带质量、速度和形变等状态。每个子步中，MPM 求解器将质量和动量传到背景网格，在网格上更新运动，再将结果传回材料点。

[软垫教程](#deformable-modeling)中，`dx` 决定在软垫里放多少个点，`world.mpm_options.spacing` 决定网格单元的边长。

### 从软垫尺寸确定采样密度

| 设置 | 教程取值 | 影响 |
| --- | --- | --- |
| 材料点间距 `dx` | 0.02 m | 在 0.4 m × 0.4 m × 0.2 m 的体积内均匀排列 4,000 个点。 |
| 每点静止体积 | 0.000008 m³ | 与密度一起决定每个点代表的质量。均匀立方采样时取 `dx**3`。 |
| 网格间距 `spacing` | 0.04 m | 初始状态下，软垫内部一个完整网格单元对应约 2 × 2 × 2 个点。 |

想单独研究网格分辨率时，只调整 `spacing`。想保持外形和质量、增加材料点数量时，需要一起更新各轴的点数、点间距和每点静止体积。例如，将 `dx` 减半时，各轴点数翻倍，每点静止体积变为原来的八分之一。

### 留出运动空间

`msd.MpmSimulationDomain` 的两个参数分别是仿真域的下界和上界，使用世界坐标，单位为米。软垫的初始水平范围是 −0.2 m 到 0.2 m，教程把 x、y 两轴的范围都设为 −0.6 m 到 0.6 m，给受压后的横向扩张留出空间。

仿真域只限定网格范围。要托住软垫，还需在场景中放置地面。设置边界时，应覆盖材料点在整个仿真中的运动轨迹，并给邻近网格节点留出空间。若出现越界，先检查材料点的世界坐标、初速度和域边界。

### 选择存储方式和子步

- `msd.MpmGridBackend.Dense` 是默认值，适用于先验证范围较小的场景。
- `msd.MpmGridBackend.Sparse` 按块管理网格。材料只占仿真域一小部分时，可在相同分辨率下比较两种方式的内存占用。
- `max_substep_dt` 限制单个材料子步的时长，单位为秒。后端还会应用稳定性限制。改变网格间距或材料刚度后，重新检查子步数。

(deformable-coupling)=
## 刚柔耦合与接触

方箱压在软垫上时，软垫受压变形，方箱也受到软垫的反作用。耦合方式决定何时将反作用施加到方箱上，接触采样位置决定在哪里计算接触。两项设置都在构建模型前指定。

### 耦合方式

通过 `world.simulate_option.coupling_method` 设置双向耦合方式。设为 `None` 时，关闭双向耦合。

| `msd.CouplingMethod` | 刚体与柔性体的更新顺序 |
| --- | --- |
| `Staggered`（交错耦合） | 每个子步先更新刚体，再更新柔性体。柔性体产生的反作用在下一个子步施加到刚体上。 |
| `Multirate`（多速率耦合） | 在一个仿真步内，保持刚体边界固定，连续推进柔性体的多个子步。汇总各子步的反作用后，更新一次刚体。 |

### 接触采样位置

在 `msd.MpmBuildOptions` 中设置 `contact_method`，指定物质点法计算接触的位置。

- `msd.MpmContactMethod.Grid`（默认）在背景网格的节点上计算接触。
- `msd.MpmContactMethod.Particle` 在材料点上计算接触。[落箱与多层软垫示例](../../../../examples/gpu/mpm_box_stack.py)采用这种方式。

### 落箱示例的仿真结果

[落箱示例](../../../../examples/gpu/rigid_mpm_coupling.py)默认采用交错耦合。下表给出相同初始条件下两种耦合方式的实测结果。两次仿真都在背景网格节点上计算接触，仿真步长为 0.004 秒，每步包含两个材料子步，共运行 600 步。

| 方箱中心高度（m） | 交错耦合 | 多速率耦合 |
| --- | ---: | ---: |
| 最低点 `min_box_height` | 0.202 | 0.205 |
| 回弹峰值 `rebound_peak_height` | 0.332 | 0.328 |

在这组参数下，采用交错耦合时，方箱中心的最低点比采用多速率耦合时低约 3 毫米，回弹峰值高约 4 毫米。

:::{dropdown} 复现实测结果

在仓库根目录分别运行以下命令。

```bash
uv run --extra gpu python examples/gpu/rigid_mpm_coupling.py \
    --coupler staggered --headless --steps 600
uv run --extra gpu python examples/gpu/rigid_mpm_coupling.py \
    --coupler multirate --headless --steps 600
```

检查 JSON 输出中的 `finite` 是否为 `true`、`status` 是否为 `[0]`。`box_height` 表示最后一步的方箱中心高度。要观察软垫的压缩程度，可查看 `min_cushion_center_height`，它记录软垫顶面中心区域的最低平均高度。

```{figure} /_static/images/deformable/compare.jpg
:alt: 交错耦合和多速率耦合的数值输出
:width: 480px

两次仿真的 JSON 输出节选。
```
:::

### 硅胶摆锤撞击积木塔

在 [mpm_jelly_wrecking_ball.py](../../../../examples/gpu/mpm_jelly_wrecking_ball.py) 中，超弹性硅胶摆锤荡下撞击由方盒、圆柱和椭球搭成的 22 件刚体积木塔。撞击时软球受压变形并带动摆杆反向回弹，同时将冲量传给积木塔使其倒塌。

```bash
uv run --extra gpu python examples/gpu/mpm_jelly_wrecking_ball.py
```

```{video} /_static/videos/mpm_jelly_wrecking_ball.mp4
:poster: /_static/images/examples/thumbs/mpm_jelly_wrecking_ball.jpg
:preload: none
:caption: 超弹性硅胶摆锤与方盒、圆柱、椭球刚体积木塔之间的双向刚柔耦合
:playsinline:
:muted:
:width: 100%
```

### 臂力棒多材料接触与耦合

在 [mpm_power_twister.py](../../../../examples/gpu/mpm_power_twister.py) 中，场景放置了蓝、银、金三根刚度依次递增的弹性臂力棒，用于展示多柔性体之间的接触与相互作用。仿真先对三根臂力棒施加相同载荷进行弯曲，直观呈现不同材质在形变幅度上的差异；随后依次让两根臂力棒十字交叠并相互施压弯折，过程中接触面能够自然分离而不发生粘连或穿透，撤去载荷后三根臂力棒均平滑回弹复原。

```bash
uv run --extra gpu python examples/gpu/mpm_power_twister.py
```

```{video} /_static/videos/mpm_power_twister.mp4
:poster: /_static/images/examples/thumbs/mpm_power_twister.jpg
:preload: none
:caption: 三根不同刚度的弹性臂力棒先进行同载荷弯曲对比，再依次完成十字交叠互折与回弹
:playsinline:
:muted:
:width: 100%
```

(deformable-visualization)=
## 柔性体可视化

[落箱示例](../../../../examples/gpu/rigid_mpm_coupling.py)和弹性梁示例都用外层材料点作为三角网格的顶点。形变过程中，顶点之间的连接关系保持不变。[mpm_surface.py](../../../../examples/gpu/mpm_surface.py) 在初始化时用 `msd.DeformableRenderConfig` 配置表面和材质，每帧根据材料点的位置更新顶点和法线，并将网格数据写入 `data.render_deformable_geometry`。

```{figure} /_static/images/deformable/cushion-frames.jpg
:alt: 方箱下落、压入软垫和回弹时的完整模型
:width: 760px

方箱落下时，软垫中部下陷、两侧鼓起，随后回弹。
```

```{figure} /_static/images/examples/thumbs/mpm_beam_support.jpg
:alt: 不同支撑方式下两根弹性梁的弯曲轮廓
:width: 520px

在[弹性梁示例](../../../../examples/gpu/mpm_beam_support.py)中，中心支撑的梁两端下弯，两端支撑的梁跨中下弯。
```

### 观察机械臂抓取

[PiPER 海绵抓取示例](../overview/examples.md#mpm-grasping)默认显示带纹理的海绵。示例读取海绵的渲染网格和纹理坐标，将网格绑定到材料点，随材料点的运动更新顶点位置。加 `--particles` 可查看同一条轨迹中材料点的分布。

```{figure} /_static/images/examples/thumbs/piper_mpm_sponge_grasp.jpg
:alt: PiPER 夹爪刚刚松开海绵，海绵靠近桌面
:width: 520px

夹爪松开后，海绵受压的两侧逐渐恢复原状。
```
