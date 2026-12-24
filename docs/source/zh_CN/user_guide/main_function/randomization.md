# 🎲 参数随机化

{bdg-success-line}`CPU 完全支持` {bdg-warning-line}`GPU 部分支持`

MotrixSim 提供了参数随机化（Domain Randomization）能力，允许您在多环境并行仿真中为每个实例设置不同的物理参数。这对于 Sim-to-Real 迁移和强化学习训练至关重要。

## 支持的随机化参数总览

| 属性         | 对象         | 设置方法                         | 获取方法                                 | 数据维度                          | CPU | GPU |
| :----------- | :----------- | :------------------------------- | :--------------------------------------- | :-------------------------------- | :-: | :-: |
| 质量         | `Link`       | `set_mass_override`              | `get_mass_override`                      | `(batch,)`                        | ✅  | ✅  |
| 质心         | `Link`       | `set_center_of_mass_override`    | `get_center_of_mass_override`            | `(batch, 3)`                      | ✅  | ✅  |
| 惯量张量     | `Link`       | `set_inertia_override`           | `get_inertia_override`                   | `(batch, 6)`                      | ✅  | ❌  |
| 主惯量+主轴  | `Link`       | `set_principal_inertia_override` | —                                        | `(batch, 3)` + `(batch, 4)`       | ✅  | ❌  |
| 摩擦力       | `Geom`       | `set_friction_override`          | `get_friction_override`                  | `(batch, 3)`                      | ✅  | ✅  |
| 接触阻抗     | `Geom`       | `set_contact_impedance_override` | `get_contact_impedance_override`         | `(batch, 5)`                      | ✅  | ✅  |
| 接触响应     | `Geom`       | `set_contact_response_override`  | `get_contact_response_override`          | `(batch, 2)`                      | ✅  | ✅  |
| 几何体尺寸   | `Geom`       | `set_size_override`              | `get_size_override`                      | `(batch, N)`                      | ✅  | ✅  |
| 几何体启停   | `Geom`       | `set_active_override`            | `get_active_override`                    | `(batch,)`                        | ✅  | ❌  |
| 几何体位姿   | `Geom`       | `set_pose_override`              | `get_pos_override` / `get_quat_override` | `(batch, 3)` + `(batch, 4)`       | ✅  | ❌  |
| 电枢惯量     | `Joint`      | `set_armature_override`          | `get_armature_override`                  | `(batch,)`                        | ✅  | ✅  |
| 关节摩擦损耗 | `Joint`      | `set_frictionloss_override`      | `get_frictionloss_override`              | `(batch,)`                        | ✅  | ✅  |
| 被动关节阻尼 | `Joint`      | `set_damping_override`           | `get_damping_override`                   | `(batch,)`                        | ✅  | ✅  |
| 比例增益     | `Actuator`   | `set_kp_override`                | `get_kp_override`                        | `(batch,)`                        | ✅  | ✅  |
| 阻尼增益     | `Actuator`   | `set_damping_override`           | `get_kd_override`                        | `(batch,)`                        | ✅  | ✅  |
| 输出力范围   | `Actuator`   | `set_force_range_override`       | `get_force_range_override`               | `(batch, 2)`                      | ✅  | ❌  |
| 重力         | `SceneModel` | `set_gravity_override`           | `get_gravity_override`                   | `(batch, 3)`                      | ✅  | ✅  |

```{note}
所有 override 方法都作用于 `SceneData`，不会修改 `SceneModel` 本身。这使得同一个模型可以在不同实例中使用不同的参数。
```

```{note}
GPU 支持按环境设置和读取重力、关节参数、几何体摩擦力、几何体尺寸、接触阻抗和接触响应。这些参数的 getter 返回 `warp.array`，调用 `.numpy()` 可将结果复制到主机。

GPU 支持调整球体、胶囊体、圆柱体和长方体的尺寸。接触阻抗和接触响应适用于采用阻抗模型的软接触。

执行器 Kp 和阻尼 override 仅适用于目标为 joint 或 floating_base 的 position actuator。Motor、Velocity 等其他执行器类型，以及 tendon / link target，会抛出 `ValueError`。
```

## 核心概念

参数随机化通过 **Override API** 实现。Override 作用于 `SceneData` 而非 `SceneModel`，这意味着同一个模型的不同仿真实例可以拥有不同的物理参数，而无需重新加载模型。

基本使用模式：

```python
# 创建批量仿真数据
data = mtx.SceneData(model, batch=(16,))

# 获取模型对象
link = model.get_link("body_name")

# 设置 override（shape 包含 batch 维度）
mass = np.random.uniform(0.1, 10.0, size=(16,))
link.set_mass_override(data, mass)

# 读取 override
mass_get = link.get_mass_override(data)
```

## 支持的随机化参数

### 连杆参数

#### 质量随机化

通过 `Link.set_mass_override` 修改连杆质量。质量、质心和关于质心的惯量张量是相互独立的运行时属性，因此修改质量不会隐式缩放惯量张量。

```{figure} /_static/images/examples/randomize_mass.jpg
:width: 100%
:align: center
```

```{literalinclude} ../../../../examples/randomize/mass.py
:language: python
:dedent:
:lines: 27-47
```

完整示例：[`examples/randomize/mass.py`](../../../../examples/randomize/mass.py)

#### 质心随机化

通过 `Link.set_center_of_mass_override` 修改连杆质心位置，影响物体的旋转行为和稳定性。

```{figure} /_static/images/examples/randomize_com.jpg
:width: 100%
:align: center
```

```python
com_offset = np.zeros((16, 3), dtype=np.float32)
com_offset[:, 0] = np.random.uniform(-0.25, 0.25, 16)
link.set_center_of_mass_override(data, com_offset)
```

完整示例：[`examples/randomize/com.py`](../../../../examples/randomize/com.py)

#### 惯量张量随机化

通过 `Link.set_inertia_override` 设置 link 局部坐标系中、关于当前质心的转动惯量张量。六个分量采用与 MJCF `fullinertia` 一致的 `[Ixx, Iyy, Izz, Ixy, Ixz, Iyz]` 顺序。输入形状为 `(6,)` 时广播到所有实例，为 `(*data.shape, 6)` 时逐实例设置。质量和质心保持不变。

```python
periods = np.linspace(2.5, 8.0, 16, dtype=np.float32)
omega = 2 * np.pi / periods
axis_inertia = (stiffness + np.sqrt(stiffness**2 - damping**2 * omega**2)) / (2 * omega**2)
inertia = np.zeros((16, 6), dtype=np.float32)
inertia[:, 0] = axis_inertia  # Ixx
inertia[:, 1] = axis_inertia  # Iyy
inertia[:, 2] = axis_inertia  # Izz
link.set_inertia_override(data, inertia)
```

完整示例：[`examples/randomize/inertia.py`](../../../../examples/randomize/inertia.py)

#### 主惯量随机化

通过 `Link.set_principal_inertia_override` 以主惯量加主轴姿态的形态随机化惯量张量。它是 `set_inertia_override` 的便捷写法：两组输入在一次调用中原子合成为 `I = R @ diag(principal_moments) @ R.T`（关于当前质心、表达在 link 局部坐标系）。`principal_moments` 形状为 `(3,)` 或 `(*data.shape, 3)`；`principal_axes` 是把主轴坐标系旋转到 link 局部坐标系的 `[x, y, z, w]` 四元数，形状为 `(4,)` 或 `(*data.shape, 4)`。四元数在内部归一化，两个参数各自独立支持广播或逐实例输入。

```python
moments = np.zeros((16, 3), dtype=np.float32)
moments[:, 0] = axis_inertia
moments[:, 1] = axis_inertia * np.random.uniform(1.0, 1.4, 16)
moments[:, 2] = axis_inertia * np.random.uniform(1.0, 1.4, 16)

angles = np.random.uniform(-np.pi, np.pi, 16).astype(np.float32)
axes = np.zeros((16, 4), dtype=np.float32)
axes[:, 2] = np.sin(angles / 2)
axes[:, 3] = np.cos(angles / 2)

link.set_principal_inertia_override(data, moments, axes)
```

读取有效张量仍使用 `get_inertia_override`（canonical getter）：主惯量出现重根（例如球对称）时主轴方向不唯一，因此不提供主惯量形态的 getter。

### 几何体参数

#### 摩擦力随机化

通过 `Geom.set_friction_override` 修改几何体的摩擦系数。CPU 与 GPU 均接受三维向量 `(slide, spin, roll)`，支持 `(3,)` 广播或 `(batch, 3)` 按环境设置；包含负值或非有限分量的行会保留原值，显式 `<pair>` 接触对仍优先使用自身材质参数。

在仓库根目录选择一个通道运行。四个环境的初速度相同，从左到右只有选定的摩擦系数增大。观察下方曲线：系数越大，速度下降越快。旋转摩擦使用 `condim="4"`，滚动摩擦使用 `condim="6"`。

```bash
uv run python examples/randomize/friction.py --parameter slide
uv run python examples/randomize/friction.py --parameter spin
uv run python examples/randomize/friction.py --parameter roll
```

```{video} /_static/videos/randomize/friction.mp4
:poster: ../../_static/images/examples/randomize_friction.jpg
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

滑动摩擦：比较滑块的滑行距离和线速度。

```{video} /_static/videos/randomize/friction_spin.mp4
:poster: ../../_static/images/examples/randomize_friction_spin.webp
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

旋转摩擦：观察转盘上的标记和角速度曲线。

```{video} /_static/videos/randomize/friction_roll.mp4
:poster: ../../_static/images/examples/randomize_friction_roll.webp
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

滚动摩擦：比较小球的滚动距离和线速度。

```python
geom = model.get_geom("sample")
frictions = np.zeros((4, 3), dtype=np.float32)
frictions[:, 0] = [0.01, 0.04, 0.08, 0.16]  # slide friction
geom.set_friction_override(data, frictions)
```

完整示例：[`examples/randomize/friction.py`](../../../../examples/randomize/friction.py)

#### Panda 抓放中的三通道摩擦

Panda 抓取一个质心位于球心的均匀实心球。搬运时，夹爪绕两指的夹持轴倾转 45° 再回正，随后一边向前移动一边松爪。球通过指尖接触获得向前的速度。四个环境使用相同的指令和初始状态，指尖和放置台均使用 `condim="6"`。

```bash
uv run python examples/randomize/friction_grasp.py
```

```{video} /_static/videos/randomize/friction_grasp.mp4
:poster: ../../_static/images/examples/friction_grasp.jpg
:playsinline:
:muted:
:loop:
:width: 100%
```

虚线表示基准轨迹。每列只降低一项摩擦参数。

- **左侧，指尖滑动摩擦**。球在提起时沿指尖滑落，抬升高度随之下降。
- **中间，指尖旋转摩擦**。夹爪倾转时，球的转动跟不上夹爪。曲线显示球相对夹爪的转角大小，开始松爪时保留读数。
- **右侧，台面滚动摩擦**。球带着向前的速度落台，滚动阻力越小，球滚得越远。曲线从 3.30 s 开始测量球心的水平位移，排除松爪后短暂的下落和初始滑动。

完整示例见 [`friction_grasp.py`](../../../../examples/randomize/friction_grasp.py)。

#### 接触阻抗与响应随机化

{bdg-success-line}`CPU 完全支持` {bdg-success-line}`GPU 完全支持`

在软接触模型中，用 `Geom.set_contact_response_override` 调整接触弹簧的响应时间和阻尼比，用 `Geom.set_contact_impedance_override` 调整接触约束的阻抗曲线。可以为同一模型的不同环境设置不同的接触软硬程度，比较支撑变形和回弹。

下面的模型让 1 kg 盒体从刚好接触地面的高度开始沉降。盒体的 `priority="1"` 高于地面，使这组接触采用盒体的接触参数。在仓库根目录运行下方 Python 代码，加载模型并设置四个环境的接触响应：

```{literalinclude} ../../../../examples/assets/randomize/contact_parameters.xml
:language: xml
```

```python
import motrixsim as mx
import numpy as np

model = mx.load_model("examples/assets/randomize/contact_parameters.xml")
data = mx.SceneData(model, batch=(4,))
geom = model.get_geom("box_geom")
response = np.array([[0.02, 1.0], [0.04, 1.0], [0.08, 1.0], [0.16, 1.0]], dtype=np.float32)
geom.set_contact_impedance_override(data, [0.5, 0.5, 0.01, 0.5, 2.0])
geom.set_contact_response_override(data, response)
np.testing.assert_allclose(geom.get_contact_response_override(data), response)
```

- **响应 `[timeconst, dampratio]`**：时间常数单位为秒，阻尼比无量纲，两项均为有限正数。固定阻尼比和阻抗时，增大时间常数会减小接触弹簧刚度；本例中盒体沉入地面的深度增加。调整接触响应时，阻抗曲线保持不变。
- **阻抗 `[d0, dmax, width, middle, power]`**：`d0` 和 `dmax` 控制曲线两端的阻抗；`width` 是约束违反量过渡带的宽度（本例为米），`middle` 和 `power` 控制过渡形状。`d0 ∈ [0, 1]`、`dmax ∈ (0, 1]`、`width > 0`、`middle ∈ (0, 1)`、`power ≥ 1`，所有分量均须有限。调整阻抗时，接触弹簧的刚度和阻尼保持不变。

[MJCF](../getting_started/mjcf_reference.md) 的 `body/geom` 属性指定模型默认值，运行时可按环境覆盖：

| MJCF 属性 | 运行时参数 |
| --- | --- |
| `solref="timeconst dampratio"` | `contact_response=[timeconst, dampratio]` |
| `solimp="d0 dmax width middle power"` | `contact_impedance=[d0, dmax, width, middle, power]` |

`solref` 也支持用负值直接指定刚度和阻尼，`set_contact_response_override` 只接受正值格式。

要单独比较阻抗，将响应统一设置为 `[0.08, 1.0]`，再逐环境设置恒定阻抗曲线：

```python
geom.set_contact_response_override(data, [0.08, 1.0])
impedance = np.array([[d, d, 0.01, 0.5, 2.0] for d in [0.2, 0.5, 0.8, 0.95]], dtype=np.float32)
geom.set_contact_impedance_override(data, impedance)
np.testing.assert_allclose(geom.get_contact_impedance_override(data), impedance)
```

要为当前数据视图中的所有环境设置相同的参数，传入形状为 `(2,)` 的接触响应或 `(5,)` 的阻抗参数，系统会将其广播到所有环境。要为每个环境分别设置参数，接触响应和阻抗的输入形状分别为 `(*data.shape, 2)` 和 `(*data.shape, 5)`。

通过 getter 读取各环境当前生效的参数。未设置覆盖值时，返回模型默认值。在 CPU 上，`geom.contact_response` 和 `geom.contact_impedance` 始终返回编译后的模型默认值。

使用时注意：

- 这两组 API 作用于 impedance 软接触。hard contact 的 setter 会保留原值，getter 会抛出 `ValueError`。显式 `contact/pair` 使用自己的参数，应在模型定义中配置。
- 实际接触参数还取决于参与接触的两个几何体及其优先级。GPU 按几何体存储覆盖值。在 CPU 上，多个几何体若共享同一底层物理材质槽，则最后写入该槽的值生效。MJCF 的视觉 `material` 引用与该物理材质槽是不同概念。
- 如果某个环境的参数值不符合要求，该环境仍使用原来的参数；形状不匹配会抛出 `ValueError`。写入后用 getter 检查结果。时间常数按输入使用，请结合步长选择稳定参数，本例步长为 0.002 s。
- 编译后的响应由弹簧系数推导，不能表示为有限正响应的值会包含诊断标记 `dampratio=-1`；这类值不能直接写回 response setter。

在仓库根目录分别运行两个对照：

```bash
uv run python examples/randomize/contact_parameters.py --parameter response
uv run python examples/randomize/contact_parameters.py --parameter impedance
```

每个窗口循环播放 3 秒实验。`response` 中四个盒体的最终中心高度约为 0.248、0.242、0.219、0.124 m；时间常数越大，沉降越深。`impedance` 中最终高度约为 0.200、0.219、0.237、0.247 m；恒定阻抗越高，沉降越小。视频中的曲线显示仿真实测的盒体中心高度。示例刻意放大软接触沉降，便于比较参数效果。

```{video} /_static/videos/randomize/contact_response.mp4
:poster: ../../_static/images/examples/randomize_contact_response.webp
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

虚线标出盒体顶面的初始高度，实线标出地面。下方按从左到右的顺序列出时间常数和实时中心高度。

```{video} /_static/videos/randomize/contact_impedance.mp4
:poster: ../../_static/images/examples/randomize_contact_impedance.webp
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

从左到右阻抗增大，盒体沉降量减小。

添加 `--headless` 可只运行一次并检查数值关系、getter 和两种 reset 行为。`data.reset(model, reset_overrides=False)` 保留覆盖；`data.reset(model)` 恢复模型默认值。完整示例：[`contact_parameters.py`](../../../../examples/randomize/contact_parameters.py)。

#### 几何体尺寸随机化

在 CPU 上，通过各几何体子类的 `set_size_override` 方法修改碰撞体尺寸。在 GPU 上，使用 `Geom.set_size_override`。下表中的椭球体仅支持在 CPU 上调整尺寸。

```{figure} /_static/images/examples/randomize_geom_size.jpg
:width: 100%
:align: center

每行对应一种几何体。七列从左到右按尺寸区间采样，每 2.5 秒重新采样并释放。
```

| 几何体类型      | size 维度 | 含义           |
| :-------------- | :-------- | :------------- |
| `GeomSphere`    | 1         | 半径           |
| `GeomCapsule`   | 2         | 半径, 半高     |
| `GeomCuboid`    | 3         | X/Y/Z 方向半长 |
| `GeomCylinder`  | 2         | 半径, 半高     |
| `GeomEllipsoid` | 3         | X/Y/Z 方向半径 |

```python
from motrixsim import GeomSphere

sphere = model.get_geom("sphere")
assert isinstance(sphere, GeomSphere)
radii = np.linspace(0.2, 0.55, 7, dtype=np.float32)[:, None]
sphere.set_size_override(data, radii)
```

完整示例：[`examples/randomize/geom_size.py`](../../../../examples/randomize/geom_size.py)

#### 几何体形状随机化

通过 `Geom.set_shape_override` 为每个批量实例独立选择 primitive 碰撞与渲染形状。Primitive id 顺序与 `Shape.types()` 一致。所有数组参数（`shape`、`size`、`variant`）的 batch 维度必须与 `data` 完全一致，不接受单值广播。Mesh 候选必须在构建 Model 前通过 `msd.World.mesh_variant_sets` 注册（每个 set 是一个持有有序 `meshes` 列表的 `msd.GeometryMeshVariantSet`），几何体通过 `msd.Geometry.mesh_variant_set` 按名字引用某个 set，选择时传入 set 内的候选序号；`model.mesh_variant_sets` 返回各 set 的有序候选资产名（位置即序号），持久化配置建议保存资产名、使用时再解析为序号。MJCF 暂不提供 variant 声明语法。

```python
from motrixsim import DisjointIndices, Shape

# 每个数据实例一个 Shape 序号，数组长度必须与 data batch 一致
shape_ids = np.resize(
    np.array([Shape.Sphere, Shape.Cylinder, Shape.Capsule, Shape.Cuboid], dtype=np.int64),
    16,
)
geom.set_shape_override(data, shape_ids)

# 按 set 内序号选择 mesh 候选，候选资产名的位置即序号
candidates = model.mesh_variant_sets[geom.mesh_variant_set]
geom.set_shape_override(
    data[DisjointIndices([0])],
    np.array([Shape.Mesh], dtype=np.int64),
    variant=np.array([candidates.index("tetra")], dtype=np.int64),
)
```

`RenderApp.sync(data)` 会将 visual geometry 同步为 effective selection。Mesh variant 渲染对应的 source Mesh；collision cooking hull 仍只是内部物理表示。

#### 几何体启停随机化

通过 `Geom.set_active_override` 让某个几何体在部分实例上不存在（absent slot）：无碰撞、无 raycast 命中、不渲染。它独立于形状选择，对所有几何体开放（包括不可换形的 Plane/HField/SDF/mesh），禁用期间的 shape/size/pose override 原样保留，重新启用即恢复。适合表达"canonical 模型有该槽位、部分实例的资产变体没有该零件"的场景（如无头工具的 head 槽）。

```python
# 混合禁用：实例 0 无 head 零件，实例 1 正常
geom.set_active_override(data, np.array([False, True]))
# 标量广播：全部实例禁用 / 启用
geom.set_active_override(data, False)
```

`get_active_override(data)` 返回 `(*data.shape,)` 的布尔数组。active 不联动质量属性；需要联动惯量时配合 `Link.set_inertia_override`。

完整示例：[`examples/randomize/geom_shape.py`](../../../../examples/randomize/geom_shape.py)

#### 几何体位姿随机化

通过 `Geom.set_pose_override` 替换每个批量实例的局部 `pos`/`quat`（相对父 link 的安装位姿）。位姿是替换式语义：与形状/尺寸 override 相互独立，mesh 候选自身的 asset 变换仍在其上叠加。`pos` 支持 `(3,)` 广播或 `(*data.shape, 3)`，`quat` 为 `[i, j, k, w]` 顺序、支持 `(4,)` 广播或 `(*data.shape, 4)`，内部归一化；非法输入（NaN/零范数四元数）的实例被静默忽略。

```python
geom.set_pose_override(
    data,
    np.array([[0.0, 0.0, 0.05], [0.0, 0.0, -0.05]], dtype=np.float32),
    np.array([[0, 0, 0, 1], [0, 0, 0, 1]], dtype=np.float32),
)
```

Getter `get_pos_override(data)` / `get_quat_override(data)` 分别返回 `(*data.shape, 3)` 与 `(*data.shape, 4)`（`[i, j, k, w]`），支持 `out=` 预分配缓冲。

### 关节参数

#### 电枢惯量随机化

通过 `Joint.set_armature_override` 修改关节的电枢惯量（虚拟转动惯量），影响关节的动态响应速度。

```{video} /_static/videos/randomize/armature.mp4
:poster: ../../_static/images/examples/randomize_armature.jpg
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

从左到右，转臂的振荡周期约为 4、6、8、10 秒。比较同一时间内各条曲线的振荡次数。

```python
joint = model.get_joint("rotor_joint")
armature = np.array([0.13, 1.39, 3.16, 5.44], dtype=np.float32)
joint.set_armature_override(data, armature)
```

完整示例：[`examples/randomize/armature.py`](../../../../examples/randomize/armature.py)

#### 关节摩擦损耗随机化

通过 `Joint.set_frictionloss_override` 修改关节的库仑干摩擦，影响关节的阻力特性。

```{video} /_static/videos/randomize/frictionloss.mp4
:poster: ../../_static/images/examples/randomize_frictionloss.jpg
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

四个摆锤从同一角度释放。比较各自摆过竖直虚线的次数和最终停留的位置。

```python
joint = model.get_joint("pendulum_hinge")
frictionloss = np.array([0, 20, 90, 200], dtype=np.float32)
joint.set_frictionloss_override(data, frictionloss)
```

完整示例：[`examples/randomize/frictionloss.py`](../../../../examples/randomize/frictionloss.py)

#### 被动关节阻尼随机化

{bdg-success-line}`CPU 完全支持` {bdg-success-line}`GPU 完全支持`

使用 `Joint.set_damping_override` 设置关节的被动粘性阻尼，阻力矩为 `-c * qvel`，铰链关节的系数单位为 N·m·s/rad。它作用于关节自身；位置执行器的 Kd 则通过 `Actuator.set_damping_override` 设置。

下面的片段使用示例中的四环境模型和 `rotor_joint`。输入支持标量广播或 `(*data.shape,)` 数组，getter 返回每个环境的有效阻尼。

```python
joint = model.get_joint("rotor_joint")
damping = np.array([0.0, 0.3, 1.0, 2.0], dtype=np.float32)
joint.set_damping_override(data, damping)
print(joint.get_damping_override(data))

# 运行中重新赋值，下一步使用新阻尼
joint.set_damping_override(data, damping[::-1].copy())

# 重置状态并保留阻尼覆盖
data.reset(model, reset_overrides=False)
# 重置状态并恢复模型默认阻尼（joint.damping）
data.reset(model)
```

在仓库根目录运行完整示例：

```bash
uv run python examples/randomize/joint_damping.py
```

四个转臂从相同初始状态出发，阻尼越大，振幅衰减越快。示例依次演示不同阻尼、运行时重赋值、reset 保留覆盖和 reset 恢复默认值；每阶段 6 秒，循环播放，关闭窗口退出。下方曲线显示当前阶段相对平衡位置的偏角，恢复默认阻尼后四条轨迹重合。

```{video} /_static/videos/randomize/joint_damping_live.mp4
:poster: ../../_static/images/examples/randomize_joint_damping_live.jpg
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

视频展示第一阶段：虚线标出平衡位置，转臂颜色与下方偏角曲线一一对应。

完整示例：[`examples/randomize/joint_damping.py`](../../../../examples/randomize/joint_damping.py)。

#### UR5e 转运中的关节动力学

将 1 kg 工件固定到 UR5e 末端，固定其余五个关节，给底座关节相同的 90° 转动指令。依次运行基准、降低被动阻尼、增加附加惯量和增加摩擦损耗四组实验。按 `N` 切换到下一组。

```bash
uv run python examples/randomize/joint_transfer.py
```

```{video} /_static/videos/randomize/joint_transfer.mp4
:poster: ../../_static/images/examples/joint_transfer.jpg
:playsinline:
:muted:
:loop:
:width: 100%
```

对照蓝色基准曲线和橙色实测曲线。降低阻尼时，机械臂越过目标后回摆。增加附加惯量时，起步变慢。增加摩擦损耗时，工件停在目标前。水平定位偏差是工件中心与绿色定位座中心在水平面内的距离。

完整示例见 [`joint_transfer.py`](../../../../examples/randomize/joint_transfer.py)。

### 驱动器参数

#### Kp/Kd 随机化

通过 `Actuator.set_kp_override` 和 `Actuator.set_damping_override` 修改位置驱动器的比例增益和阻尼增益。

```{figure} /_static/images/examples/randomize_actuator_kp_kd.jpg
:width: 100%
:align: center
```

```python
actuator = model.get_actuator("servo")
kp = np.array([10.0, 30.0, 60.0, 120.0], dtype=np.float32)
kd = np.array([1.0, 3.0, 8.0, 20.0], dtype=np.float32)
actuator.set_kp_override(data, kp)
actuator.set_damping_override(data, kd)
```

完整示例：[`examples/randomize/actuator_kp_kd.py`](../../../../examples/randomize/actuator_kp_kd.py)

#### 输出力与力矩范围随机化

{bdg-success-line}`CPU 完全支持` {bdg-danger-line}`GPU 不支持`

使用 `Actuator.set_force_range_override` 为每个环境设置执行器输出的 `[lower, upper]`。位置执行器的控制量是目标位置，输出范围限制的是由伺服控制器计算的力或力矩；电机执行器则限制其输出。该覆盖适用于各类执行器，也可用于原模型未限幅的执行器。

下面使用已有位置伺服摆模型。四个环境的目标角度相同，仅改变输出力矩上限：

```python
import motrixsim as mx
import numpy as np

model = mx.load_model("examples/assets/randomize/servo_pendulum.xml")
TARGET = 0.8  # rad
```

```{literalinclude} ../../../../examples/randomize/actuator_force_range.py
:language: python
:dedent:
:start-after: "# tag::force_override[]"
:end-before: "# end::force_override[]"
```

要让所有环境共用同一组力矩上下限，传入形状为 `(2,)` 的 `[lower, upper]`。要为每个环境分别设置上下限，传入形状为 `(*data.shape, 2)` 的数组。

上下限必须是有限数，且下限可以等于上限，但不能高于上限。如果某个环境的上下限不满足上述条件，该环境仍使用原来的力矩范围。输入形状不匹配时，接口会抛出 `ValueError`。

`get_force_range_override` 返回各环境当前生效的力矩范围，模型属性 `actuator.force_range` 保持不变。如果模型默认不限制力矩，未设置覆盖值时，返回值为 `[-inf, inf]`。由于 setter 只接受有限数，请用 `data.reset(model)` 恢复默认的无限制状态。

在仓库根目录运行：

```bash
uv run python examples/randomize/actuator_force_range.py
```

窗口每 3 秒从同一初始状态重新开始实验。四个环境的目标角度均为 0.8 rad，力矩上限分别为 5、20、80 和 320 N·m。3 秒后，关节角分别约为 0.041、0.160、0.236 和 0.236 rad。

本例中，位置控制器所需的峰值力矩约为 32 N·m。上限为 5 或 20 N·m 时，执行器无法提供足够的力矩，跟踪误差较大。80 N·m 已超过整个运动过程中的力矩需求，因此将上限提高到 320 N·m 时，关节角轨迹完全重合。在重力作用下，关节达到平衡时仍与目标角度存在偏差。

```{video} /_static/videos/randomize/force_range.mp4
:poster: ../../_static/images/examples/randomize_force_range.webp
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

下方曲线显示实际关节角。80 N·m 的实线与 320 N·m 的虚线重合。

添加 `--headless` 可检查数值关系和 reset。`data.reset(model, reset_overrides=False)` 保留界限；`data.reset(model)` 恢复模型界限，并恢复状态和控制输入。重置后重新设置本回合的目标控制量。完整示例：[`actuator_force_range.py`](../../../../examples/randomize/actuator_force_range.py)。

### 场景参数

#### 重力方向随机化

通过 `SceneModel.set_gravity_override` 修改每个实例的重力向量。

```{video} /_static/videos/randomize/gravity_direction.mp4
:poster: ../../_static/images/examples/randomize_gravity_direction.jpg
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

青色箭头表示重力方向，橙色轨迹记录小球的实际运动。六个环境每 2.5 秒重新采样方向，重力大小保持为 6 m/s²。

```python
gravity = np.random.randn(6, 3).astype(np.float32)
gravity /= np.linalg.norm(gravity, axis=1, keepdims=True)
gravity *= 6.0
model.set_gravity_override(data, gravity)
```

完整示例：[`examples/randomize/gravity_direction.py`](../../../../examples/randomize/gravity_direction.py)
