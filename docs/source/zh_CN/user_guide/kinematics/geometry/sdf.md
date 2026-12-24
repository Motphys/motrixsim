# 有符号距离场（SDF）

{bdg-success-line}`CPU 完全支持`

MotrixSim CPU 版本支持使用有符号距离场（Signed Distance Field，简称 SDF）进行碰撞检测。对于带有凹槽、孔洞或齿形的物体，SDF 可以保留普通凸包近似难以表达的碰撞形状。您可以通过 MJCF 或 USD 启用 SDF，MotrixSim 会在加载模型时根据网格自动生成所需数据。

## 什么是 SDF

SDF 用空间中的点到物体表面的距离来描述形状，同时用距离的正负区分物体内部和外部：物体外部为正，表面为零，内部为负。

设物体占据的闭合区域为 $\Omega \subset \mathbb{R}^3$，其表面为 $\partial\Omega$。对于空间中的点 $\mathbf{x}$，它到物体表面的最短距离定义为：

```{math}
d(\mathbf{x}, \partial\Omega)
= \min_{\mathbf{y}\in\partial\Omega}\|\mathbf{x}-\mathbf{y}\|_2
```

其中，$\mathbf{y}$ 是表面上的点，$\|\mathbf{x}-\mathbf{y}\|_2$ 表示两点之间的直线距离。在此基础上，有符号距离场是一个函数 $\phi:\mathbb{R}^3\to\mathbb{R}$：

```{math}
\phi(\mathbf{x}) =
\begin{cases}
 d(\mathbf{x}, \partial\Omega), & \mathbf{x}\notin\Omega,\\
 0, & \mathbf{x}\in\partial\Omega,\\
 -d(\mathbf{x}, \partial\Omega), & \mathbf{x}\in\operatorname{int}(\Omega).
\end{cases}
```

这里 $\operatorname{int}(\Omega)$ 表示物体内部。因此，$|\phi(\mathbf{x})|$ 表示点到表面的距离，而正负号表示点位于哪一侧。所有满足 $\phi(\mathbf{x})=0$ 的点共同构成物体表面，也称为 SDF 的**零等值面**。

例如，球心为 $\mathbf{c}$、半径为 $r$ 的球体，其 SDF 为：

```{math}
\phi(\mathbf{x}) = \|\mathbf{x}-\mathbf{c}\|_2-r
```

若球的半径为 1 米，距离球心 1.2 米的点，其 SDF 值为 0.2 米，表示它在球外、距离表面 0.2 米；距离球心 0.7 米的点，其 SDF 值为 -0.3 米，表示它在球内、距离表面 0.3 米。

在使用上，您仍然通过网格提供物体的形状和外观。启用 SDF 后，MotrixSim 使用由该网格生成的距离场计算碰撞，模型仍以网格显示，无需另外编写距离函数或准备专门的 SDF 文件。

## 什么时候使用 SDF

普通网格碰撞体通常使用凸包近似。凸包可以理解为包住物体的紧绷外壳，它会填平凹槽、封住孔洞，也可能把齿轮的齿间空隙包在内部。物体外观虽然仍有这些细节，碰撞形状却可能已经不同。

SDF 能够表达这些非凸结构，适合碰撞行为依赖局部形状的场景，例如齿轮啮合、物体进入凹槽，以及物体与带孔零件的接触。使用 SDF 时，无需为了表示这些凹陷而手动将物体拆成多个凸形状。

下面的演示展示小球沿螺旋轨道逐层滚落。轨道使用 SDF 表达凹槽形状，使小球能够沿槽道运动。

```{video} /_static/videos/sdf_trail_ball.mp4
:poster: /_static/images/poster/sdf_trail_ball.jpg
:caption: 小球沿着凹槽轨道螺旋滚落
:playsinline:
:muted:
:width: 100%
```

对于球、盒体等规则形状，直接使用对应的基础几何体即可。SDF 会增加模型加载时的数据准备和内存开销，细小结构的接触效果也需要结合实际模型验证。

## 支持范围

以下碰撞组合适用于 MotrixSim CPU 版本：

| 与 SDF 碰撞的几何体                | 当前支持情况 |
| :--------------------------------- | :----------- |
| SDF                                | 支持         |
| 球体（`sphere`）                   | 支持         |
| 盒体（`box`）                      | 支持         |
| 胶囊体（`capsule`）                | 支持         |
| 圆柱体（`cylinder`）               | 支持         |
| 椭球（`ellipsoid`）                | 支持         |
| 普通网格碰撞体（`mesh`，包括凸包） | 暂不支持     |
| 平面（`plane`）                    | 暂不支持     |
| 高度场（`hfield`）                 | 暂不支持     |

这里的“普通网格碰撞体”指未启用 SDF 的网格碰撞形状。SDF 本身虽然也使用网格资产，但两个都启用了 SDF 的几何体可以相互碰撞。

```{important}
暂不支持的组合不会产生碰撞响应。模型能够加载、外观能够显示，并不代表该组合可以碰撞。

如果两个复杂网格需要相互碰撞，请将两者都配置为 SDF。如果需要地面承托 SDF 物体，可以使用有厚度的静态盒体；盒体只覆盖指定范围，不具备无限平面的效果。
```

## 网格和场景要求

- **使用闭合且三角面绕向一致的表面。** 每个连通分支都必须闭合，相邻三角面的绕向必须一致。带通孔的实体只要孔壁与外表面完整相连，就满足闭合要求。
- **共面三角形不得有正面积重叠。** 即使各部件分别闭合，重复面或两个实体贴合时保留的内部面也可能产生正面积重叠。部分重叠同样会导致校验失败。仅在点或边上接触可以通过重叠检查。对于面贴合的实体，可导出布尔并集的外边界，或为各部件分别设置碰撞体。
- **保留需要参与碰撞的几何细节。** 凹槽、孔壁和齿形需要体现在网格中，仅靠贴图或材质表现的细节不会参与碰撞。
- **检查尺寸、厚度和间隙。** 网格单位与场景缩放应一致。对于很薄的壁面、很窄的间隙或相对整体尺寸很小的细节，应先验证接触效果；不能仅凭渲染外观判断碰撞精度。
- **检查碰撞双方的配置。** 双方都应启用碰撞，且未被碰撞过滤规则排除；另一方的几何类型需要在上述支持范围内。

表面校验失败且能拟合出有效包围盒时，MotrixSim 使用该包围盒作为碰撞体。若只检测到非共面疑似自交，MotrixSim 会记录告警并继续烘焙。

## 在 MJCF 中使用

先在 `<asset>` 中声明网格，再在 `<geom>` 上设置 `type="sdf"`，并通过 `mesh` 引用该资产。

下面的例子将一个网格物体配置为 SDF，并用静态盒体作为地面。将 `part.obj` 替换为自己的闭合网格，并根据模型实际尺寸调整物体位置和地面大小。

```xml
<mujoco model="sdf_example">
    <asset>
        <mesh name="part_mesh" file="part.obj"/>
    </asset>

    <worldbody>
        <!-- 盒体顶面位于 z = 0 -->
        <geom name="floor" type="box" size="2 2 0.1" pos="0 0 -0.1"/>

        <body name="part" pos="0 0 1">
            <freejoint/>
            <geom name="part_collision" type="sdf" mesh="part_mesh" mass="1"/>
        </body>
    </worldbody>
</mujoco>
```

`type="sdf"` 决定碰撞表示，`mesh="part_mesh"` 指定形状来源。几何体的尺寸来自网格；如果需要缩放，请设置网格资产的 `scale`，而不是在 SDF 几何体上设置 `size`：

```xml
<mesh name="part_mesh" file="part.obj" scale="0.01 0.01 0.01"/>
```

对于已有的网格几何体，可以将 `<geom type="mesh" mesh="part_mesh"/>` 改为 `<geom type="sdf" mesh="part_mesh"/>`。如果它需要与另一个普通网格碰撞，也要相应调整另一方的碰撞类型。

保存为 `scene.xml` 后，按通常方式加载：

```python
from motrixsim import load_model

model = load_model("scene.xml")
```

## 在 USD 中使用

在需要参与碰撞的 `Mesh` 上应用 `PhysicsCollisionAPI` 和 `PhysicsMeshCollisionAPI`，并将 `physics:approximation` 设置为 `"sdf"`。

下面仅展示已有网格需要添加的碰撞配置。请保留该网格原有的顶点、面索引、材质和变换等数据；已有其他 API 配置时，也应保留。

```usda
def Mesh "PartMesh" (
    prepend apiSchemas = ["PhysicsCollisionAPI", "PhysicsMeshCollisionAPI"]
)
{
    bool physics:collisionEnabled = true
    uniform token physics:approximation = "sdf"

    # 此处保留已有的网格数据。
}
```

这些属性需要设置在实际的 `Mesh` 上。若一个物体由多个网格组成，需要分别配置参与碰撞的网格，并确保它们各自满足网格要求。

SDF 配置只决定碰撞形状。如果物体需要自由运动，仍需按通常方式为所属物体配置 `PhysicsRigidBodyAPI`、质量等刚体属性。

保存 USD 文件后，按通常方式加载：

```python
from motrixsim import load_model

model = load_model("scene.usda")
```

将两个网格都设为 `"sdf"` 后，可以使用 SDF 与 SDF 碰撞。仅设置 `"convexHull"` 或保留默认网格碰撞配置，不会启用 SDF。其他 USD 导入说明见 [USD 支持参考](../../getting_started/usd_reference.md)。

(sdf-running-examples)=
## 运行示例

前七个示例共用 [`_common.py`](../../../../../examples/physics/sdf/_common.py)，并从 [`examples/assets/`](https://github.com/Motphys/motrixsim-docs/tree/main/examples/assets) 加载模型和贴图。请按 {ref}`克隆仓库运行示例 <install-from-repository>` 准备环境，保留仓库的目录结构。

在仓库根目录运行以下命令。前七个示例的右侧面板显示模型设定的物理步长（ms）和实测渲染循环帧率（FPS）。

### 齿轮碰撞

```bash
uv run examples/physics/sdf/sdf_collision.py
```

该示例展示两个齿轮之间的 SDF 碰撞，并可查看接触位置和接触法向。示例入口见 [`examples/physics/sdf/sdf_collision.py`](../../../../../examples/physics/sdf/sdf_collision.py)。

### 行星齿轮

```bash
uv run examples/physics/sdf/planetary.py
```

从太阳轮、内齿圈和行星架中任选两项，分别输入目标角速度（rad/s）并按回车确认。第三项自动变为只读，显示由齿面接触带动的实测角速度。

例如，将太阳轮设为 `1`、内齿圈设为 `0`，观察行星架随动。要改为驱动行星架，清空内齿圈的输入并按回车，再输入行星架的目标角速度并按回车。输入 `0` 会使驱动器维持零速，清空并确认才会解除驱动。

```{video} /_static/videos/planetary_gear.mp4
:poster: /_static/images/poster/planetary_gear.jpg
:preload: none
:caption: 行星轮与太阳轮、内齿圈的啮合
:playsinline:
:muted:
:width: 100%
```

### 蜗轮蜗杆

```bash
uv run examples/physics/sdf/worm.py
```

在「蜗杆目标角速度」中输入 −10 至 10 rad/s 的数值，按回车确认。默认值为 `5`。试着输入 `-2.5` 让蜗杆反转，再输入 `0` 停转，观察蜗轮的角速度变化。

```{video} /_static/videos/worm_wheel.mp4
:poster: /_static/images/poster/worm_wheel.jpg
:preload: none
:caption: 蜗杆带动蜗轮旋转
:playsinline:
:muted:
:width: 100%
```

### 棘轮与棘爪

```bash
uv run examples/physics/sdf/ratchet.py
```

在「棘轮驱动力矩」中输入 −0.05 至 0.05 N·m 的数值，按回车确认。默认力矩为 `0.032` N·m。输入 `-0.05` 施加反向力矩，观察棘爪如何阻止棘轮倒转。输入 `0` 撤去驱动力矩。

```{video} /_static/videos/ratchet.mp4
:poster: /_static/images/poster/ratchet.jpg
:preload: none
:caption: 棘爪阻止棘轮倒转
:playsinline:
:muted:
:width: 100%
```

### 挂锁

```bash
uv run examples/physics/sdf/padlock.py
```

闭锁时点击「试错钥匙」，观察第三颗下弹子与套筒的接触。等错钥匙拔出后，点击「开锁」，待锁梁弹起后点击「关锁」。

```{video} /_static/videos/padlock.mp4
:poster: /_static/images/poster/padlock.jpg
:preload: none
:caption: 钥匙插入时锁芯内弹子的移动
:playsinline:
:muted:
:width: 100%
```

### 螺栓与螺母的螺纹接触

```bash
uv run examples/bench/sdf_screw/screw.py
```

[示例程序](../../../../../examples/bench/sdf_screw/screw.py) 加载[自由关节场景](../../../../../examples/assets/sdf/scraw/scene_freejoint_sdf.xml)中的 `upper_spin_down` 关键帧。螺栓和两颗螺母各有六个自由度。内外螺纹都使用 SDF 碰撞几何体，螺纹表面的接触使零件在下落时旋转。

观察左侧螺栓与垫圈之间的间隙，再对比右侧两颗螺母的下移距离。粗牙丝杠上的黄铜螺母先到底，细牙丝杠上的钢螺母继续旋转下移。点击「重新加载关键帧」可重复观察。

```{video} /_static/videos/screw.mp4
:poster: /_static/images/poster/screw.jpg
:preload: none
:caption: 螺栓旋入透明块，两颗螺母沿不同螺距的丝杠旋转下移
:playsinline:
:muted:
:width: 100%
```

### 拧入灯泡并点亮

```bash
uv run examples/physics/sdf/bulb.py
```

[示例程序](../../../../../examples/physics/sdf/bulb.py) 启动后，速度驱动器带动灯泡旋转。透过灯座前方的半透明观察窗，可以看到灯头沿螺纹逐渐拧入。[场景](../../../../../examples/assets/sdf/bulb/scene.xml)中的观察窗只改变灯座的外观，SDF 碰撞计算仍使用完整的内螺纹。

观察右侧面板的「下移距离」。灯泡下移约 26.8 mm 时，程序将目标角速度设为零并点亮灯泡，暖光照亮灯座和地面。点击「重新拧入」可重复观察。

```{video} /_static/videos/bulb.mp4
:poster: /_static/images/poster/bulb.jpg
:preload: none
:caption: 灯头沿螺纹旋入灯座，拧紧后灯泡亮起
:playsinline:
:muted:
:width: 100%
```

### 灵巧手抓苹果

抓苹果示例展示 SDF 与 SDF 之间的抓取接触。苹果（包括苹果梗）和灵巧手指腹的碰撞几何体均使用 `type="sdf"`，可以观察手指夹住细梗、提起苹果，以及改为抓住果身时的接触行为。苹果的显示网格与碰撞几何体分开配置，外观由网格渲染，碰撞由 SDF 计算。

在仓库根目录运行：

```bash
uv run examples/control/apple_grasp.py
```

程序打开窗口并自动回放 40 秒动作序列：夹住苹果梗、提起、放回、松开，再抓住果身并提起。窗口支持暂停和继续，终端显示初始化进度，并每秒输出仿真时间、苹果高度以及食指和拇指指腹的接触点数量。回放结束时显示完成或提前停止提示。

场景为食指、拇指的指腹与苹果分别配置了显式接触对：

```{literalinclude} ../../../../../examples/assets/apple_grasp/scene.xml
:language: xml
:start-at: <pair geom1="r_index_finger_pad_collision"
:end-before: <pair geom1="table"
:dedent: 4
```

SDF 描述碰撞形状，接触参数则影响接触响应。

完整代码见 [`examples/control/apple_grasp.py`](../../../../../examples/control/apple_grasp.py)，场景和接触配置见 [`examples/assets/apple_grasp/scene.xml`](../../../../../examples/assets/apple_grasp/scene.xml)。

### GPU 并行齿轮传动

```bash
uv run --extra gpu python examples/gpu/sdf_gear_train.py
```

[示例程序](../../../../../examples/gpu/sdf_gear_train.py) 在 GPU 上并行运行 128 个独立随机化环境的 4 级一字啮合齿轮传动链（共 512 只齿轮）。每组仅由电机驱动蓝色主动轮，其余三只纯靠 GPU SDF–SDF 齿面接触传递扭矩，各组目标转速与转向独立随机。

```{video} /_static/videos/gpu_sdf_gears.mp4
:poster: /_static/images/examples/thumbs/sdf_gear_train.jpg
:preload: none
:caption: 128 个并行环境的 4 级 SDF 齿轮传动链：从齿面啮合特写到三组实测转速对比与完整阵列
:playsinline:
:muted:
:width: 100%
```

### USD 配置

USD 配置可以参考 [`examples/assets/usd/sdf_bookshelf_with_book.usda`](../../../../../examples/assets/usd/sdf_bookshelf_with_book.usda)，其中书架和书本的网格均启用了 SDF。
