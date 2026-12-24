# 📚 示例程序

在仓库根目录执行 `uv sync` 准备 CPU 环境；需要运行 GPU 示例时，改用 `uv sync --extra gpu`。

:::{tip}
模型和代码详见 [MotrixSim Docs](https://github.com/Motphys/motrixsim-docs) 仓库

在运行示例之前，请先参考 {ref}`路径二：克隆仓库运行示例 <install-from-repository>` 完成环境准备。

画廊中的下载链接仅提供单个脚本。运行 SDF 机械示例还需要共享模块和模型资产，详见 {ref}`SDF 示例运行说明 <sdf-running-examples>`。
:::

**CPU / GPU** 表示示例脚本提供的物理仿真入口，与渲染或策略推理所用设备无关。**PRO** 表示示例使用需要商业或学术授权的功能；具体权限要求请查看对应功能页。例如，[3DGS 支持](../render/3dgs.md)说明 3DGS 的授权要求。

在仓库根目录运行命令，可按需追加示例列出的参数：

- **CPU**：`uv run python examples/getting_started/falling_ball.py`。
- **GPU**：共用脚本使用 `uv run python examples/getting_started/falling_ball.py --gpu`；提供独立 GPU 脚本时，直接运行该脚本，例如 `uv run python examples/gpu/body.py`。
- **macOS**：仅支持 CPU 仿真。RenderApp 窗口示例请将复制命令中的 `python` 替换为 `mxpython`。

## 基础入门

```{list-table}
:header-rows: 1
:class: longtable
:widths: 18 22 26 34

* - **展示**
  - **示例**
  - **参数**
  - **说明**
* - ![falling_ball](/_static/images/examples/thumbs/falling_ball.jpg)
  - **小球自由落体** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`falling_ball.py`](../../../../examples/getting_started/falling_ball.py)
  - —
  - 小球在重力作用下下落，展示如何创建`model`与`data`。
* - ![load_from_str](/_static/images/examples/thumbs/load_from_str.jpg)
  - **从字符串加载场景** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`load_from_str.py`](../../../../examples/getting_started/load_from_str.py)
  - —
  - 从字符串加载 MJCF 模型，展示如何直接从 XML 字符串创建场景。
* - ![hello_usd](/_static/images/examples/thumbs/hello_usd.jpg)
  - **加载 USD 机械臂** <span class="ex-cpu">CPU</span>

    [`hello_usd.py`](../../../../examples/physics/hello_usd.py)
  - —
  - 从 USD 文件加载场景（cobotta_pro_1300 机械臂），展示与 MJCF 相同的 `load_model` 入口。
```

## 物理仿真

```{list-table}
:header-rows: 1
:class: longtable
:widths: 18 22 26 34

* - **展示**
  - **示例**
  - **参数**
  - **说明**
* - ![actuator](/_static/images/examples/thumbs/actuator.jpg)
  - **执行器参数设置** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`actuator.py`](../../../../examples/physics/actuator.py)
  - —
  - 获取和配置`actuator`的参数。
* - ![body](/_static/images/examples/thumbs/body.jpg)
  - **访问刚体状态** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`body.py`](../../../../examples/physics/body.py) · [GPU 源码](../../../../examples/gpu/body.py)
  - —
  - `body`相关 API 的使用，这里的`body`特指根节点的 world body。
* - ![joint](/_static/images/examples/thumbs/joint.jpg)
  - **关节位置与速度** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`joint.py`](../../../../examples/physics/joint.py) · [GPU 源码](../../../../examples/gpu/joint.py)
  - —
  - `joint`相关 API 的使用，包括读写`dof_position`和`dof_velocity`。
* - ![link](/_static/images/examples/thumbs/link.jpg)
  - **读取连杆状态** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`link.py`](../../../../examples/physics/link.py)
  - —
  - `link`相关 API 的使用。
* - ![options](/_static/images/examples/thumbs/options.jpg)
  - **仿真参数配置** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`options.py`](../../../../examples/physics/options.py)
  - —
  - 使用`options`对模拟器进行参数配置。
* - ![site_and_sensor](/_static/images/examples/thumbs/site_and_sensor.jpg)
  - **标记点与传感器** <span class="ex-cpu">CPU</span>

    [`site_and_sensor.py`](../../../../examples/physics/site_and_sensor.py)
  - —
  - `site`和`sensor`相关 API 的使用。
* - ![friction](/_static/images/examples/thumbs/friction.jpg)
  - **物体表面摩擦** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`friction.py`](../../../../examples/physics/friction.py)
  - —
  - 摩擦力配置的场景。
* - ![geom](/_static/images/examples/thumbs/geom.jpg)
  - **几何体属性** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`geom.py`](../../../../examples/physics/geom.py)
  - —
  - 几何体相关 API 的使用，展示如何访问和查询几何体的位置、速度等信息。
* - ![hfield](/_static/images/examples/thumbs/hfield.jpg)
  - **高度场地形** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`hfield.py`](../../../../examples/physics/hfield.py)
  - —
  - 高度场 API 的使用，展示如何访问地形高度数据并进行统计分析。
* - ![combine_msd](/_static/images/examples/thumbs/combine_msd.jpg)
  - **组合 MSD 模型** <span class="ex-cpu">CPU</span>

    [`combine_msd.py`](../../../../examples/physics/combine_msd.py)
  - —
  - 组合多个 MSD 模型，展示如何使用 `Scene.attach()` 方法将多个模型附加到一起，支持变换和命名空间前缀。
* - ![adhesion](/_static/images/examples/thumbs/adhesion.jpg)
  - **吸附执行器** <span class="ex-cpu">CPU</span>

    [`adhesion.py`](../../../../examples/physics/adhesion.py)
  - —
  - 使用吸附功能的机械臂。
* - ![external_force](/_static/images/examples/thumbs/external_force.jpg)
  - **施加外力** <span class="ex-cpu">CPU</span>

    [`external_force.py`](../../../../examples/physics/external_force.py)
  - —
  - 外力与外力矩施加示例，展示如何使用 `add_external_force` 和 `add_external_torque` API 在局部坐标系中对刚体施加力和力矩。包含质心推力、绕轴力矩、偏移点施力三个阶段的演示。
* - ![external_force_lab](/_static/images/examples/thumbs/external_force_lab.jpg)
  - **外力实验台** <span class="ex-cpu">CPU</span>

    [`external_force_lab.py`](../../../../examples/physics/external_force_lab.py)
  - —
  - 在{ref}`外力实验台 <external-force-example>`逐步对比临时与持续外力、质心与偏心施力、清零与重置。
* - ![lidar_point_cloud_demo](/_static/images/examples/thumbs/lidar_point_cloud_demo.jpg)
  - **激光雷达点云** <span class="ex-cpu">CPU</span>

    [`lidar_point_cloud_demo.py`](../../../../examples/sensors/lidar_point_cloud_demo.py)
  - —
  - 雷达点云演示，展示旋转式（16 线环形）与固态网格型 lidar 传感器的配置及点云可视化。
* - ![touch_sensor_demo](/_static/images/examples/thumbs/touch_sensor_demo.jpg)
  - **触觉传感器** <span class="ex-cpu">CPU</span>

    [`touch_sensor_demo.py`](../../../../examples/sensors/touch_sensor_demo.py)
  - —
  - 触觉传感器演示，展示如何读取 touch sensor 数据检测机械臂末端与环境物体的接触，并进行力反馈可视化。
* - ![gripper_tactile_grasp](/_static/images/examples/thumbs/gripper_tactile_grasp.jpg)
  - **凝胶触觉抓取** <span class="ex-cpu">CPU</span> <span class="ex-pro">PRO</span>

    [`gripper_tactile_grasp.py`](../../../../examples/sensors/gripper_tactile_grasp.py)
  - `--object block` 抓取物块 · `--headless` 无窗口运行（需先 `uv sync --extra tactile`，仅支持 Linux x86_64 + NVIDIA GPU）
  - 凝胶触觉传感器抓取演示：UR5e 与 Robotiq 2F-85 夹取小球（`--object block` 换为物块）并抬起、放下，`motrixsim-tactile` 根据两侧指腹的凝胶接触以 25 Hz 计算表面位移场，窗口右侧上方实时绘制两指法向力随时间的曲线并标出当前阶段，下方为两指的法向位移与切向位移图。
* - ![braille_tactile_reading](/_static/images/examples/thumbs/braille_tactile_reading.jpg)
  - **凝胶触觉读盲文** <span class="ex-cpu">CPU</span> <span class="ex-pro">PRO</span>

    [`braille_tactile_reading.py`](../../../../examples/sensors/braille_tactile_reading.py)
  - `--text "Hello" "World"` 换成其他文字 · `--headless` 无窗口运行（需先 `uv sync --extra tactile`，仅支持 Linux x86_64 + NVIDIA GPU）
  - 凝胶触觉传感器读盲文演示：指尖的凝胶滑过盲文书上的标题，`motrixsim-tactile` 以 50 Hz 计算表面位移场，窗口右侧显示当前位移图，并把滑过的位移拼成整行点阵、读出文字。
* - ![sdf_collision](/_static/images/examples/thumbs/sdf_collision.jpg)
  - **SDF 齿轮碰撞** <span class="ex-cpu">CPU</span>

    [`sdf_collision.py`](../../../../examples/physics/sdf/sdf_collision.py)
  - —
  - 调整主动轮的角速度，观察齿面接触如何带动从动轮。橙色球体标出接触点，青色箭头显示接触法向。详见 [SDF 碰撞文档](../kinematics/geometry/sdf.md)。
* - ![planetary](/_static/images/examples/thumbs/planetary.jpg)
  - **行星齿轮** <span class="ex-cpu">CPU</span>

    [`planetary.py`](../../../../examples/physics/sdf/planetary.py)
  - —
  - 为太阳轮、内齿圈和行星架中的任意两项设置目标角速度，观察第三项的实测角速度。
* - ![worm](/_static/images/examples/thumbs/worm.jpg)
  - **蜗轮蜗杆** <span class="ex-cpu">CPU</span>

    [`worm.py`](../../../../examples/physics/sdf/worm.py)
  - —
  - 输入蜗杆的目标角速度，观察蜗轮的转向和转速变化。
* - ![ratchet](/_static/images/examples/thumbs/ratchet.jpg)
  - **棘轮与棘爪** <span class="ex-cpu">CPU</span>

    [`ratchet.py`](../../../../examples/physics/sdf/ratchet.py)
  - —
  - 正转时观察棘爪逐齿滑过棘轮，再施加反向力矩，观察棘爪如何阻止棘轮倒转。
* - ![padlock](/_static/images/examples/thumbs/padlock.jpg)
  - **挂锁** <span class="ex-cpu">CPU</span>

    [`padlock.py`](../../../../examples/physics/sdf/padlock.py)
  - —
  - 分别试用错误和正确的钥匙，观察弹子如何限制锁芯转动，以及开锁和复锁时锁梁的运动。
* - ![sdf_gear_train](/_static/images/examples/thumbs/sdf_gear_train.jpg)
  - **GPU 并行齿轮传动（SDF）** <span class="ex-gpu">GPU</span>

    [`sdf_gear_train.py`](../../../../examples/gpu/sdf_gear_train.py)
  - `--num-worlds`（默认 128）· `--speed` · `--seed` · `--headless`
  - 128 个独立随机化环境的 4 级一字啮合齿轮传动链（共 512 只齿轮）。每组仅电机驱动蓝色主动轮，其余三只纯靠 GPU SDF–SDF 齿面接触传递扭矩。支持 `r` 重置、`a` 重新随机化、`space` 反向与方向键调速。详见[有符号距离场（SDF）](../kinematics/geometry/sdf.md)。
* - ![equality_transmission_demo](/_static/images/examples/thumbs/equality_transmission_demo.jpg)
  - **等式约束与传动** <span class="ex-cpu">CPU</span>

    [`equality_transmission_demo.py`](../../../../examples/control/equality_transmission_demo.py)
  - —
  - equality 约束演示，包含焊接法兰平台与关节传动画廊两个场景，展示由 equality/joint 行耦合的传动结构。
* - ![strandbeest](/_static/images/examples/thumbs/strandbeest.jpg)
  - **单曲柄步行机构** <span class="ex-cpu">CPU</span>

    [`strandbeest.py`](../../../../examples/physics/strandbeest.py)
  - `--suspended` 悬空展示 · `--headless` 进入测量模式（其余参数用于基准测量输出）
  - 单曲柄 Strandbeest 多足步行机构，展示 equality 闭环连接约束驱动的行走运动。
* - ![screw_joint](/_static/images/examples/thumbs/screw_joint.jpg)
  - **螺旋关节自锁与反驱** <span class="ex-cpu">CPU</span>

    [`screw_joint.py`](../../../../examples/physics/screw_joint.py)
  - `--mode compare|torque|target|push` · `--headless` 无窗口校验 · `--native` 原生查看器
  - 三螺丝自锁对比台架（CPU）：展示 M24×3 螺栓压紧垫片、M20×1.5 细牙钢螺母与四头黄铜螺母的 1:8 同速进给比及撤矩后自锁与重力反驱对比，附实时轴向位移曲线与手动控制面板。详见{ref}`关节文档 · 螺旋关节 <screw-joint>`。
* - ![闭环输送线](/_static/images/conveyor.webp)
  - **闭环输送线** <span class="ex-cpu">CPU</span>

    [`conveyor.py`](../../../../examples/physics/conveyor.py)
  - —
  - 观察定速带、低摩擦段、弯道和主动滚筒如何输送纸箱。建模步骤见[传送带建模](conveyor.md)。
```

(mpm-examples)=
## 柔性体仿真

以下示例使用物质点法（MPM），需要按[安装指南](../getting_started/installation.md#install-from-repository)配置 NVIDIA GPU 环境。

建模步骤见[使用 MSD 构建柔性体](../main_function/deformable.md#deformable-modeling)。

(mpm-materials)=
### 刚柔接触与形变

```{list-table}
:header-rows: 1
:class: longtable
:widths: 18 22 26 34

* - **展示**
  - **示例**
  - **参数**
  - **说明**
* - ![不同支撑方式下的两根弹性梁](/_static/images/examples/thumbs/mpm_beam_support.jpg)
  - **弹性梁支撑对比** <span class="ex-gpu">GPU</span>

    [`mpm_beam_support.py`](../../../../examples/gpu/mpm_beam_support.py)
  - —
  - 对比两根相同的弹性梁。中心单支撑时观察两端的弯曲，两端支撑时观察跨中的弯曲。
* - ![刚性方块压入弹性块，顶面形成凹陷](/_static/images/examples/thumbs/mpm_box_edge_impact.jpg)
  - **刚体撞击软垫** <span class="ex-gpu">GPU</span>

    [`mpm_box_edge_impact.py`](../../../../examples/gpu/mpm_box_edge_impact.py)
  - —
  - 刚性方块斜向撞击弹性块的一端。观察冲击附近的局部凹陷，以及方块在接触时的转动。
* - ![层叠方箱和两层软垫](/_static/images/examples/thumbs/mpm_box_stack.jpg)
  - **方箱与软垫堆叠** <span class="ex-gpu">GPU</span>

    [`mpm_box_stack.py`](../../../../examples/gpu/mpm_box_stack.py)
  - `--youngs-modulus`

    `--poisson-ratio`

    `--box-mass`
  - 四个刚性方箱落到两层软垫上。调整方箱质量或软垫的材料参数，对比两层软垫的压缩和箱体的移动。
* - ![俯视环形排列的多米诺骨牌及弹性块](/_static/images/examples/thumbs/mpm_domino.jpg)
  - **弹性块撞击多米诺骨牌** <span class="ex-gpu">GPU</span>

    [`mpm_domino.py`](../../../../examples/gpu/mpm_domino.py)
  - —
  - 发射的弹性块撞向紫色骨牌。沿环形排列观察倒塌如何从受撞骨牌传到相邻骨牌。
* - ![共用地面上并排显示的五组落箱与软垫](/_static/images/examples/thumbs/mpm_youngs_comparison.jpg)
  - **杨氏模量对比** <span class="ex-gpu">GPU</span>

    [`mpm_youngs_comparison.py`](../../../../examples/gpu/mpm_youngs_comparison.py)
  - `--youngs-moduli` 接受五个值，单位为 Pa
  - 五个相同的方箱从同一高度落下，软垫从左到右逐渐变硬。首次撞击时画面以十分之一速度播放，便于比较压缩量和回弹时刻。
* - ![弹性块撞上障碍物](/_static/images/examples/thumbs/mpm_elastomer_box_impact.jpg)
  - **弹性块撞击障碍物** <span class="ex-gpu">GPU</span>

    [`mpm_elastomer_box_impact.py`](../../../../examples/gpu/mpm_elastomer_box_impact.py)
  - `--sparse`
  - 观察弹性块在障碍物边缘的压缩和回弹。无窗口模式会报告粒子体积比的范围。
* - ![橡皮泥块在障碍物边缘变形](/_static/images/examples/thumbs/mpm_plasticine_box_impact.jpg)
  - **橡皮泥撞击障碍物** <span class="ex-gpu">GPU</span>

    [`mpm_plasticine_box_impact.py`](../../../../examples/gpu/mpm_plasticine_box_impact.py)
  - `--sparse`
  - 橡皮泥块以与上例弹性块相同的初速度撞向同一障碍物。比较两者离开障碍物后保留的形变。用无窗口报告中的塑性应变衡量形变程度。
* - ![超弹性与橡皮泥同压头对比](/_static/images/examples/thumbs/mpm_materials_comparison.jpg)
  - **超弹性与橡皮泥压印对比** <span class="ex-gpu">GPU</span>

    [`mpm_materials_comparison.py`](../../../../examples/gpu/mpm_materials_comparison.py)
  - `--headless` · `--steps`
  - 同一三肋压头同步压下并抬起两只同造型软体小鸭：左侧 Stable Neo-Hookean 超弹性样本回弹复原，右侧 Plasticine 橡皮泥保留三条永久压痕。详见[柔性体材料模型](../main_function/deformable.md#deformable-materials)。
* - ![超弹性硅胶摆锤撞击刚体积木塔](/_static/images/examples/thumbs/mpm_jelly_wrecking_ball.jpg)
  - **硅胶摆锤撞击积木塔** <span class="ex-gpu">GPU</span>

    [`mpm_jelly_wrecking_ball.py`](../../../../examples/gpu/mpm_jelly_wrecking_ball.py)
  - `--headless` · `--steps`
  - 超弹性硅胶摆锤撞击由方盒、圆柱和椭球搭成的 22 件刚体积木塔。撞击时软球压缩并使摆杆反向回弹，同时将冲量传给积木塔使其倒塌，演示多几何体双向刚柔耦合。详见[刚柔耦合与接触](../main_function/deformable.md#deformable-coupling)。
* - ![三根不同刚度的弹性臂力棒十字交叠互折演示](/_static/images/examples/thumbs/mpm_power_twister.jpg)
  - **臂力棒多材料耦合** <span class="ex-gpu">GPU</span>

    [`mpm_power_twister.py`](../../../../examples/gpu/mpm_power_twister.py)
  - `--headless` · `--free-camera` · `--steps`
  - 蓝、银、金三根刚度依次递增的弹性臂力棒先在相同载荷下弯曲对比形变差异，随后两两十字交叠相互弯折并在卸载后平滑回弹，展示多柔性体之间的接触与相互作用。详见[刚柔耦合与接触](../main_function/deformable.md#deformable-coupling)。
* - ![刚性球撞击蓝色弹性墙](/_static/images/examples/thumbs/mpm_sphere_wall_impact.jpg)
  - **刚性球撞击柔性墙** <span class="ex-gpu">GPU</span>

    [`mpm_sphere_wall_impact.py`](../../../../examples/gpu/mpm_sphere_wall_impact.py)
  - `--plasticine`

    `--neo-hookean`
  - 默认使用弹性墙。加 `--plasticine` 切换为橡皮泥墙，比较刚性球撞击后墙面的弯曲和局部凹陷。
* - ![刚性方箱压入蓝色软垫中部](/_static/images/examples/thumbs/rigid_mpm_coupling.jpg)
  - **方箱与软垫双向耦合** <span class="ex-gpu">GPU</span>

    [`rigid_mpm_coupling.py`](../../../../examples/gpu/rigid_mpm_coupling.py)
  - `--coupler multirate`
  - 观察方箱下落时软垫中部的下陷和两侧的形变。切换耦合方式，比较箱体的回弹。
* - ![弹性体和橡皮泥与两个刚性方箱交替堆叠](/_static/images/examples/thumbs/mpm_multi_field_stack.jpg)
  - **多材料堆叠** <span class="ex-gpu">GPU</span>

    [`mpm_multi_field_stack.py`](../../../../examples/gpu/mpm_multi_field_stack.py)
  - `--mix`

    `--box-mass-scale 2`
  - 默认场景有三层弹性体和两个刚性方箱。图中使用 `--mix`，从下到上依次为弹性体、方箱、橡皮泥和方箱。调整方箱质量，比较两种材料的压缩量。
```

(mpm-grasping)=
### 机械臂抓取软体

运行前，在仓库根目录执行 `git lfs pull`，获取机械臂和海绵的模型与纹理。

```{list-table}
:header-rows: 1
:class: longtable
:widths: 18 22 26 34

* - **展示**
  - **示例**
  - **参数**
  - **说明**
* - ![Panda 夹爪提起蓝色软块](/_static/images/examples/thumbs/panda_mpm_pick_place.jpg)
  - **Panda 抓取与放置软块** <span class="ex-gpu">GPU</span>

    [`panda_mpm_pick_place.py`](../../../../examples/gpu/panda_mpm_pick_place.py)
  - `--headless`
  - 观察夹爪闭合、提起软块并将其放到绿色目标区。无窗口模式会检查放置位置与目标的偏差。
* - ![PiPER 夹爪张开，刚刚松开海绵](/_static/images/examples/thumbs/piper_mpm_sponge_grasp.jpg)
  - **PiPER 抓取海绵** <span class="ex-gpu">GPU</span>

    [`piper_mpm_sponge_grasp.py`](../../../../examples/gpu/piper_mpm_sponge_grasp.py)
  - `--particles`

    `--calibrated-grasp`
  - 回放夹爪指令，观察海绵在夹持、搬运和释放时的形变。默认显示带纹理的海绵表面，加 `--particles` 可查看材料点。
```

PiPER 示例从 `examples/assets/piper_sponge/` 读取轨迹和模型。默认轨迹已对齐夹爪指令。加 `--calibrated-grasp` 可改用原始指令和标定后的驱动参数。

用 `--report` 将回放全程的海绵位置和形变写入 JSON。安装 FFmpeg 后，用 `--video` 导出手机视角片段，追加 `--wide-camera` 可导出全程广角视频。

## 控制

```{list-table}
:header-rows: 1
:class: longtable
:widths: 18 22 26 34

* - **展示**
  - **示例**
  - **参数**
  - **说明**
* - ![keyboard_car](/_static/images/examples/thumbs/keyboard_car.jpg)
  - **键盘驾驶小车** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`keyboard_car.py`](../../../../examples/control/keyboard_car.py)
  - —
  - 使用键盘操控小车移动，展示键盘事件的使用。W/S 前进后退，A/D 转向。
* - ![car](/_static/images/examples/thumbs/car.jpg)
  - **车辆转向与制动** <span class="ex-cpu">CPU</span>

    [`car.py`](../../../../examples/control/car.py)
  - —
  - 遥控小车完整驾驶示例，展示转向/驱动/刹车执行器控制、航向保持与速度渐变，搭配自定义 UI 布局。
* - ![mouse_click](/_static/images/examples/thumbs/mouse_click.jpg)
  - **鼠标控制小球** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`mouse_click.py`](../../../../examples/control/mouse_click.py) · [GPU 源码](../../../../examples/gpu/mouse_click.py)
  - —
  - 使用鼠标点击地面移动小球，展示鼠标事件的使用。
* - ![inverse kinematics](/_static/images/examples/thumbs/ik.jpg)
  - **机械臂逆运动学** <span class="ex-cpu">CPU</span>

    [`ik.py`](../../../../examples/control/ik.py)
  - —
  - 展示如何使用 MotrixSim 内置的 IK 模块进行逆运动学求解。
* - ![local_arm](/_static/images/examples/thumbs/local_arm.jpg)
  - **搭建简易机械臂** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`local_arm.py`](../../../../examples/control/local_arm.py)
  - —
  - 由简单几何形状和`joint`组成的机械臂。
* - ![robotic_arm](/_static/images/examples/thumbs/robotic_arm.jpg)
  - **机械臂抓取与放置** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`robotic_arm.py`](../../../../examples/control/robotic_arm.py)
  - —
  - 斯坦福机械臂使用移动命令序列进行小球的抓取与摆放。
* - ![apple_grasp](/_static/images/examples/thumbs/apple_grasp.jpg)
  - **抓取苹果** <span class="ex-cpu">CPU</span>

    [`apple_grasp.py`](../../../../examples/control/apple_grasp.py)
  - —
  - 回放夹苹果梗、提起、放回、抓果身并再次提起的动作序列。自动播放 40 秒动作序列，支持暂停和继续，运行结果输出到终端。
* - ![robot_locomotion](/_static/images/poster/go2_keyboard_control.jpg)
  - **机器人行走与转向** <span class="ex-cpu">CPU</span>

    [`robot_locomotion.py`](../../../../examples/control/robot_locomotion.py)
  - `--robot go1|go2|g1|microduck`（默认 go2）
    `--scene playground|parlour|plane|stairs`（默认 playground，microduck 仅支持内置平地）
    `--lidar <profile>`（仅 g1 / go1 / go2）
  - 机械狗/人形机器人的键盘控制示例，方向键和 WASD 控制行走与转向。microduck 使用内置 ONNX 行走策略，躯干触地后自动复位。
* - ![g1_motion_tracking](/_static/images/poster/g1_motion_tracking.png)
  - **G1 动作跟踪** <span class="ex-cpu">CPU</span>

    [`g1_motion_tracking.py`](../../../../examples/control/g1_motion_tracking.py)
  - —
  - g1 人形机器人的运动跟踪播放示例，加载内置 motion 参考轨迹和 ONNX actor 进行单环境播放。
* - ![rm65_open_cabinet](/_static/images/examples/thumbs/rm65_open_cabinet.jpg)
  - **RM65 开抽屉** <span class="ex-cpu">CPU</span>

    [`rm65_open_cabinet.py`](../../../../examples/control/rm65_open_cabinet.py)
  - —
  - RM65 开抽屉策略示例，展示如何加载 ONNX 策略并控制机械臂完成柜体抽屉操作。[演示视频](/_static/videos/rm65_open_cabinet.mp4)。按 `R` 重置，按 `ESC` 退出。
* - ![shadow_hand_repose](/_static/images/examples/thumbs/shadow_hand_repose.jpg)
  - **灵巧手调整方块姿态** <span class="ex-cpu">CPU</span>

    [`shadow_hand_repose.py`](../../../../examples/control/shadow_hand_repose.py)
  - —
  - Shadow Hand 方块重定向策略示例，展示如何加载 ONNX 策略并控制灵巧手调整方块姿态。[演示视频](/_static/videos/shadow_hand_repose.mp4)。按 `R` 重置，按 `ESC` 退出。
* - ![osc](/_static/images/examples/thumbs/osc.jpg)
  - **操作空间控制** <span class="ex-cpu">CPU</span>

    [`osc.py`](../../../../examples/control/osc.py)
  - —
  - 操作空间控制（OSC）交互示例，展示如何使用 `OscSolver` 配合 `IkChain` 通过计算力矩控制机械臂末端执行器的位置和姿态。方向键和 WASD 控制目标移动，Q/E 旋转，R 重置。
* - ![pick_and_place_panda_demo](/_static/images/examples/thumbs/pick_and_place_panda_demo.jpg)
  - **货架抓取与上架** <span class="ex-cpu">CPU</span>

    [`pick_and_place_panda_demo.py`](../../../../examples/motion_planning/pick_and_place_panda_demo.py)
  - `--seed <int>` · `--headless`
  - Franka Panda 零中间点直达位姿货架抓取演示：仅以抓取和上架 2 个末端目标完成夹取、附着物挂载与避障上架。[演示视频](/_static/videos/motion_planning_shelf.mp4)。详见[运动规划指南](../main_function/motion_planning.md)。
* - ![table_sort_panda_demo](/_static/images/examples/thumbs/table_sort_panda_demo.jpg)
  - **桌面跨障碍分拣** <span class="ex-cpu">CPU</span>

    [`table_sort_panda_demo.py`](../../../../examples/motion_planning/table_sort_panda_demo.py)
  - `--rounds <N>` · `--seed <int>` · `--shuffle` · `--headless`
  - Franka Panda 零中间点直达位姿桌面分拣演示：自动规划平滑弧线将 5 件物品越过玻璃瓶、书架与花盆障碍墙放入目标容器。[演示视频](/_static/videos/motion_planning_table_sort.mp4)。详见[运动规划指南](../main_function/motion_planning.md)。
* - ![washbasin_panda_demo](/_static/images/examples/thumbs/washbasin_panda_demo.jpg)
  - **洗手池绕障收纳** <span class="ex-cpu">CPU</span>

    [`washbasin_panda_demo.py`](../../../../examples/motion_planning/washbasin_panda_demo.py)
  - `--rounds <N>` · `--seed <int>` · `--shuffle` · `--headless`
  - Franka Panda 零中间点直达位姿洗手池收纳演示：自动绕开可旋转鹅颈龙头将 3 只水杯竖直下放至池底目标点。[演示视频](/_static/videos/motion_planning_washbasin.mp4)。详见[运动规划指南](../main_function/motion_planning.md)。
* - ![go1](/_static/images/poster/go1.jpg)
  - **Go1 运动策略** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`go1.py`](../../../../examples/control/go1.py) · [GPU 源码](../../../../examples/gpu/go1.py)
  - —
  - go1 机械狗的随机运动，展示如何引入神经网络和使用`.onnx`文件。
* - ![go1_multi_task](/_static/images/examples/thumbs/go1_multi_task.jpg)
  - **Go1 多任务控制** <span class="ex-cpu">CPU</span>

    [`go1_multi_task.py`](../../../../examples/control/go1_multi_task.py)
  - —
  - Go1 机械狗多任务策略示例，支持行走、倒立、脚立、起身恢复等多种运动模式切换。WASD 控制移动，U 倒立，I 脚立，O 恢复，P 重置。
```

## 并行仿真

```{list-table}
:header-rows: 1
:class: longtable
:widths: 18 22 26 34

* - **展示**
  - **示例**
  - **参数**
  - **说明**
* - ![parallelsim](/_static/images/examples/thumbs/parallelsim.jpg)
  - **多环境并行仿真** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`parallelsim.py`](../../../../examples/parallel/parallelsim.py) · [GPU 源码](../../../../examples/gpu/parallelsim.py)
  - —
  - 多环境并行仿真；GPU 版本使用 Warp kernel 生成批量随机控制量。
```

## 随机化

```{list-table}
:header-rows: 1
:class: longtable
:widths: 18 22 26 34

* - **展示**
  - **示例**
  - **参数**
  - **说明**
* - ![randomize_mass](/_static/images/examples/thumbs/randomize_mass.jpg)
  - **刚体质量随机化** <span class="ex-cpu">CPU</span>

    [`mass.py`](../../../../examples/randomize/mass.py)
  - —
  - 随机化刚体质量，在 16 个并行实例中将质量从 0.1 kg 到 500 kg 变化，展示质量对下落动力学的影响。
* - ![randomize_friction](/_static/images/examples/thumbs/randomize_friction.jpg)
  - **摩擦系数随机化** <span class="ex-cpu">CPU</span>

    [`friction.py`](../../../../examples/randomize/friction.py)
  - `--parameter slide / spin / roll`; `--headless`
  - 分别比较滑块、转盘和滚动小球的速度衰减。每次只改变一个摩擦通道。
* - ![Panda 抓放中的三通道摩擦](/_static/images/examples/thumbs/friction_grasp.jpg)
  - **Panda 抓放中的三通道摩擦** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`friction_grasp.py`](../../../../examples/randomize/friction_grasp.py)
  - `--gpu`, `--headless`
  - 同步对比均匀球在提起时的滑动、夹爪倾转时的相对转动和落台后的滚动。GPU 模式需要支持三通道摩擦覆盖。
* - ![randomize_armature](/_static/images/examples/thumbs/randomize_armature.jpg)
  - **关节转子惯量随机化** <span class="ex-cpu">CPU</span>

    [`armature.py`](../../../../examples/randomize/armature.py)
  - —
  - 随机化关节转动惯量（虚拟转子惯量），展示 armature 参数对扭转弹簧驱动臂的固有频率的影响。
* - ![joint_damping](/_static/images/examples/randomize_joint_damping_live.jpg)
  - **关节阻尼对比** <span class="ex-cpu">CPU</span>

    [`joint_damping.py`](../../../../examples/randomize/joint_damping.py)
  - —
  - 四个 CPU 环境比较被动关节阻尼的振幅衰减，下方面板实时绘制四条环境曲线，并验证运行时重赋值和 reset 恢复默认/保留覆盖两种路径。
* - ![randomize_frictionloss](/_static/images/examples/thumbs/randomize_frictionloss.jpg)
  - **关节干摩擦随机化** <span class="ex-cpu">CPU</span>

    [`frictionloss.py`](../../../../examples/randomize/frictionloss.py)
  - —
  - 随机化关节干摩擦力（库仑摩擦），从 0 到 200 N·m 变化，展示摩擦力如何使摆锤在不同角度停止。
* - ![UR5e 转运中的关节动力学](/_static/images/examples/thumbs/joint_transfer.jpg)
  - **UR5e 转运中的关节动力学** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`joint_transfer.py`](../../../../examples/randomize/joint_transfer.py)
  - `--gpu`, `--headless`
  - 保持转运指令一致，比较阻尼、附加惯量和摩擦损耗对定位的影响。
* - ![randomize_com](/_static/images/examples/thumbs/randomize_com.jpg)
  - **质心偏移与滚动** <span class="ex-cpu">CPU</span>

    [`com.py`](../../../../examples/randomize/com.py)
  - —
  - 随机化质心位置，在圆柱体截面内偏移质心，展示质心偏移对滚动行为的影响。
* - ![inertia](/_static/images/examples/thumbs/inertia.jpg)
  - **惯量张量随机化** <span class="ex-cpu">CPU</span>

    [`inertia.py`](../../../../examples/randomize/inertia.py)
  - —
  - 随机化 link 局部坐标系中关于质心的完整惯量张量，展示在质量和质心不变时，铰链轴惯量如何改变扭转弹簧臂的振荡周期。
* - ![接触参数对照](/_static/images/examples/randomize_contact_response.webp)
   - [`contact_parameters.py`](../../../../examples/randomize/contact_parameters.py)
   - `--parameter response / impedance`；`--headless`
   - 比较软接触响应与阻抗对盒体沉降的影响。详见[参数随机化](../main_function/randomization.md)。
* - ![执行器输出限幅对照](/_static/images/examples/randomize_force_range.webp)
   - [`actuator_force_range.py`](../../../../examples/randomize/actuator_force_range.py)
   - `--headless`
   - 相同位置目标下，比较不同输出力矩上限造成的跟踪误差；包含实测曲线与 reset 检查。
* - ![randomize_actuator_kp_kd](/_static/images/examples/thumbs/randomize_actuator_kp_kd.jpg)
  - **执行器 PD 增益随机化** <span class="ex-cpu">CPU</span>

    [`actuator_kp_kd.py`](../../../../examples/randomize/actuator_kp_kd.py)
  - —
  - 在 4×4 网格中随机化位置执行器的 PD 增益，行方向变化 kp（10–120 N·m/rad），列方向变化 kd（1–20 N·m·s/rad），可视化 PD 伺服动力学。
* - ![randomize_geom_size](/_static/images/examples/thumbs/randomize_geom_size.jpg)
  - **几何体尺寸随机化** <span class="ex-cpu">CPU</span>

    [`geom_size.py`](../../../../examples/randomize/geom_size.py)
  - —
  - 随机化五种几何体（球体、胶囊体、盒体、圆柱体、椭球体）的碰撞和视觉尺寸，展示尺寸对沉降高度和接触行为的影响。
* - ![geom_shape](/_static/images/examples/thumbs/geom_shape.jpg)
  - **几何体形状随机化** <span class="ex-cpu">CPU</span>

    [`geom_shape.py`](../../../../examples/randomize/geom_shape.py)
  - —
  - 在 16 个并行实例中随机选择 primitive 和编译期 Mesh，同时同步 effective collision 与 visual geometry，并展示 Mesh variant metadata。
* - ![randomize_gravity_direction](/_static/images/examples/thumbs/randomize_gravity_direction.jpg)
  - **重力方向随机化** <span class="ex-cpu">CPU</span>

    [`gravity_direction.py`](../../../../examples/randomize/gravity_direction.py)
  - —
  - 六个透明盒中的青色箭头标出重力方向，橙色轨迹显示小球碰壁前后的运动。
```

## 可视化与渲染

```{list-table}
:header-rows: 1
:class: longtable
:widths: 18 22 26 34

* - **展示**
  - **示例**
  - **参数**
  - **说明**
* - ![bloom_3d](/_static/images/examples/thumbs/bloom_3d.jpg)
  - **三维辉光效果** <span class="ex-cpu">CPU</span>

    [`bloom_3d.py`](../../../../examples/viewer/bloom_3d.py)
  - —
  - 3D Bloom 辉光后处理示例，旋转的发光转盘光晕随转动扫过画面。详见[Bloom 文档](../render/bloom.md)。
* - ![camera_control](/_static/images/examples/thumbs/change_camera_state.jpg)
  - **相机控制** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`camera_control.py`](../../../../examples/viewer/camera_control.py)
  - —
  - 相机控制 API 的使用，展示如何启用/禁用系统相机和场景相机，以及获取相机位姿。
* - ![camera_viewport](/_static/images/examples/thumbs/camera_viewport.jpg)
  - **相机视口** <span class="ex-cpu">CPU</span>

    [`camera_viewport.py`](../../../../examples/viewer/camera_viewport.py)
  - —
  - 相机视口组件的使用，展示不同相机画面的显示，以及切换相机、调整大小和位置等交互控制。
* - ![capture_segmentation](/_static/images/examples/thumbs/capture_segmentation.jpg)
  - **采集分割图** <span class="ex-cpu">CPU</span>

    [`capture_segmentation.py`](../../../../examples/viewer/capture_segmentation.py)
  - —
  - 分割图捕获示例，展示如何将场景相机配置为 Segmentation 视觉传感器，获取语义分割图或几何体 ID 单通道图像；可通过面板在运行时切换模式，捕获结果实时显示在窗口内的图片组件上。详见[相机文档](../render/camera.md)。
* - ![viewport_camera_targets](/_static/images/examples/thumbs/viewport_camera_targets.jpg)
  - **双视口相机绑定** <span class="ex-cpu">CPU</span>

    [`viewport_camera_targets.py`](../../../../examples/viewer/viewport_camera_targets.py)
  - —
  - 双视口相机绑定演示，展示视口与系统/场景相机的绑定切换，相机组件在绑定变化时保持跟随。详见[相机文档](../render/camera.md)。
* - ![dynamic_texture_per_instance](/_static/images/examples/thumbs/dynamic_texture_per_instance.jpg)
  - **逐实例动态纹理** <span class="ex-cpu">CPU</span>

    [`dynamic_texture_per_instance.py`](../../../../examples/viewer/dynamic_texture_per_instance.py)
  - —
  - 逐实例动态纹理演示，在屏幕平面公告板上为 4 个相机视锥形状物体分别渲染各自的动态纹理。
* - ![render_app_frame](/_static/images/examples/thumbs/render_app_frame.jpg)
  - **动态切换渲染面板** <span class="ex-cpu">CPU</span>

    [`render_app_frame.py`](../../../../examples/viewer/render_app_frame.py)
  - —
  - RenderApp 帧面板演示，展示参数模式切换时如何动态替换 UI 控件，以及 `RenderClosedError` 的处理。
* - ![ui_gallery](/_static/images/examples/thumbs/ui_gallery.jpg)
  - **交互组件展示** <span class="ex-cpu">CPU</span>

    [`ui_gallery.py`](../../../../examples/viewer/ui_gallery.py)
  - —
  - 通过按钮回调或逐帧查询，让 Spot 在站立和下蹲之间切换。查看布局、内置与自定义组件及视图生命周期。
* - ![gizmos](/_static/images/examples/thumbs/gizmos.jpg)
  - **三维辅助绘图** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`gizmos.py`](../../../../examples/viewer/gizmos.py)
  - —
  - 3D 辅助绘图系统的使用，展示如何绘制球体、立方体、胶囊体、箭头、网格等可视化辅助元素。
* - ![image_widget](/_static/images/examples/thumbs/image_widget.jpg)
  - **交互图像面板** <span class="ex-cpu">CPU</span>

    [`image_widget.py`](../../../../examples/viewer/image_widget.py)
  - —
  - 图像组件系统的使用，展示如何显示和交互操作多个图像面板。
* - ![render_settings](/_static/images/examples/thumbs/render_settings.jpg)
  - **渲染参数配置** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`render_settings.py`](../../../../examples/viewer/render_settings.py)
  - —
  - 渲染设置配置示例，展示如何使用 `RenderSettings` 配置阴影、屏幕空间环境光遮蔽（SSAO）等渲染效果。
* - ![partial_rendering](/_static/images/examples/thumbs/partial_rendering.jpg)
  - **选择性批量渲染** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`partial_rendering.py`](../../../../examples/viewer/partial_rendering.py)
  - —
  - 批量渲染中的选择性渲染控制，展示如何在多环境并行仿真中动态控制特定场景的可见性。按 A/D 键切换部分场景可见性，Q/E 键控制所有场景。
* - ![share_lights_between_envs](/_static/images/examples/thumbs/share_lights_between_envs.jpg)
  - **多环境共享光源** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`share_lights_between_envs.py`](../../../../examples/viewer/share_lights_between_envs.py)
  - `--share_lights=False` 禁用光源共享
  - 多环境间的光源共享优化，展示如何在并行仿真中共享光源以提升性能。
* - ![ssgi](/_static/images/poster/go2-ssgi.jpg)
  - **屏幕空间全局光照** <span class="ex-cpu">CPU</span>

    [`ssgi.py`](../../../../examples/viewer/ssgi.py)
  - —
  - 屏幕空间全局光照（SSGI）渲染示例，展示如何使用 `RenderSettings` 启用高质量 SSGI 渲染效果。
* - ![headless](/_static/images/examples/thumbs/empty.jpg)
  - **无窗口渲染** <span class="ex-cpu">CPU</span>

    [`headless.py`](../../../../examples/viewer/headless.py)
  - `--no-wait` 切换异步捕获
  - 无头渲染示例，展示如何使用 `RenderApp(headless=True)` 在无窗口模式下运行仿真并通过系统相机批量截取图像。
* - ![batch_camera_observations](/_static/images/examples/thumbs/batch_camera_observations.jpg)
  - **批量相机观测** <span class="ex-cpu">CPU</span>

    [`batch_camera_observations.py`](../../../../examples/viewer/batch_camera_observations.py)
  - —
  - 批量无窗口渲染示例，以 Franka Emika Panda 机械臂为例，为每个实例的 7 个机械臂关节分别随机设置幅度、频率与相位并逐帧更新，采集场景相机画面；CPU atlas 保存为预览图，GPU 导出缓冲区演示一次性请求、逐帧刷新与可选的 DLPack/torch 消费。详见[相机文档](../render/camera.md)。
* - ![g1_3dgs_locomotion](/_static/images/examples/thumbs/g1_3dgs.jpg)
  - **G1 在高斯场景中行走** <span class="ex-cpu">CPU</span>

    [`g1_3dgs_locomotion.py`](../../../../examples/viewer/g1_3dgs_locomotion.py)
  - —
  - G1 人形机器人在 3DGS 高斯场景中的键盘控制，头部第一人称画面以视口组件叠加显示，展示多相机 3DGS 渲染效果。
* - ![g1_3dgs_relighting](/_static/images/pro/g1-3dgs-relight-on.png)
  - **3DGS 重光照与阴影** <span class="ex-cpu">CPU</span> <span class="ex-pro">PRO</span>

    [`3dgs_relighting.py`](../../../../examples/pro/3dgs_relighting.py)
  - —
  - PRO 3DGS 示例，组合代理网格、IBL、SSGI、重光照和逐灯阴影投影。使用方向键调整太阳光的高度角和方位角。
```

## 基准测试

```{list-table}
:header-rows: 1
:class: longtable
:widths: 18 22 26 34

* - **展示**
  - **示例**
  - **参数**
  - **说明**
* - ![gyroscope](/_static/images/examples/thumbs/gyroscope.jpg)
  - **陀螺运动** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`gyroscope_mx.py`](../../../../examples/bench/gyroscope/gyroscope_mx.py)
  - —
  - 陀螺的物理仿真场景。
* - ![gyroscope_zero_gravity](/_static/images/examples/thumbs/gyroscope_zero_gravity.jpg)
  - **零重力陀螺** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`gyroscope_zero_gravity_mx.py`](../../../../examples/bench/gyroscope_zero_gravity/gyroscope_zero_gravity_mx.py)
  - —
  - 零重力环境下的陀螺场景，展示角动量守恒的物理特性。
* - ![newton_cradle](/_static/images/examples/thumbs/newton_cradle.jpg)
  - **牛顿摆** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`newton_cradle_mx.py`](../../../../examples/bench/newton_cradle/newton_cradle_mx.py)
  - —
  - 牛顿摆的物理仿真场景。
* - ![grasp_shaking_test](/_static/images/examples/thumbs/grasp_shaking_test.jpg)
  - **抓取稳定性测试** <span class="ex-cpu">CPU</span>

    [`shake_test_mx.py`](../../../../examples/bench/grasp/shake_test_mx.py)
  - `--object cube|ball|bottle`（默认 cube） · `--noshake` 关闭抖动 · `--record` 录制视频

    注意：本示例需以模块方式运行 `uv run python -m examples.bench.grasp.shake_test_mx`
  - Franka Panda 机械臂的抓取与抖动测试，展示机械臂如何抓取物体并保持稳定。
```
