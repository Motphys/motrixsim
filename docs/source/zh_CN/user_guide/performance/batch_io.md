# 批量读写仿真数据

{bdg-success-line}`CPU 完全支持` {bdg-warning-line}`GPU 不支持本页 Program API`

控制和强化学习循环常常需要将多个关节状态、传感器输出或控制量组织成固定布局的数组。本页介绍如何预先编译读写计划、分配缓冲区，并在循环中复用，减少逐字段调用 Python 接口与组织数组的开销。前置知识见[数据](../main_function/scene_data.md)与[多环境并行仿真](../main_function/parallel.md)。

使用 `QueryProgram`（批量读取）和 `WriteProgram`（批量写入），通过 `SceneModel.compile_query()` / `compile_write()` 创建计划，再调用计划的 `allocate()` 分配程序。

## 选择访问方式

| 任务 | 建议 |
| --- | --- |
| 偶尔检查一个组件的状态 | 使用组件 getter，代码简洁 |
| 直接处理完整的 DoF 数组 | 使用 `data.dof_pos`、`data.dof_vel` 等数组接口 |
| 每步收集固定的一组字段，或向多个目标写入 | 编译计划，复用 Program 和缓冲区 |
| 在 GPU 上计算观测或控制量 | 使用设备端数组和 Warp kernel，见 [GPU 性能优化](../gpu_version/performance_tuning.md#数据传输优化) |

“批量”包含两个维度：一次执行多个字段，以及一次执行多个仿真环境。Program 也适用于单环境 `batch=()`。

## Query 和 Write 支持哪些操作？

选择操作对象，点击类名查看参数和形状。`—` 表示该模块没有直接对应的字段。

::::{tab-set}
:class: batch-fields

:::{tab-item} 关节

| 操作 | Query (`mx.query`) | Write (`mx.write`) |
| --- | --- | --- |
| 单自由度位置 | {py:class}`~motrixsim.query.JointPosition` | {py:class}`~motrixsim.write.BodyJointPosition` |
| 单自由度速度 | {py:class}`~motrixsim.query.JointVelocity` | {py:class}`~motrixsim.write.BodyJointVelocity` |
| 球关节局部四元数 | {py:class}`~motrixsim.query.JointQuaternion` | {py:class}`~motrixsim.write.JointQuaternion` |
| 球关节局部角速度 | {py:class}`~motrixsim.query.JointAngularVelocity` | {py:class}`~motrixsim.write.JointAngularVelocity` |
| 附加惯量 | — | {py:class}`~motrixsim.write.JointArmatureOverride` |
| 阻尼 | — | {py:class}`~motrixsim.write.JointDampingOverride` |
| 干摩擦 | — | {py:class}`~motrixsim.write.JointFrictionLossOverride` |

**关节参数**：`armature`、`damping`、`frictionloss` 每个关节各用一个有限非负数。无效输入保留原值；默认重置恢复模型值，`reset_overrides=False` 保留参数覆盖。

:::

:::{tab-item} 连杆

| 操作 | Query (`mx.query`) | Write (`mx.write`) |
| --- | --- | --- |
| 世界位置 | {py:class}`~motrixsim.query.LinkPosition` | — |
| 世界旋转四元数 | {py:class}`~motrixsim.query.LinkRotation` | — |
| 世界旋转矩阵 | {py:class}`~motrixsim.query.LinkRotationMatrix` | — |
| 世界线速度 | {py:class}`~motrixsim.query.LinkLinearVelocity` | — |
| 世界角速度 | {py:class}`~motrixsim.query.LinkAngularVelocity` | — |
| 质量 | {py:class}`~motrixsim.query.LinkMassOverride` | {py:class}`~motrixsim.write.LinkMassOverride` |
| 局部质心 | {py:class}`~motrixsim.query.LinkCenterOfMassOverride` | {py:class}`~motrixsim.write.LinkCenterOfMassOverride` |
| 绕质心的惯量 | {py:class}`~motrixsim.query.LinkInertiaOverride` | {py:class}`~motrixsim.write.LinkInertiaOverride` |
| 接触合力与力矩 | {py:class}`~motrixsim.query.LinkNetContactForces` | — |
| 持续外力与力矩 | — | {py:class}`~motrixsim.write.LinkExternalWrench` |

- **连杆参数**：读回覆盖值，未覆盖时取模型默认值。质心 `[x, y, z]` 和绕质心的惯量 `[Ixx, Iyy, Izz, Ixy, Ixz, Iyz]` 均用连杆局部坐标系表示。单独修改质量时，惯量保持原值。
- **旋转矩阵**：形状为 `(*data.shape, 连杆数, 3, 3)`，按行存储，`v_world = R @ v_local`。
- **持续载荷**：用世界坐标系下的 `[Fx, Fy, Fz, Tx, Ty, Tz]` 写入作用于当前质心的力（N）和绕质心的力矩（N·m）。写六个零或重置即可清除，即使 `reset_overrides=False` 也会清除。详见[外力与力矩](../main_function/external_force.md)。

:::

:::{tab-item} 刚体与自由度

| 操作 | Query (`mx.query`) | Write (`mx.write`) |
| --- | --- | --- |
| 全部自由度位置 | {py:class}`~motrixsim.query.DofPosition` | — |
| 全部自由度速度 | {py:class}`~motrixsim.query.DofVelocity` | — |
| 单个刚体的自由度位置 | {py:class}`~motrixsim.query.BodyDofPosition` | — |
| 单个刚体的自由度速度 | {py:class}`~motrixsim.query.BodyDofVelocity` | — |
| 浮动体与 mocap 世界位置 | — | {py:class}`~motrixsim.write.BodyPosition` |
| 浮动体与 mocap 世界四元数 | — | {py:class}`~motrixsim.write.BodyRotation` |
| 浮动体世界线速度 | — | {py:class}`~motrixsim.write.BodyLinearVelocity` |
| 浮动体世界角速度 | — | {py:class}`~motrixsim.write.BodyAngularVelocity` |
| 浮动体世界线速度增量 | — | {py:class}`~motrixsim.write.AddBodyLinearVelocity` |

:::

:::{tab-item} 执行器

| 操作 | Query (`mx.query`) | Write (`mx.write`) |
| --- | --- | --- |
| 控制量 | {py:class}`~motrixsim.query.ActuatorControls` | {py:class}`~motrixsim.write.ActuatorCtrls` |
| 位置增益 | — | {py:class}`~motrixsim.write.ActuatorKpOverride` |
| 阻尼 | — | {py:class}`~motrixsim.write.ActuatorDampingOverride` |
| 力范围 | — | {py:class}`~motrixsim.write.ActuatorForceRangeOverride` |

:::

:::{tab-item} 几何体

| 操作 | Query (`mx.query`) | Write (`mx.write`) |
| --- | --- | --- |
| 世界位置 | {py:class}`~motrixsim.query.GeomPosition` | — |
| 世界旋转四元数 | {py:class}`~motrixsim.query.GeomRotation` | — |
| 世界线速度 | {py:class}`~motrixsim.query.GeomLinearVelocity` | — |
| 世界角速度 | {py:class}`~motrixsim.query.GeomAngularVelocity` | — |
| 局部位姿 | {py:class}`~motrixsim.query.GeomPosOverride` {py:class}`~motrixsim.query.GeomQuatOverride` | {py:class}`~motrixsim.write.GeomPoseOverride` |
| 启用状态 | {py:class}`~motrixsim.query.GeomActiveOverride` | {py:class}`~motrixsim.write.GeomActiveOverride` |
| 尺寸 | {py:class}`~motrixsim.query.GeomSizeOverride` | {py:class}`~motrixsim.write.GeomSizeOverride` |
| 形状与网格变体 | {py:class}`~motrixsim.query.GeomShapeOrdinal` {py:class}`~motrixsim.query.GeomMeshVariant` | {py:class}`~motrixsim.write.GeomShapeOverride` |
| 摩擦 | — | {py:class}`~motrixsim.write.GeomFrictionOverride` |
| 接触阻抗 | — | {py:class}`~motrixsim.write.GeomContactImpedanceOverride` |
| 接触响应 | — | {py:class}`~motrixsim.write.GeomContactResponseOverride` |
| 几何体对碰撞状态 | {py:class}`~motrixsim.query.GeomPairCollision` | — |

:::

:::{tab-item} 站点

| 操作 | Query (`mx.query`) | Write (`mx.write`) |
| --- | --- | --- |
| 世界位置 | {py:class}`~motrixsim.query.SitePosition` | — |
| 世界旋转四元数 | {py:class}`~motrixsim.query.SiteRotation` | — |

:::

:::{tab-item} 传感器

| 操作 | Query (`mx.query`) | Write (`mx.write`) |
| --- | --- | --- |
| 读数 | {py:class}`~motrixsim.query.SensorValues` | — |

:::

::::

## 运行最小示例

在仓库根目录完成[安装](../getting_started/installation.md)后运行：

```sh
uv run python examples/performance/batch_io.py
```

完整示例：[`examples/performance/batch_io.py`](../../../../examples/performance/batch_io.py)。程序仅使用 CPU，无需启动渲染窗口或下载模型。

### 1. 创建模型、计划和程序

示例的 MJCF 包含一个铰链关节和一个电机：

```{literalinclude} ../../../../examples/performance/batch_io.py
:language: python
:start-after: "# tag::model[]"
:end-before: "# end::model[]"
```

先导入依赖并设置环境数量，再依次执行本页代码片段：

```python
import motrixsim as mx
import numpy as np

worlds = 2048
```

完整脚本通过 `--worlds` 参数设置环境数量，默认值为 2048。

```{literalinclude} ../../../../examples/performance/batch_io.py
:language: python
:dedent:
:start-after: "# tag::setup[]"
:end-before: "# end::setup[]"
```

- `compile_query()` 接受“字段名 → 查询源”的映射，返回 `QueryPlan`。例如 `JointPosition(["hinge"])` 指定要读取的关节；名称在编译时解析。
- `compile_write()` 接受“字段名 → 写入目标”的映射，返回 `WritePlan`。示例使用 `BodyJointPosition` 写入单自由度关节的位置，使用 `ActuatorCtrls` 写入电机控制量。
- `allocate(data)` 根据 `data.shape` 分配缓冲区，返回可执行的 Program。编译和分配应放在循环外。
- `forward_kinematic=True` 使写入后执行正向运动学，刷新依赖位置的派生状态。仅写控制量的每步操作可以使用单独的控制写入计划。

### 2. 填充输入并执行读写

```{literalinclude} ../../../../examples/performance/batch_io.py
:language: python
:dedent:
:start-after: "# tag::execute[]"
:end-before: "# end::execute[]"
```

`writer["q"][:] = 0.25` 修改 Program 的输入缓冲区；`writer.execute(data)` 将缓冲区散写到仿真状态。`reader.execute(data)` 将当前状态收集到输出缓冲区。程序断言所有环境的关节位置为 `0.25`、电机控制量为 `0.5`，通过后打印 `[PASS]`。

### 3. 在控制循环中复用

```{literalinclude} ../../../../examples/performance/batch_io.py
:language: python
:dedent:
:start-after: "# tag::loop[]"
:end-before: "# end::loop[]"
```

这里使用独立的控制写入程序，每步只写控制量；前面的初始位置写入程序用于初始化和重设状态。循环按“读取 → 计算控制量 → 写入 → 步进”执行，最后检查状态中均为有限数值。

## 缓冲区布局与生命周期

映射的迭代顺序决定字段布局，也是写入字段的执行顺序。`program.buffer` 是连续的 NumPy 数组，其形状为 `(*data.shape, plan.total_width)`。本例中：

| 对象 | 形状 | 含义 |
| --- | --- | --- |
| `reader.buffer` | `(2048, 3)` | 位置、速度、控制量各占一列 |
| `reader["q"]` | `(2048, 1)` | 每个环境的一个关节位置 |
| `writer.buffer` | `(2048, 2)` | 位置和控制量各占一列 |

`program["字段名"]` 是缓冲区的零拷贝视图。对写入视图使用 `[:]` 或 `[...]` 赋值；读取视图会在下一次执行时被覆盖，需要保留历史观测时调用 `.copy()`。单个字段视图可能带有跨行步长；下游接口需要连续数组时可使用 `np.ascontiguousarray()`。

查询计划会合并相同查询源的存储区域，这些字段的视图共享内存。可以通过 `plan.fields` 查看每个字段的 `name`、`shape`、`offset` 和 `size`。写入计划则拒绝对同一底层通道的重复写入。

Plan 绑定编译时的模型，Program 持有按批次形状分配的缓冲区。根据模型和批次形状的变化，按以下方式复用或重建：

| 使用场景 | 操作 |
| --- | --- |
| 更换模型 | 为新模型重新编译 Plan，再调用 `plan.allocate(data)` 创建 Program |
| 同一模型，改变批次形状 | 复用 Plan，调用 `plan.allocate(new_data)` 创建匹配新批次形状的 Program |
| 同一模型、相同批次形状，更换 `SceneData` | 复用 Program，调用 `program.execute(new_data)` |

创建新 Program 后，从新对象获取字段视图，例如 `q = reader["q"]`。字段视图引用所属 Program 的缓冲区。

CPU 接口支持单环境 `batch=()` 和一维环境批次 `batch=(N,)`。

## 进阶：仅更新选中的环境

```{literalinclude} ../../../../examples/performance/batch_io.py
:language: python
:dedent:
:start-after: "# tag::selection[]"
:end-before: "# end::selection[]"
```

`env_ids` 选择第一维的环境索引。输入和输出缓冲区始终保留完整批次形状，所选环境使用各自原始行号：上例先将全部环境的位置设为 `0.25`、控制量设为 `0.5`，再更新第一个和最后一个环境的位置，其他环境保持 `0.25`。

对读取程序使用 `env_ids` 时，也只有所选输出行会刷新，其他行保留上次的值。需要所有环境的当前状态时，执行 `reader.execute(data)`。

## 测量性能收益

示例最后比较两条等价的读取路径：

1. 分别调用各字段的组件 getter，填入预分配的连续观测数组。
2. 调用一次复用的 `QueryProgram.execute()`，得到相同布局的观测数组。

每组计时前校验两者结果一致并预热 30 次；执行 7 轮，每轮每种方式调用 1000 次，交替计时顺序，取七轮每次调用平均耗时的中位数。组件对象、查询计划与观测缓冲区均在计时前创建。编译、分配、物理步进和写入均在计时范围之外。

```sh
uv run python examples/performance/batch_io.py --worlds 2048 --iterations 1000
```

AMD Ryzen 7 9700X 上一次运行的读取微基准结果（2048 个环境）：

| API 组合（逐组增加字段） | 每环境输出宽度 | 组件 getter + 打包 | QueryProgram | 耗时比（组件 / Program） |
| --- | ---: | ---: | ---: | ---: |
| 关节位置、速度 | 2 | 25.70 μs | 26.02 μs | 0.99× |
| 再加控制量 | 3 | 34.86 μs | 27.61 μs | 1.26× |
| 再加 link 位置、四元数 | 10 | 109.73 μs | 35.65 μs | 3.08× |
| 再加 link 线速度、角速度 | 16 | 180.04 μs | 50.05 μs | 3.60× |

输出宽度为每个环境的浮点数数量。示例对同一个关节、电机和 link 逐步增加观测类型。两字段组合耗时接近，加入位姿与速度后，合并查询的收益更明显。

性能收益随字段数量、环境数量、查询类型和线程调度开销变化。评估实际收益时，在目标工作负载上分别测量 Program 执行耗时与完整仿真循环耗时。

```{figure} ../../_static/images/performance/batch_io_en.svg
:alt: 四组 API 组合的分组柱状图：组件读取与 QueryProgram 耗时分别为 25.70/26.02、34.86/27.61、109.73/35.65、180.04/50.05 微秒。
:width: 100%

2048 个环境下的读取与打包耗时，越低越好。
```

## 使用注意事项

- **状态刷新**：查询读取现有状态。需要位置派生数据时，在写位置的计划中启用 `forward_kinematic=True`，或在相关状态更新后显式调用 `mx.forward_kinematic(model, data)`。步进与观测的放置顺序决定读到哪个时刻的状态。
- **重设状态**：`compile_write(..., reset=True)` 使每次执行先将所选环境恢复到模型初始状态，再应用写入。默认还会恢复运行时参数覆盖；使用 `reset_overrides=False` 可保留随机化覆盖。求解器缓存和传感器输出会保留，重设后应根据所需观测更新状态。
- **输入有效性**：按字段视图的形状和物理含义填值。分配后的写入缓冲区初始为零，执行前应初始化所有要写入的字段，尤其是旋转四元数等有约束的数据。
- **查询前提**：接触力等查询需要模型启用相应 report。具体字段支持的选择方式、单位和前提以 API 参考为准。

## API 参考

- {py:meth}`~motrixsim.SceneModel.compile_query` 与 {py:meth}`~motrixsim.SceneModel.compile_write`：编译入口与重设选项。
- [批量读写模块](../../api_reference/batch_io.md)：查询源、写入目标、Plan、Program 与字段元数据。
