# 🧭 运动规划

{bdg-success-line}`CPU 完全支持` {bdg-danger-line}`GPU 不支持`

MotrixSim 在 `motrixsim.planner` 模块中提供机械臂无碰撞运动规划器 [`MotionPlanner`]。规划器基于关节运动链 [`IkChain`]，结合多初值位姿逆运动学、两阶段 RRT-Connect 关节空间路径搜索、路径简化、速度/加速度/Jerk 限幅时间参数化以及最终路径碰撞校验，为关节目标或末端位姿目标生成无碰撞可执行轨迹。

```{video} /_static/videos/motion_planning_shelf.mp4
:caption: Franka Panda 货架抓取与上架演示（2x 倍速，实际执行时长 25.80 s）：零中间路径点直达位姿规划（仅抓取与上架 2 个末端目标），青色线条为规划末端曲线，橙色线条为实际闭环轨迹。
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

## 准备

开始前请确认以下条件：

- **SDK 环境**：使用包含 `motrixsim.planner` 模块的 CPU 版 MotrixSim SDK。该模块属于 CPU 仿真能力，`motrixsim.gpu` 后端不包含此模块。
- **前置概念**：先了解如何加载场景模型并构建 [`IkChain`]（参见[反向运动学](ik.md)）。
- **场景资产**：下文代码片段均使用仓库自带的 `examples/assets/franka_emika_panda/scene_pick_cube.xml`，在仓库根目录直接运行即可。

## 快速开始：规划并执行第一条轨迹

下面以仓库自带的 Franka Panda 场景为例，完成一个最小闭环：加载模型 → 创建 `IkChain` 与 `MotionPlanner` → 提交关节目标请求 → 采样轨迹并驱动机械臂到达目标。

```python
import numpy as np
import motrixsim as mx
from motrixsim import SceneData, step
from motrixsim.ik import IkChain
from motrixsim.planner import JointGoal, MotionPlanner, MotionPlanRequest

# 1. 加载场景并应用初始关键帧
model = mx.load_model("examples/assets/franka_emika_panda/scene_pick_cube.xml")
model.options.timestep = 0.002
data = SceneData(model)
model.keyframes[0].apply(data)
mx.forward_kinematic(model, data)

# 2. 定义 7-DOF 规划链并创建规划器
chain = IkChain(
    model,
    end_link="hand",
    start_link="link0",
    end_effector_offset=[0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 1.0],
)
planner = MotionPlanner(
    chain,
    max_velocity=1.0,
    max_acceleration=4.0,
    max_iterations=5000,
    seed=42,
)

# 3. 构造关节空间目标并规划
goal_q = np.array([0.3, -0.4, 0.0, -2.0, 0.0, 1.6, 0.8], dtype=np.float32)
result = planner.plan(data, MotionPlanRequest(JointGoal(goal_q.tolist())))
assert result.success and result.trajectory is not None

traj = result.trajectory
print(
    f"规划成功: {len(result.waypoints)} 个路点, "
    f"时长 {traj.duration_sec:.2f}s, 耗时 {result.timings.total_sec * 1e3:.1f}ms"
)

# 4. 按 10 ms 控制周期采样并闭环执行
samples = traj.sample_positions(sample_dt=0.01, max_points=4096)
for q_cmd in samples:
    ctrls = data.actuator_ctrls.copy()
    ctrls[:7] = np.asarray(q_cmd, dtype=np.float32)
    data.actuator_ctrls = ctrls
    for _ in range(5):  # 5 * 0.002s = 0.01s
        step(model, data)

err = float(np.linalg.norm(chain.get_dof_pos(data) - goal_q, ord=np.inf))
print(f"最终最大关节误差: {err:.4f} rad")
```

运行后预期输出（`status` 为成功，轨迹时长约 1–2 秒，关节跟踪误差在毫弧度量级）：

```text
规划成功: 2 个路点, 时长 0.72s, 耗时 0.8ms
最终最大关节误差: 0.0061 rad
```

## 设置目标：关节空间与末端位姿

[`MotionPlanRequest`] 通过 `goal` 参数接收两类目标（均属于 [`PlanGoal`]）：

| 目标类型 | 适用场景 | 构造方式 |
| --- | --- | --- |
| [`JointGoal`] | 已知目标关节角（如回 Home、指定构型） | `JointGoal(target_q)` |
| [`CartesianGoal`] + [`FreeOrientationGoal`] | 只要求末端到达指定 XYZ 位置，不约束姿态 | `CartesianGoal(PointPositionGoal(pos, pos_tol), FreeOrientationGoal())` |
| [`CartesianGoal`] + [`QuaternionOrientationGoal`] | 要求末端位置与姿态均满足容差（如竖直抓取） | `CartesianGoal(PointPositionGoal(pos, pos_tol), QuaternionOrientationGoal(quat_xyzw, ori_tol))` |

:::{note}
四元数采用 MotrixSim 统一的 `[qx, qy, qz, qw]` 顺序，`QuaternionOrientationGoal` 的 `tolerance` 单位为弧度（rad），`PointPositionGoal` 的 `tolerance` 单位为米（m）。
:::

### 多初值位姿 IK 与候选目标树

提交 [`CartesianGoal`] 时，规划器会先用多个随机/启发式种子并行求解位姿 IK，过滤掉存在碰撞的解，并将多个无碰撞候选构型作为目标树根加入双向 RRT-Connect 搜索：

- 在 [`MotionPlanRequest`] 中控制单次 IK 采样：
  - `num_ik_seeds`（默认 `64`）：每轮采样的 IK 初值数量；
  - `ik_max_iter`（默认 `100`）：单个初值的阻尼最小二乘 IK 最大迭代次数；
  - `ik_damping`（默认 `1e-3`）：阻尼系数。
- 在 [`MotionPlanner`] 中控制目标树根与补充采样：
  - `max_goal_attempts`（默认 `12`）：最多加入目标树的无碰撞 IK 候选解数量；
  - `min_goal_candidates`（默认 `2`）：进入第二阶段搜索前，若无碰撞候选解少于该值则会先补充 IK 采样。

```python
import motrixsim as mx
from motrixsim import SceneData
from motrixsim.ik import IkChain
from motrixsim.planner import (
    CartesianGoal,
    MotionPlanner,
    MotionPlanRequest,
    PointPositionGoal,
    QuaternionOrientationGoal,
)

model = mx.load_model("examples/assets/franka_emika_panda/scene_pick_cube.xml")
data = SceneData(model)
model.keyframes[0].apply(data)
mx.forward_kinematic(model, data)

chain = IkChain(
    model,
    end_link="hand",
    start_link="link0",
    end_effector_offset=[0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 1.0],
)
planner = MotionPlanner(chain, max_velocity=1.0, max_acceleration=4.0, max_goal_attempts=12, seed=42)

# 规划末端到达方块上方 [0.65, 0.0, 0.18]，夹爪朝下 [-1, 0, 0, 0]
request = MotionPlanRequest(
    CartesianGoal(
        PointPositionGoal([0.65, 0.0, 0.18], 0.01),
        QuaternionOrientationGoal([-1.0, 0.0, 0.0, 0.0], 0.5),
    ),
    num_ik_seeds=64,
    ik_max_iter=100,
    ik_damping=1e-3,
)
res = planner.plan(data, request)
assert res.success and res.diagnostics is not None

d = res.diagnostics
print(
    f"IK 收敛 {d.num_converged_candidates}/{d.num_ik_candidates}, "
    f"无碰撞候选 {d.num_collision_free_candidates}, 目标树根 {d.num_goal_roots}, "
    f"最优位置误差 {d.best_position_error:.5f} m"
)
```

## 规划预算、超时与轨迹参数化

### 两阶段 RRT-Connect 搜索预算与 `planning_timeout`

[`MotionPlanner`] 的采样搜索与时间预算由以下构造参数共同控制：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `max_iterations` | `5000` | 第一阶段 RRT-Connect 迭代上限（由所有目标候选共享）。 |
| `enable_extra_search` | `True` | 开启失败时的补充采样与第二阶段续搜：无碰撞目标为空时补充 IK；第一阶段未连通时保留搜索树继续扩展。最终路径碰撞验证始终执行。 |
| `extra_search_iterations` | `50000` | 第二阶段续搜时的**累计** RRT-Connect 迭代上限。 |
| `min_goal_candidates` | `2` | 进入第二阶段前触发补充 IK 的最低无碰撞候选数阈值。 |
| `step_size` | `0.1` | 关节空间 RRT 扩展步长（rad 或 m）。 |
| `goal_bias` | `0.05` | RRT 采样偏向目标构型的概率。 |
| `planning_timeout` | `None` | 单次末端位姿规划查询的挂钟时间上限（秒），按间隔检查（正在进行的子操作可能略微超出）。 |
| `seed` | `42` | 确定性随机数种子。 |

:::{important}
**只调低 `max_iterations` 不一定能缩短不可达查询的等待时间。**

当 `enable_extra_search=True`（默认开启）且查询为末端位姿目标时，两阶段累计迭代上限取 `max(extra_search_iterations, max_iterations)`（默认仍高达 `50000`）。因此仅把 `max_iterations` 调小，困难或不可达查询仍会在第二阶段继续搜索直到 `extra_search_iterations`。

如需严格限制单次规划耗时，应采取以下做法之一：

1. 显式设置 `planning_timeout`（例如 `planning_timeout=0.5`）；
2. 将 `extra_search_iterations` 设为与 `max_iterations` 相同（跳过第二阶段 RRT 续搜，同时保留首轮无解时的 IK 补充）；
3. 直接设置 `enable_extra_search=False`（仅执行第一阶段）。
:::

### 轨迹时间参数化：`linear` 与 `quintic_stop`

路径找到并简化后，规划器按以下参数将其转换为时间参数化关节轨迹 [`JointTrajectory`]：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `trajectory_mode` | `"linear"` | `"linear"` 按关节速度/加速度限幅生成分段线性/梯形时间参数化轨迹；`"quintic_stop"` 在每个路点处使用静止过渡的五次多项式，满足 Jerk 约束且加减速连续。 |
| `max_velocity` | `2.0` | 各关节速度上限（rad/s 或 m/s）。 |
| `max_acceleration` | `10.0` | 各关节加速度上限（rad/s² 或 m/s²）。 |
| `max_jerk` | `100.0` | `trajectory_mode="quintic_stop"` 时的关节 Jerk 上限（rad/s³ 或 m/s³）。 |
| `return_end_effector_waypoints` | `False` | 为 `True` 时在 `result.end_effector_waypoints` 返回用于可视化的采样末端 XYZ 点（最多 `max_end_effector_waypoints` 个，默认 `512`）。 |
| `return_trajectory_end_effector_waypoints` | `False` | 为 `True` 时在 `result.trajectory_end_effector_waypoints` 返回与轨迹存储节点一一对应的末端 XYZ 点。 |

返回对象 [`JointTrajectory`] 支持逐时刻求值（`position_at(t)`、`velocity_at(t)`、`acceleration_at(t)`、`jerk_at(t)`）以及批量采样：

- `sample_positions(sample_dt=..., max_points=...)`：返回等时间步长的关节位置数组；
- `sample_positions_and_velocities(sample_dt=..., max_points=...)`：返回 [`JointTrajectorySamples`]（包含 `.positions`、`.velocities`、`.len`、`.dim`）。

```python
import motrixsim as mx
from motrixsim import SceneData
from motrixsim.ik import IkChain
from motrixsim.planner import JointGoal, MotionPlanner, MotionPlanRequest

model = mx.load_model("examples/assets/franka_emika_panda/scene_pick_cube.xml")
data = SceneData(model)
model.keyframes[0].apply(data)
mx.forward_kinematic(model, data)

chain = IkChain(model, end_link="hand", start_link="link0", end_effector_offset=[0, 0, 0.1, 0, 0, 0, 1])
goal = MotionPlanRequest(JointGoal([0.3, -0.4, 0.0, -2.0, 0.0, 1.6, 0.8]))

for mode in ("linear", "quintic_stop"):
    planner = MotionPlanner(
        chain,
        max_velocity=1.0,
        max_acceleration=4.0,
        max_jerk=40.0,
        trajectory_mode=mode,
        planning_timeout=2.0,
        seed=42,
    )
    res = planner.plan(data, goal)
    assert res.success and res.trajectory is not None
    traj = res.trajectory
    samples = traj.sample_positions_and_velocities(sample_dt=0.01, max_points=4096)
    print(
        f"mode={mode:12s} duration={traj.duration_sec:.3f}s, "
        f"samples={samples.len}, mid_jerk={traj.jerk_at(traj.duration_sec * 0.5)[0]:.3f}"
    )
```

## 碰撞检查、附着物与几何排除

### 静态碰撞查询

规划器提供两种无需修改 `SceneData` 物理步进的静态构型碰撞检查方法：

- `planner.is_collision_free(data, dof_pos, excluded_geoms=None, excluded_bodies=None)`：返回布尔值，适合快速过滤构型。
- `planner.check_collision(data, dof_pos, excluded_geoms=None, excluded_bodies=None)`：返回 [`MotionPlanCollisionCheck`]，可读取 `collision_free`、`num_contacts`、`num_pairs_tested` 以及首个碰撞对 `first_collision`（[`MotionPlanCollisionPair`]，含 `body_a/b`、`geom_a/b`、`collider_a/b`）。

### 附着物挂载（抓取搬运）

抓取物体后，使用 `attach_body()` 将被夹持刚体绑定到指定连杆，规划器会自动将其碰撞几何体随机械臂末端一起做无碰撞检测，同时忽略附着物与夹爪自身连杆之间的接触：

```python
planner.attach_body(
    model,
    body_name="obj",
    mount_link_name="hand",
    ignored_gripper_links=["hand", "left_finger", "right_finger"],
    grasp_offset=np.array([0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 1.0], dtype=np.float32),
)
```

其中 `grasp_offset` 为被抓物体相对挂载连杆的位姿 `[x, y, z, qx, qy, qz, qw]`。可通过 `planner.has_attached_body` 查询当前是否已挂载附着物；放下物体后调用 `planner.detach_body(model)` 解除绑定。

### 持久排除与单次请求排除

在靠近待抓取物体、或需要临时忽略某些几何体时，可以按名称、表观索引（`Geom.index`）或 `Geom` 对象排除碰撞，排除作用范围分为两层：

- **规划器级（持久生效，直到再次设置或清空）**：
  - `planner.set_excluded_bodies(model, body_names)` / `planner.clear_excluded_bodies(model)`
  - `planner.set_excluded_geoms(model, geoms)` / `planner.clear_excluded_geoms(model)`
- **请求级（仅本次 `plan()` 生效，与规划器级排除取并集）**：
  - `MotionPlanRequest(..., excluded_bodies=[...], excluded_geoms=[...])`

:::{note}
`worldbody` 下的静态几何体（如地面或未挂在命名刚体下的墙体）没有命名刚体归属，必须使用 `set_excluded_geoms` 或请求级 `excluded_geoms` 进行排除。
:::

```python
import numpy as np
import motrixsim as mx
from motrixsim import SceneData
from motrixsim.ik import IkChain
from motrixsim.planner import (
    CartesianGoal,
    MotionPlanner,
    MotionPlanRequest,
    PointPositionGoal,
    QuaternionOrientationGoal,
)

model = mx.load_model("examples/assets/franka_emika_panda/scene_pick_cube.xml")
data = SceneData(model)
model.keyframes[0].apply(data)
mx.forward_kinematic(model, data)

chain = IkChain(model, end_link="hand", start_link="link0", end_effector_offset=[0, 0, 0.1, 0, 0, 0, 1])
planner = MotionPlanner(chain, max_velocity=1.0, max_acceleration=4.0, seed=42)

# 1. 静态碰撞查询
q0 = chain.get_dof_pos(data)
check = planner.check_collision(data, q0)
print(f"初始构型无碰撞={check.collision_free}, 检测碰撞对={check.num_pairs_tested}")

# 2. 单次请求排除目标方块 "obj"（不污染后续规划状态）
pre_grasp = MotionPlanRequest(
    CartesianGoal(
        PointPositionGoal([0.65, 0.0, 0.18], 0.01),
        QuaternionOrientationGoal([-1.0, 0.0, 0.0, 0.0], 0.5),
    ),
    excluded_bodies=["obj"],
)
res_approach = planner.plan(data, pre_grasp)
assert res_approach.success

# 3. 挂载附着物后规划搬运，再解除挂载
grasp_offset = np.array([0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 1.0], dtype=np.float32)
planner.attach_body(model, "obj", "hand", ["hand", "left_finger", "right_finger"], grasp_offset)
print(f"已挂载附着物: {planner.has_attached_body}")

res_carry = planner.plan(
    data,
    MotionPlanRequest(
        CartesianGoal(
            PointPositionGoal([0.45, -0.3, 0.18], 0.01),
            QuaternionOrientationGoal([-1.0, 0.0, 0.0, 0.0], 0.5),
        )
    ),
)
assert res_carry.success
planner.detach_body(model)
print(f"解除后状态: {planner.has_attached_body}")
```

## 失败诊断与耗时排查

`planner.plan()` 返回 [`MotionPlanResult`]，无论成功与否都可检查以下结构化字段定位瓶颈：

- **状态与原因**：`result.success`、`result.status`、`result.failure_reason`。
- **碰撞失败定位**（`result.collision_failure`，[`CollisionFailure`]）：在起始点、目标点或最终路径校验碰撞失败时，报告 `stage`、`first_collision`（`body_a/b`、`geom_a/b`）、`segment_index` 与 `segment_t`。
- **搜索与 IK 诊断**（`result.diagnostics`，[`MotionPlanDiagnostics`]）：
  - `num_ik_candidates`、`num_converged_candidates`、`num_collision_free_candidates`、`num_goal_roots`、`num_ik_supplements`；
  - `num_search_stages`、`num_rrt_iterations`、`num_pruned_subtrees`、`connected_goal_index`；
  - `best_position_error`、`best_orientation_error`、`best_ik_residual`；
  - `rejected_collision_candidates`：因碰撞被剔除的 IK 候选详情列表（[`RejectedIkCandidateDiagnostics`]）。
- **分阶段耗时**（`result.timings`，[`MotionPlanTimings`]）：`start_collision_check_sec`、`ik_sec`、`goal_collision_filter_sec`、`path_planning_sec`、`simplification_sec`、`time_parameterization_sec`、`path_validation_sec`、`end_effector_path_sampling_sec`、`total_sec`。

| 常见现象 | 重点检查字段 | 处理建议 |
| --- | --- | --- |
| 起点报碰撞失败 | `collision_failure.stage`、`first_collision.geom_a/b` | 抓取后若夹爪与被抓物接触，确认已在 `attach_body()` 的 `ignored_gripper_links` 中包含夹爪连杆，或用 `excluded_bodies/geoms` 临时排除目标物体。 |
| IK 有收敛但无无碰撞目标 | `diagnostics.num_converged_candidates > 0` 且 `num_collision_free_candidates == 0`、`rejected_collision_candidates` | 核对目标位姿是否深入桌面/货架，适当放宽 `QuaternionOrientationGoal` 容差或提高 `num_ik_seeds`。 |
| 困难查询耗时长 | `diagnostics.num_search_stages`、`num_rrt_iterations`、`timings.path_planning_sec` | 设置 `planning_timeout` 限制总耗时，或同步调低 `extra_search_iterations`（仅降 `max_iterations` 不限制第二阶段）。 |
| 回放末端跟踪滞后 | 实际关节角与 `sample_positions` 偏差 | 调低 `max_velocity` / `max_acceleration`，或切换 `trajectory_mode="quintic_stop"` 并在末端增加静置等待步数。 |

## 完整示例与下一步

仓库在 `examples/motion_planning/` 提供了三个完整的 Franka Panda **零中间路径点（zero-via-point）直达位姿**无碰撞运动规划演示脚本——使用当前 CPU SDK 的 `MotionPlanner(..., trajectory_mode="quintic_stop")` 配合 `IkChain.get_bias_force()` 重力前馈，不手写 `pre-grasp`、`lift` 或绕障中间点，仅提供抓取与放置目标位姿即可自动生成平滑立体避障曲线。窗口模式启动后按 `Space` 开始执行（按 `R` 重置），也可追加 `--headless` 在无窗口模式下运行完整闭环并输出验收结果。

### 货架抓取与上架

对应页首演示视频，演示 Franka Panda 以 2 个直达末端位姿从纸箱抓取罐子、挂载附着物并自动避障竖直放置到货架第三层（支持 `--seed <int>`、`--headless`）：

```bash
uv run python examples/motion_planning/pick_and_place_panda_demo.py
```

### 桌面跨障碍分拣

演示 Franka Panda 以 10 个直达末端位姿（5 件物品 × 抓取/放置）将桌面玩具与积木自动越过中间的玻璃瓶、书架与花盆障碍墙，依次分拣放入对侧果盘与各色碗中（支持 `--rounds <N>`、`--seed <int>`、`--shuffle`、`--headless`）：

```bash
uv run python examples/motion_planning/table_sort_panda_demo.py
```

```{video} /_static/videos/motion_planning_table_sort.mp4
:caption: Franka Panda 桌面跨障碍分拣演示（8x 倍速，实际执行时长 176.42 s）：零中间路径点直达位姿规划，依次抓持 5 件物体并自动规划平滑弧线越过中间障碍墙放入目标容器。
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

### 洗手池绕障收纳

演示 Franka Panda 以 6 个直达末端位姿（3 只水杯 × 抓取/放置）抓取洗手台两侧的水杯，自动绕开可旋转鹅颈龙头障碍物，将杯子竖直下放至洗手池底指定位置（支持 `--rounds <N>`、`--seed <int>`、`--shuffle`、`--headless`）：

```bash
uv run python examples/motion_planning/washbasin_panda_demo.py
```

```{video} /_static/videos/motion_planning_washbasin.mp4
:caption: Franka Panda 洗手池绕障收纳演示（5x 倍速，实际执行时长 126.96 s）：零中间路径点直达位姿规划，自动生成平滑曲线绕开旋转龙头将 3 只水杯竖直放入池底目标点。
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

### 下一步

- 完整类签名、方法参数与返回值请查阅 [Python API 参考：`motrixsim.planner`](../../api_reference/planner/index.md)。
- 了解 `IkChain` 与单点逆运动学求解，参见[反向运动学](ik.md)。
- 了解任务空间力矩控制，参见[操作空间控制器](osc.md)。

[`MotionPlanner`]: motrixsim.planner.MotionPlanner
[`MotionPlanRequest`]: motrixsim.planner.MotionPlanRequest
[`MotionPlanResult`]: motrixsim.planner.MotionPlanResult
[`PlanGoal`]: motrixsim.planner.PlanGoal
[`JointGoal`]: motrixsim.planner.JointGoal
[`CartesianGoal`]: motrixsim.planner.CartesianGoal
[`PointPositionGoal`]: motrixsim.planner.PointPositionGoal
[`FreeOrientationGoal`]: motrixsim.planner.FreeOrientationGoal
[`QuaternionOrientationGoal`]: motrixsim.planner.QuaternionOrientationGoal
[`JointTrajectory`]: motrixsim.planner.JointTrajectory
[`JointTrajectorySamples`]: motrixsim.planner.JointTrajectorySamples
[`MotionPlanCollisionCheck`]: motrixsim.planner.MotionPlanCollisionCheck
[`MotionPlanCollisionPair`]: motrixsim.planner.MotionPlanCollisionPair
[`CollisionFailure`]: motrixsim.planner.CollisionFailure
[`MotionPlanDiagnostics`]: motrixsim.planner.MotionPlanDiagnostics
[`RejectedIkCandidateDiagnostics`]: motrixsim.planner.RejectedIkCandidateDiagnostics
[`MotionPlanTimings`]: motrixsim.planner.MotionPlanTimings
[`IkChain`]: motrixsim.ik.IkChain
