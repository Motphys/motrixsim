(step-observation-timing)=
# ⏱️ 仿真步进与观测时序

{bdg-success-line}`CPU`

**在 CPU 上，推荐使用 `model.step(data, post_kinematics=True)`。** 这样，步进返回后读取的自由度状态、连杆位姿和速度、关节位置传感器等纯运动学读数都对应步末。接触力和射线图像则有各自的更新时间。连续步进时，下一步还能复用这次计算的结果。

## 仿真时间与步长

设当前仿真时间为 `t`，模型的时间步长 `model.options.timestep` 为 `Δt`。一次成功的 `step` 将仿真时间推进到 `t + Δt`；`step_n(data, n)` 连续执行 n 个物理步，推进到 `t + n × Δt`。关于一次写入的外力会作用于哪些子步，见{ref}`多步仿真中的外力 <external-force-duration>`。

下文以 [SceneData](scene_data.md) 为例。使用的 CPU SDK 需支持步进参数 `post_kinematics` 和正向运动学参数 `skip_collision`。

## 一次 step 做了什么？

先设置控制输入，再调用 `model.step`。图中的虚线是积分前后的时间分界。沿两条分支读到返回点，可以看到同一次积分产生的两种观测结果。

```{figure} /_static/images/step_timeline.svg
:alt: 积分前计算或复用步首运动学，随后检测碰撞并求解。积分后，默认路径保留步首连杆状态，推荐路径在返回前刷新步末运动学。

两条路径都只推进一个物理步。蓝色表示步首，绿色表示步末。图中的 FK 包括纯运动学传感器更新。右侧的步末 FK 只更新运动学，不重复碰撞检测和采样。
```

1. **步首运动学（FK）**：根据广义位置 `q`（`data.dof_pos`）和广义速度 `v`（`data.dof_vel`），得到连杆在世界坐标系中的位姿和速度。同时更新关节位置、参考框速度等运动学读数。已有有效结果时直接复用。
2. **碰撞检测与采样**：根据步首位姿检测接触。碰撞检测后，射线相机和 LiDAR 按各自的采样规则更新，采样周期可以跨越多个物理步。
3. **动力学求解**：结合控制输入、外力、接触和其他约束，求出这一时间步内的运动变化。
4. **积分与结果写入**：把 q、v 更新到 `t + Δt`，推进射线传感器的采样时钟，再写入执行器实际输出力、接触力及加速度计和触觉传感器的读数。默认返回时，连杆位姿和速度仍来自第 1 步。
5. **可选的步末 FK**：`post_kinematics=True` 用更新后的 q、v 再计算一次连杆状态和纯运动学观测。仿真时间仍是 `t + Δt`，不会再求解或采样一次。

## 连续步进后读到哪个时刻？

从 0 ms 开始，每步 10 ms，连续调用三次 `step`。下图每列表示一次返回，格内的时间表示该数据对应的仿真时刻。

```{figure} /_static/images/step_observations.svg
:alt: 第一次、第二次、第三次返回时，默认连杆状态与运动学传感器读数分别对应 0、10、20 ms。启用步末刷新后，连杆与自由度状态都对应 10、20、30 ms。

看最右一列：默认模式下，q、v 对应 30 ms，连杆状态和关节位置传感器读数对应 20 ms。启用步末刷新后，两者都对应 30 ms。
```

用 `model.step_n(data, 3, post_kinematics=True)` 可以一次完成这三步。每个成功的子步都刷新步末运动学，调用结束时读取的是最后一列。省略该参数时，连杆状态对应最后一个子步的步首。

### 步末 FK 会增加计算量吗？

**连续步进时，只要两步之间没有改写运动学输入，每步就不需要额外计算一次 FK。** 例如，第 1 步结束和第 2 步开始都在 10 ms。第 1 步已经计算了 10 ms 的连杆状态，第 2 步就跳过步首 FK，直接复用该结果，只在 20 ms 计算新的步末 FK。

从没有缓存的初始状态连续执行 n 步，启用步末刷新通常共计算 **n + 1 次 FK**：一次初始计算，加上每步一次步末计算。只更新执行器控制量不影响复用。若在两步之间写入 q、v，修改动捕位姿或重置状态，原结果会失效，下一步需重新计算或使用显式刷新后的结果。

只需要 q、v 时可以使用默认步进。若已按默认方式步进，又需要当前连杆状态，调用 `model.forward_kinematic(data, skip_collision=True)` 即可，无需再走一步。

## 写入或重置后立即读取

1. 用 `data.set_dof_pos(q, model)` 或 `data.set_dof_vel(v)` 写入状态。若要重置到初始状态，使用 `data.reset(model)`。
2. 调用 `model.forward_kinematic(data, skip_collision=True)`，再读取 `link.get_pose(data)` 和 `link.get_linear_velocity(data)`。这只刷新运动学和依赖它的观测，跳过碰撞、射线和触觉采样。
3. 如果还需要更新碰撞和射线查询，第二步改用 `model.forward_kinematic(data)`（默认 `skip_collision=False`）。重置时可直接用 `data.reset(model, forward_kinematic=True)` 完成重置和刷新。

两种 FK 都不推进仿真时间，也不改变 q、v。执行器实际输出力和依赖动力学的传感器读数由物理步求解后写入；FK 不重新求解这些量。

## 传感器读数对应哪个时刻？

**读取传感器时，先看它依赖什么数据。** 例如，在同一个运动部件上测量位置和加速度，位置由当前位姿决定，加速度需要本步动力学求解的结果。两者即使在同一行代码中读出，也可能来自不同阶段。

| 观测 | 默认 `step` 返回时 | 开启 `post_kinematics=True` 后 |
| --- | --- | --- |
| [关节位置与速度](../kinematics/sensor/joint.md)、[参考框位姿与速度](../kinematics/sensor/frame.md) | 步首运动学读数 | 与步末 q、v 对齐 |
| [加速度计](../kinematics/sensor/accelerometer.md)、[触觉](../kinematics/sensor/touch.md)和[接触传感器](../kinematics/sensor/contact.md) | 积分后写入本步求解结果，使用步首参考系 | 保留同一次求解的结果，不按步末位姿重新计算 |
| 射线相机、LiDAR | 碰撞检测后按步首位姿和采样计划采集；未到期时可能读到更早的帧 | 不额外采样，也不额外推进扫描 |

例如，第三步从 20 ms 推进到 30 ms。默认返回时，直接读取 `data.dof_pos` 得到 30 ms 的位置，但对应的 `jointpos` 传感器仍报告 20 ms 的位置。开启步末刷新后，两者都对应 30 ms。若射线相机在本步开始时采集了一帧，图像仍来自 20 ms 的位姿。

### 显式 FK 会更新哪些读数？

`skip_collision=True` 只刷新运动学及其观测。默认的 `model.forward_kinematic(data)` 还会执行碰撞检测和射线查询。两种调用都不会重新求解接触力或更新触觉读数。默认调用按当前采样时钟处理射线传感器：

- [射线相机](../kinematics/sensor/raycast_camera.md)在图像无效或到期时采集；`update_period=0` 时每次都采集。
- [静态 LiDAR](../kinematics/sensor/lidar.md) 采集完整帧；滚动 LiDAR 可重新采集当前窗口，扫描相位不前进。
