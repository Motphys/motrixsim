(external-force-example)=
# 🧲 外力与力矩

{bdg-success-line}`CPU`

给[连杆](../kinematics/link.md)施加一次短暂扰动，用 `add_external_force` 或 `add_external_torque`。要让推力或力矩持续多个物理步，用 `set_external_wrench`。两种输入可以叠加，例如在恒定推力上再推一下。

```{video} /_static/videos/external_force.mp4
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

视频的第一组实验中，蓝色方块只受一次推力，绿色持续受力，紫色叠加两种输入。橙色直箭头表示力，弧形箭头表示力矩，黄色标记表示质心投影。视频在物理步之间插值，右侧读数按步更新。

在仓库根目录运行[外力实验台](../../../../examples/physics/external_force_lab.py)：

```bash
uv run python examples/physics/external_force_lab.py
```

在右侧选择 **Duration**（作用步数）、**Force and torque**（力与力矩）或 **Clear and reset**（清零与重置）。勾选 **Pause** 暂停，点击 **Replay** 回到起点，再用 **Step** 逐步观察。

(external-force-duration)=
## 多步仿真中的外力

在 `model.step_n(data, 10)` 前只写入一次，**临时外力只作用于第一步，持续外力作用于全部十步**。[实验台模型](../../../../examples/assets/external_force_lab.xml)使用 1 kg 的方块、5 N 的推力和 0.1 s 的步长。下面换一组参数，受力步数保持不变。

```{figure} /_static/images/force_steps.svg
:alt: 临时推力作用一步，持续推力作用十步。两者叠加时，第一步有两份推力，后九步各有一份。

每列是一个物理步，每个色块代表沿世界 X 轴的 125 N 推力。蓝色表示临时输入，绿色表示持续输入，灰色表示没有推力。最右列是十步后的速度。
```

方块质量为 125 kg，步长为 0.01 s。落地前，重力只影响竖直速度。每个色块使水平速度增加 `125 N ÷ 125 kg × 0.01 s = 0.01 m/s`。两种输入叠加时，第一步合力为 250 N，后九步各为 125 N，因此速度达到 0.11 m/s。

## 施加临时外力与力矩

在仓库根目录启动 Python，加载[方块模型](../../../../examples/assets/box_on_plane.xml)。以下代码按顺序运行。

```python
from motrixsim import SceneData, load_model

model = load_model("examples/assets/box_on_plane.xml")
data = SceneData(model)
box = model.get_link("box")

box.add_external_force(data, [125, 0, 0], local=False)
model.step_n(data, 10)
print(f"{data.dof_vel[0]:.3f} m/s")  # 0.010 m/s
```

同一步前多次调用 `add` 接口，力和力矩分别累加。下一物理步结束时，临时输入清零。要让方块绕世界 Z 轴转动，可在下一次步进前施加 5 N·m 的力矩：

```python
box.add_external_torque(data, [0, 0, 5], local=False)
model.step(data)
```

### 坐标系与施力点

两个 `add` 接口默认使用连杆局部坐标系。传入 `local=False` 时，力和力矩的方向使用世界坐标系。指定偏心施力点时，下面的示例用局部坐标同时表示力和施力点。

- **质心施力**：省略 `point`。上例中的水平推力通过质心，只改变平动速度。
- **偏心施力**：指定 `point`。例如，`box.add_external_force(data, [125, 0, 0], point=[0, 0, 0.2])` 在方块局部原点上方 0.2 m 处沿局部 X 轴推。这个方块的质心在局部原点，因此还会产生绕局部 Y 轴的 25 N·m 力矩。

```{figure} /_static/images/external_torque.jpg
:alt: 蓝色方块质心受力，绿色方块绕质心转动，紫色方块偏心受力，同时平移和旋转。

实验台的 **Force and torque** 模式。观察白色方向标记：蓝色方块只平移，绿色只旋转，紫色同时平移和旋转。紫色方块的施力线与质心相距 0.15 m，5 N 的推力产生 0.75 N·m 的力矩。
```

## 施加持续外力与力矩

`set_external_wrench` 一次设置六个分量 `[Fx, Fy, Fz, Tx, Ty, Tz]`：前三项是力（N），后三项是绕连杆质心的力矩（N·m）。所有分量都使用**世界坐标系**，直接传入数值，无需乘以步长。批量仿真时输入形状为 `(*data.shape, 6)`。

从静止重新开始，沿世界 X 轴持续施加 125 N：

```python
data.reset(model)
box.set_external_wrench(data, [125, 0, 0, 0, 0, 0])
model.step_n(data, 10)
print(f"{data.dof_vel[0]:.3f} m/s")  # 0.100 m/s
```

后续调用 `step` 或 `step_n` 时，持续输入保持生效。再次调用 `set_external_wrench` 会**覆盖**该连杆的六个分量。要复现图中第三行，在上面 `step_n` 之前加一行 `box.add_external_force(data, [125, 0, 0], local=False)`。

## 清零与重置

**停止施力，保留运动状态**：把持续力和力矩写为零。接着上面的恒力示例再推进十步，水平速度仍为 0.100 m/s。

```python
box.set_external_wrench(data, [0] * 6)
model.step_n(data, 10)
print(f"{data.dof_vel[0]:.3f} m/s")  # 0.100 m/s
```

**开始新一轮仿真**：`data.reset(model)` 恢复初始运动状态，并清除被重置实例的持续力和力矩，即使设置 `reset_overrides=False` 也一样。

```{important}
已提交但尚未步进的临时输入在重置后仍会作用一次。请先重置，再提交新一轮的扰动。
```
