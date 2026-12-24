# 触觉传感器（Tactile）

<p class="motphys-pro-license-note">🔒 该功能需要包含 <code>tactile</code> 权限的商业或学术授权（license），<a class="pro-license-btn">联系 Motphys 获取授权</a></p>

{bdg-success-line}`CPU 完全支持` {bdg-danger-line}`GPU 不支持`

触觉传感器模拟贴在指腹上的一块弹性凝胶：物体压到凝胶上时，它逐步计算凝胶表面每一点的三维位移，输出一张位移场，用于感知接触形状、压力分布和滑移。该功能以独立的 Python 包 `motrixsim-tactile` 随 MotrixSim 正式版本发行；其版本与 MotrixSim Core 保持一致，并精确依赖同版本 Core。仿真使用 MotrixSim CPU 版本，触觉计算在 NVIDIA GPU 上进行。触觉传感器目前处于 Beta 阶段，接口和输出可能在后续版本中调整。

```{video} /_static/videos/gripper_tactile_grasp.mp4
:nocontrols:
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

视频为下文「运行抓取示例」中的示例运行的一个完整回合：UR5e 用 2F-85 夹爪夹起小球，举起、保持后放下。右侧实时显示两个指腹的法向力，以及两块凝胶表面的法向位移（颜色）和切向位移（箭头）。

```{video} /_static/videos/braille_tactile_reading.mp4
:nocontrols:
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

视频为下文「运行盲文示例」中的示例：指尖的凝胶滑过盲文书上的一行标题。右侧实时显示凝胶的位移，并把滑过的位移拼成整行点阵，读出文字 “Evolution Beyond Physics”。

## 概述

触觉传感器以 MJCF [接触传感器](contact.md)的输出为输入：场景中为凝胶与物体配置一个接触传感器，触觉传感器把这些接触点换算成整个凝胶表面的位移。位移场包含两部分：

-   **法向位移**：凝胶表面被压入的深度，反映接触区的形状和压力分布。
-   **切向位移**：凝胶表面沿接触面的滑移，反映摩擦和剪切。切向位移随时间累积，因此传感器按固定的时间间隔逐步推进。

一个传感器可以同时计算 B 个并行环境，每个环境输出 3 个通道、48 × 64 的网格，单位 mm。

| 传感器                   | 来源                   | 输出                              | 典型用途                           |
| ------------------------ | ---------------------- | --------------------------------- | ---------------------------------- |
| [触摸传感器](touch.md)   | MJCF `<touch>`         | site 范围内的法向力合力，1 个标量 | 判断是否接触、测量力的大小         |
| [接触传感器](contact.md) | MJCF `<contact>`       | 每个接触点的力、位置、法向等      | 分析接触点级别的力                 |
| 触觉传感器               | `motrixsim-tactile` 包 | 凝胶表面的位移场 `[B, 3, 48, 64]` | 获取接触形状、压力分布和滑移的图像 |

## 环境要求与安装

### 系统要求

-   Linux x86_64，NVIDIA GPU 与 CUDA 12 驱动；
-   Python 3.10 – 3.13；
-   MotrixSim 1.0.0 及以上的 CPU 版本（`import motrixsim`）。GPU 版本（`motrixsim.gpu`）不提供接触传感器的数值，因此暂不支持触觉传感器。
-   包含 `tactile` 权限且覆盖当前 MotrixSim 版本的商业或学术授权。并非所有商业或学术授权都包含该权限；首版 Community Trial 不包含该权限。

### 选择安装路径

| 使用目标                             | 安装路径                                                           |
| ------------------------------------ | ------------------------------------------------------------------ |
| 在自己的项目中使用触觉传感器         | {ref}`路径一：在自己的项目中安装 <tactile-install-from-pypi>`       |
| 运行仓库附带的抓取和盲文示例         | {ref}`路径二：在仓库中运行示例 <tactile-install-from-repository>`   |

(tactile-install-from-pypi)=

### 路径一：在自己的项目中安装

按 {ref}`路径一：从 PyPI 安装 <install-from-pypi>` 安装 MotrixSim 后，在项目根目录执行：

```bash
uv add motrixsim-tactile
```

::::{dropdown} 使用其他包管理器

在对应的项目环境中执行：

| 工具      | 安装命令                                 |
| --------- | ---------------------------------------- |
| pip 23.0+ | `python -m pip install motrixsim-tactile` |
| pdm       | `pdm add motrixsim-tactile`              |
| poetry    | `poetry add motrixsim-tactile`           |

后续验证命令中的 `uv run python`，在已激活的 pip 虚拟环境中使用 `python`，在 pdm / poetry 项目中分别使用 `pdm run python` / `poetry run python`。

::::

(tactile-install-from-repository)=

### 路径二：在仓库中运行示例

按 {ref}`路径二：克隆仓库运行示例 <install-from-repository>` 克隆仓库后，在仓库根目录执行：

```bash
uv sync --extra tactile
```

### 激活并验证授权

`motrixsim-tactile` 与 MotrixSim Core 共用授权服务和本地授权信息。已经通过 Core 的 `mxlicense activate` 激活本机时，无需为触觉包重复激活。先检查当前授权：

```bash
uv run mxlicense status
```

输出的功能列表应包含 `tactile`。新授权按 MotrixSim Core 的激活流程运行 `mxlicense activate`；加购或更新 `tactile` 权限后运行 `uv run mxlicense refresh`，再重新创建传感器。

### 验证运行环境

```bash
uv run python -c "import motrixsim_tactile as tactile; print(tactile.is_available())"
```

`is_available()` 只检查运行时 C ABI 和 CUDA 设备等环境条件，不检查授权。输出 `True` 后，继续运行下文的[最小流程](#最小流程)：成功创建 `TactileSensor` 并完成 `step()` 才能验证环境、授权和计算链路。

常见问题：

| 现象                                          | 检查与处理                                                             |
| --------------------------------------------- | ---------------------------------------------------------------------- |
| 找不到匹配的安装包                            | 检查系统是否为 Linux x86_64，Python 版本是否在 3.10 – 3.13 之间        |
| `is_available()` 返回 `False`                 | 打印 `tactile.unavailable_reason()` 查看原因，例如没有可见的 CUDA 设备 |
| `import motrixsim_tactile` 抛出 `ImportError` | 在安装依赖的项目目录中运行，或按错误信息重新执行安装命令               |
| 创建时抛出 `PermissionError`                  | 运行 `uv run mxlicense status`；确认授权包含 `tactile` 且覆盖当前版本。授权更新后运行 `uv run mxlicense refresh` |
| 创建或 `step()` 时抛出 `RuntimeError`         | 授权服务暂时不可达或联网复查未完成。恢复网络后重试；`step()` 会在后续授权复查成功后恢复 |
| 创建或 `step()` 时抛出 `OSError`              | 检查本地授权存储的读写权限，再按异常信息重试                           |

`tactile.build_info()` 返回包、运行时和 CUDA 的版本信息，可以随训练记录一起保存，便于复现。

## 配置场景

触觉传感器对场景有两条要求。`SceneInputs` 创建时检查这两条，不满足时抛出 `ValueError` 并给出原因。

**1. 凝胶是一个 box 几何体，`+z` 面朝向物体。** box 的局部坐标系就是触觉坐标系：x 轴对应触觉图像的列，y 轴对应行，`+z` 面是未变形的凝胶表面。box 的 `size` 是半尺寸，创建传感器时按它换算：

-   感知区域 `sensor_size_m` = (2 × `size[0]`, 2 × `size[1]`)；
-   厚度 `gel_box_thickness_m` = 2 × `size[2]`。

厚度决定凝胶表面的位置；凝胶的弹性响应来自传感器内置的标定数据。

**2. 凝胶与物体之间有一个接触传感器**，各属性取以下值：

| 属性       | 取值                                           | 说明                                     |
| ---------- | ---------------------------------------------- | ---------------------------------------- |
| **geom1**  | 凝胶 geom 名称                                 | 凝胶在前，接触法向从凝胶指向物体         |
| **geom2**  | 物体 geom 名称                                 | 与凝胶接触的物体                         |
| **data**   | `"found force torque dist pos normal tangent"` | 包含全部 7 项，每个接触点 16 个值        |
| **num**    | `4`                                            | 固定为 4                                 |
| **reduce** | `"none"`                                       | 不做约简                                 |

下面的场景把一块 40 × 40 × 4 mm 的凝胶固定在空中，`+z` 面朝上，一个 1 kg 的小球从上方落到凝胶上。将它保存为 `gel_ball.xml`：

```xml
<mujoco model="gel_ball">
  <option timestep="0.002"/>
  <worldbody>
    <!-- 凝胶：40 x 40 x 4 mm 的 box，+z 面朝上 -->
    <geom name="gel" type="box" size="0.02 0.02 0.002" pos="0 0 0.05"/>
    <body name="ball" pos="0 0 0.08">
      <freejoint/>
      <geom name="object" type="sphere" size="0.01" mass="1.0"/>
    </body>
  </worldbody>
  <sensor>
    <contact name="gel_contact" geom1="gel" geom2="object"
             data="found force torque dist pos normal tangent" num="4" reduce="none"/>
  </sensor>
</mujoco>
```

## 基本用法

### 最小流程

在 `gel_ball.xml` 所在目录运行下面的程序。它创建一个传感器，仿真 1 秒，读取最后一步的结果：

```python
import numpy as np
import motrixsim as mx
import motrixsim_tactile as tactile

model = mx.load_model("gel_ball.xml")
data = mx.SceneData(model)

with tactile.TactileSensor(
    1,                                          # 环境数 B
    tactile_timestep_s=model.options.timestep,  # 每个物理步推进一次触觉
    sensor_size_m=(0.04, 0.04),                 # 2 × size[0]，2 × size[1]，米
    gel_box_thickness_m=0.004,                  # 2 × size[2]，米
) as sensor:
    inputs = tactile.SceneInputs(
        model, sensor, gel_geom="gel", object_geom="object", contact_sensor="gel_contact"
    )
    sensor.set_object_primitive(*tactile.primitive_from_geom(inputs.object_geom))

    for _ in range(500):
        mx.step(model, data)
        result = sensor.step(*inputs.read(data))

    disp = result.to_host()
    print("OK:", result.status[0] == tactile.EnvStatus.OK)
    print("shape:", disp.shape)
    print(f"min normal displacement: {np.nanmin(disp[0, 2]):.3f} mm")
```

程序依次完成以下操作：

1. **创建传感器**：一个 `TactileSensor` 对应一对凝胶与物体，感知区域和厚度由凝胶 box 的 `size` 换算得到。
2. **绑定场景**：`SceneInputs` 记录凝胶、物体和接触传感器的名称，并检查场景配置。
3. **注册物体形状**：`primitive_from_geom` 从球或长方体 geom 读出形状和尺寸，传给 `set_object_primitive`。
4. **逐步推进**：每次 `mx.step` 之后，把 `inputs.read(data)` 的结果原样传给 `sensor.step`。
5. **读取结果**：检查状态，再取位移场。`with` 结束时释放传感器。

小球静止在凝胶上后，输出如下：

```text
OK: True
shape: (1, 3, 48, 64)
min normal displacement: -0.365 mm
```

### 返回值与状态码

`result.to_host()` 返回 `numpy.ndarray[float32]`，形状为 `(B, 3, 48, 64)`，单位 mm。其中 3 为通道，48 行沿凝胶 y 轴，64 列沿凝胶 x 轴，网格均匀铺满感知区域：

-   通道 0：沿凝胶 x 轴的切向位移；
-   通道 1：沿凝胶 y 轴的切向位移；
-   通道 2：法向位移，压入凝胶为负值。

`result.status` 给出每个环境的状态，形状为 `[B]`，可以直接与 `tactile.EnvStatus` 比较：

| 状态                                                       | 处理方式                                                                                 |
| ---------------------------------------------------------- | ---------------------------------------------------------------------------------------- |
| `OK`、`NO_CONTACT`                                         | 结果有效。`NO_CONTACT` 表示接触没有覆盖任何网格节点，例如接触区小于网格节点间距          |
| `PATCH_TOO_LARGE`、`INVALID_INPUT`、`NUMERICAL_FAILURE`    | 该环境本步无效：位移为 NaN，历史已被重置。结束这个回合，并丢弃这一步的数据               |
| `BATCH_ERROR`                                              | 整批失败，`step()` 同时抛出 `StepError`。调用 `sensor.recover_all()` 恢复后再继续        |

`result.valid` 标出每个环境的结果是否有效，`result.all_valid` 表示全部有效。

### 在 GPU 上使用结果

结果保存在 GPU 上。把位移场作为策略网络的观测时，用 DLPack 直接交给 PyTorch：

```python
import torch

obs = torch.from_dlpack(result.displacement).clone()  # [B, 3, 48, 64]，cuda
```

`result.displacement` 是传感器内部缓冲区的视图，下一次 `step()` 会覆盖它。需在默认 CUDA 流上调用 `from_dlpack`；若导入后在其他流上读取，需在下一次 `step()` 之前完成同步，或先 `.clone()`。

### 多环境与回合重置

传感器的环境数与 `SceneData` 的环境数相同：

```python
data = mx.SceneData(model, batch=(B,))
sensor = tactile.TactileSensor(B, tactile_timestep_s=model.options.timestep, ...)
```

重置部分环境时，用 `sensor.reset(env_ids)` 清除这些环境的切向历史，`env_ids` 为环境序号数组；不传参数时重置全部环境。

### 常用接口

`TactileSensor` 的参数：

| 参数                    | 类型           | 默认值     | 说明                                                                            |
| ----------------------- | -------------- | ---------- | ------------------------------------------------------------------------------- |
| **batch**               | int            | -          | 环境数 B                                                                        |
| **tactile_timestep_s**  | float          | 必填       | 两次触觉步之间的时间，秒；每个物理步推进一次时取物理步长                        |
| **device**              | int            | 0          | CUDA 设备序号                                                                   |
| **sensor_size_m**       | (float, float) | 60 × 60 mm | 凝胶感知区域（宽, 高），米，以凝胶表面中心为原点                                |
| **large_contact**       | bool           | True       | 接触范围超过求解区域时，在拉伸的网格上求解；为 `False` 时返回 `PATCH_TOO_LARGE` |
| **gel_box_thickness_m** | float          | 4 mm       | 场景中凝胶 box 的厚度，米                                                       |

其他方法：

| 方法                                                     | 说明                                                                                                 |
| -------------------------------------------------------- | ---------------------------------------------------------------------------------------------------- |
| `set_object_mesh(vertices_m, triangles, backend="mesh")` | 注册封闭、朝向一致、无自交的三角网格，用于球和长方体以外的形状；`backend="sdf"` 速度更快，为体素近似 |
| `set_tactile_timestep(timestep_s)`                       | 推进间隔变化时，修改两次触觉步之间的时间                                                             |
| `recover_all()`                                          | 整批失败后恢复，重置所有环境                                                                         |

## 运行抓取示例

示例 [`gripper_tactile_grasp.py`](../../../../../examples/sensors/gripper_tactile_grasp.py) 把触觉传感器用在一个完整的抓取任务中：UR5e 机械臂配 Robotiq 2F-85 夹爪，两侧指腹各装一块 37.5 × 22 × 2 mm 的凝胶，夹取 5 cm 小球，依次举起、保持、放下和松开。

按 {ref}`路径二：在仓库中运行示例 <tactile-install-from-repository>` 安装后，在仓库根目录执行：

```bash
uv run python examples/sensors/gripper_tactile_grasp.py                  # 小球
uv run python examples/sensors/gripper_tactile_grasp.py --object block   # 7 cm 方块
uv run python examples/sensors/gripper_tactile_grasp.py --headless       # 不开窗口，结束后打印汇总
```

```{figure} /_static/images/examples/thumbs/gripper_tactile_grasp.jpg
:alt: UR5e 夹住小球，右侧显示两个指腹的法向力曲线和凝胶位移图

保持阶段（t = 6.92 s）的窗口：左侧 UR5e 用 2F-85 夹住小球；右上为两个指腹的法向力随时间的变化，夹紧后稳定在约 20 N；右下为左右两块凝胶的法向位移（颜色，接触中心最深）和切向位移（箭头，放大 60 倍）。
```

示例在最小流程的基础上做了两处调整，使单环境带窗口运行时保持实时：

-   **降低触觉频率**：物理以 250 Hz 推进，触觉每 `TACTILE_STEPS = 10` 个物理步推进一次，即 25 Hz。`tactile_timestep_s` 相应取两次触觉步之间的时间 `DT * TACTILE_STEPS`。
-   **并行求解两个指腹**：每个指腹一个传感器，各用一个线程调用 `step()`。`step()` 等待 GPU 时释放 Python 的全局解释器锁，两个指腹的求解与物理推进同时进行，结果在下一个触觉步取回。

下面的代码整理自示例的 `run()` 和 `_episode()`，省略了夹爪控制和数据记录；`DT`、`SENSOR_SIZE`、`GEL_THICKNESS` 和 `target` 是示例中定义的物理步长、凝胶尺寸和物体描述：

```python
from concurrent.futures import ThreadPoolExecutor

PADS = ("left", "right")

# 每个指腹一个传感器，批量为 1；凝胶感知区域 37.5 × 22 mm，厚 2 mm
sensors = {
    side: tactile.TactileSensor(
        1, tactile_timestep_s=DT * TACTILE_STEPS, sensor_size_m=SENSOR_SIZE, gel_box_thickness_m=GEL_THICKNESS
    )
    for side in PADS
}
inputs = {
    side: tactile.SceneInputs(
        model, sensors[side], gel_geom=f"{side}_gel", object_geom="object", contact_sensor=f"{side}_gel_contact"
    )
    for side in PADS
}
for sensor in sensors.values():
    sensor.set_object_primitive(target.kind, target.size)

def solve(sensor, arrays):
    result = sensor.step(*arrays)
    return int(result.status[0]), result.to_host()[0]  # 状态，位移 [3, 48, 64]，mm

pool = ThreadPoolExecutor(len(PADS))

# 每个触觉步：读取当前接触，在后台求解
arrays = {side: inputs[side].read(data) for side in PADS}
pending = {side: pool.submit(solve, sensors[side], arrays[side]) for side in PADS}

# 下一个触觉步：取回结果
results = {side: pending[side].result() for side in PADS}
```

两块凝胶和对应的接触传感器定义在 [`ur5e_2f85.xml`](../../../../../examples/assets/gripper_tactile_grasp/ur5e_2f85.xml) 中，名称分别为 `left_gel`、`right_gel` 和 `left_gel_contact`、`right_gel_contact`。窗口中的指腹法向力由接触传感器输出中各接触点的法向分量求和得到（示例中的 `pad_force`）。

`--headless` 运行结束后，汇总中的结果应接近下表：

| 物体 | 保持阶段每个指腹的法向力 | 最大法向位移 | 保持阶段的状态 |
| ---- | ------------------------ | ------------ | -------------- |
| 小球 | 约 19.6 N                | 约 −0.70 mm  | 全部为 `OK`    |
| 方块 | 约 20.2 N                | 约 −0.42 mm  | 全部为 `OK`    |

夹爪闭合和松开的过程中会出现 `NO_CONTACT`，此时接触区还没有覆盖网格节点。

## 运行盲文示例

示例 [`braille_tactile_reading.py`](../../../../../examples/sensors/braille_tactile_reading.py) 用触觉传感器感知细小的表面纹理：指尖上一块 16 × 12 × 2 mm 的凝胶以 1 N 的力按在盲文书上，沿标题 “Evolution Beyond Physics” 滑动，读出这一行文字。

```{figure} /_static/images/examples/thumbs/braille_tactile_reading.jpg
:alt: 指尖的凝胶按在盲文书上，右侧显示凝胶位移图和已读出的文字

左侧为盲文书和指尖；右上为凝胶当前的法向位移（颜色）和切向位移（箭头，放大 150 倍），每个亮点对应一个压入凝胶的盲文凸点；右下把滑过的法向位移拼成整行点阵，并显示读出的文字。
```

安装方式与抓取示例相同。在仓库根目录执行：

```bash
uv run python examples/sensors/braille_tactile_reading.py                          # 读标题
uv run python examples/sensors/braille_tactile_reading.py --text "Hello" "World"   # 换成其他文字，1 至 3 行
uv run python examples/sensors/braille_tactile_reading.py --headless               # 不开窗口，结束后打印汇总
```

盲文凸点直径 1.5 mm、高 0.5 mm，形状无法用球或长方体表示，因此用 `set_object_mesh` 注册三角网格：

```python
with tactile.TactileSensor(
    1,
    tactile_timestep_s=DT * TACTILE_STEPS,
    sensor_size_m=(GEL[0] / 1e3, GEL[1] / 1e3),
    gel_box_thickness_m=GEL[2] / 1e3,
) as sensor:
    inputs = tactile.SceneInputs(model, sensor, gel_geom="gel", object_geom="page", contact_sensor="gel_contact")
    sensor.set_object_mesh(*page_mesh(a.text))
```

处理带细小纹理的物体时，注意以下三点：

-   **网格坐标**：顶点以米为单位，位于物体 geom 的局部坐标系。示例的 `page_mesh()` 按盲文点位生成一块带凸点的封闭网格。
-   **凝胶尺寸决定分辨率**：48 × 64 的网格铺满感知区域。16 × 12 mm 的凝胶节点间距约 0.25 mm，每个凸点覆盖多个节点；凝胶越大，节点越稀，细小的凸点会漏检。
-   **物理形状与触觉形状分别设置**：示例的物理接触使用一块与凸点顶部等高的平板 `page`，触觉使用上面的网格。平板承受指尖的压力，网格决定凝胶上的位移分布。

示例按标准盲文的点位逐格检查拼出的点阵：某个点位的压入深度超过阈值时，判定该处有凸点，再查表得到字母。`--headless` 运行结束后，汇总中的 `read` 应与输入文字一致：

```text
'read': ['Evolution Beyond Physics']
```

## 限制与注意事项

1. **位移的绝对尺度尚未标定**：默认标定下的位移适合做相对比较，例如比较不同接触或不同时刻；其绝对数值可能与真实凝胶不同。
2. **单向耦合**：触觉结果只作为观测输出，物体的受力和滑动由 MotrixSim 的接触模型计算。
3. **感知区域尺寸**：默认标定对应 60 × 60 mm 的凝胶。其他尺寸在横向拉伸标定数据，精度随尺寸变化；`backend="sdf"` 的网格物体仅支持 60 × 60 mm 凝胶。
4. **接口可能调整**：`motrixsim-tactile` 目前处于 Beta 阶段，后续版本中接口可能变化。
