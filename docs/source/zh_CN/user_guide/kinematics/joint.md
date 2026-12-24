# 🔩 关节

{bdg-success-line}`CPU 完全支持` {bdg-warning-line}`GPU 部分支持`

关节用来定义它所在的刚体 ([Body](body.md)) 与父刚体之间的运动自由度。每个刚体可以定义多个关节，组合多种自由度。如果一个刚体没有定义关节，该刚体与父刚体刚性连接。世界刚体 (world body) 中不能定义关节。关节的状态数据（位置、速度）保存在 [SceneData](../main_function/scene_data.md) 中，由于关节定义的自由度不同，状态数据的长度也有所不同。

## 关节类型

```{list-table}
   :header-rows: 1
   :widths: 16 18 14 10 42

   * - 类型
     - 自由度
     - 旋转表示
     - 限制
     - 说明
   * - 滑动关节（Slide）
     - 1 位移
     - 无
     - 可配置
     - 由关节位置和滑动方向定义。
   * - 铰链关节（Hinge）
     - 1 旋转
     - 角度
     - 可配置
     - 绕指定旋转轴旋转，旋转通过指定位置，是默认的关节类型。
   * - 球形关节（Ball）
     - 3 旋转
     - 四元数
     - 可配置
     - 绕指定点旋转，可与滑动关节组合，不可与球形、铰链或螺旋关节同时定义。
   * - 螺旋关节（Screw）
     - 1 耦合（旋转 + 轴向平移）
     - 角度（rad）
     - 可配置
     - 绕指定轴旋转并沿同一轴线刚性耦合平移（$s = h \cdot q$），支持轴向载荷相关螺纹自锁摩擦；可与滑动关节组合，不可与球形关节同时定义；仅 CPU 支持。
```

与 Mujoco 不同，mjcf 文件中的`<freejoint>`元素在 MotrixSim 中会解析为[FloatingBase](floating_base.md)。

(screw-joint)=
### 螺旋关节（Screw Joint）

螺旋关节将绕轴旋转与沿轴平移刚性耦合（$s = h \cdot q$，其中 $h$ 为 MJCF 的 `pitch`，单位 m/rad，每转一圈的导程为 $2\pi h$），并支持随轴向载荷变化的螺纹自锁摩擦。配置 `screwthreadfriction`（$\mu$）、`screwthreadradius`（$r$）和 `screwthreadangle`（半牙型角 $\alpha$，默认 $30^\circ$）后，当等效摩擦系数 $\mu' = \mu / \cos\alpha$ 大于螺纹升角正切 $\tan\psi = |h| / r$ 时，撤去驱动力矩后关节可在轴向载荷下保持自锁；当 $\mu' < \tan\psi$ 时，轴向载荷会驱动关节反向旋转（反驱）。属性定义见 {ref}`MotrixSim MJCF 参考 · joint <worldbody-joint-pitch>`。

```{video} /_static/videos/screw_joint.mp4
:caption: 三螺丝自锁与反驱对比（Gravity Self-Lock Compare，1x 原速，仿真时长 8.252 s）。前 4 s 驱动三组机构下行并刹停，工位 B 两颗螺母在相同角速度下的轴向进给比为 1:8；t = 5.0 s 撤去螺栓力矩（Bolt off）后，A 螺栓（M24×3，LOCK）稳停在 -9.85 mm，保持 0.550 mm 垫片压缩与 7.70 N 夹紧力；t = 6.0 s 撤去螺母力矩（Nuts off）后，B 细牙钢螺母（M20×1.5，LOCK）在 -3.67 mm 保持静止，B 四头黄铜螺母（导程 +12 mm/rev，FREE）在重力作用下反驱旋转下落，于 t = 8.252 s 到达 -50.00 mm。
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

在仓库根目录运行交互台架示例 [`examples/physics/screw_joint.py`](../../../../examples/physics/screw_joint.py)，可切换自动对比、手动施矩、目标圈数与轴向推力测试，并开关螺纹摩擦对比自锁效果：

```bash
uv run python examples/physics/screw_joint.py
```

## 配置示例

关节通过 MJCF 文件进行配置，可参考 [`examples/assets/joint.xml`](../../../../examples/assets/joint.xml)

[MJCF 关节相关标签说明](https://mujoco.readthedocs.io/en/stable/XMLreference.html#body-joint) · {ref}`MotrixSim MJCF 参考 · joint <worldbody-joint>`

## API 使用示例

在 MotrixSim 中加载 MJCF 文件创建场景和数据

```{literalinclude} ../../../../examples/physics/joint.py
:language: python
:dedent:
:start-after: "# tag::init[]"
:end-before:  "# end::init[]"
```

获取场景中的所有关节

```{literalinclude} ../../../../examples/physics/joint.py
:language: python
:dedent:
:start-after: "# tag::access_all[]"
:end-before:  "# end::access_all[]"
```

通过关节名称获取关节索引和访问

```{literalinclude} ../../../../examples/physics/joint.py
:language: python
:dedent:
:start-after: "# tag::joint_index[]"
:end-before:  "# end::joint_index[]"
```

获取关节对应自由度的值和速度

```{literalinclude} ../../../../examples/physics/joint.py
:language: python
:dedent:
:start-after: "# tag::joint_dof_pos_vel[]"
:end-before:  "# end::joint_dof_pos_vel[]"
```

获取关节的限制

```{literalinclude} ../../../../examples/physics/joint.py
:language: python
:dedent:
:start-after: "# tag::joint_limits[]"
:end-before:  "# end::joint_limits[]"
```

配置关节的位置和速度

```{literalinclude} ../../../../examples/physics/joint.py
:language: python
:dedent:
:start-after: "# tag::set_pos_vel[]"
:end-before:  "# end::set_pos_vel[]"
```

完整代码见 [joint.py](../../../../examples/physics/joint.py)

## GPU 版本差异

| 关节类型 | CPU | GPU | 说明 |
| --- | :-: | :-: | --- |
| 滑动关节（Slide） | ✅ | ✅ | 1 自由度平移 |
| 铰链关节（Hinge） | ✅ | ✅ | 1 自由度旋转 |
| 球形关节（Ball） | ✅ | ✅ | 3 自由度旋转（四元数表示） |
| 螺旋关节（Screw） | ✅ | ❌ | 耦合旋转-平移及螺纹自锁摩擦当前仅 CPU 支持 |

## API Reference

更多与 Joint 相关的 API，请参考 [`Joint API`]

[`Joint API`]: motrixsim.Joint
