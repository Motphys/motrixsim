# 📏 连杆

{bdg-success-line}`CPU 完全支持` {bdg-success-line}`GPU 完全支持`

我们将多体系统中的刚性构件称为连杆（Link）。在 MotrixSim 中，连杆是一个重要的概念，它代表了多体系统中的每个刚性部分。每个连杆都可以有不同的属性和行为，并通过 Joint（关节）连接到其他连杆。

![link](/_static/images/link.png)

## MJCF 映射

当您使用 MJCF 来描述多体系统时，MotrixSim 会将所有的 `<body>` 元素映射为 `Link` 对象。

关于 MotrixSim 目前对 MJCF 中 `<body>` 标签属性的支持情况，您可以参考 [MJCF 支持情况](../getting_started/mjcf_reference.md)。

```{note}
MJCF 中的`<worldbody>`不会被视作一个 Link 对象。
```

## 主要接口

在 CPU 上，默认步进后读取的连杆位姿和速度对应最后一步的步首。需要步末值时，见{ref}`仿真步进与观测时序 <step-observation-timing>`。

在 MotrixSim 中，您可以通过以下方式访问 Link 对象：

-   [`model.num_links`]: 获取当前世界中的 Link 数量。
-   [`model.links`]: 获取当前世界中的所有 Link 对象。
-   [`model.get_link(key)`]: 根据名称或索引获取特定的 Link 对象。

当您获取到一个 Link 对象后，可以通过系列的属性和方法来操作它，更细的 API 请参考 [`Link API`]。

要给连杆施加一次扰动或持续推力，见[外力与力矩](../main_function/external_force.md)。

## 例子

您可以通过

```bash
uv run examples/physics/link.py
```

来运行一个简单的关于 link api 调用的例子。场景是一个悬挂在立柱上的三级摆链,每帧通过 gizmo 叠加显示各连杆的坐标系、质心和速度。

在 MotrixSim 中加载 MJCF 文件创建场景和数据

```{literalinclude} ../../../../examples/physics/link.py
:language: python
:dedent:
:start-after: "# tag::link_struct[]"
:end-before:  "# end::link_struct[]"
```

查询连杆的位姿、旋转和速度

```{literalinclude} ../../../../examples/physics/link.py
:language: python
:dedent:
:start-after: "# tag::link_query[]"
:end-before:  "# end::link_query[]"
```

对连杆施加外力

```{literalinclude} ../../../../examples/physics/link.py
:language: python
:dedent:
:start-after: "# tag::link_force[]"
:end-before:  "# end::link_force[]"
```

源码可以参考 [`examples/physics/link.py`](../../../../examples/physics/link.py)。

## API Reference

更多与 Link 相关的 API，请参考 [`Link API`]

[`model.num_links`]: motrixsim.SceneModel.num_links
[`model.links`]: motrixsim.SceneModel.links
[`model.get_link(key)`]: motrixsim.SceneModel.get_link
[`Link API`]: motrixsim.Link
