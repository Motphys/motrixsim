# 🎮 交互式查看器

{bdg-success-line}`CPU 完全支持` {bdg-danger-line}`GPU 不支持`

## 概述

交互式查看器用于打开模型、检查结构、调整关节和执行器，以及播放物理仿真。使用 `mxview` 命令或 [`viewer.launch()`] 启动后，查看器会管理物理步进、渲染和界面交互。

```{important}
交互式查看器是阻塞的。调用 `viewer.launch()` 后，你的 Python 代码不会继续执行，直到查看器窗口关闭。如果需要在窗口打开期间继续执行 Python 代码，例如运行控制算法或其他并发任务，请使用 [`RenderApp`](motrixsim.render.RenderApp)，并在 Python 中管理物理步进和渲染同步。
```

如果需要在 Python 中逐步执行控制算法、处理自定义 UI 回调或同时渲染多个仿真实例，请使用 [RenderApp](render.md)。

```{figure} /_static/images/managed_viewer/overview.webp
:alt: 查看器的中央视口、底部 Files 和右侧场景对象与属性面板
:width: 100%

查看器的主要区域：三维视口、文件浏览器和对象检查面板。可用文件来源会随运行方式变化；桌面查看器可以浏览本地目录。
```

## 使用场景

交互式查看器适合测试和调试模型、教学演示，以及模型原型开发。使用内建面板即可播放仿真、检查对象和调整参数，适合不需要自行管理运行循环的交互式工具。

### 主要特性

- 自动管理物理步进和渲染同步。
- 提供播放、暂停、单步、重置和速度控制。
- 支持空参数、仅模型、模型和初始数据三种调用方式。
- 支持拖入模型文件，也可以从文件面板加载模型。
- 使用默认面板布局，或通过 `blueprint` 组合内建面板。

## 命令行接口

安装 `motrixsim` 后，在项目环境中运行：

```bash
uv run mxview examples/assets/boston_dynamics_spot/scene_arm.xml
```

也可以不指定文件，打开空查看器后拖入模型，或从 `Files` 面板中选择文件。

```bash
# 打开空查看器
uv run mxview

# 加载模型后立即播放
uv run mxview examples/assets/boston_dynamics_spot/scene_arm.xml --play

# 预览独立的 OBJ / STL 网格
uv run mxview path/to/part.stl
```

### CLI 参数

| 参数 | 用途 |
| --- | --- |
| `model` | 可选的位置参数，指定模型或独立 OBJ / STL 网格的路径 |
| `--play` | 加载后立即运行仿真；省略时从编辑状态开始 |

独立网格会被包装为用于显示的最小场景，适合检查网格外观。`mxview` 会加载文件、创建初始场景数据，再启动交互式查看器。激活项目虚拟环境后，也可以直接运行 `mxview`。

Python 接口支持传入模型和初始状态。

## 使用模式

### 1. 空会话

```python
import motrixsim as mx

mx.viewer.launch()
```

不传入模型时，打开空查看器。可以在窗口中选择文件或拖入模型资源；此时传入的 `data` 不会被使用。

### 2. 仅模型

```python
import motrixsim as mx

model = mx.load_model("examples/assets/boston_dynamics_spot/scene_arm.xml")
mx.viewer.launch(model)
```

查看器会为模型创建内部仿真数据。需要启动后立即播放时，传入 `play=True`：

```python
mx.viewer.launch(model, play=True)
```

### 3. 模型和数据

```python
import motrixsim as mx

model = mx.load_model("examples/assets/boston_dynamics_spot/scene_arm.xml")
data = mx.SceneData(model)

# 在打开窗口前，先执行一些物理步。
for _ in range(20):
    mx.step(model, data)

mx.viewer.launch(model, data)
```

查看器使用 `data` 中的状态创建内部副本，再管理自己的仿真循环。需要从 Python 持续读取或更新同一份数据时，请使用 {ref}`RenderApp 的同步循环 <render-sync>`。

传入初始数据适合设置位置、速度或控制输入，也适合从预先计算的仿真状态开始查看。

### 预仿真示例

上面的循环在打开查看器前执行 20 个物理步。可以用这种方式预计算派生量，或让初始接触状态先演化一段时间。20 步不保证模型已经达到平衡，需要根据模型检查状态。

## 完整示例

下面的示例加载带机械臂的 Spot 模型，创建 `SceneData`，执行 20 个物理步，再调用 `viewer.launch(model, data)`：

```{literalinclude} ../../../../examples/viewer/interactive_viewer.py
:language: python
:start-at: import motrixsim as mx
```

## 内置控件

下图展示桌面查看器的默认布局。在图下方选择要执行的操作。

```{figure} /_static/images/managed_viewer/viewer-window.webp
:alt: A 顶部菜单，B 左侧工具栏，C 中央视口，D 右上对象列表，E 右下属性与选项，F 底部文件与日志
:width: 100%
```

| 图中位置 | 操作 |
| --- | --- |
| A 顶部菜单栏 | [打开场景和管理面板](#menu)、[切换主题和设置背景](#preferences) |
| B 左侧工具栏 | [控制仿真播放](#simulation-toolbar) |
| C 中央视口 | [调整视角和显示设置](#viewport-settings) |
| D 右上方 | [在场景树中查找对象](#scene-hierarchy)、[查看运行数据](#inspector)、[收藏和分组管理对象](#favorites) |
| E 右下方 | [查看和搜索对象属性](#properties)、[调整场景选项](#options) |
| F 底部 | [查找和加载模型文件](#files)、[筛选和搜索日志](#log) |

点击标签页可切换面板。若找不到目标标签，请参阅[查看和关闭标签页](#tab-overflow)。

(area-a)=
(menu)=
### 打开场景和管理面板

在窗口左上角打开 **File**、**View** 或 **Help** 菜单。右上角的太阳或月亮按钮可切换明暗主题。

```{figure} /_static/images/managed_viewer/viewer-menu.webp
:alt: File、View、Help 的可用命令和切换明暗主题的太阳与月亮按钮
:width: 100%
```

1. **File**　选择 **Open…**。在 **Open Scene** 对话框中选择模型文件。要调整物理、渲染或光照参数，选择 **Preferences**。
2. **View**　选择 **Panel → Viewport** 添加视口。已打开的面板旁有勾号。要重新打开场景树，选择 **Panel → Scene Hierarchy**。
3. **Help**　选择 **Reset Layout** 恢复默认布局。**Native UI Gallery** 展示原生控件。**Editor Style** 用于预览和调整界面样式。**Documentation** 打开在线指南。
4. **主题切换**　点击太阳按钮切换到浅色主题。点击月亮按钮切回深色主题。

(tab-overflow)=
#### 查看和关闭标签页

标签栏放不下所有标签时，将鼠标悬停在标签栏上，向下滚动滚轮查看后面的标签，向上滚动查看前面的标签。也可以点击标签栏两端的箭头，或拖动分隔线加宽面板。点击目标标签即可切换面板。

```{figure} /_static/images/managed_viewer/tabs.webp
:alt: 标签栏中可见 Files 和 Log，两端显示左右滚动箭头
:width: 614px
```

要关闭未选中的标签页，将鼠标悬停在该标签上，点击右侧出现的 **×**。例如，选中 **Files** 时，可以直接关闭 **Log**，无需先切换到 **Log**。

```{figure} /_static/images/managed_viewer/tab-close.webp
:alt: Files 处于选中状态，鼠标悬停在 Log 上，Log 右侧显示关闭按钮
:width: 614px
```

(preferences)=
### 切换主题和设置背景

要更改界面配色或三维背景，打开 **File → Preferences**，选择 **Appearance**。

```{figure} /_static/images/managed_viewer/viewer-appearance.webp
:alt: Preferences 中的 Appearance、主题选择、三维背景和场景设置入口
:width: 884px
```

1. **Appearance**　设置界面主题和三维背景。
2. **主题下拉框**　从七套预设中选择主题。
3. **3D background**　开启 **Override** 并选色，让三维背景保持固定颜色。关闭后背景重新跟随主题。
4. **场景设置**　在左侧切换 **Physics**、**Rendering** 和 **Lighting**，集中调整物理、渲染和光照参数。

桌面和独立 Web 查看器都提供 **Physics**。Web 版的 **Rendering** 不提供桌面版的环境光遮蔽（**Ambient Occlusion**）和全局光照（**Global Illumination**）设置。

窗口化的 [RenderApp](render.md) 默认提供 **File → Preferences**，其中包含 **Appearance**、**Rendering** 和 **Lighting**。在布局中加入 `ui.Options()` 可停靠显示 **Rendering** 和 **Lighting**。这两个入口都没有 **Physics**。

(area-b)=
(simulation-toolbar)=
### 控制仿真播放

左侧工具栏控制仿真播放。下图从左到右依次为编辑、播放和暂停状态。相同编号表示同一项操作。

```{figure} /_static/images/managed_viewer/viewer-toolbar.webp
:alt: 编辑、播放和暂停时的工具栏，停止按钮仅在播放和暂停时显示
:width: 435px
```

1. **播放与暂停**（`Space`）　点击三角形开始或继续仿真。播放时，点击双竖线暂停。
2. **单步**（`F10`）　向前执行一帧后保持暂停。连续点击可逐帧查看运动。
3. **停止**　播放或暂停时，点击方形按钮重置仿真并返回编辑状态。
4. **重置**（`Ctrl+E`）　将仿真恢复到初始状态。
5. **重载**（`Ctrl+R`）　重新读取模型文件和相关资源。在外部修改并保存模型后，点击此按钮查看更新。

快捷键作用于当前接收输入的视口或面板。如果光标还在搜索框或其他可编辑字段中，先点击目标视口或面板。

(area-c)=
(viewport-settings)=
### 调整视角和显示设置

视口左上角的齿轮用来调整观察方式。下图使用系统相机，切换相机后可用的菜单项会变化。

```{figure} /_static/images/managed_viewer/viewer-viewport.webp
:alt: 视口齿轮菜单和相机选择器，显示统计信息、显示模式、相机、可见性和调试选项
:width: 650px
```

1. **齿轮**　打开或关闭 **Viewport Settings**。
2. **相机选择器**　切换当前视口使用的相机。
3. **Statistics**　显示或隐藏当前视口的统计信息。
4. **Display Mode 和 Camera Settings**　切换系统相机的显示模式，调整相机参数。
5. **Visibility 和 Gizmos**　调整可见距离和辅助标记。
6. **Debug View**　在交互式查看器中查看仿真调试信息。

相机操作：

- 鼠标左键拖动：围绕焦点旋转。
- 鼠标右键拖动：平移视角。
- 滚轮：缩放。
- 启用物理拖拽时，按住 `Ctrl` 并用鼠标左键拖动物体。

(area-d)=
(scene-hierarchy)=
### 在场景树中查找对象

在 **Scene Hierarchy** 中展开 `body → fl_hip`，可以看到关节 `fl_hx` 和几何体 `geometry-4`。点击对象名称可查看属性。

```{figure} /_static/images/managed_viewer/viewer-hierarchy.webp
:alt: 场景树中，⑥ 指向 geometry-3 的眼睛按钮，⑦ 指向 fl_hx 关节已点亮的星标
:width: 744px
```

1. **搜索框**　输入名称、完整路径或路径片段。即使列表只显示路径的最后一段（叶节点名），也可以搜索上级目录名。点击 **×** 清空关键词。
2. **按选择筛选**　先在视口选中物体，再点击靶心，只保留选中对象及其上级。再点一次取消。
3. **类型筛选**　点击漏斗，在 `Object type` 中勾选一种或多种类型。例如，勾选 `Geometry` 可查找几何体。点击 `Reset filters` 清除类型限制。
4. **层级设置**　点击齿轮。勾选 `Show Full Name` 显示完整路径，`Type column` 控制类型列。`Low Level` 切换到物理引擎的连杆、关节和碰撞体层级，此时无法切换完整名称。
5. **对象树**　展开 `Body Tree`，点击对象行查看属性。默认视图保留物理父子关系，在同一连杆下按路径组织几何体和资源。没有碰撞体的纯视觉几何体也可以选中。
6. **可见性**　点击 `geometry-3` 所在行的眼睛图标，显示或隐藏该几何体。
7. **收藏**　点击关节 `fl_hx` 所在行的星标，在 `Pin to groups` 中勾选分组，再点击 **Done**。图中的蓝底实心星标表示该关节已收藏。再次点击星标可调整分组，或前往 [Favorites 面板](#favorites) 查看收藏。

(inspector)=
### 查看运行数据

打开 **Inspector**，按名称或类型查找关节、执行器和传感器。
点击对象名称左侧的星标，在 `Pin to groups` 中选择分组并点击 **Done**，即可在 **Favorites** 中[查看和管理收藏](#favorites)。

#### 搜索并定位运行数据

```{figure} /_static/images/managed_viewer/viewer-search.webp
:alt: 搜索 LF 后，Joint 和 Actuator 各有三项结果，名称中的 LF 以金色高亮
:width: 744px
```

1. 在 **Search Inspector** 中输入 `LF`，列表随输入更新。
2. 展开 **Joint**。图中三个关节名称里的 `LF` 都以金色高亮。点击 `LF_HAA`，在 **Properties** 查看该关节。
3. **Actuator** 也会显示匹配项。继续输入 `HAA`，用空格分隔成 `LF HAA`，只保留同时匹配两个关键词的条目。
4. 点击搜索框右侧的 **×** 清空关键词。已启用的类别和选择筛选仍然生效。

#### 按类别和类型筛选

在 **Inspector** 中按类别查看运行数据。例如，要观察旋转关节的角度，可以同时使用对象类别和具体类型两个条件。

```{figure} /_static/images/managed_viewer/viewer-inspector.webp
:alt: Inspector 的 Filter entries 菜单展开，显示 Object kind 和 Type 两组筛选条件
:width: 744px
```

1. **搜索框**　按名称、路径或类型搜索。用空格分隔多个关键词时，结果须同时匹配所有关键词。
2. **按选择筛选**　点击靶心，只查看与当前选中对象相关的运行数据。切换选择后，列表随之更新。
3. **筛选菜单**　点击漏斗打开 `Filter entries`。
4. **Object kind**　选择关节、执行器、传感器或肌腱。这里勾选 `Joint`。
5. **Type**　从模型包含的类型中勾选 `Revolute`，将关节列表缩小到旋转关节。
6. **Reset filters**　清除菜单内的勾选。若仍看不到目标对象，清空搜索框并关闭按选择筛选。
7. **数据行**　读取数值和单位，点击名称查看属性。悬停可查看未截断的叶节点名，右键选择 `Copy original name` 可复制包含路径的原名。

(favorites)=
### 收藏和分组管理对象

在 **Favorites** 中把关节和执行器放在同一组。播放仿真时，可以同时观察关节角度和执行器的控制输入。

#### 将对象加入分组

```{figure} /_static/images/managed_viewer/viewer-pin.webp
:alt: 在 Inspector 中点击关节旁的星标，打开 Pin to groups
:width: 744px
```

1. 在 **Inspector** 中点击对象名称左侧的**星标**，打开 `Pin to groups`。
2. 在 **Search groups** 中查找分组，勾选要加入的组。取消勾选即可从该组移除对象。
3. 要单独管理一组数据，选择 **New group…**，输入组名并勾选新组。
4. 点击 **Done** 保存选择，再切换到 **Favorites**。

#### 查找和管理收藏

```{figure} /_static/images/managed_viewer/viewer-favorites.webp
:alt: Favorites 中的搜索、分组筛选、新建分组和组内数据
:width: 744px
```

1. **搜索框**　输入组名、对象名称或路径，在收藏中查找。
2. **筛选菜单**　点击漏斗，按 `Object kind`、`Type` 或 `Groups` 筛选。
3. **加号**　新建收藏分组。
4. **分组标题**　点击箭头展开或收起分组。数字表示当前匹配的条目数。
5. **分组管理**　点击铅笔重命名，点击垃圾桶删除分组。删除分组会保留场景中的对象。
6. **收藏条目**　点击名称查看属性，右键选择 `Copy original name` 复制原名。点击星标可调整所属分组。

::::{dropdown} Filter favorites · 筛选收藏

点击漏斗。要查找某个分组中的旋转关节，在 **Object kind** 中勾选 **Joint**，在 **Type** 中勾选 **Revolute**，再在 **Groups** 中勾选目标分组。点击 **Reset filters** 清除筛选条件。这里的筛选与 **Inspector** 相互独立。

```{figure} /_static/images/managed_viewer/fav-filter.webp
:alt: Filter favorites · 筛选收藏
:width: 350px
```

::::

::::{dropdown} New group · 新建分组

点击搜索框右侧的 **+**，在 **Group name** 中输入组名，例如 `Front legs`，再点击 **Create**。点击对象旁的星标即可把它加入新组。

```{figure} /_static/images/managed_viewer/fav-new.webp
:alt: New group · 新建分组
:width: 350px
```

::::

::::{dropdown} Rename group · 重命名分组

点击分组标题右侧的铅笔，在输入框中修改组名。点击 **Save** 保存，或点击 **Cancel** 保留原名。

```{figure} /_static/images/managed_viewer/fav-rename.webp
:alt: Rename group · 重命名分组
:width: 350px
```

::::

::::{dropdown} Delete group · 删除分组

点击分组标题右侧的垃圾桶，在确认框中核对组名。点击 **Delete group** 删除分组，场景中的对象会保留。点击 **Cancel** 取消删除。

```{figure} /_static/images/managed_viewer/fav-delete.webp
:alt: Delete group · 删除分组
:width: 350px
```

::::

(area-e)=
(properties)=
### 查看和搜索对象属性

在视口、场景树、**Inspector** 或 **Favorites** 中选择对象，**Properties** 会随之更新。顶部的导航栏和搜索框用于定位对象和字段，下方的属性分组随对象类型变化。点击组名前的箭头可以展开或收起该组。

```{figure} /_static/images/managed_viewer/viewer-properties.webp
:alt: Properties 顶部路径栏中，base 和 mesh_0 之间的箭头可打开子对象列表。下方的 Full 已开启。
:width: 744px
```

1. **导航栏**　点击路径中的 `base` 查看该连杆的属性。点击 `base` 和 `mesh_0` 之间的 **›**，打开 `base` 的子对象列表。选择一个子对象，**Properties** 会显示它的属性。用左侧的后退和前进按钮查看浏览记录。
2. **返回和定位**　查看关联对象时，点击房屋图标返回当前选择，点击靶心在场景树中定位并选中正在查看的对象。
3. **Search properties**　按字段名筛选属性。
4. **Name**　点击 `Full` 在叶节点名和完整路径之间切换，便于区分不同分支下的同名对象。

在场景树中选中 `base → collisions → mesh_0`，向下滚动即可查看**几何体与碰撞体**的形状、碰撞设置和关联对象。

```{figure} /_static/images/managed_viewer/viewer-geometry.webp
:alt: mesh_0 的形状、碰撞掩码、底层碰撞体和所属连杆
:width: 744px
```

1. **Shape**　查看形状类型和尺寸。图中的 `Box` 沿 X 轴的半尺寸为 0.290 m，对应的完整边长为 0.580 m。
2. **Collision**　`Group` 表示所属碰撞组，`Collide With` 表示允许与之碰撞的组。两者都以十六进制掩码显示。
3. **Colliders**　`Count` 是底层碰撞体数量。展开单个碰撞体可查看索引、类型和尺寸。纯视觉几何体的数量为 0。
4. **Relationships**　`Link` 显示该几何体所属的连杆。

要对照几何体和碰撞体的尺寸，可以直接**搜索属性字段**。保持选中 `mesh_0`，在顶部搜索框中输入 `size`。

```{figure} /_static/images/managed_viewer/viewer-field-search.webp
:alt: 搜索 size 后，Shape 和 Colliders 中的 Half Size 字段同时高亮
:width: 744px
```

1. **Search properties**　匹配的字段名中，`Size` 以金色高亮。
2. **Shape** 下的三行是盒形几何体沿各轴的半尺寸。
3. **Colliders** 下也有三个同名字段。对照分组标题，可以区分几何体尺寸和底层碰撞体尺寸。
4. 点击 **×** 恢复全部属性。切换对象后搜索词仍会保留。如果看到 `No matching properties`，点击 `Reset search` 即可清空搜索。

清空搜索后，点击 `Relationships → Link` 中的 `/anymal/base`。同一面板会切换到**连杆属性**，显示位姿、速度、质量和惯性。

```{figure} /_static/images/managed_viewer/viewer-link.webp
:alt: base 连杆的世界坐标、速度、质量、质心和惯性矩阵
:width: 744px
```

1. **World Position 和 World Orientation**　查看世界坐标系中的位置和朝向。朝向以四元数的 x、y、z、w 分量显示。
2. **速度**　查看世界坐标系中的线速度（m/s）和角速度（rad/s）。
3. **Mass 和 CoM**　查看连杆质量（kg）和质心的三个坐标（m）。
4. **Inertia**　按行列下标查看惯性矩阵的九个分量（kg·m²）。

要查看**关节属性**，在 **Inspector** 中选中 `LF_HAA`。可以在这里检查运动范围，暂停仿真后还可以调整关节位置。

```{figure} /_static/images/managed_viewer/viewer-joint.webp
:alt: 旋转关节 LF_HAA 的运动范围、位置、速度、加速度及关联对象
:width: 744px
```

1. **Type 和 Range**　图中的关节为旋转关节（`Revolute`），位置范围约为 −0.72 到 0.49 rad。
2. **Instance**　确认正在检查的是哪个仿真实例。
3. **Position**　在编辑或暂停状态下，可拖动数值条调整旋转关节的角度或滑动关节的位移。播放时该字段只读。
4. **Velocity 和 Acceleration**　查看当前速度和加速度。图中为只读的角速度和角加速度。
5. **Relationships**　查看与关节关联的连杆和执行器。

在关节的 `Relationships` 中点击 `LF_HAA_actuator`，即可查看**执行器属性**，对照控制输入和实际输出力。

```{figure} /_static/images/managed_viewer/viewer-actuator.webp
:alt: 执行器的控制范围、输入值、输出力和目标关节
:width: 744px
```

1. **Type 和 Range**　确认执行器类型和控制输入范围。
2. **Control**　拖动数值条调整控制输入，播放仿真时也可调节。
3. **Output force**　查看实际输出力。未提供执行器力报告时显示 `Unavailable`，此时无法从该字段判断输出力是否为零。
4. **Target**　点击目标名称，返回该执行器驱动的关节。

(options)=
### 调整场景选项

在默认布局中，点击 **Properties** 旁的 **Options** 标签即可边观察场景边调参。这里的同名参数与 **File → Preferences** 同步。图中打开的是 **Rendering**。

```{figure} /_static/images/managed_viewer/viewer-options.webp
:alt: Options 的三个标签页和 Rendering 下的几何体分组、透明度状态与深度设置
:width: 744px
```

1. **Physics**　展开 `Dynamics` 调整重力或启停执行器。模型带有关键帧时，可从 `Keyframes` 加载预设状态。
2. **Rendering**　切换到渲染选项，检查几何体可见性、透明度和深度显示。
3. **Lighting**　调整环境光颜色、环境光强度和头灯强度。
4. **Geometry Groups**　点击组号切换整组几何体的可见性。图中第 0、1、2 组可见，第 3 组已隐藏。
5. **Transparency**　查看顺序无关透明度（OIT）的开关状态。这里的值为只读。
6. **Depth**　用 `Max Depth` 设置深度显示上限，用 `Depth Scale` 调整深度颜色映射的比例。

(area-f)=
(files)=
### 查找和加载模型文件

在桌面查看器底部打开 **Files**。拖动分隔线可分别调整目录树、文件列表和详情栏的宽度。例如，在文档仓库的 `examples/assets` 中查找 `box_on_plane.xml`，输入文件名的一部分。

```{figure} /_static/images/managed_viewer/viewer-files.webp
:alt: 搜索 box 后，匹配文字高亮，选中的 box_on_plane.xml 右侧显示文件详情
:width: 960px
```

1. **路径栏**　点击 `examples` 返回该目录。点击 `examples` 右侧的 **›**，从列表中选择要打开的子目录。左侧的后退和前进按钮可切换到之前访问过的目录。
2. **目录树**　展开 `examples`，选择 `assets`，确定搜索的起始目录。
3. **Search**　输入 `box`，搜索当前目录和子目录中的名称。深色主题下，匹配的文字以金色高亮。点击 **×** 清空关键词。
4. **文件类型**　点击漏斗，勾选 `MJCF` 缩小范围。要重新显示所有类型，点击菜单中的 `Reset filters`。
5. **视图切换**　在列表和网格之间切换。列表视图可点击列标题排序。
6. **搜索结果**　单击 `box_on_plane.xml` 选中整行，双击文件名加载模型。高亮的文字表示搜索命中，整行底色表示当前选择。
7. **文件详情**　加载前可在右侧核对类型、位置、修改日期和大小，区分不同目录中的同名文件。

(log)=
### 筛选和搜索日志

加载模型或运行仿真时遇到问题，打开底部的 **Log**。先按时间和消息级别筛选，再搜索关键词。下图以一条显示设备警告为例。

```{figure} /_static/images/managed_viewer/viewer-log.webp
:alt: 搜索 display 后，日志行和下方详情中的匹配文字同时高亮
:width: 960px
```

1. **Search logs**　输入消息或来源中的关键词。图中搜索 `display`，列表和详情中的匹配文字同时高亮。
2. **时间范围**　选择全部、最近一分钟或最近五分钟。旁边的重置按钮会清空搜索、恢复全部时间和默认日志级别。
3. **日志级别**　点击右侧图标显示或隐藏对应级别。数字表示当前搜索和时间范围内该级别的记录数。
4. **日志列表**　按时间、来源和消息定位记录。点击一行打开详情。
5. **详情**　在下方查看级别、来源和完整消息。
6. **复制**　`Copy` 仅复制消息正文，`Copy Details` 还包含时间、级别、来源等信息。
7. **自动滚动与折叠**　关闭 `Auto Scroll` 可停在当前行继续接收日志。开启 `Collapse` 可合并连续重复的消息。
8. **清空**　垃圾桶按钮清空面板中的历史记录，保留筛选条件。要找回被筛掉的消息，请用第 2 项的重置按钮。

### 逐帧检查连杆的位置

1. 在 **Files** 中双击模型文件。如果视口没有显示模型，打开 **Log** 查看加载消息。
2. 在 **Scene Hierarchy** 中选择一个连杆。视口中对应的部位会高亮。
3. 在 **Properties** 中找到 **World Position**。
4. 点击视口，按 `Space` 开始仿真。再次按 `Space` 暂停。
5. 每按一次 `F10`，仿真前进一帧。对比 **World Position** 的值，查看连杆的位置变化。

## 自定义面板布局

使用 `motrixsim.ui` 声明需要显示的内建面板，通过 `blueprint` 传给 [`viewer.launch()`]。

```python
import motrixsim as mx
from motrixsim import ui

model = mx.load_model("examples/assets/boston_dynamics_spot/scene_arm.xml")
viewport = ui.Viewport(camera=ui.CameraRef.system(), title="Simulation")
objects = ui.Tabs([ui.SceneTree(), ui.Inspector(), ui.Favorites()])
settings = ui.Tabs([ui.Properties(), ui.Options()])

blueprint = ui.Horizontal(
    [
        ui.Vertical([viewport, ui.Log()], shares=[4, 1]),
        ui.Vertical([objects, settings]),
    ],
    shares=[3, 1],
)
mx.viewer.launch(model, blueprint=blueprint)
```

`Horizontal` 和 `Vertical` 划分区域，`Tabs` 将多个面板放在同一组标签页中。`shares` 按子项顺序指定相对比例，不要求加起来等于 1。上面的布局给视口列和右侧面板列分配了 3:1 的宽度。

自定义布局中的系统相机视口使用 `camera=ui.CameraRef.system()` 绑定系统相机。每个 View 和布局只能移交一次；再次启动查看器时，请重新声明。

```{note}
交互式查看器支持上述内建面板的布局。需要 Python 控件回调、动态 Frame 或图片绑定时，请使用 {ref}`RenderApp 的自定义 UI <render-custom-ui>`。
```

## 与 RenderApp 的对比

| 需求 | 交互式查看器 | RenderApp |
| --- | --- | --- |
| 执行模式 | 阻塞到窗口关闭 | Python 管理自己的运行循环 |
| 快速打开并检查模型 | 直接使用 `mxview` 或 `viewer.launch()` | 需要编写加载和同步代码 |
| 物理循环 | 查看器自动管理 | Python 调用 `step()` |
| 渲染同步 | 自动处理 | Python 调用 `sync()` |
| 关节、执行器和对象检查 | 内建 `Inspector`、`Properties` 等面板 | 从 Python 读取数据，按需要声明自定义控件 |
| 面板布局 | 可组合内建查看器面板 | 可组合视口、Options、Log 和自定义 View |
| Python 控制算法和 UI 回调 | 使用 RenderApp | 在自己的循环中处理 |
| 多实例或无头渲染 | 使用 RenderApp | 支持 |

### 何时使用

以下场景适合使用交互式查看器：

- 测试或调试模型，检查关节、执行器和物体状态。
- 创建教学演示，使用内建控件播放、暂停和重置仿真。
- 利用内建面板构建简单的交互式工具。
- 用少量代码打开模型，让查看器管理物理步进和渲染。

以下场景适合使用 [RenderApp](render.md)：

- 将仿真接入现有应用程序或控制算法。
- 自行控制物理步进、渲染频率和同步时机。
- 构建需要自定义运行流程的生产应用程序。
- 添加自定义 UI、处理控件回调或绘制调试信息。
- 运行无头仿真，并按需采集渲染图像。

## 最佳实践

### 模型加载

`load_model()` 接受绝对路径或相对于当前工作目录的路径。在脚本中，可以用 `pathlib` 相对于脚本位置构造路径，避免从不同目录启动时找不到资源：

```python
from pathlib import Path
import motrixsim as mx

model_path = Path(__file__).parent / "assets" / "model.xml"
model = mx.load_model(str(model_path))
```

### 数据初始化

`SceneData` 的 `qpos` 和 `qvel` 分别保存位置和速度。示例中的 `initial_positions` 和 `initial_velocities` 由调用方提供，维度须分别与模型的 `qpos`、`qvel` 一致：

```python
data = mx.SceneData(model)
data.qpos[:] = initial_positions
data.qvel[:] = initial_velocities

for _ in range(10):
    mx.step(model, data)

mx.viewer.launch(model, data)
```

## 限制和注意事项

- `viewer.launch()` 会阻塞，直到窗口关闭；需要在 Python 中继续执行循环时，使用 RenderApp。
- 一次只能有一个交互式查看器处于活动状态。
- 传入的 `SceneData` 用作初始状态；交互式查看器不接收批量数据实例。
- 需要从磁盘重新读取模型修改时，使用重载；只恢复仿真状态时，使用重置。

## 相关文档

- [渲染器](render.md)
- [相机](../render/camera.md)
- [Widget 组件](../render/widgets.md)
- [网页仿真器](../getting_started/motrixsim_web.md)

### API 参考

- [`viewer.launch()`]
- [`SceneModel`](motrixsim.SceneModel)
- [`SceneData`](motrixsim.SceneData)
- [`step()`](motrixsim.step)

[`viewer.launch()`]: motrixsim.viewer.launch
