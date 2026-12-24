# 🎮 Interactive Viewer

{bdg-success-line}`CPU: fully supported` {bdg-danger-line}`GPU: not supported`

## Overview

The Interactive Viewer provides a simplified interface for quickly visualizing and interacting with physics simulations. The [`viewer.launch()`] function operates in a blocking mode, meaning it will not return control to your Python code until the viewer window is closed. This blocking behavior enables precise timing of the physics loop and automatic handling of the simulation.

Unlike the lower-level [`RenderApp`] API which requires manual synchronization and loop management, the interactive viewer automatically handles the simulation loop, rendering synchronization, and common UI controls.

```{figure} /_static/images/managed_viewer/overview.webp
:alt: The central viewport, Files panel at the bottom, and inspection panels on the right
:width: 100%

The viewer has a viewport, a file browser, and object inspection panels. The desktop viewer can also browse local directories.
```

## When to Use

The interactive viewer is designed for scenarios where you want to:

-   **Quickly visualize models**: Test and inspect physics simulations with minimal code
-   **Interactive debugging**: Examine simulation behavior using built-in playback controls
-   **Educational demonstrations**: Focus on physics concepts without rendering complexity
-   **Prototype development**: Rapidly iterate on model designs and behaviors
-   **Simple applications**: When custom rendering logic or non-blocking execution is not required

For production applications requiring fine-grained control over the simulation loop, consider using [`RenderApp`] instead.

### Key Features

-   **Blocking execution**: Runs until the window is closed, supporting precise physics loop timing
-   **Automatic simulation loop**: Physics steps and rendering are handled automatically
-   **Built-in controls**: Play/pause, reset, step-through, and speed control out of the box
-   **Multiple invocation modes**: Supports empty session, model-only, and model with data
-   **File loading**: Drag XML model files directly into the viewer window to load them instantly
-   **Panel layouts**: Use the default layout or arrange built-in panels with a `blueprint`

## Command-Line Interface

Installing `motrixsim` provides the `mxview` command, an out-of-the-box visualization entry point that requires no Python code (with the virtual environment activated you can run `mxview` directly; in a uv-managed environment use `uv run mxview`):

```bash
# Launch with a specific model file
uv run mxview path/to/your/model.xml

# Preview a standalone mesh (OBJ/STL)
uv run mxview path/to/convex_parts/part.stl

# Launch empty viewer (drag and drop model files to load)
uv run mxview

# Start playing immediately after launch
uv run mxview path/to/your/model.xml --play
```

`mxview` is built on the interactive viewer ([`viewer.launch()`]); the physics and render loops are handled internally.

### CLI Arguments

| Argument | Required | Description                                                                                                                                 |
| -------- | -------- | ------------------------------------------------------------------------------------------------------------------------------------------- |
| `model`  | No       | Path to a model file or standalone OBJ/STL mesh (positional). If not provided, launches an empty viewer where you can drag and drop models. |
| `--play` | No       | Start in the playing (simulation running) state instead of the default paused (editor) state.                                               |

### Examples

```bash
# Launch viewer with a specific model
uv run mxview examples/assets/boston_dynamics_spot/scene_arm.xml

# Preview offline convex decomposition output
uv run mxview path/to/convex_parts/link1_convex.obj

# Launch empty viewer for drag-and-drop interaction
uv run mxview
```

The CLI provides a quick way to visualize models without writing Python code. When a file is provided, it automatically:

-   Loads the specified model, or wraps a standalone OBJ/STL mesh in a minimal display-only scene
-   Creates scene data with initial state
-   Launches the interactive viewer

When you launch `mxview` without arguments, drag a model file into the window to load it. You can also browse to the model in **Files** and double-click the file name.

```{note}
For more control over initial conditions or custom callbacks, use the Python API directly with [`viewer.launch()`].
```

## Usage Modes

The [`viewer.launch()`] function supports three distinct invocation patterns to accommodate different use cases:

### 1. Empty Session (Default Model)

```python
import motrixsim as mx

# Launch with default demonstration model
mx.viewer.launch()
```

Launches an interactive visualization session with a default demonstration model. This is the quickest way to explore the viewer functionality.

**Tip:** You can also drag XML model files directly into the viewer window to load them instantly, making it easy to quickly preview different models without writing code.

### 2. Model Only

```python
import motrixsim as mx

# Load your model
model = mx.load_model("path/to/your/model.xml")

# Launch viewer - will create internal SceneData automatically
mx.viewer.launch(model)
```

Launches a visualization session for the given model. The viewer internally creates its own instance of [`SceneData`] for the simulation.

### 3. Model and Data

```python
import motrixsim as mx
from motrixsim import SceneData

# Load model and create data
model = mx.load_model("path/to/your/model.xml")
data = SceneData(model)

# Configure initial state
data.qpos[:] = initial_positions
data.qvel[:] = initial_velocities

# Launch viewer with initial data
mx.viewer.launch(model, data)
```

Uses the provided [`SceneData`] instance as the initial state for the simulation. The viewer creates an internal copy of the data for its simulation loop. This mode is useful when you need to:

-   Set specific initial conditions (positions, velocities, control inputs)
-   Run stabilization steps before visualization
-   Start the viewer from a particular simulation state

### Pre-Simulation Example

Run some physics steps before launching the viewer to stabilize the initial state:

```{literalinclude} ../../../../examples/viewer/interactive_viewer.py
:language: python
:dedent:
:start-after: "# Use custom model with physics data"
:end-before: "viewer.launch(model, data)"
```

This pre-simulation approach is particularly useful for:

-   Allowing initial contact forces to settle
-   Reaching a stable equilibrium configuration
-   Pre-computing derived quantities before visualization

## Complete Example

Here's a complete example demonstrating the interactive viewer with the Boston Dynamics Spot robot:

```{literalinclude} ../../../../examples/viewer/interactive_viewer.py
:language: python
:dedent:
:start-after: "# Copyright (C)"
```

This example:

1. Loads the Spot robot model with robotic arm (includes actuators)
2. Creates scene data
3. Runs 20 physics steps to stabilize the simulation
4. Launches the interactive viewer

## Built-in controls and panels

The desktop viewer opens with six main areas. Select a task below the image for instructions.

```{figure} /_static/images/managed_viewer/viewer-window.webp
:alt: A menus, B simulation toolbar, C viewport, D object lists, E properties and options, F files and logs
:width: 100%
```

| Location | Task |
| --- | --- |
| A Menu bar | [Open scenes and manage panels](#menu-bar), [Change the theme and background](#preferences) |
| B Left toolbar | [Control simulation playback](#simulation-toolbar) |
| C Viewport | [Adjust the camera and display](#viewport-settings) |
| D Upper right | [Find objects in the scene tree](#scene-hierarchy), [Inspect runtime data](#inspector), [Save objects to favorites and organize groups](#favorites) |
| E Lower right | [Inspect and search object properties](#properties), [Adjust scene options](#options) |
| F Bottom | [Find and load model files](#files), [Filter and search log messages](#log) |

Click a tab to switch panels. If you cannot find a tab, see [Reveal and close tabs](#tab-overflow).

(area-a)=
(menu-bar)=
### Open scenes and manage panels

Open **File**, **View**, or **Help** at the top left. The sun or moon button at the top right switches themes.

```{figure} /_static/images/managed_viewer/viewer-menu.webp
:alt: Available File, View, and Help commands and the sun and moon buttons for switching themes
:width: 100%
```

1. **File**. Choose **Open…** to select a model file in the **Open Scene** dialog and load the scene. Choose **Preferences** to change the theme or adjust physics, rendering, and lighting.
2. **View**. Open **Panel** and choose **Viewport** to add a viewport. A check mark beside another panel indicates that it is open. To reopen the scene tree, choose **View → Panel → Scene Hierarchy**.
3. **Help**. Choose **Reset Layout** to restore the initial panel layout. **Native UI Gallery** previews native controls, **Editor Style** lets you preview and adjust interface styles, and **Documentation** opens the online viewer guide.
4. **Theme switch**. Click the sun at the top right to switch to the light theme. Click the moon to return to the dark theme. For more presets, open **File → Preferences → Appearance**.

(tab-overflow)=
#### Reveal and close tabs

When the tabs no longer fit, hover over the tab bar and scroll down to reveal later tabs or up to reveal earlier ones. You can also click the scroll arrows or drag a divider to widen the panel. Click a tab to switch panels.

```{figure} /_static/images/managed_viewer/tabs.webp
:alt: Files and Log tabs with scroll arrows at both ends of the tab bar
:width: 614px
```

To close an inactive tab, hover over it and click the **×** that appears on its right. For example, you can close **Log** while keeping **Files** active.

```{figure} /_static/images/managed_viewer/tab-close.webp
:alt: Files is active and hovering over Log reveals its close button
:width: 614px
```

(preferences)=
### Change the theme and background

Open **File → Preferences** from the menu bar. Choose **Appearance** to change interface colors or **Lighting** to adjust the light in the scene.

```{figure} /_static/images/managed_viewer/viewer-appearance.webp
:alt: Preferences with Appearance, theme selector, 3D background, and scene settings
:width: 884px
```

1. **Appearance**. Configure the interface theme and 3D background.
2. **Theme selector**. Choose one of seven presets. The sun or moon button on the title bar switches between **Light** and **Dark**.
3. **3D background**. Enable **Override** and pick a fixed background color. Turn it off to follow the theme again.
4. **Scene settings**. Select **Physics**, **Rendering**, or **Lighting** in the sidebar to adjust scene parameters.

Both desktop and standalone Web viewers include **Physics**. The Web viewer omits the desktop **Ambient Occlusion** and **Global Illumination** settings from **Rendering**.

A windowed [RenderApp](render.md) includes **File → Preferences** by default, with **Appearance**, **Rendering**, and **Lighting**. Add `ui.Options()` to the layout for a docked panel with **Rendering** and **Lighting**. Both omit **Physics**.

(area-b)=
(simulation-toolbar)=
### Control simulation playback

Use the toolbar on the left to control playback. From left to right, the toolbar shows the editing, playing, and paused states. The same number identifies each action across states.

```{figure} /_static/images/managed_viewer/viewer-toolbar.webp
:alt: Toolbar in editing, playing, and paused states, with Stop visible only during playback and pause
:width: 435px
```

1. **Play and pause** (`Space`) — Click the triangle to start or resume the simulation. During playback, click the two vertical bars to pause.
2. **Next frame** (`F10`) — Advance one frame and leave the simulation paused. Click repeatedly to inspect motion frame by frame.
3. **Stop**. While playing or paused, click the square to reset the simulation and return to editing.
4. **Reset** (`Ctrl+E`) — Restore the initial simulation state.
5. **Reload** (`Ctrl+R`) — Read the model file and its assets again. Use this after saving changes in an external editor.

Keyboard shortcuts apply to the focused viewport or panel. If the cursor is in a search field or another editable control, click the target viewport or panel first.

(area-c)=
(viewport-settings)=
### Adjust the camera and display

Use the gear in the upper-left corner of the viewport to adjust how you view the scene. The figure shows the system camera. Menu items vary by camera.

```{figure} /_static/images/managed_viewer/viewer-viewport.webp
:alt: Viewport gear menu and camera selector with statistics, display, camera, visibility, and debug options
:width: 650px
```

1. **Gear**. Open or close **Viewport Settings**.
2. **Camera selector**. Choose the camera for this viewport.
3. **Statistics**. Show or hide statistics for this viewport.
4. **Display Mode and Camera Settings**. Switch the system camera’s display mode and adjust camera parameters.
5. **Visibility and Gizmos**. Adjust the visible range and visual aids.
6. **Debug View**. Show simulation diagnostics in the interactive viewer.

Drag with the left mouse button to orbit and with the right button to pan. Scroll to zoom. If physics drag is enabled, hold `Ctrl` and drag an object with the left mouse button.

(area-d)=
(scene-hierarchy)=
### Find objects in the scene tree

In **Scene Hierarchy**, expand `body → fl_hip` to find the `fl_hx` joint and the `geometry-4` geometry. Click an object name to inspect its properties.

```{figure} /_static/images/managed_viewer/viewer-hierarchy.webp
:alt: In the scene tree, 6 marks the eye for geometry-3 and 7 marks the filled star for the fl_hx joint
:width: 744px
```

1. **Search objects**. Enter a name, full path, or path fragment. You can search for a parent folder even when the tree shows only the last segment (the leaf name). Click **×** to clear the search.
2. **Filter selection**. Select an object in the viewport, then click the target to keep only that object and its ancestors. Click again to turn the filter off.
3. **Object type**. Click the funnel and check one or more types. Select **Geometry** to find geometry, for example. **Reset filters** clears the type restrictions.
4. **Hierarchy options**. Click the gear. **Show Full Name** displays full paths and **Type column** toggles the type column. **Low Level** shows the physics engine’s links, joints, and colliders and disables the full-name toggle.
5. **Object tree**. Expand **Body Tree** and click a row to inspect the object. The default view preserves physical parent-child relationships and groups geometry and assets by path within each link. You can select visual-only geometry even when it has no collider.
6. **Visibility**. Click the eye in the `geometry-3` row to show or hide that geometry.
7. **Favorites**. Click the star in the `fl_hx` joint row, select a group in `Pin to groups`, and click **Done**. The filled star on a blue background shows that the joint is saved. Click the star again to change groups or open the [Favorites panel](#favorites) to see the saved joint.

(inspector)=
### Inspect runtime data

Open **Inspector** to find joints, actuators, and sensors by name or type.
Click the star to the left of an object’s name, select a group in `Pin to groups`, and click **Done**. Open **Favorites** to [view and manage saved objects](#favorites).

#### Find a runtime entry

```{figure} /_static/images/managed_viewer/viewer-search.webp
:alt: Searching for LF highlights the matching text in three joints and three actuators
:width: 744px
```

1. Type `LF` into **Search Inspector**. The list updates as you type.
2. Expand **Joint**. The three matching names show `LF` in gold. Click `LF_HAA` to inspect the joint in **Properties**.
3. **Actuator** also shows matches. Narrow the search to `LF HAA` to keep entries that match both terms.
4. Click **×** to clear the search. Any active category and selection filters still apply.

#### Filter by kind and type

Use **Inspector** to monitor runtime values by category. To watch the angles of revolute joints, combine an object kind with a specific type.

```{figure} /_static/images/managed_viewer/viewer-inspector.webp
:alt: Inspector with the Filter entries menu open, showing Object kind and Type
:width: 744px
```

1. **Search Inspector**. Search by name, path, or type. Separate terms with spaces to require all of them.
2. **Filter selection**. Click the target to show runtime entries related to the current selection. The list updates as you select different objects.
3. **Filter entries**. Click the funnel to open the filter menu.
4. **Object kind**. Choose joints, actuators, sensors, or tendons. For this example, check **Joint**.
5. **Type**. Choose **Revolute** from the types in the model to narrow the joint list to revolute joints.
6. **Reset filters**. Clear the menu selections. If an entry is still missing, clear the search box and turn off the selection filter.
7. **Entry**. Read the value and unit or click the name to inspect its properties. Hover for the untruncated leaf name. Right-click and choose **Copy original name** to copy the name with its path.

(favorites)=
### Save objects to favorites and organize groups

Group values you often compare to watch joint angles and actuator inputs side by side during playback.

#### Pin an object to a group

```{figure} /_static/images/managed_viewer/viewer-pin.webp
:alt: The star next to a joint in Inspector opens Pin to groups
:width: 744px
```

1. Click the **star** beside an entry in **Inspector** to open **Pin to groups**.
2. Use **Search groups** to find a group and check it to add the object. Clear the checkbox to remove the object from that group.
3. To keep a separate set of values, choose **New group…**, enter a name, and check the new group.
4. Click **Done** to save your choices, then switch to **Favorites**.

#### Find and manage favorites

```{figure} /_static/images/managed_viewer/viewer-favorites.webp
:alt: Favorites search, filters, group controls, and pinned values
:width: 744px
```

1. **Search favorites**. Find a group name, object name, or path in your favorites.
2. **Filters**. Click the funnel to filter by **Object kind**, **Type**, or **Groups**.
3. **Plus**. Create a group.
4. **Group header**. Click the arrow to expand or collapse the group. The count reflects the matching entries.
5. **Group controls**. Click the pencil to rename a group or the trash icon to delete it. The objects remain in the scene.
6. **Pinned entries**. Click a name to inspect it, right-click for **Copy original name**, or click the star to change group membership.

::::{dropdown} Filter favorites · Narrow the list

Click the funnel. To find revolute joints in a group, select **Joint** under **Object kind**, **Revolute** under **Type**, and the desired group under **Groups**. Click **Reset filters** to clear the filters. These settings are independent of **Inspector**.

```{figure} /_static/images/managed_viewer/fav-filter.webp
:alt: Filter favorites · Narrow the list
:width: 350px
```

::::

::::{dropdown} New group · Create a group

Click **+** beside the search box. Enter a name such as `Front legs` in **Group name** and click **Create**. Click the star next to an object to add it to the new group.

```{figure} /_static/images/managed_viewer/fav-new.webp
:alt: New group · Create a group
:width: 350px
```

::::

::::{dropdown} Rename group · Change a group name

Click the pencil beside the group name, edit the name, and click **Save**. Click **Cancel** to keep the original name.

```{figure} /_static/images/managed_viewer/fav-rename.webp
:alt: Rename group · Change a group name
:width: 350px
```

::::

::::{dropdown} Delete group · Remove a group

Click the trash icon beside the group name and check the name in the dialog. Click **Delete group** to remove the group. The objects remain in the scene. Click **Cancel** to keep the group.

```{figure} /_static/images/managed_viewer/fav-delete.webp
:alt: Delete group · Remove a group
:width: 350px
```

::::

(area-e)=
(properties)=
### Inspect and search object properties

Select an object in the viewport, scene tree, **Inspector**, or **Favorites** to update **Properties**. The navigation bar and search box help you locate objects and fields. The groups below depend on the selected object. Click the arrow beside a group to expand or collapse it.

```{figure} /_static/images/managed_viewer/viewer-properties.webp
:alt: The arrow between base and mesh_0 in Properties opens the list of child objects. Full is enabled below.
:width: 744px
```

1. **Navigation**. Click `base` in the path to inspect the link. Click **›** between `base` and `mesh_0` to list the children of `base`. Select a child to inspect its properties. Use the back and forward buttons on the left to revisit objects.
2. **Return and locate**. While inspecting a related object, click Home to return to the current selection or the target to locate and select the inspected object in the tree.
3. **Search properties**. Filter properties by field name.
4. **Name**. Toggle **Full** to switch between the leaf name and the full path when objects in different branches share a name.

Select `base → collisions → mesh_0` in the scene tree. Scroll down to inspect the **geometry and colliders**, including their shapes, collision settings, and related objects.

```{figure} /_static/images/managed_viewer/viewer-geometry.webp
:alt: Shape, collision masks, underlying collider, and parent link of mesh_0
:width: 744px
```

1. **Shape**. Check the type and dimensions. The box has a half extent of 0.290 m along X, so its full length along X is 0.580 m.
2. **Collision**. **Group** identifies group membership and **Collide With** specifies the groups this geometry can collide with. Both are hexadecimal masks.
3. **Colliders**. **Count** gives the number of underlying colliders. Expand one to inspect its index, type, and dimensions. Visual-only geometry has zero colliders.
4. **Relationships**. **Link** identifies the link that owns this geometry.

To compare dimensions, **search the property fields**. Keep `mesh_0` selected and enter `size` in the search box at the top.

```{figure} /_static/images/managed_viewer/viewer-field-search.webp
:alt: Searching for size highlights Half Size fields under both Shape and Colliders
:width: 744px
```

1. **Search properties**. Matching field names show `Size` in gold.
2. **Shape** shows the three half extents of the box geometry.
3. **Colliders** shows the same field names. Check the group heading to distinguish the geometry’s dimensions from those of the underlying collider.
4. Click **×** to restore all fields. The query persists when you select another object. If **No matching properties** appears, click **Reset search**.

Clear the search and click `/anymal/base` under **Relationships → Link**. The same panel now shows **link properties**, including pose, velocities, mass, and inertia.

```{figure} /_static/images/managed_viewer/viewer-link.webp
:alt: World pose, velocities, mass, center of mass, and inertia matrix of the base link
:width: 744px
```

1. **World Position and World Orientation**. Inspect the world-space position and orientation. The orientation is shown as quaternion components x, y, z, and w.
2. **Velocities**. Read the world-space linear velocity in m/s and angular velocity in rad/s.
3. **Mass and CoM**. Check the link mass in kg and the three center-of-mass coordinates in meters.
4. **Inertia**. Read the nine inertia matrix entries by row and column in kg·m².

To inspect **joint properties**, select `LF_HAA` in **Inspector**. Check the range of motion or pause the simulation to adjust the joint position.

```{figure} /_static/images/managed_viewer/viewer-joint.webp
:alt: Range, position, velocity, acceleration, and related objects for the LF_HAA joint
:width: 744px
```

1. **Type and Range**. This revolute joint has a position range of approximately −0.72 to 0.49 rad.
2. **Instance**. Check which simulation instance you are inspecting.
3. **Position**. In edit mode or while paused, drag the value bar to change a revolute joint’s angle or a slide joint’s displacement. During playback this field is read-only.
4. **Velocity and Acceleration**. Monitor the current rates of motion. The angular velocity and angular acceleration shown here are read-only.
5. **Relationships**. Check which link and actuator are associated with the joint.

Under **Relationships** for the joint, click `LF_HAA_actuator` to inspect **actuator properties** and compare the control input with the reported output force.

```{figure} /_static/images/managed_viewer/viewer-actuator.webp
:alt: Actuator range, control input, output force, and target joint
:width: 744px
```

1. **Type and Range**. Check the actuator type and control input range.
2. **Control**. Drag the value bar to adjust the input, including during playback.
3. **Output force**. Read the reported force. **Unavailable** means there is no actuator force report, so the value is unknown.
4. **Target**. Click the target name to inspect the joint driven by this actuator.

(options)=
### Adjust scene options

In the default layout, click **Options** next to **Properties** to adjust parameters while watching the scene. Corresponding settings stay in sync with **File → Preferences**. The figure shows **Rendering**.

```{figure} /_static/images/managed_viewer/viewer-options.webp
:alt: The three Options tabs and the geometry groups, transparency status, and depth controls in Rendering
:width: 744px
```

1. **Physics**. Expand **Dynamics** to change gravity or enable and disable actuators. If the model includes keyframes, load a saved state from **Keyframes**.
2. **Rendering**. Open the controls for geometry visibility, transparency, and depth display.
3. **Lighting**. Adjust the ambient color, ambient intensity, and headlight intensity.
4. **Geometry Groups**. Click a group number to toggle visibility for the entire group. Groups 0, 1, and 2 are visible here and group 3 is hidden.
5. **Transparency**. Check whether order-independent transparency (OIT) is enabled. This value is read-only.
6. **Depth**. Set the upper display limit with **Max Depth** and adjust the depth color scale with **Depth Scale**.

(area-f)=
(files)=
### Find and load model files

Drag the dividers to resize the directory tree, file list, and details pane.

Open **Files** at the bottom of the desktop viewer. To find `box_on_plane.xml` in the documentation repository’s `examples/assets` folder, start with part of its name.

```{figure} /_static/images/managed_viewer/viewer-files.webp
:alt: Searching for box highlights matching text and shows details for the selected box_on_plane.xml
:width: 960px
```

1. **Path bar**. Click `examples` to return to that folder. Click **›** after `examples` to list its subfolders. Select a subfolder to open it. Use the back and forward buttons on the left to revisit folders.
2. **Folder tree**. Expand `examples` and select `assets` as the starting folder.
3. **Search**. Enter `box` to search names in this folder and its subfolders. The dark theme highlights matches in gold. Click **×** to clear the query.
4. **File type**. Open the funnel menu and check **MJCF** to narrow the results. Choose **Reset filters** in the menu to show all file types again.
5. **View mode**. Switch between list and grid views. In list view, click a column heading to sort.
6. **Results**. Click `box_on_plane.xml` to select the row. The text highlight marks a match, while the row background marks the selection. Double-click the filename to load the model.
7. **Details**. Check the type, location, modification date, and size before loading a file, especially when multiple folders contain the same name.

(log)=
### Filter and search log messages

If a model fails to load or a simulation behaves unexpectedly, open **Log** at the bottom of the desktop viewer. Narrow the time range and log levels, search for a keyword, then copy the details. The display warning shown here is specific to the example environment.

```{figure} /_static/images/managed_viewer/viewer-log.webp
:alt: The search term display is highlighted in both the log row and the details pane
:width: 960px
```

1. **Search logs**. Enter a keyword from the message or source. Here, `display` is highlighted in both the list and the details pane.
2. **Time range**. Choose **All time**, **Last minute**, or **Last 5 minutes**. The reset button clears the search and restores all time and the default log levels.
3. **Log levels**. Click a level icon to show or hide its entries. Counts reflect the current search and time range.
4. **Log rows**. Identify an entry by time, source, and message. Click the row to open its details.
5. **Details**. Read the level, source, and full message below the list.
6. **Copy**. **Copy** copies the message text. **Copy Details** includes the timestamp, level, source, and other context.
7. **Auto Scroll and Collapse**. Turn off **Auto Scroll** to keep your place while new logs arrive. Enable **Collapse** to group consecutive repeats.
8. **Clear**. The trash button clears the displayed history and keeps the filters. To reveal filtered messages, use the reset button in item 2.

### Check a link’s position frame by frame

1. Double-click a model file in **Files**. If the viewport stays empty, check **Log** for loading messages.
2. Select a link in **Scene Hierarchy**. The viewport highlights the link.
3. Find **World Position** in **Properties**.
4. Click the viewport and press `Space` to start the simulation. Press `Space` again to pause.
5. Press `F10` to advance one frame at a time. Compare the **World Position** values between frames.

## Set a custom panel layout

Build a layout with built-in panels from `motrixsim.ui` and pass it to [`viewer.launch()`] as a `blueprint`. Run this example from the repository root.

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

The viewer opens with the **Simulation** viewport and **Log** on the left and two tab groups on the right. `Horizontal` and `Vertical` split an area, and `Tabs` groups panels. The `shares` values set relative sizes. Here the left column is three times as wide as the right column.

`ui.CameraRef.system()` binds the viewport to the system camera. Create fresh panels and a fresh layout for each call to `viewer.launch()`. Use {ref}`RenderApp custom UI <render-custom-ui>` to add Python controls, callbacks, dynamic frames, or images.

## Comparison with RenderApp

The interactive viewer and [`RenderApp`] serve different use cases:

| Feature             | Interactive Viewer               | RenderApp                      |
| ------------------- | -------------------------------- | ------------------------------ |
| **Execution mode**  | Blocking (runs until closed)     | Non-blocking (manual control)  |
| **Simulation loop** | Automatic                        | Manual (`step()` calls)        |
| **Synchronization** | Automatic                        | Manual (`render.sync()` calls) |
| **Use case**        | Quick visualization, prototyping | Production apps, custom logic  |
| **Control flow**    | Viewer controls flow             | You control flow               |
| **Panel layouts**   | Built-in viewer panels           | Viewports, Options, Log, and custom Views |

### When to Use Each

**Use Interactive Viewer when:**

-   Quickly testing or debugging a model
-   Creating educational demonstrations
-   Building simple interactive tools
-   You want minimal code

**Use RenderApp when:**

-   Integrating with existing application logic
-   Need fine-grained control over rendering timing
-   Building production applications
-   Implementing custom UI or visualization
-   Running headless simulations with optional rendering

## Best Practices

### Model Loading

```python
# Good: Absolute or relative paths
model = mx.load_model("examples/assets/boston_dynamics_spot/scene_arm.xml")

# Good: Use pathlib for cross-platform compatibility
from pathlib import Path
model_path = Path(__file__).parent / "assets" / "model.xml"
model = mx.load_model(str(model_path))
```

### Data Initialization

```python
# Initialize data
data = SceneData(model)

# Set initial configuration
data.qpos[:] = initial_positions
data.qvel[:] = initial_velocities

# Run a few steps to stabilize
for _ in range(10):
    mx.step(model, data)

# Launch viewer
mx.viewer.launch(model, data)
```

## Limitations and Notes

```{warning}
The interactive viewer is blocking - your Python code will not continue until the viewer window is closed. If you need concurrent execution, use [`RenderApp`] instead.
```

**Other considerations:**

-   **Single window**: Only one interactive viewer can be active at a time
-   **No multi-instance rendering**: For batch rendering, use [`RenderApp`]

## Related Documentation

-   [Renderer (RenderApp)](render.md) - Lower-level rendering API with full control
-   [Camera](../render/camera.md) - Camera control and configuration
-   [Widget Components](../render/widgets.md) - Multi-viewport rendering

### API Reference

-   [`viewer.launch()`]
-   [`SceneModel`]
-   [`SceneData`]
-   [`step()`]

[`RenderApp`]: motrixsim.render.RenderApp
[`viewer.launch()`]: motrixsim.viewer.launch
[`SceneModel`]: motrixsim.SceneModel
[`SceneData`]: motrixsim.SceneData
[`step()`]: motrixsim.step
