# 📚 Example Programs

Run `uv sync` at the repository root for CPU examples. For GPU examples, use `uv sync --extra gpu` instead.

:::{tip}
For models and code, see the [MotrixSim Docs](https://github.com/Motphys/motrixsim-docs) repository.

Before running the examples, please refer to {ref}`Path 2: Clone the Repository and Run Examples <install-from-repository>` to complete the environment setup.

Each gallery download contains a single script. The SDF mechanism examples also require a shared module and model assets. See {ref}`Running the SDF examples <sdf-running-examples>`.
:::

**CPU / GPU** identify the physics backends exposed by each example, independently of rendering or policy inference. **PRO** marks a feature requiring a commercial or academic license; see the corresponding feature page for its entitlement requirements. For example, [3DGS support](../render/3dgs.md) describes the 3DGS license requirement.

Run commands from the repository root and append any optional arguments you need:

- **CPU**: `uv run python examples/getting_started/falling_ball.py`.
- **GPU**: for a shared script, use `uv run python examples/getting_started/falling_ball.py --gpu`. For a separate GPU script, run it directly, for example `uv run python examples/gpu/body.py`.
- **macOS**: only CPU simulation is supported. For RenderApp windows, replace `python` in the copied command with `mxpython`.

## Getting Started

```{list-table}
:header-rows: 1
:class: longtable
:widths: 18 22 26 34

* - **Preview**
  - **Example**
  - **Arguments**
  - **Description**
* - ![falling_ball](/_static/images/examples/thumbs/falling_ball.jpg)
  - **Free fall** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`falling_ball.py`](../../../../examples/getting_started/falling_ball.py)
  - —
  - A ball falls under gravity, demonstrating how to create a `model` and `data`.
* - ![load_from_str](/_static/images/examples/thumbs/load_from_str.jpg)
  - **Load MJCF from a string** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`load_from_str.py`](../../../../examples/getting_started/load_from_str.py)
  - —
  - Load an MJCF model from a string, demonstrating how to create a scene directly from an XML string.
* - ![hello_usd](/_static/images/examples/thumbs/hello_usd.jpg)
  - **Load a USD robot arm** <span class="ex-cpu">CPU</span>

    [`hello_usd.py`](../../../../examples/physics/hello_usd.py)
  - —
  - Load a scene from a USD file (cobotta_pro_1300 arm), demonstrating the same `load_model` entry point as MJCF.
```

## Physics

```{list-table}
:header-rows: 1
:class: longtable
:widths: 18 22 26 34

* - **Preview**
  - **Example**
  - **Arguments**
  - **Description**
* - ![actuator](/_static/images/examples/thumbs/actuator.jpg)
  - **Configure actuators** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`actuator.py`](../../../../examples/physics/actuator.py)
  - —
  - Retrieve and configure `actuator` parameters.
* - ![body](/_static/images/examples/thumbs/body.jpg)
  - **Read body state** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`body.py`](../../../../examples/physics/body.py) · [GPU source](../../../../examples/gpu/body.py)
  - —
  - Usage of `body`-related APIs; here, `body` specifically refers to the root world body.
* - ![joint](/_static/images/examples/thumbs/joint.jpg)
  - **Joint position and velocity** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`joint.py`](../../../../examples/physics/joint.py) · [GPU source](../../../../examples/gpu/joint.py)
  - —
  - Usage of `joint`-related APIs, including reading and writing `dof_position` and `dof_velocity`.
* - ![link](/_static/images/examples/thumbs/link.jpg)
  - **Inspect link state** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`link.py`](../../../../examples/physics/link.py)
  - —
  - Usage of `link`-related APIs.
* - ![options](/_static/images/examples/thumbs/options.jpg)
  - **Simulation settings** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`options.py`](../../../../examples/physics/options.py)
  - —
  - Configure simulator parameters using `options`.
* - ![site_and_sensor](/_static/images/examples/thumbs/site_and_sensor.jpg)
  - **Sites and sensors** <span class="ex-cpu">CPU</span>

    [`site_and_sensor.py`](../../../../examples/physics/site_and_sensor.py)
  - —
  - Usage of `site` and `sensor`-related APIs.
* - ![friction](/_static/images/examples/thumbs/friction.jpg)
  - **Surface friction** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`friction.py`](../../../../examples/physics/friction.py)
  - —
  - Scene demonstrating friction configuration.
* - ![geom](/_static/images/examples/thumbs/geom.jpg)
  - **Geometry properties** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`geom.py`](../../../../examples/physics/geom.py)
  - —
  - Usage of geometry-related APIs, showing how to access and query geometry position, velocity, and other information.
* - ![hfield](/_static/images/examples/thumbs/hfield.jpg)
  - **Heightfield terrain** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`hfield.py`](../../../../examples/physics/hfield.py)
  - —
  - Usage of height field APIs, demonstrating how to access terrain height data and perform statistical analysis.
* - ![combine_msd](/_static/images/examples/thumbs/combine_msd.jpg)
  - **Combine MSD models** <span class="ex-cpu">CPU</span>

    [`combine_msd.py`](../../../../examples/physics/combine_msd.py)
  - —
  - Combine multiple MSD models, demonstrating how to use the `Scene.attach()` method to attach multiple models together, supporting transforms and namespace prefixes.
* - ![adhesion](/_static/images/examples/thumbs/adhesion.jpg)
  - **Adhesion actuators** <span class="ex-cpu">CPU</span>

    [`adhesion.py`](../../../../examples/physics/adhesion.py)
  - —
  - A robotic arm with adhesion actuator.
* - ![external_force](/_static/images/examples/thumbs/external_force.jpg)
  - **Apply external forces** <span class="ex-cpu">CPU</span>

    [`external_force.py`](../../../../examples/physics/external_force.py)
  - —
  - External force and torque application example, demonstrating how to use `add_external_force` and `add_external_torque` APIs to apply forces and torques to links in local coordinate frames. Includes three phases: center-of-mass thrust, Z-axis torque, and offset-point force.
* - ![external_force_lab](/_static/images/examples/thumbs/external_force_lab.jpg)
  - **External force lab** <span class="ex-cpu">CPU</span>

    [`external_force_lab.py`](../../../../examples/physics/external_force_lab.py)
  - —
  - Step through the {ref}`external force lab <external-force-example>` to compare temporary and persistent loads, centered and offset pushes, and clearing versus resetting.
* - ![lidar_point_cloud_demo](/_static/images/examples/thumbs/lidar_point_cloud_demo.jpg)
  - **LiDAR point clouds** <span class="ex-cpu">CPU</span>

    [`lidar_point_cloud_demo.py`](../../../../examples/sensors/lidar_point_cloud_demo.py)
  - —
  - Lidar point cloud demo, showing the configuration of rotating (16-channel ring) and solid-state grid lidar sensors with point cloud visualization.
* - ![touch_sensor_demo](/_static/images/examples/thumbs/touch_sensor_demo.jpg)
  - **Touch sensors** <span class="ex-cpu">CPU</span>

    [`touch_sensor_demo.py`](../../../../examples/sensors/touch_sensor_demo.py)
  - —
  - Touch sensor demo, showing how to read touch sensor data to detect contact between the robot end-effector and environmental objects, with force feedback visualization.
* - ![gripper_tactile_grasp](/_static/images/examples/thumbs/gripper_tactile_grasp.jpg)
  - **Gel tactile grasp** <span class="ex-cpu">CPU</span> <span class="ex-pro">PRO</span>

    [`gripper_tactile_grasp.py`](../../../../examples/sensors/gripper_tactile_grasp.py)
  - `--object block` grasp a block · `--headless` run without a window (needs `uv sync --extra tactile`; Linux x86_64 with an NVIDIA GPU only)
  - Gel tactile sensor grasp demo: a UR5e with a Robotiq 2F-85 picks up a ball (a block with `--object block`), lifts it and puts it down, while `motrixsim-tactile` computes the surface displacement field of the gel on each finger pad at 25 Hz; the panel on the right plots the normal force of each pad over the episode, with the current phase, above the normal and tangential displacement maps of both pads.
* - ![braille_tactile_reading](/_static/images/examples/thumbs/braille_tactile_reading.jpg)
  - **Gel tactile braille reading** <span class="ex-cpu">CPU</span> <span class="ex-pro">PRO</span>

    [`braille_tactile_reading.py`](../../../../examples/sensors/braille_tactile_reading.py)
  - `--text "Hello" "World"` read other text · `--headless` run without a window (needs `uv sync --extra tactile`; Linux x86_64 with an NVIDIA GPU only)
  - Gel tactile sensor braille demo: the gel on a fingertip slides over a heading in a braille book, while `motrixsim-tactile` computes its surface displacement field at 50 Hz; the panel on the right shows the current displacement map and puts the fields together into a row of dots, with the text read.
* - ![sdf_collision](/_static/images/examples/thumbs/sdf_collision.jpg)
  - **SDF gear collision** <span class="ex-cpu">CPU</span>

    [`sdf_collision.py`](../../../../examples/physics/sdf/sdf_collision.py)
  - —
  - Change the drive gear speed and watch tooth contacts turn the idler. Orange spheres mark contact points and cyan arrows show contact normals. See the [SDF collision guide](../kinematics/geometry/sdf.md).
* - ![planetary](/_static/images/examples/thumbs/planetary.jpg)
  - **Planetary gears** <span class="ex-cpu">CPU</span>

    [`planetary.py`](../../../../examples/physics/sdf/planetary.py)
  - —
  - Set target speeds for any two of the sun gear, ring gear, and carrier. Observe the measured speed of the third member.
* - ![worm](/_static/images/examples/thumbs/worm.jpg)
  - **Worm gear** <span class="ex-cpu">CPU</span>

    [`worm.py`](../../../../examples/physics/sdf/worm.py)
  - —
  - Set the target angular velocity of the worm and observe how the wheel changes speed and direction.
* - ![ratchet](/_static/images/examples/thumbs/ratchet.jpg)
  - **Ratchet and pawl** <span class="ex-cpu">CPU</span>

    [`ratchet.py`](../../../../examples/physics/sdf/ratchet.py)
  - —
  - Watch the pawl ride over the teeth, then reverse the torque to see the pawl stop the ratchet from turning backward.
* - ![padlock](/_static/images/examples/thumbs/padlock.jpg)
  - **Padlock** <span class="ex-cpu">CPU</span>

    [`padlock.py`](../../../../examples/physics/sdf/padlock.py)
  - —
  - Try both keys to see how the pins block or allow the plug to turn. Watch the shackle move as you unlock and relock the padlock.
* - ![sdf_gear_train](/_static/images/examples/thumbs/sdf_gear_train.jpg)
  - **GPU parallel gear trains (SDF)** <span class="ex-gpu">GPU</span>

    [`sdf_gear_train.py`](../../../../examples/gpu/sdf_gear_train.py)
  - `--num-worlds` (default 128) · `--speed` · `--seed` · `--headless`
  - 128 independently randomized 4-stage meshing gear trains (512 gears total) on the GPU. Only the blue gear is motorized; the other three are driven purely by SDF–SDF tooth contact. Supports `r` to reset, `a` to re-randomize, `space` to reverse, and arrow keys to adjust speed. See [Signed Distance Fields (SDF)](../kinematics/geometry/sdf.md).
* - ![equality_transmission_demo](/_static/images/examples/thumbs/equality_transmission_demo.jpg)
  - **Equality constraints and transmission** <span class="ex-cpu">CPU</span>

    [`equality_transmission_demo.py`](../../../../examples/control/equality_transmission_demo.py)
  - —
  - Equality constraint demo with two scenes: a welded flange platform and a joint transmission gallery, showing drivetrains coupled by equality/joint rows.
* - ![strandbeest](/_static/images/examples/thumbs/strandbeest.jpg)
  - **Strandbeest linkage** <span class="ex-cpu">CPU</span>

    [`strandbeest.py`](../../../../examples/physics/strandbeest.py)
  - `--suspended` suspended view · `--headless` measurement mode (remaining flags are for benchmark output)
  - Single-crank Strandbeest multi-leg walking mechanism, showing locomotion driven by equality loop-closure constraints.
* - ![screw_joint](/_static/images/examples/thumbs/screw_joint.jpg)
  - **Screw self-locking and backdriving** <span class="ex-cpu">CPU</span>

    [`screw_joint.py`](../../../../examples/physics/screw_joint.py)
  - `--mode compare|torque|target|push` · `--headless` headless verification · `--native` managed viewer
  - Three-screw self-locking test bench (CPU): demonstrates an M24×3 bolt seating onto a compliant washer, a 1:8 equal-speed axial feed ratio between a fine M20×1.5 steel nut and a four-start brass nut, and self-locking vs. gravity backdriving after torque release, with a live axial-travel chart and interactive control panel. See the {ref}`Screw Joint section <screw-joint>` in the Joint guide.
* - ![Conveyor loop](/_static/images/conveyor.webp)
  - **Conveyor loop** <span class="ex-cpu">CPU</span>

    [`conveyor.py`](../../../../examples/physics/conveyor.py)
  - —
  - observe cartons on belts, bends and powered rollers. See [Modeling conveyor belts](conveyor.md) for setup details.
```

(mpm-examples)=
## Deformable Body Simulation

The following examples use the Material Point Method (MPM). Follow the [installation guide](../getting_started/installation.md#install-from-repository) to set up an NVIDIA GPU.

For a step-by-step tutorial, see [Building a Deformable Body with MSD](../main_function/deformable.md#deformable-modeling).

(mpm-materials)=
### Rigid–soft contact and deformation

```{list-table}
:header-rows: 1
:class: longtable
:widths: 18 22 26 34

* - **Preview**
  - **Example**
  - **Arguments**
  - **Description**
* - ![Two elastic beams with different supports](/_static/images/examples/thumbs/mpm_beam_support.jpg)
  - **Elastic beam supports** <span class="ex-gpu">GPU</span>

    [`mpm_beam_support.py`](../../../../examples/gpu/mpm_beam_support.py)
  - —
  - Compare two identical elastic beams. Watch the ends bend over a center support and the middle bend between two end supports.
* - ![A rigid cube pressing into a deep indentation in the elastic block](/_static/images/examples/thumbs/mpm_box_edge_impact.jpg)
  - **Rigid impact on a soft pad** <span class="ex-gpu">GPU</span>

    [`mpm_box_edge_impact.py`](../../../../examples/gpu/mpm_box_edge_impact.py)
  - —
  - A rigid cube strikes one end of an elastic block at an angle. Watch the local indentation and the cube rotate during contact.
* - ![Stacked boxes and two elastic cushions](/_static/images/examples/thumbs/mpm_box_stack.jpg)
  - **Boxes on stacked pads** <span class="ex-gpu">GPU</span>

    [`mpm_box_stack.py`](../../../../examples/gpu/mpm_box_stack.py)
  - `--youngs-modulus`

    `--poisson-ratio`

    `--box-mass`
  - Four rigid boxes fall onto two elastic cushions. Vary the box mass or cushion material parameters to compare the compression of the two layers and the motion of the boxes.
* - ![Overhead view of a circular domino arrangement and an elastic block](/_static/images/examples/thumbs/mpm_domino.jpg)
  - **Elastic block striking dominoes** <span class="ex-gpu">GPU</span>

    [`mpm_domino.py`](../../../../examples/gpu/mpm_domino.py)
  - —
  - A launched elastic block strikes a purple domino. Follow the fall as it passes from that domino to its neighbors around the ring.
* - ![Five falling-box and cushion setups on a shared floor](/_static/images/examples/thumbs/mpm_youngs_comparison.jpg)
  - **Compare Young’s moduli** <span class="ex-gpu">GPU</span>

    [`mpm_youngs_comparison.py`](../../../../examples/gpu/mpm_youngs_comparison.py)
  - `--youngs-moduli` accepts five values in Pa
  - Five identical boxes fall from the same height. The cushions get stiffer from left to right. The viewer plays the first impact at one-tenth speed so you can compare how far each cushion compresses and when it rebounds.
* - ![Elastic block striking the obstacle](/_static/images/examples/thumbs/mpm_elastomer_box_impact.jpg)
  - **Elastic block impact** <span class="ex-gpu">GPU</span>

    [`mpm_elastomer_box_impact.py`](../../../../examples/gpu/mpm_elastomer_box_impact.py)
  - `--sparse`
  - Watch the block compress against the edge of the obstacle and rebound. The headless report gives the range of particle volume ratios.
* - ![Plasticine deforming against the edge of the obstacle](/_static/images/examples/thumbs/mpm_plasticine_box_impact.jpg)
  - **Plasticine block impact** <span class="ex-gpu">GPU</span>

    [`mpm_plasticine_box_impact.py`](../../../../examples/gpu/mpm_plasticine_box_impact.py)
  - `--sparse`
  - The plasticine block strikes the same obstacle at the same initial velocity as the elastic block above. Compare the residual deformation of the two blocks. Use the plastic strain in the headless report to quantify the deformation.
* - ![Stable Neo-Hookean and Plasticine ducks under compression](/_static/images/examples/thumbs/mpm_materials_comparison.jpg)
  - **Stable Neo-Hookean vs. Plasticine** <span class="ex-gpu">GPU</span>

    [`mpm_materials_comparison.py`](../../../../examples/gpu/mpm_materials_comparison.py)
  - `--headless` · `--steps`
  - Two identical deformable ducks compressed by the same three-rib press and released: the teal Stable Neo-Hookean sample springs back to shape, while the terracotta Plasticine sample retains three permanent grooves. See [Choosing a Material Model](../main_function/deformable.md#deformable-materials).
* - ![Silicone wrecking ball striking a rigid block tower](/_static/images/examples/thumbs/mpm_jelly_wrecking_ball.jpg)
  - **Silicone wrecking ball coupling** <span class="ex-gpu">GPU</span>

    [`mpm_jelly_wrecking_ball.py`](../../../../examples/gpu/mpm_jelly_wrecking_ball.py)
  - `--headless` · `--steps`
  - A hyperelastic silicone wrecking ball swings into a 22-piece rigid tower of boxes, cylinders, and ellipsoids. On impact, the soft ball compresses and reverses the pendulum arm while transferring momentum to topple the tower. See [Rigid–Deformable Coupling](../main_function/deformable.md#deformable-coupling).
* - ![Three elastic power twisters of increasing stiffness cross-bending](/_static/images/examples/thumbs/mpm_power_twister.jpg)
  - **Power twister multi-material coupling** <span class="ex-gpu">GPU</span>

    [`mpm_power_twister.py`](../../../../examples/gpu/mpm_power_twister.py)
  - `--headless` · `--free-camera` · `--steps`
  - Three elastic power twisters (blue, silver, and gold in increasing order of stiffness) first bend under an equal load to compare deformation, then cross-bend in pairs and rebound smoothly upon release, illustrating multi-body deformable contact. See [Rigid–Deformable Coupling](../main_function/deformable.md#deformable-coupling).
* - ![A rigid sphere bending a blue elastic wall](/_static/images/examples/thumbs/mpm_sphere_wall_impact.jpg)
  - **Sphere striking a deformable wall** <span class="ex-gpu">GPU</span>

    [`mpm_sphere_wall_impact.py`](../../../../examples/gpu/mpm_sphere_wall_impact.py)
  - `--plasticine`

    `--neo-hookean`
  - The wall is elastic by default. Use `--plasticine` to compare bending and local indentation in a plasticine wall under the same impact.
* - ![A rigid box compressing the center of a blue cushion](/_static/images/examples/thumbs/rigid_mpm_coupling.jpg)
  - **Two-way box and cushion coupling** <span class="ex-gpu">GPU</span>

    [`rigid_mpm_coupling.py`](../../../../examples/gpu/rigid_mpm_coupling.py)
  - `--coupler multirate`
  - Watch the cushion dip in the middle and bulge at the sides as the box lands. Switch coupling methods to compare the rebound.
* - ![Elastomer and plasticine alternating with two rigid boxes](/_static/images/examples/thumbs/mpm_multi_field_stack.jpg)
  - **Multi-material stack** <span class="ex-gpu">GPU</span>

    [`mpm_multi_field_stack.py`](../../../../examples/gpu/mpm_multi_field_stack.py)
  - `--mix`

    `--box-mass-scale 2`
  - The default stack has three elastic layers and two rigid boxes. The preview uses `--mix`. From bottom to top, the layers are elastomer, a rigid box, plasticine and another rigid box. Vary the box masses to compare compression in the two materials.
```

(mpm-grasping)=
### Robotic grasping of soft objects

Run `git lfs pull` at the repository root to fetch the robot and sponge meshes and textures.

```{list-table}
:header-rows: 1
:class: longtable
:widths: 18 22 26 34

* - **Preview**
  - **Example**
  - **Arguments**
  - **Description**
* - ![Panda lifting a blue block](/_static/images/examples/thumbs/panda_mpm_pick_place.jpg)
  - **Panda pick and place** <span class="ex-gpu">GPU</span>

    [`panda_mpm_pick_place.py`](../../../../examples/gpu/panda_mpm_pick_place.py)
  - `--headless`
  - Watch the gripper close, lift the block and place it in the green target area. Headless mode checks the final placement error.
* - ![PiPER opening its gripper to release the sponge](/_static/images/examples/thumbs/piper_mpm_sponge_grasp.jpg)
  - **PiPER sponge grasp** <span class="ex-gpu">GPU</span>

    [`piper_mpm_sponge_grasp.py`](../../../../examples/gpu/piper_mpm_sponge_grasp.py)
  - `--particles`

    `--calibrated-grasp`
  - Replay the recorded commands to see the sponge deform during grasp, transfer and release. The viewer shows the textured sponge by default. Use `--particles` to inspect the material points.
```

The PiPER example loads trajectories and models from `examples/assets/piper_sponge/`. The default trajectory uses aligned gripper commands. Use `--calibrated-grasp` to replay the raw commands with calibrated drive settings.

Use `--report` to save sponge position and deformation over the full replay as JSON. With FFmpeg installed, use `--video` to export the phone camera segment. Add `--wide-camera` to export the full replay in a wide view.

## Control

```{list-table}
:header-rows: 1
:class: longtable
:widths: 18 22 26 34

* - **Preview**
  - **Example**
  - **Arguments**
  - **Description**
* - ![keyboard_car](/_static/images/examples/thumbs/keyboard_car.jpg)
  - **Keyboard driving** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`keyboard_car.py`](../../../../examples/control/keyboard_car.py)
  - —
  - Control a cart using the keyboard; demonstrates keyboard event handling. W/S to move forward/backward, A/D to turn.
* - ![car](/_static/images/examples/thumbs/car.jpg)
  - **Steering and braking** <span class="ex-cpu">CPU</span>

    [`car.py`](../../../../examples/control/car.py)
  - —
  - Full remote-controlled car driving example, showing steering/drive/brake actuator control, heading hold, and speed ramping, with a custom UI layout.
* - ![mouse_click](/_static/images/examples/thumbs/mouse_click.jpg)
  - **Move a ball with the mouse** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`mouse_click.py`](../../../../examples/control/mouse_click.py) · [GPU source](../../../../examples/gpu/mouse_click.py)
  - —
  - Move a ball by clicking on the ground with the mouse; demonstrates mouse event handling.
* - ![inverse kinematics](/_static/images/examples/thumbs/ik.jpg)
  - **Robot arm IK** <span class="ex-cpu">CPU</span>

    [`ik.py`](../../../../examples/control/ik.py)
  - —
  - Demonstrates how to use the built-in IK module in MotrixSim for inverse kinematics solving.
* - ![local_arm](/_static/images/examples/thumbs/local_arm.jpg)
  - **Build a simple arm** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`local_arm.py`](../../../../examples/control/local_arm.py)
  - —
  - A robotic arm composed of simple geometries and `joints`.
* - ![robotic_arm](/_static/images/examples/thumbs/robotic_arm.jpg)
  - **Arm pick and place** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`robotic_arm.py`](../../../../examples/control/robotic_arm.py)
  - —
  - The Stanford robotic arm uses a sequence of movement commands to pick and place a ball.
* - ![apple_grasp](/_static/images/examples/thumbs/apple_grasp.jpg)
  - **Grasp an apple** <span class="ex-cpu">CPU</span>

    [`apple_grasp.py`](../../../../examples/control/apple_grasp.py)
  - —
  - Replay a stem pinch, lift, placement, fruit-body grasp, and second lift. Automatically plays the 40-second sequence, with pause and resume controls. Results are printed to the terminal.
* - ![robot_locomotion](/_static/images/poster/go2_keyboard_control.jpg)
  - **Robot locomotion** <span class="ex-cpu">CPU</span>

    [`robot_locomotion.py`](../../../../examples/control/robot_locomotion.py)
  - `--robot go1|go2|g1|microduck` (default go2)
    `--scene playground|parlour|plane|stairs` (default playground; microduck only supports its bundled plane)
    `--lidar <profile>` (g1 / go1 / go2 only)
  - Keyboard control for quadrupeds and humanoids: arrow keys and WASD control walking and turning. Microduck uses a bundled ONNX walking policy and resets automatically when its trunk touches the floor.
* - ![g1_motion_tracking](/_static/images/poster/g1_motion_tracking.png)
  - **G1 motion tracking** <span class="ex-cpu">CPU</span>

    [`g1_motion_tracking.py`](../../../../examples/control/g1_motion_tracking.py)
  - —
  - G1 humanoid motion-tracking playback example. It loads the bundled reference motion and ONNX actor for single-environment playback.
* - ![rm65_open_cabinet](/_static/images/examples/thumbs/rm65_open_cabinet.jpg)
  - **Open a drawer with RM65** <span class="ex-cpu">CPU</span>

    [`rm65_open_cabinet.py`](../../../../examples/control/rm65_open_cabinet.py)
  - —
  - RM65 cabinet-opening policy example using an ONNX policy. [Demo video](/_static/videos/rm65_open_cabinet.mp4). Press `R` to reset and `ESC` to exit.
* - ![shadow_hand_repose](/_static/images/examples/thumbs/shadow_hand_repose.jpg)
  - **Reorient a cube with Shadow Hand** <span class="ex-cpu">CPU</span>

    [`shadow_hand_repose.py`](../../../../examples/control/shadow_hand_repose.py)
  - —
  - Shadow Hand cube reorientation policy example using an ONNX policy. [Demo video](/_static/videos/shadow_hand_repose.mp4). Press `R` to reset and `ESC` to exit.
* - ![osc](/_static/images/examples/thumbs/osc.jpg)
  - **Operational space control** <span class="ex-cpu">CPU</span>

    [`osc.py`](../../../../examples/control/osc.py)
  - —
  - Operational Space Control (OSC) interactive example, demonstrating how to use `OscSolver` with `IkChain` to control end-effector position and orientation via computed torques. Arrow keys and WASD to move target, Q/E to rotate, R to reset.
* - ![pick_and_place_panda_demo](/_static/images/examples/thumbs/pick_and_place_panda_demo.jpg)
  - **Shelf pick-and-place** <span class="ex-cpu">CPU</span>

    [`pick_and_place_panda_demo.py`](../../../../examples/motion_planning/pick_and_place_panda_demo.py)
  - `--seed <int>` · `--headless`
  - Franka Panda zero-via-point shelf demo: picks a can from a carton, attaches the payload, and places it upright on the third shelf using only two direct Cartesian goals. [Demo video](/_static/videos/motion_planning_shelf.mp4). See the [Motion Planning Guide](../main_function/motion_planning.md).
* - ![table_sort_panda_demo](/_static/images/examples/thumbs/table_sort_panda_demo.jpg)
  - **Tabletop sorting** <span class="ex-cpu">CPU</span>

    [`table_sort_panda_demo.py`](../../../../examples/motion_planning/table_sort_panda_demo.py)
  - `--rounds <N>` · `--seed <int>` · `--shuffle` · `--headless`
  - Franka Panda zero-via-point tabletop sorting demo: automatically arcs five items over a central obstacle wall of bottles, books, and a flower into target bowls. [Demo video](/_static/videos/motion_planning_table_sort.mp4). See the [Motion Planning Guide](../main_function/motion_planning.md).
* - ![washbasin_panda_demo](/_static/images/examples/thumbs/washbasin_panda_demo.jpg)
  - **Washbasin cup placement** <span class="ex-cpu">CPU</span>

    [`washbasin_panda_demo.py`](../../../../examples/motion_planning/washbasin_panda_demo.py)
  - `--rounds <N>` · `--seed <int>` · `--shuffle` · `--headless`
  - Franka Panda zero-via-point washbasin demo: automatically curves past articulated gooseneck taps to place three cups upright inside the sink. [Demo video](/_static/videos/motion_planning_washbasin.mp4). See the [Motion Planning Guide](../main_function/motion_planning.md).
* - ![go1](/_static/images/poster/go1.jpg)
  - **Go1 locomotion policy** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`go1.py`](../../../../examples/control/go1.py) · [GPU source](../../../../examples/gpu/go1.py)
  - —
  - Random motion of the Go1 quadruped robot, demonstrating how to integrate a neural network and use `.onnx` files.
* - ![go1_multi_task](/_static/images/examples/thumbs/go1_multi_task.jpg)
  - **Go1 multi-task control** <span class="ex-cpu">CPU</span>

    [`go1_multi_task.py`](../../../../examples/control/go1_multi_task.py)
  - —
  - Go1 quadruped multi-task policy example, supporting walking, handstand, footstand, and getup recovery mode switching. WASD to move, U for handstand, I for footstand, O for recovery, P to reset.
```

## Parallel Simulation

```{list-table}
:header-rows: 1
:class: longtable
:widths: 18 22 26 34

* - **Preview**
  - **Example**
  - **Arguments**
  - **Description**
* - ![parallelsim](/_static/images/examples/thumbs/parallelsim.jpg)
  - **Parallel environments** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`parallelsim.py`](../../../../examples/parallel/parallelsim.py) · [GPU source](../../../../examples/gpu/parallelsim.py)
  - —
  - Multi-environment parallel simulation; the GPU version generates batched random controls with a Warp kernel.
```

## Randomization

```{list-table}
:header-rows: 1
:class: longtable
:widths: 18 22 26 34

* - **Preview**
  - **Example**
  - **Arguments**
  - **Description**
* - ![randomize_mass](/_static/images/examples/thumbs/randomize_mass.jpg)
  - **Randomize body mass** <span class="ex-cpu">CPU</span>

    [`mass.py`](../../../../examples/randomize/mass.py)
  - —
  - Randomize rigid body mass from 0.1 kg to 500 kg across 16 parallel instances, demonstrating how mass affects falling dynamics.
* - ![randomize_friction](/_static/images/examples/thumbs/randomize_friction.jpg)
  - **Randomize surface friction** <span class="ex-cpu">CPU</span>

    [`friction.py`](../../../../examples/randomize/friction.py)
  - `--parameter slide / spin / roll`; `--headless`
  - Compare speed decay for a sliding block, spinning disc or rolling ball, varying one friction channel at a time.
* - ![Three friction channels in a Panda grasp](/_static/images/examples/thumbs/friction_grasp.jpg)
  - **Three friction channels in a Panda grasp** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`friction_grasp.py`](../../../../examples/randomize/friction_grasp.py)
  - `--gpu`, `--headless`
  - Compare a uniform ball slipping during lift, rotating relative to the tilting gripper and rolling after landing. GPU mode requires three-channel friction overrides.
* - ![randomize_armature](/_static/images/examples/thumbs/randomize_armature.jpg)
  - **Randomize joint armature** <span class="ex-cpu">CPU</span>

    [`armature.py`](../../../../examples/randomize/armature.py)
  - —
  - Randomize joint armature (virtual rotor inertia), showing how armature affects the natural frequency of a torsion-spring-driven arm.
* - ![joint_damping](/_static/images/examples/randomize_joint_damping_live.jpg)
  - **Compare joint damping** <span class="ex-cpu">CPU</span>

    [`joint_damping.py`](../../../../examples/randomize/joint_damping.py)
  - —
  - Compare passive joint damping decay in four CPU environments with live per-environment curves in a custom panel; verify runtime reassignment and reset with defaults or preserved overrides.
* - ![randomize_frictionloss](/_static/images/examples/thumbs/randomize_frictionloss.jpg)
  - **Randomize joint friction loss** <span class="ex-cpu">CPU</span>

    [`frictionloss.py`](../../../../examples/randomize/frictionloss.py)
  - —
  - Randomize joint frictionloss (Coulomb dry friction) from 0 to 200 N·m, demonstrating how friction can freeze a pendulum at different angles.
* - ![Joint dynamics during a UR5e transfer](/_static/images/examples/thumbs/joint_transfer.jpg)
  - **Joint dynamics during a UR5e transfer** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`joint_transfer.py`](../../../../examples/randomize/joint_transfer.py)
  - `--gpu`, `--headless`
  - Repeat one transfer to compare the effects of damping, armature and friction loss on positioning.
* - ![randomize_com](/_static/images/examples/thumbs/randomize_com.jpg)
  - **Center of mass and rolling** <span class="ex-cpu">CPU</span>

    [`com.py`](../../../../examples/randomize/com.py)
  - —
  - Randomize center of mass position within the cylinder cross-section, showing how COM offset affects rolling behavior.
* - ![inertia](/_static/images/examples/thumbs/inertia.jpg)
  - **Randomize inertia tensors** <span class="ex-cpu">CPU</span>

    [`inertia.py`](../../../../examples/randomize/inertia.py)
  - —
  - Randomize the complete link-local inertia tensor about the center of mass, showing how hinge-axis inertia changes a torsion-spring arm's oscillation period while mass and COM remain fixed.
* - ![Contact parameter comparison](/_static/images/examples/randomize_contact_response.webp)
   - [`contact_parameters.py`](../../../../examples/randomize/contact_parameters.py)
   - `--parameter response / impedance`; `--headless`
   - Compare soft-contact response and impedance through box settlement. See [Parameter Randomization](../main_function/randomization.md).
* - ![Actuator output bound comparison](/_static/images/examples/randomize_force_range.webp)
   - [`actuator_force_range.py`](../../../../examples/randomize/actuator_force_range.py)
   - `--headless`
   - Compare tracking error under different output torque bounds and the same position target, with measured curves and reset checks.
* - ![randomize_actuator_kp_kd](/_static/images/examples/thumbs/randomize_actuator_kp_kd.jpg)
  - **Randomize actuator PD gains** <span class="ex-cpu">CPU</span>

    [`actuator_kp_kd.py`](../../../../examples/randomize/actuator_kp_kd.py)
  - —
  - Randomize position actuator PD gains in a 4×4 grid with kp (10–120 N·m/rad) varying by row and kd (1–20 N·m·s/rad) by column, visualizing PD servo dynamics.
* - ![randomize_geom_size](/_static/images/examples/thumbs/randomize_geom_size.jpg)
  - **Randomize geometry size** <span class="ex-cpu">CPU</span>

    [`geom_size.py`](../../../../examples/randomize/geom_size.py)
  - —
  - Randomize collision and visual sizes of five geometry types (sphere, capsule, box, cylinder, ellipsoid), showing how size affects settling height and contact behavior.
* - ![geom_shape](/_static/images/examples/thumbs/geom_shape.jpg)
  - **Randomize geometry shape** <span class="ex-cpu">CPU</span>

    [`geom_shape.py`](../../../../examples/randomize/geom_shape.py)
  - —
  - Randomize primitive and compile-time Mesh selections across 16 parallel instances, synchronizing effective collision and visual geometry while exposing Mesh variant metadata.
* - ![randomize_gravity_direction](/_static/images/examples/thumbs/randomize_gravity_direction.jpg)
  - **Randomize gravity direction** <span class="ex-cpu">CPU</span>

    [`gravity_direction.py`](../../../../examples/randomize/gravity_direction.py)
  - —
  - Compare gravity directions in six transparent boxes. Cyan arrows show gravity and orange trails track the balls before and after wall contact.
```

## Viewer

```{list-table}
:header-rows: 1
:class: longtable
:widths: 18 22 26 34

* - **Preview**
  - **Example**
  - **Arguments**
  - **Description**
* - ![bloom_3d](/_static/images/examples/thumbs/bloom_3d.jpg)
  - **3D bloom** <span class="ex-cpu">CPU</span>

    [`bloom_3d.py`](../../../../examples/viewer/bloom_3d.py)
  - —
  - 3D bloom post-processing demo: halos of a rotating emissive carousel sweep through the frame. See the [Bloom guide](../render/bloom.md).
* - ![camera_control](/_static/images/examples/thumbs/change_camera_state.jpg)
  - **Control cameras** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`camera_control.py`](../../../../examples/viewer/camera_control.py)
  - —
  - Camera control API usage, showing how to enable/disable system and scene cameras, and get camera poses.
* - ![camera_viewport](/_static/images/examples/thumbs/camera_viewport.jpg)
  - **Camera viewports** <span class="ex-cpu">CPU</span>

    [`camera_viewport.py`](../../../../examples/viewer/camera_viewport.py)
  - —
  - Camera viewport widgets displaying different camera feeds with interactive controls for switching cameras, resizing, and repositioning viewports.
* - ![capture_segmentation](/_static/images/examples/thumbs/capture_segmentation.jpg)
  - **Capture segmentation images** <span class="ex-cpu">CPU</span>

    [`capture_segmentation.py`](../../../../examples/viewer/capture_segmentation.py)
  - —
  - Segmentation capture example, showing how to configure a scene camera as a Segmentation sensor to obtain semantic segmentation maps or the single-channel geom-id image. A UI panel switches modes at runtime and captured frames are displayed live in an on-screen image widget. See the [camera documentation](../render/camera.md).
* - ![viewport_camera_targets](/_static/images/examples/thumbs/viewport_camera_targets.jpg)
  - **Bind cameras to two viewports** <span class="ex-cpu">CPU</span>

    [`viewport_camera_targets.py`](../../../../examples/viewer/viewport_camera_targets.py)
  - —
  - Two-viewport camera binding demo, showing how to switch viewport bindings between system and scene cameras while the widget stays attached to its target. See the [camera documentation](../render/camera.md).
* - ![dynamic_texture_per_instance](/_static/images/examples/thumbs/dynamic_texture_per_instance.jpg)
  - **Per-instance dynamic textures** <span class="ex-cpu">CPU</span>

    [`dynamic_texture_per_instance.py`](../../../../examples/viewer/dynamic_texture_per_instance.py)
  - —
  - Per-instance dynamic texture demo: four camera-frustum-shaped objects each render their own dynamic texture on screen-plane billboards.
* - ![render_app_frame](/_static/images/examples/thumbs/render_app_frame.jpg)
  - **Switch render panels** <span class="ex-cpu">CPU</span>

    [`render_app_frame.py`](../../../../examples/viewer/render_app_frame.py)
  - —
  - RenderApp frame panel demo, showing how to swap UI controls dynamically when the parameter mode changes, and how to handle `RenderClosedError`.
* - ![ui_gallery](/_static/images/examples/thumbs/ui_gallery.jpg)
  - **UI gallery** <span class="ex-cpu">CPU</span>

    [`ui_gallery.py`](../../../../examples/viewer/ui_gallery.py)
  - —
  - Toggle Spot between standing and crouching using callbacks or per-frame queries. Explore layouts, built-in and custom widgets, and the view lifecycle.
* - ![gizmos](/_static/images/examples/thumbs/gizmos.jpg)
  - **Draw 3D gizmos** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`gizmos.py`](../../../../examples/viewer/gizmos.py)
  - —
  - Usage of the 3D gizmo drawing system, demonstrating how to draw spheres, cubes, capsules, arrows, grids, and other visualization helpers.
* - ![image_widget](/_static/images/examples/thumbs/image_widget.jpg)
  - **Interactive image panels** <span class="ex-cpu">CPU</span>

    [`image_widget.py`](../../../../examples/viewer/image_widget.py)
  - —
  - Image widget system usage, demonstrating how to display and interactively manipulate multiple image panels.
* - ![render_settings](/_static/images/examples/thumbs/render_settings.jpg)
  - **Render settings** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`render_settings.py`](../../../../examples/viewer/render_settings.py)
  - —
  - Rendering settings configuration example, demonstrating how to use `RenderSettings` to configure shadows, screen-space ambient occlusion (SSAO), and other rendering effects.
* - ![partial_rendering](/_static/images/examples/thumbs/partial_rendering.jpg)
  - **Selective batch rendering** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`partial_rendering.py`](../../../../examples/viewer/partial_rendering.py)
  - —
  - Selective rendering control in batch rendering, showing how to dynamically control visibility of specific scenes in multi-environment parallel simulation. Press A/D keys to toggle partial scene visibility, Q/E keys for all scenes.
* - ![share_lights_between_envs](/_static/images/examples/thumbs/share_lights_between_envs.jpg)
  - **Share lights across environments** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`share_lights_between_envs.py`](../../../../examples/viewer/share_lights_between_envs.py)
  - `--share_lights=False` disables light sharing
  - Light sharing optimization between environments, demonstrating how to share lights in parallel simulation to improve performance.
* - ![ssgi](/_static/images/poster/go2-ssgi.jpg)
  - **Screen-space global illumination** <span class="ex-cpu">CPU</span>

    [`ssgi.py`](../../../../examples/viewer/ssgi.py)
  - —
  - Screen Space Global Illumination (SSGI) rendering example, demonstrating how to use `RenderSettings` to enable high-quality SSGI rendering effects.
* - ![headless](/_static/images/examples/thumbs/empty.jpg)
  - **Headless rendering** <span class="ex-cpu">CPU</span>

    [`headless.py`](../../../../examples/viewer/headless.py)
  - `--no-wait` switches to async capture
  - Headless rendering example, demonstrating how to use `RenderApp(headless=True)` to run simulation without a window and batch-capture images via the system camera.
* - ![batch_camera_observations](/_static/images/examples/thumbs/batch_camera_observations.jpg)
  - **Batched camera observations** <span class="ex-cpu">CPU</span>

    [`batch_camera_observations.py`](../../../../examples/viewer/batch_camera_observations.py)
  - —
  - Batched headless rendering example using a Franka Emika Panda arm: each instance's seven arm joints get seeded random amplitudes, frequencies, and phases that are updated every frame, and each scene camera is captured; the CPU atlas is saved as a preview, while the GPU export buffer demonstrates one-time request, per-frame refresh, and optional DLPack/torch consumption. See the [camera guide](../render/camera.md).
* - ![g1_3dgs_locomotion](/_static/images/examples/thumbs/g1_3dgs.jpg)
  - **G1 in a 3DGS scene** <span class="ex-cpu">CPU</span>

    [`g1_3dgs_locomotion.py`](../../../../examples/viewer/g1_3dgs_locomotion.py)
  - —
  - G1 humanoid keyboard control in a 3D Gaussian Splatting scene, with a first-person head camera shown as an on-screen viewport widget, demonstrating multi-camera 3DGS rendering.
* - ![g1_3dgs_relighting](/_static/images/pro/g1-3dgs-relight-on.png)
  - **3DGS relighting and shadows** <span class="ex-cpu">CPU</span> <span class="ex-pro">PRO</span>

    [`3dgs_relighting.py`](../../../../examples/pro/3dgs_relighting.py)
  - —
  - PRO 3DGS example combining a proxy mesh, IBL, SSGI, relighting, and per-light shadow projection. Use the arrow keys to adjust the sun elevation and azimuth.
```

## Benchmark

```{list-table}
:header-rows: 1
:class: longtable
:widths: 18 22 26 34

* - **Preview**
  - **Example**
  - **Arguments**
  - **Description**
* - ![gyroscope](/_static/images/examples/thumbs/gyroscope.jpg)
  - **Gyroscope dynamics** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`gyroscope_mx.py`](../../../../examples/bench/gyroscope/gyroscope_mx.py)
  - —
  - Physical simulation of a gyroscope.
* - ![gyroscope_zero_gravity](/_static/images/examples/thumbs/gyroscope_zero_gravity.jpg)
  - **Zero-gravity gyroscope** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`gyroscope_zero_gravity_mx.py`](../../../../examples/bench/gyroscope_zero_gravity/gyroscope_zero_gravity_mx.py)
  - —
  - Gyroscope in a zero-gravity environment, demonstrating conservation of angular momentum.
* - ![newton_cradle](/_static/images/examples/thumbs/newton_cradle.jpg)
  - **Newton’s cradle** <span class="ex-cpu">CPU</span> <span class="ex-gpu">GPU</span>

    [`newton_cradle_mx.py`](../../../../examples/bench/newton_cradle/newton_cradle_mx.py)
  - —
  - Physical simulation of Newton's cradle.
* - ![grasp_shaking_test](/_static/images/examples/thumbs/grasp_shaking_test.jpg)
  - **Grasp stability test** <span class="ex-cpu">CPU</span>

    [`shake_test_mx.py`](../../../../examples/bench/grasp/shake_test_mx.py)
  - `--object cube|ball|bottle` (default cube) · `--noshake` disables shaking · `--record` records video

    Note: run this example as a module with `uv run python -m examples.bench.grasp.shake_test_mx`
  - Grasping and shaking test for the Franka Panda robotic arm, demonstrating how the arm grasps objects and maintains stability.
```
