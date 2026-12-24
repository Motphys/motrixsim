(external-force-example)=
# 🧲 External Forces and Torques

{bdg-success-line}`CPU`

Use `add_external_force` or `add_external_torque` to disturb a [link](../kinematics/link.md) for one physics step. Use `set_external_wrench` to maintain a force or torque across steps. You can combine the two inputs, for example to add a brief push on top of steady thrust.

```{video} /_static/videos/external_force.mp4
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

In the first trial, blue gets a single push, green a steady force and purple both. Straight orange arrows show forces, curved arrows show torques, and yellow marks the projected center of mass. The video interpolates motion between physics steps; the panel updates once per step.

Run the [external force lab](../../../../examples/physics/external_force_lab.py) from the repository root:

```bash
uv run python examples/physics/external_force_lab.py
```

Select **Duration**, **Force and torque** or **Clear and reset** on the right. Check **Pause**, press **Replay** to return to the start, then use **Step** to advance one step at a time.

(external-force-duration)=
## Forces across multiple steps

Write once before `model.step_n(data, 10)`. **A temporary force acts only during the first step. A persistent force acts during all ten.** The [lab model](../../../../examples/assets/external_force_lab.xml) uses 1 kg cubes, a 5 N push and a 0.1 s timestep. The numerical example below changes these parameters but keeps the same step counts.

```{figure} /_static/images/force_steps.svg
:alt: A temporary push lasts one step and a persistent push lasts ten. Combining them gives two pushes in the first step and one in each remaining step.

Each column is one physics step. Each colored block represents 125 N along world X. Blue marks a temporary input, green a persistent input, and gray no push. The last column shows velocity after ten steps.
```

The box has a mass of 125 kg and the timestep is 0.01 s. While the box is airborne, gravity affects only vertical velocity. Each colored block adds `125 N ÷ 125 kg × 0.01 s = 0.01 m/s` to the horizontal velocity. Combining the inputs gives 250 N for the first step and 125 N for each of the next nine, bringing the velocity to 0.11 m/s.

## Apply a temporary force or torque

Start Python from the repository root and load the [box model](../../../../examples/assets/box_on_plane.xml). Run the snippets in order.

```python
from motrixsim import SceneData, load_model

model = load_model("examples/assets/box_on_plane.xml")
data = SceneData(model)
box = model.get_link("box")

box.add_external_force(data, [125, 0, 0], local=False)
model.step_n(data, 10)
print(f"{data.dof_vel[0]:.3f} m/s")  # 0.010 m/s
```

Repeated `add` calls before a step accumulate forces and torques. Temporary inputs clear at the end of the next physics step. To spin the box about world Z, apply 5 N·m of torque before the next step:

```python
box.add_external_torque(data, [0, 0, 5], local=False)
model.step(data)
```

### Coordinate frames and application points

Both `add` methods use the link's local frame by default. Pass `local=False` to express force and torque directions in world coordinates. For an offset push, the example below specifies both the force and its application point in the local frame.

- **At the center of mass**: omit `point`. The horizontal force above passes through the center of mass and changes only linear velocity.
- **At an offset**: specify `point`. For example, `box.add_external_force(data, [125, 0, 0], point=[0, 0, 0.2])` pushes along local X at a point 0.2 m above the local origin. This box has its center of mass at the local origin, so the push also produces 25 N·m of torque about local Y.

```{figure} /_static/images/external_torque.jpg
:alt: A centered push translates the blue cube, a torque spins the green cube and an offset push does both to the purple cube.

In **Force and torque** mode, watch the white chevrons. Blue translates, green spins in place and purple does both. The 5 N push on purple acts 0.15 m from the center of mass, producing 0.75 N·m of torque.
```

## Apply a persistent force or torque

`set_external_wrench` sets six components at once: `[Fx, Fy, Fz, Tx, Ty, Tz]`. The first three specify force in N and the last three specify torque about the link's center of mass in N·m. All components use the **world frame**. Pass the values directly, without multiplying by the timestep. For batched simulations, the input shape is `(*data.shape, 6)`.

Start again from rest and maintain a force of 125 N along world X:

```python
data.reset(model)
box.set_external_wrench(data, [125, 0, 0, 0, 0, 0])
model.step_n(data, 10)
print(f"{data.dof_vel[0]:.3f} m/s")  # 0.100 m/s
```

The input stays active across subsequent `step` and `step_n` calls. Calling `set_external_wrench` again **replaces** all six components for that link. To reproduce the third row of the diagram, insert `box.add_external_force(data, [125, 0, 0], local=False)` just before `step_n` above.

## Clear a load or reset the simulation

**Stop pushing and preserve motion**: set the persistent force and torque to zero. After another ten steps in the steady-force example, the horizontal velocity remains 0.100 m/s.

```python
box.set_external_wrench(data, [0] * 6)
model.step_n(data, 10)
print(f"{data.dof_vel[0]:.3f} m/s")  # 0.100 m/s
```

**Start a new episode**: `data.reset(model)` restores the initial motion state and clears persistent loads for the reset instances, even with `reset_overrides=False`.

```{important}
Pending temporary inputs still apply once after a reset. Reset first, then submit disturbances for the new episode.
```
