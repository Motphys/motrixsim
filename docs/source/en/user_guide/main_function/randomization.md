# 🎲 Parameter Randomization

{bdg-success-line}`CPU: fully supported` {bdg-warning-line}`GPU: partially supported`

MotrixSim provides Domain Randomization capabilities, allowing you to set different physical parameters for each instance in multi-environment parallel simulations. This is essential for Sim-to-Real transfer and reinforcement learning training.

## Supported Randomization Parameters Overview

| Property           | Object       | Setter                           | Getter                                   | Data Shape                        | CPU | GPU |
| :----------------- | :----------- | :------------------------------- | :--------------------------------------- | :-------------------------------- | :-: | :-: |
| Mass               | `Link`       | `set_mass_override`              | `get_mass_override`                      | `(batch,)`                        | ✅  | ✅  |
| Center of Mass     | `Link`       | `set_center_of_mass_override`    | `get_center_of_mass_override`            | `(batch, 3)`                      | ✅  | ✅  |
| Inertia Tensor     | `Link`       | `set_inertia_override`           | `get_inertia_override`                   | `(batch, 6)`                      | ✅  | ❌  |
| Principal Inertia  | `Link`       | `set_principal_inertia_override` | —                                        | `(batch, 3)` + `(batch, 4)`       | ✅  | ❌  |
| Friction           | `Geom`       | `set_friction_override`          | `get_friction_override`                  | `(batch, 3)`                      | ✅  | ✅  |
| Contact Impedance  | `Geom`       | `set_contact_impedance_override` | `get_contact_impedance_override`         | `(batch, 5)`                      | ✅  | ✅  |
| Contact Response   | `Geom`       | `set_contact_response_override`  | `get_contact_response_override`          | `(batch, 2)`                      | ✅  | ✅  |
| Geom Size          | `Geom`       | `set_size_override`              | `get_size_override`                      | `(batch, N)`                      | ✅  | ✅  |
| Geom Active        | `Geom`       | `set_active_override`            | `get_active_override`                    | `(batch,)`                        | ✅  | ❌  |
| Geom Pose          | `Geom`       | `set_pose_override`              | `get_pos_override` / `get_quat_override` | `(batch, 3)` + `(batch, 4)`       | ✅  | ❌  |
| Armature           | `Joint`      | `set_armature_override`          | `get_armature_override`                  | `(batch,)`                        | ✅  | ✅  |
| Friction Loss      | `Joint`      | `set_frictionloss_override`      | `get_frictionloss_override`              | `(batch,)`                        | ✅  | ✅  |
| Passive Damping    | `Joint`      | `set_damping_override`           | `get_damping_override`                   | `(batch,)`                        | ✅  | ✅  |
| Kp Gain            | `Actuator`   | `set_kp_override`                | `get_kp_override`                        | `(batch,)`                        | ✅  | ✅  |
| Damping (Kd)       | `Actuator`   | `set_damping_override`           | `get_kd_override`                        | `(batch,)`                        | ✅  | ✅  |
| Output Force Range | `Actuator`   | `set_force_range_override`       | `get_force_range_override`               | `(batch, 2)`                      | ✅  | ❌  |
| Gravity            | `SceneModel` | `set_gravity_override`           | `get_gravity_override`                   | `(batch, 3)`                      | ✅  | ✅  |

```{note}
All override methods act on `SceneData` and do not modify the `SceneModel` itself. This allows the same model to use different parameters across different instances.
```

```{note}
On the GPU, you can set and read gravity, joint parameters, geom friction, geom size, contact impedance, and contact response per environment. The getters for these parameters return a `warp.array`. Call `.numpy()` to copy the result to the host.

The GPU supports size overrides for spheres, capsules, cylinders, and boxes. Contact impedance and response overrides apply to soft contacts that use the impedance model.

Actuator Kp and damping overrides only apply to position actuators targeting a joint or floating_base. Other actuator types such as Motor and Velocity, as well as tendon / link targets, raise `ValueError`.
```

## Core Concept

Parameter randomization is implemented through the **Override API**. Overrides act on `SceneData` rather than `SceneModel`, meaning different simulation instances of the same model can have different physical parameters without reloading the model.

Basic usage pattern:

```python
# Create batch simulation data
data = mtx.SceneData(model, batch=(16,))

# Get model object
link = model.get_link("body_name")

# Set override (shape includes batch dimension)
mass = np.random.uniform(0.1, 10.0, size=(16,))
link.set_mass_override(data, mass)

# Read override
mass_get = link.get_mass_override(data)
```

## Supported Randomization Parameters

### Link Parameters

#### Mass Randomization

Use `Link.set_mass_override` to modify link mass. Mass, center of mass, and the inertia tensor about the center of mass are independent runtime properties, so changing mass does not implicitly scale the inertia tensor.

```{figure} /_static/images/examples/randomize_mass.jpg
:width: 100%
:align: center
```

```{literalinclude} ../../../../examples/randomize/mass.py
:language: python
:dedent:
:lines: 27-47
```

Full example: [`examples/randomize/mass.py`](../../../../examples/randomize/mass.py)

#### Center of Mass Randomization

Use `Link.set_center_of_mass_override` to modify link center of mass position, affecting rotational behavior and stability.

```{figure} /_static/images/examples/randomize_com.jpg
:width: 100%
:align: center
```

```python
com_offset = np.zeros((16, 3), dtype=np.float32)
com_offset[:, 0] = np.random.uniform(-0.25, 0.25, 16)
link.set_center_of_mass_override(data, com_offset)
```

Full example: [`examples/randomize/com.py`](../../../../examples/randomize/com.py)

#### Inertia Tensor Randomization

Use `Link.set_inertia_override` to set the rotational inertia tensor about the current center of mass in the link local frame. The six components are ordered like MJCF `fullinertia`: `[Ixx, Iyy, Izz, Ixy, Ixz, Iyz]`. The input shape is `(6,)` for broadcast or `(*data.shape, 6)` for per-instance values. Mass and center of mass remain unchanged.

```python
periods = np.linspace(2.5, 8.0, 16, dtype=np.float32)
omega = 2 * np.pi / periods
axis_inertia = (stiffness + np.sqrt(stiffness**2 - damping**2 * omega**2)) / (2 * omega**2)
inertia = np.zeros((16, 6), dtype=np.float32)
inertia[:, 0] = axis_inertia  # Ixx
inertia[:, 1] = axis_inertia  # Iyy
inertia[:, 2] = axis_inertia  # Izz
link.set_inertia_override(data, inertia)
```

Full example: [`examples/randomize/inertia.py`](../../../../examples/randomize/inertia.py)

#### Principal Inertia Randomization

Use `Link.set_principal_inertia_override` to randomize the inertia tensor through its principal moments and principal axes orientation. This is a convenience over `set_inertia_override`: the inputs are combined atomically into `I = R @ diag(principal_moments) @ R.T` about the current center of mass in the link local frame. `principal_moments` has shape `(3,)` or `(*data.shape, 3)`, and `principal_axes` is an `[x, y, z, w]` quaternion rotating principal-frame axes into the link local frame, with shape `(4,)` or `(*data.shape, 4)`. The quaternion is normalized internally, and each argument may independently be broadcast or per-instance.

```python
moments = np.zeros((16, 3), dtype=np.float32)
moments[:, 0] = axis_inertia
moments[:, 1] = axis_inertia * np.random.uniform(1.0, 1.4, 16)
moments[:, 2] = axis_inertia * np.random.uniform(1.0, 1.4, 16)

angles = np.random.uniform(-np.pi, np.pi, 16).astype(np.float32)
axes = np.zeros((16, 4), dtype=np.float32)
axes[:, 2] = np.sin(angles / 2)
axes[:, 3] = np.cos(angles / 2)

link.set_principal_inertia_override(data, moments, axes)
```

Read back the effective tensor with `get_inertia_override`, which stays the canonical getter: when the principal moments have repeated roots, the principal axes are not unique, so no principal-form getter is provided.

### Geometry Parameters

#### Friction Randomization

Use `Geom.set_friction_override` to change a geom's friction coefficients. Both CPU and GPU accept a three-component vector `(slide, spin, roll)`, either `(3,)` to broadcast or `(batch, 3)` for per-world values. Rows with negative or non-finite components keep their previous values, and explicit `<pair>` contacts still use their own pair material.

Run one channel at a time from the repository root. The four environments start at the same speed. Only the selected coefficient increases from left to right. Higher friction produces a faster drop in speed. The spinning and rolling examples use `condim="4"` and `condim="6"`, respectively.

```bash
uv run python examples/randomize/friction.py --parameter slide
uv run python examples/randomize/friction.py --parameter spin
uv run python examples/randomize/friction.py --parameter roll
```

```{video} /_static/videos/randomize/friction.mp4
:poster: ../../_static/images/examples/randomize_friction.jpg
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

Sliding friction: compare travel distances and linear speeds.

```{video} /_static/videos/randomize/friction_spin.mp4
:poster: ../../_static/images/examples/randomize_friction_spin.webp
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

Torsional friction: follow the disc markers and angular speed curves.

```{video} /_static/videos/randomize/friction_roll.mp4
:poster: ../../_static/images/examples/randomize_friction_roll.webp
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

Rolling friction: compare rolling distances and linear speeds.

```python
geom = model.get_geom("sample")
frictions = np.zeros((4, 3), dtype=np.float32)
frictions[:, 0] = [0.01, 0.04, 0.08, 0.16]  # slide friction
geom.set_friction_override(data, frictions)
```

Full example: [`examples/randomize/friction.py`](../../../../examples/randomize/friction.py)

#### Three friction channels in a Panda grasp

The Panda picks up a uniform solid ball. The gripper tilts 45° about the pinch axis, returns upright, then opens while moving forward. Fingertip contact gives the ball its forward speed. All four environments use the same commands and initial state, with `condim="6"` on the fingertips and landing pad.

```bash
uv run python examples/randomize/friction_grasp.py
```

```{video} /_static/videos/randomize/friction_grasp.mp4
:poster: ../../_static/images/examples/friction_grasp.jpg
:playsinline:
:muted:
:loop:
:width: 100%
```

The dashed traces show the reference. Each column reduces one friction parameter.

- **Left, fingertip sliding friction.** The ball slips during the lift and its height drops.
- **Middle, fingertip spin friction.** The ball lags behind the tilting gripper. The plot shows the magnitude of their relative angle and holds the reading when the fingers start to open.
- **Right, rolling friction on the pad.** The ball lands with forward speed and rolls farther with less resistance. The plot measures horizontal displacement of the ball center from 3.30 s, after the short drop and initial slip.

See [`friction_grasp.py`](../../../../examples/randomize/friction_grasp.py).

#### Contact Impedance and Response Randomization

{bdg-success-line}`CPU: fully supported` {bdg-success-line}`GPU: fully supported`

For soft contacts, use `Geom.set_contact_response_override` to set the contact spring's response time and damping ratio, and `Geom.set_contact_impedance_override` to set its impedance profile. Assign different parameters to environments sharing one model to compare support deflection and rebound.

This model starts a 1 kg box just touching the ground. The box has `priority="1"`, higher than the ground, so these contacts use the box's parameters. Run the Python snippet from the repository root to load the model and set contact responses in four environments:

```{literalinclude} ../../../../examples/assets/randomize/contact_parameters.xml
:language: xml
```

```python
import motrixsim as mx
import numpy as np

model = mx.load_model("examples/assets/randomize/contact_parameters.xml")
data = mx.SceneData(model, batch=(4,))
geom = model.get_geom("box_geom")
response = np.array([[0.02, 1.0], [0.04, 1.0], [0.08, 1.0], [0.16, 1.0]], dtype=np.float32)
geom.set_contact_impedance_override(data, [0.5, 0.5, 0.01, 0.5, 2.0])
geom.set_contact_response_override(data, response)
np.testing.assert_allclose(geom.get_contact_response_override(data), response)
```

- **Response `[timeconst, dampratio]`**: the time constant is in seconds and the damping ratio is dimensionless; both must be finite and positive. At fixed damping ratio and impedance, a larger time constant reduces the contact spring stiffness. The boxes in this example settle deeper into the floor. Changing response preserves the impedance profile.
- **Impedance `[d0, dmax, width, middle, power]`**: `d0` and `dmax` set the profile's endpoints; `width` is the transition width in constraint violation units (meters here), while `middle` and `power` control its shape. All components must be finite, with `d0 ∈ [0, 1]`, `dmax ∈ (0, 1]`, `width > 0`, `middle ∈ (0, 1)`, and `power ≥ 1`. Changing impedance preserves the contact spring.

The `body/geom` attributes in [MJCF](../getting_started/mjcf_reference.md) set model defaults that you can override per environment at runtime:

| MJCF attribute | Runtime parameter |
| --- | --- |
| `solref="timeconst dampratio"` | `contact_response=[timeconst, dampratio]` |
| `solimp="d0 dmax width middle power"` | `contact_impedance=[d0, dmax, width, middle, power]` |

`solref` also accepts negative values to specify stiffness and damping directly. `set_contact_response_override` accepts only the positive form.

To compare impedance alone, set the same response `[0.08, 1.0]` and assign constant impedance profiles per environment:

```python
geom.set_contact_response_override(data, [0.08, 1.0])
impedance = np.array([[d, d, 0.01, 0.5, 2.0] for d in [0.2, 0.5, 0.8, 0.95]], dtype=np.float32)
geom.set_contact_impedance_override(data, impedance)
np.testing.assert_allclose(geom.get_contact_impedance_override(data), impedance)
```

To use the same parameters in every environment in the current data view, pass a response of shape `(2,)` or an impedance profile of shape `(5,)`. For per-environment settings, use `(*data.shape, 2)` for response and `(*data.shape, 5)` for impedance.

Getters return effective values, falling back to model defaults. On the CPU, the properties `geom.contact_response` and `geom.contact_impedance` read compiled model defaults.

Usage constraints:

- These APIs apply to impedance soft contacts. For hard contacts, setters preserve the previous values and getters raise `ValueError`. Explicit `contact/pair` entries use their own parameters, configured in the model.
- Effective contact parameters also depend on the two participating geoms and their priorities. The GPU stores overrides per geom. On the CPU, if several geoms share a physics material slot, the last value written to that slot applies to all of them. MJCF visual `material` references are separate from physics material slots.
- If the values for an environment are invalid, that environment keeps its previous settings; shape mismatches raise `ValueError`. Read back the result to check a write. Time constants are used as supplied: select stable values for your timestep. This example uses 0.002 s.
- Compiled response values are derived from spring coefficients. Springs that cannot be represented by finite positive response values return the diagnostic `dampratio=-1`; such values cannot be passed straight back to the response setter.

Run the two comparisons separately from the repository root:

```bash
uv run python examples/randomize/contact_parameters.py --parameter response
uv run python examples/randomize/contact_parameters.py --parameter impedance
```

Each window repeats a three-second experiment. With `response`, final box center heights are approximately 0.248, 0.242, 0.219, and 0.124 m: larger time constants produce deeper settlement. With `impedance`, final heights are approximately 0.200, 0.219, 0.237, and 0.247 m: higher constant impedance produces less settlement. The chart shows box heights read from the simulation. Soft-contact settlement is deliberately exaggerated to make the effect visible.

```{video} /_static/videos/randomize/contact_response.mp4
:poster: ../../_static/images/examples/randomize_contact_response.webp
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

Dashed lines mark the initial top edges and solid lines mark the floor. The readouts below show the time constant and current center height in the same left-to-right order.

```{video} /_static/videos/randomize/contact_impedance.mp4
:poster: ../../_static/images/examples/randomize_contact_impedance.webp
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

Impedance increases from left to right and the boxes settle less.

Add `--headless` to run once and check physical ordering, getters, and both reset choices. `data.reset(model, reset_overrides=False)` preserves overrides; `data.reset(model)` restores model defaults. Full example: [`contact_parameters.py`](../../../../examples/randomize/contact_parameters.py).

#### Geometry Size Randomization

On the CPU, call `set_size_override` on the geometry subclass to change the collision shape's size. On the GPU, call `Geom.set_size_override`. Size overrides for ellipsoids are available only on the CPU.

```{figure} /_static/images/examples/randomize_geom_size.jpg
:width: 100%
:align: center

Each row shows one shape. The seven columns sample progressively larger size bands from left to right. The shapes are resampled and dropped every 2.5 s.
```

| Geometry Type   | Size Dims | Meaning             |
| :-------------- | :-------- | :------------------ |
| `GeomSphere`    | 1         | Radius              |
| `GeomCapsule`   | 2         | Radius, half-height |
| `GeomCuboid`    | 3         | X/Y/Z half-extents  |
| `GeomCylinder`  | 2         | Radius, half-height |
| `GeomEllipsoid` | 3         | X/Y/Z semi-axes     |

```python
from motrixsim import GeomSphere

sphere = model.get_geom("sphere")
assert isinstance(sphere, GeomSphere)
radii = np.linspace(0.2, 0.55, 7, dtype=np.float32)[:, None]
sphere.set_size_override(data, radii)
```

Full example: [`examples/randomize/geom_size.py`](../../../../examples/randomize/geom_size.py)

#### Geometry Shape Randomization

Use `Geom.set_shape_override` to select a primitive collision and visual shape independently for each batch instance. Primitive ids follow `Shape.types()`. Every array argument (`shape`, `size`, `variant`) must have the same batch dimension as `data`; single-value broadcasting is not accepted. Mesh candidates must be registered on the scene before building the model via `msd.World.mesh_variant_sets` (each a `msd.GeometryMeshVariantSet` holding an ordered `meshes` list), and a geometry references one set by name through `msd.Geometry.mesh_variant_set`; selection then passes the set-local ordinal. `model.mesh_variant_sets` returns each set's ordered candidate asset names (position is the ordinal), and persisted configurations should store asset names and resolve them to ordinals at use time. MJCF does not currently expose a variant declaration syntax.

```python
from motrixsim import DisjointIndices, Shape

# One Shape ordinal per data instance; the length must match the data batch.
shape_ids = np.resize(
    np.array([Shape.Sphere, Shape.Cylinder, Shape.Capsule, Shape.Cuboid], dtype=np.int64),
    16,
)
geom.set_shape_override(data, shape_ids)

# Select a mesh candidate by its set-local ordinal; candidate asset names are
# positionally indexed.
candidates = model.mesh_variant_sets[geom.mesh_variant_set]
geom.set_shape_override(
    data[DisjointIndices([0])],
    np.array([Shape.Mesh], dtype=np.int64),
    variant=np.array([candidates.index("tetra")], dtype=np.int64),
)
```

`RenderApp.sync(data)` updates the visual geometry to match the effective selection. Mesh variants render their source meshes; collision cooking hulls remain an internal physics representation.

#### Geometry active randomization

`Geom.set_active_override` makes a geom absent for selected instances (no collision, no raycast hit, no rendering). It is orthogonal to the shape selection, accepted for every geom (including non-switchable Plane/HField/SDF/mesh geoms), and keeps the shape/size/pose overrides while inactive — re-enabling restores them. Use it for slots that exist in the canonical model but are missing from some instances' asset variants (e.g. headless tools).

```python
# Mixed absence: instance 0 has no head part, instance 1 is normal.
geom.set_active_override(data, np.array([False, True]))
# Scalar broadcast: disable / enable every instance.
geom.set_active_override(data, False)
```

`get_active_override(data)` returns a `(*data.shape,)` boolean array. The flag does not couple to mass properties; combine it with `Link.set_inertia_override` when needed.

Full example: [`examples/randomize/geom_shape.py`](../../../../examples/randomize/geom_shape.py)

#### Geometry pose randomization

`Geom.set_pose_override` replaces the per-instance local `pos`/`quat` (the mounting pose relative to the parent link). The pose is a replacement: it is orthogonal to the shape/size selections, and a mesh candidate's own asset transform still composes on top. `pos` accepts a `(3,)` broadcast or `(*data.shape, 3)`; `quat` is `[i, j, k, w]` order and accepts `(4,)` or `(*data.shape, 4)`, normalized internally. Instances with invalid input (NaN translation or zero-norm quaternion) are silently ignored.

```python
geom.set_pose_override(
    data,
    np.array([[0.0, 0.0, 0.05], [0.0, 0.0, -0.05]], dtype=np.float32),
    np.array([[0, 0, 0, 1], [0, 0, 0, 1]], dtype=np.float32),
)
```

The getters `get_pos_override(data)` / `get_quat_override(data)` return `(*data.shape, 3)` and `(*data.shape, 4)` (`[i, j, k, w]`) respectively, with optional `out=` pre-allocated buffers.

### Joint Parameters

#### Armature Randomization

Use `Joint.set_armature_override` to modify joint armature (virtual rotor inertia), affecting joint dynamic response speed.

```{video} /_static/videos/randomize/armature.mp4
:poster: ../../_static/images/examples/randomize_armature.jpg
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

From left to right, the periods are about 4, 6, 8 and 10 seconds. Compare the number of cycles in each trace.

```python
joint = model.get_joint("rotor_joint")
armature = np.array([0.13, 1.39, 3.16, 5.44], dtype=np.float32)
joint.set_armature_override(data, armature)
```

Full example: [`examples/randomize/armature.py`](../../../../examples/randomize/armature.py)

#### Joint Frictionloss Randomization

Use `Joint.set_frictionloss_override` to modify Coulomb dry friction at the joint, affecting joint resistance characteristics.

```{video} /_static/videos/randomize/frictionloss.mp4
:poster: ../../_static/images/examples/randomize_frictionloss.jpg
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

All four pendulums start at the same angle. Compare how often they cross the dashed vertical line and where they settle.

```python
joint = model.get_joint("pendulum_hinge")
frictionloss = np.array([0, 20, 90, 200], dtype=np.float32)
joint.set_frictionloss_override(data, frictionloss)
```

Full example: [`examples/randomize/frictionloss.py`](../../../../examples/randomize/frictionloss.py)

#### Passive Joint Damping Randomization

{bdg-success-line}`CPU: fully supported` {bdg-success-line}`GPU: fully supported`

Use `Joint.set_damping_override` to set passive viscous damping, with resisting torque `-c * qvel` and a hinge coefficient in N·m·s/rad. This acts on the joint itself; use `Actuator.set_damping_override` for a position actuator's Kd gain.

The fragment below uses the example's four-environment model and `rotor_joint`. Inputs support scalar broadcast or an array of shape `(*data.shape,)`; the getter returns the effective damping per environment.

```python
joint = model.get_joint("rotor_joint")
damping = np.array([0.0, 0.3, 1.0, 2.0], dtype=np.float32)
joint.set_damping_override(data, damping)
print(joint.get_damping_override(data))

# Reassign during motion; the next step uses the new coefficients
joint.set_damping_override(data, damping[::-1].copy())

# Reset state while keeping damping overrides
data.reset(model, reset_overrides=False)
# Reset state and restore model default damping (joint.damping)
data.reset(model)
```

Run the complete example from the repository root:

```bash
uv run python examples/randomize/joint_damping.py
```

Four rotors start from identical states; higher damping produces faster amplitude decay. The example cycles through different damping, runtime reassignment, reset preserving overrides, and reset restoring defaults. Each phase lasts six seconds; close the window to exit. The chart below shows angular displacement from equilibrium for the current phase. All four trajectories coincide after default damping is restored.

```{video} /_static/videos/randomize/joint_damping_live.mp4
:poster: ../../_static/images/examples/randomize_joint_damping_live.jpg
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

The video shows the first phase. Dashed lines mark equilibrium, and each rotor matches the color of its deflection curve.

Full example: [`examples/randomize/joint_damping.py`](../../../../examples/randomize/joint_damping.py).

#### Joint dynamics during a UR5e transfer

A UR5e carries a 1 kg load fixed to its wrist. With five joints locked, the base joint receives the same 90° command in four trials. Press `N` to advance from the reference to lower damping, higher armature and higher friction loss.

```bash
uv run python examples/randomize/joint_transfer.py
```

```{video} /_static/videos/randomize/joint_transfer.mp4
:poster: ../../_static/images/examples/joint_transfer.jpg
:playsinline:
:muted:
:loop:
:width: 100%
```

Compare the orange measured angle with the blue reference. Lower damping causes overshoot and oscillation. Higher armature slows the initial motion. Higher friction loss makes the load stop short. Position error is the horizontal distance between the center of the load and the center of the green target.

See [`joint_transfer.py`](../../../../examples/randomize/joint_transfer.py).

### Actuator Parameters

#### Kp/Kd Randomization

Use `Actuator.set_kp_override` and `Actuator.set_damping_override` to modify the proportional and derivative gains of position actuators.

```{figure} /_static/images/examples/randomize_actuator_kp_kd.jpg
:width: 100%
:align: center
```

```python
actuator = model.get_actuator("servo")
kp = np.array([10.0, 30.0, 60.0, 120.0], dtype=np.float32)
kd = np.array([1.0, 3.0, 8.0, 20.0], dtype=np.float32)
actuator.set_kp_override(data, kp)
actuator.set_damping_override(data, kd)
```

Full example: [`examples/randomize/actuator_kp_kd.py`](../../../../examples/randomize/actuator_kp_kd.py)

#### Output Force and Torque Range Randomization

{bdg-success-line}`CPU: fully supported` {bdg-danger-line}`GPU: unsupported`

Use `Actuator.set_force_range_override` to set output bounds `[lower, upper]` per environment. For a position actuator, the control input is a target position and these bounds limit the force or torque computed by the servo. For a motor, they limit its output. This override applies to all actuator types, including actuators whose model has no output bounds.

The following setup reuses the position-servo pendulum model. All four environments have the same target angle; only the output torque limit changes:

```python
import motrixsim as mx
import numpy as np

model = mx.load_model("examples/assets/randomize/servo_pendulum.xml")
TARGET = 0.8  # rad
```

```{literalinclude} ../../../../examples/randomize/actuator_force_range.py
:language: python
:dedent:
:start-after: "# tag::force_override[]"
:end-before: "# end::force_override[]"
```

Pass `[lower, upper]` with shape `(2,)` to apply the same torque limits to every environment. To set separate limits for each environment, pass an array of shape `(*data.shape, 2)`.

Both bounds must be finite and `lower <= upper`. If either condition fails for an environment, it keeps its previous bounds. A shape mismatch raises `ValueError`.

`get_force_range_override` returns the effective bounds for each environment without changing the model property `actuator.force_range`. If the model has no limits, the getter returns `[-inf, inf]` by default. Since the setter accepts only finite values, use `data.reset(model)` to restore unlimited output.

Run from the repository root:

```bash
uv run python examples/randomize/actuator_force_range.py
```

The window repeats a three-second experiment from the same initial state. All four environments track a target of 0.8 rad. With torque limits of 5, 20, 80, and 320 N·m, the joint angles after three seconds are approximately 0.041, 0.160, 0.236, and 0.236 rad, respectively.

The position controller requests a peak torque of about 32 N·m in this experiment. Limits of 5 and 20 N·m clip the output and increase tracking error. The 80 N·m limit already exceeds the torque required throughout the motion, so raising it to 320 N·m leaves the entire trajectory unchanged. Gravity still causes a steady-state offset from the target angle.

```{video} /_static/videos/randomize/force_range.mp4
:poster: ../../_static/images/examples/randomize_force_range.webp
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

The chart below shows measured joint angles. The solid 80 N·m trace and the dashed 320 N·m trace overlap.

Add `--headless` to check physical ordering and reset. `data.reset(model, reset_overrides=False)` preserves the bounds; `data.reset(model)` restores model bounds, state, and control inputs. Set the target control again after resetting. Full example: [`actuator_force_range.py`](../../../../examples/randomize/actuator_force_range.py).

### Scene Parameters

#### Gravity Direction Randomization

Use `SceneModel.set_gravity_override` to modify the gravity vector for each instance.

```{video} /_static/videos/randomize/gravity_direction.mp4
:poster: ../../_static/images/examples/randomize_gravity_direction.jpg
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

Cyan arrows show gravity and orange trails record the ball paths. The six environments resample directions every 2.5 s at a fixed magnitude of 6 m/s².

```python
gravity = np.random.randn(6, 3).astype(np.float32)
gravity /= np.linalg.norm(gravity, axis=1, keepdims=True)
gravity *= 6.0
model.set_gravity_override(data, gravity)
```

Full example: [`examples/randomize/gravity_direction.py`](../../../../examples/randomize/gravity_direction.py)
