# 🔩 Joint

{bdg-success-line}`CPU: fully supported` {bdg-warning-line}`GPU: partially supported`

A joint defines the degrees of freedom (DoF) between its associated rigid body ([Body](body.md)) and its parent body. Each rigid body can define multiple joints to combine various degrees of freedom. If a body does not define any joints, it is rigidly connected to its parent. Joints cannot be defined in the world body. The state data (position, velocity) of joints is stored in [SceneData](../main_function/scene_data.md). Since joints can define different numbers of DoF, the length of the state data varies accordingly.

## Joint Types

```{list-table}
   :header-rows: 1
   :widths: 16 18 14 10 42
   * - Type
     - DoF
     - Rotation Representation
     - Limits
     - Description
   * - Slide Joint
     - 1 translation
     - None
     - Configurable
     - Defined by joint position and sliding direction.
   * - Hinge Joint
     - 1 rotation
     - Angle
     - Configurable
     - Rotates about a specified axis and position; this is the default joint type.
   * - Ball Joint
     - 3 rotations
     - Quaternion
     - Configurable
     - Rotates about a specified point; can be combined with slide joints, but cannot be combined with ball, hinge, or screw joints on the same body.
   * - Screw Joint
     - 1 coupled (rotation + axial translation)
     - Angle (rad)
     - Configurable
     - Rotates about a specified axis with rigidly coupled translation along the same axis ($s = h \cdot q$), with optional axial-load-dependent thread self-locking friction; can be combined with slide joints, cannot be combined with a ball joint on the same body; CPU only.
```

Unlike Mujoco, the `<freejoint>` element in an mjcf file is parsed as a [FloatingBase](floating_base.md) in MotrixSim.

(screw-joint)=
### Screw Joint

A screw joint rigidly couples rotation about an axis with translation along the same axis ($s = h \cdot q$, where $h$ is MJCF `pitch` in m/rad and the lead per revolution is $2\pi h$), with optional axial-load-dependent thread self-locking friction. When `screwthreadfriction` ($\mu$), `screwthreadradius` ($r$), and `screwthreadangle` (flank half-angle $\alpha$, default $30^\circ$) are configured, the joint stays self-locked under axial load after motor torque is removed if the effective friction $\mu' = \mu / \cos\alpha$ exceeds the lead-angle tangent $\tan\psi = |h| / r$; when $\mu' < \tan\psi$, axial load backdrives the joint. See {ref}`MotrixSim MJCF Reference · joint <worldbody-joint-pitch>` for attribute definitions.

```{video} /_static/videos/screw_joint.mp4
:caption: Three-screw self-locking vs. backdriving comparison (Gravity Self-Lock Compare, 1x real-time, 8.252 s simulation). During the first 4 s all three mechanisms advance and brake to rest, with Station B nuts advancing at a 1:8 axial speed ratio under equal angular velocity. After bolt torque is removed at t = 5.0 s (Bolt off), Station A Bolt (M24×3, LOCK) remains seated at -9.85 mm with 0.550 mm washer compression and 7.70 N clamp force. After nut torques are removed at t = 6.0 s (Nuts off), Station B Steel nut (M20×1.5, LOCK) holds stationary at -3.67 mm, while Station B Brass four-start nut (+12 mm/rev lead, FREE) backdrives under gravity and descends to -50.00 mm at t = 8.252 s.
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

Run the interactive bench example [`examples/physics/screw_joint.py`](../../../../examples/physics/screw_joint.py) from the repository root to switch between automatic comparison, manual torque drive, target turns, and axial push tests, or toggle thread friction to compare locking behavior:

```bash
uv run python examples/physics/screw_joint.py
```

## Configuration Example

Joints are configured via MJCF files. See [`examples/assets/joint.xml`](../../../../examples/assets/joint.xml) for reference.

[Explanation of MJCF joint-related tags](https://mujoco.readthedocs.io/en/stable/XMLreference.html#body-joint) · {ref}`MotrixSim MJCF Reference · joint <worldbody-joint>`

## API Usage Example

Load an MJCF file in MotrixSim to create a scene and data:

```{literalinclude} ../../../../examples/physics/joint.py
:language: python
:dedent:
:start-after: "# tag::init[]"
:end-before:  "# end::init[]"
```

Access all joints in the scene:

```{literalinclude} ../../../../examples/physics/joint.py
:language: python
:dedent:
:start-after: "# tag::access_all[]"
:end-before:  "# end::access_all[]"
```

Get joint index and access by joint name:

```{literalinclude} ../../../../examples/physics/joint.py
:language: python
:dedent:
:start-after: "# tag::joint_index[]"
:end-before:  "# end::joint_index[]"
```

Get the value and velocity of the DoF associated with a joint:

```{literalinclude} ../../../../examples/physics/joint.py
:language: python
:dedent:
:start-after: "# tag::joint_dof_pos_vel[]"
:end-before:  "# end::joint_dof_pos_vel[]"
```

Get joint limits:

```{literalinclude} ../../../../examples/physics/joint.py
:language: python
:dedent:
:start-after: "# tag::joint_limits[]"
:end-before:  "# end::joint_limits[]"
```

Set joint position and velocity:

```{literalinclude} ../../../../examples/physics/joint.py
:language: python
:dedent:
:start-after: "# tag::set_pos_vel[]"
:end-before:  "# end::set_pos_vel[]"
```

For the complete code, see [joint.py](../../../../examples/physics/joint.py)

## GPU Differences

| Joint Type | CPU | GPU | Notes |
| --- | :-: | :-: | --- |
| Slide Joint | ✅ | ✅ | 1-DoF translation |
| Hinge Joint | ✅ | ✅ | 1-DoF rotation |
| Ball Joint | ✅ | ✅ | 3-DoF rotation (quaternion) |
| Screw Joint | ✅ | ❌ | Coupled rotation–translation and thread self-locking friction are currently CPU-only |

## API Reference

For more APIs related to Joint, see [`Joint API`]

[`Joint API`]: motrixsim.Joint
