(step-observation-timing)=
# ⏱️ Simulation Stepping and Observation Timing

{bdg-success-line}`CPU`

**On the CPU, we recommend `model.step(data, post_kinematics=True)`.** When the call returns, DoF state, link poses and velocities, and purely kinematic readings such as joint position all describe the end of the step. Contact forces and raycast images update at different stages. The next step can reuse this result.

## Simulation time and timestep

Let `t` be the current simulation time and `Δt` the model timestep, `model.options.timestep`. One successful `step` advances time to `t + Δt`. A successful `step_n(data, n)` runs n physics steps and advances time to `t + n × Δt`. For the steps affected by a single force input, see {ref}`Forces across multiple steps <external-force-duration>`.

This guide uses [SceneData](scene_data.md) and a CPU SDK that supports `post_kinematics` for stepping and `skip_collision` for forward kinematics.

## What happens during a step?

Set the control inputs, then call `model.step`. The dashed line marks the transition at integration. Follow the two branches to see which observations each call returns for the same integration.

```{figure} /_static/images/step_timeline.svg
:alt: The step reuses or computes initial kinematics before collision detection and solving. After integration, the default path retains initial link state, while the recommended path refreshes it before returning.

Both paths advance time by one step. Blue marks the start and green the end. FK includes updates to purely kinematic sensors. Endpoint FK on the right updates kinematics without repeating collision detection or sampling.
```

1. **Initial forward kinematics (FK)** computes world-space link poses and velocities from the generalized positions `q` (`data.dof_pos`) and velocities `v` (`data.dof_vel`). This stage also updates kinematic readings such as joint position and frame velocity. It reuses valid results when available.
2. **Collision detection and sampling** use the initial poses to find contacts. After collision detection, raycast cameras and LiDAR follow their own sampling schedules, which can span multiple physics steps.
3. **Dynamics** determines how motion changes over the step, accounting for controls, external forces, contacts and other constraints.
4. **Integration and output** advance q and v to `t + Δt` and advance the ray sensor clock. The step then writes delivered actuator forces, contact forces, accelerometer readings and touch readings. By default, link poses and velocities still reflect stage 1 when the call returns.
5. **Optional endpoint FK** runs with `post_kinematics=True`. It recomputes link state and purely kinematic observations from the updated q and v. Time stays at `t + Δt` and neither the solve nor sampling repeats.

## Which instant do you read after several steps?

Start at 0 ms and call `step` three times with a 10 ms timestep. Each column shows one return. Each cell gives the simulation time that the value describes.

```{figure} /_static/images/step_observations.svg
:alt: At the three returns, default link states and kinematic sensor readings correspond to 0, 10 and 20 ms. With endpoint refresh, both link and DoF states correspond to 10, 20 and 30 ms.

Read the last column: by default q and v are at 30 ms while link state and joint position readings are at 20 ms. With endpoint refresh both are at 30 ms.
```

Use `model.step_n(data, 3, post_kinematics=True)` to run all three steps in one call. Each successful substep refreshes endpoint kinematics. On return you read the last column. Omitting the flag leaves link state at the start of the last substep.

### Does endpoint FK add work?

**Consecutive steps do not require an extra FK computation per step when kinematic inputs stay unchanged between calls.** Step 1 ends and step 2 starts at 10 ms. Step 2 reuses the 10 ms link state from step 1, skips its initial FK and computes the next endpoint only at 20 ms.

Starting with an empty cache, n consecutive steps with endpoint refresh typically require **n + 1 FK evaluations**: one initial evaluation and one per endpoint. Updating only actuator controls preserves reuse. Writing q or v, changing a mocap pose or resetting state invalidates the previous result. The next step recomputes it unless you have already refreshed it explicitly.

If you only need q and v, the default is sufficient. After a default step, call `model.forward_kinematic(data, skip_collision=True)` to obtain the current link state without taking another step.

## Read immediately after a write or reset

1. Write state with `data.set_dof_pos(q, model)` or `data.set_dof_vel(v)`. To restore the initial state instead, call `data.reset(model)`.
2. Call `model.forward_kinematic(data, skip_collision=True)` before reading `link.get_pose(data)` and `link.get_linear_velocity(data)`. This refreshes only kinematics and dependent observations, skipping collision detection, raycasts and touch sampling.
3. If you also need collision and raycast updates, use `model.forward_kinematic(data)` in step 2 instead (`skip_collision=False` by default). For a reset, `data.reset(model, forward_kinematic=True)` combines the reset and refresh.

Neither FK call advances simulation time or changes q or v. The physics step writes the delivered actuator forces and dynamics-dependent sensor readings after solving. FK does not recompute those results.

## When does each sensor update?

**Check which inputs a sensor needs.** On the same moving part, position follows the current pose, while acceleration depends on the dynamics solve. Reading them together does not mean they were computed at the same stage.

| Observation | Default `step` on return | With `post_kinematics=True` |
| --- | --- | --- |
| [Joint position and velocity](../kinematics/sensor/joint.md), [frame pose and velocity](../kinematics/sensor/frame.md) | Start of the step | Aligned with endpoint q and v |
| [Accelerometer](../kinematics/sensor/accelerometer.md), [touch](../kinematics/sensor/touch.md) and [contact sensors](../kinematics/sensor/contact.md) | Results of this solve, written after integration using the initial reference frame | Same results, not recomputed at the endpoint pose |
| Raycast camera and LiDAR | Sampled after collision detection using the initial pose and sampling schedule. A previous frame may still be current. | No extra sample or scan advance |

For example, step 3 runs from 20 ms to 30 ms. By default `data.dof_pos` returns the 30 ms position, but the corresponding `jointpos` sensor still reports the 20 ms position. Endpoint refresh aligns both at 30 ms. If a raycast camera captured a frame at the start of this step, its image still shows the 20 ms pose.

### Which readings does explicit FK update?

`skip_collision=True` refreshes only kinematics and related observations. The default `model.forward_kinematic(data)` also runs collision detection and raycasts. Neither call solves for contact forces again or updates touch readings. The default call uses the current sensor clock:

- A [raycast camera](../kinematics/sensor/raycast_camera.md) captures an invalid or due frame, or captures on every call when `update_period=0`.
- A [static LiDAR](../kinematics/sensor/lidar.md) captures a full frame. Rolling LiDAR may reacquire the current window without advancing the scan phase.
