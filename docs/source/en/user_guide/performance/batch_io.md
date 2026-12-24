# Batch Reading and Writing Simulation Data

{bdg-success-line}`CPU: fully supported` {bdg-warning-line}`GPU: Program API on this page unsupported`

Control and reinforcement learning loops often pack joint states, sensor outputs, or controls into fixed-layout arrays. This page explains how to compile read/write plans, allocate buffers, and reuse them in a loop to reduce per-field Python calls and array-packing overhead. First read about [data](../main_function/scene_data.md) and [multi-environment simulation](../main_function/parallel.md).

Use `QueryProgram` (batch reading) and `WriteProgram` (batch writing). Create a plan with `SceneModel.compile_query()` / `compile_write()`, then allocate a program with the plan's `allocate()` method.

## Choose an Access Method

| Task | Recommendation |
| --- | --- |
| Occasionally inspect one component | Use component getters for concise code |
| Process complete DoF arrays directly | Use arrays such as `data.dof_pos` and `data.dof_vel` |
| Collect a fixed set of fields or write multiple targets every step | Compile a plan and reuse its Program and buffer |
| Compute observations or controls on the GPU | Use device arrays and Warp kernels; see [GPU performance optimization](../gpu_version/performance_tuning.md#data-transfer-optimization) |

Batching covers both multiple fields in one execution and multiple simulation environments. Programs also support a single environment with `batch=()`.

## Supported Query and Write Operations

Select an object, then a class name for its parameters and shape. A dash means the module has no direct field for that operation.

::::{tab-set}
:class: batch-fields

:::{tab-item} Joint

| Operation | Query (`mx.query`) | Write (`mx.write`) |
| --- | --- | --- |
| Single-DoF position | {py:class}`~motrixsim.query.JointPosition` | {py:class}`~motrixsim.write.BodyJointPosition` |
| Single-DoF velocity | {py:class}`~motrixsim.query.JointVelocity` | {py:class}`~motrixsim.write.BodyJointVelocity` |
| Ball joint: local quaternion | {py:class}`~motrixsim.query.JointQuaternion` | {py:class}`~motrixsim.write.JointQuaternion` |
| Ball joint: local angular velocity | {py:class}`~motrixsim.query.JointAngularVelocity` | {py:class}`~motrixsim.write.JointAngularVelocity` |
| Armature | — | {py:class}`~motrixsim.write.JointArmatureOverride` |
| Damping | — | {py:class}`~motrixsim.write.JointDampingOverride` |
| Friction loss | — | {py:class}`~motrixsim.write.JointFrictionLossOverride` |

**Joint parameters**: Supply one finite, nonnegative value per joint for each of `armature`, `damping` and `frictionloss`. Invalid inputs leave previous values in place. Reset restores model defaults unless you set `reset_overrides=False`.

:::

:::{tab-item} Link

| Operation | Query (`mx.query`) | Write (`mx.write`) |
| --- | --- | --- |
| World position | {py:class}`~motrixsim.query.LinkPosition` | — |
| World quaternion | {py:class}`~motrixsim.query.LinkRotation` | — |
| World rotation matrix | {py:class}`~motrixsim.query.LinkRotationMatrix` | — |
| World linear velocity | {py:class}`~motrixsim.query.LinkLinearVelocity` | — |
| World angular velocity | {py:class}`~motrixsim.query.LinkAngularVelocity` | — |
| Mass | {py:class}`~motrixsim.query.LinkMassOverride` | {py:class}`~motrixsim.write.LinkMassOverride` |
| Local center of mass | {py:class}`~motrixsim.query.LinkCenterOfMassOverride` | {py:class}`~motrixsim.write.LinkCenterOfMassOverride` |
| Inertia about the COM | {py:class}`~motrixsim.query.LinkInertiaOverride` | {py:class}`~motrixsim.write.LinkInertiaOverride` |
| Net contact force and torque | {py:class}`~motrixsim.query.LinkNetContactForces` | — |
| Persistent force and torque | — | {py:class}`~motrixsim.write.LinkExternalWrench` |

- **Link parameters**: Queries return overrides when present and model defaults otherwise. Both the COM `[x, y, z]` and inertia about the COM `[Ixx, Iyy, Izz, Ixy, Ixz, Iyz]` use link-local axes. Changing mass alone leaves inertia unchanged.
- **Rotation matrices**: The shape is `(*data.shape, num_links, 3, 3)`. Matrices use row-major order and map local vectors to world coordinates: `v_world = R @ v_local`.
- **Persistent loads**: Write world-frame `[Fx, Fy, Fz, Tx, Ty, Tz]` for a force (N) at the effective COM and a torque (N·m) about it. Six zeros or a reset clear the load, even with `reset_overrides=False`. See [External Forces and Torques](../main_function/external_force.md).

:::

:::{tab-item} Body & DoF

| Operation | Query (`mx.query`) | Write (`mx.write`) |
| --- | --- | --- |
| All DoF positions | {py:class}`~motrixsim.query.DofPosition` | — |
| All DoF velocities | {py:class}`~motrixsim.query.DofVelocity` | — |
| One body’s DoF positions | {py:class}`~motrixsim.query.BodyDofPosition` | — |
| One body’s DoF velocities | {py:class}`~motrixsim.query.BodyDofVelocity` | — |
| World position (floating or mocap) | — | {py:class}`~motrixsim.write.BodyPosition` |
| World quaternion (floating or mocap) | — | {py:class}`~motrixsim.write.BodyRotation` |
| World linear velocity (floating) | — | {py:class}`~motrixsim.write.BodyLinearVelocity` |
| World angular velocity (floating) | — | {py:class}`~motrixsim.write.BodyAngularVelocity` |
| World linear velocity increment (floating) | — | {py:class}`~motrixsim.write.AddBodyLinearVelocity` |

:::

:::{tab-item} Actuator

| Operation | Query (`mx.query`) | Write (`mx.write`) |
| --- | --- | --- |
| Control | {py:class}`~motrixsim.query.ActuatorControls` | {py:class}`~motrixsim.write.ActuatorCtrls` |
| Position gain | — | {py:class}`~motrixsim.write.ActuatorKpOverride` |
| Damping | — | {py:class}`~motrixsim.write.ActuatorDampingOverride` |
| Force range | — | {py:class}`~motrixsim.write.ActuatorForceRangeOverride` |

:::

:::{tab-item} Geom

| Operation | Query (`mx.query`) | Write (`mx.write`) |
| --- | --- | --- |
| World position | {py:class}`~motrixsim.query.GeomPosition` | — |
| World quaternion | {py:class}`~motrixsim.query.GeomRotation` | — |
| World linear velocity | {py:class}`~motrixsim.query.GeomLinearVelocity` | — |
| World angular velocity | {py:class}`~motrixsim.query.GeomAngularVelocity` | — |
| Local pose | {py:class}`~motrixsim.query.GeomPosOverride` {py:class}`~motrixsim.query.GeomQuatOverride` | {py:class}`~motrixsim.write.GeomPoseOverride` |
| Active flag | {py:class}`~motrixsim.query.GeomActiveOverride` | {py:class}`~motrixsim.write.GeomActiveOverride` |
| Size | {py:class}`~motrixsim.query.GeomSizeOverride` | {py:class}`~motrixsim.write.GeomSizeOverride` |
| Shape and mesh variant | {py:class}`~motrixsim.query.GeomShapeOrdinal` {py:class}`~motrixsim.query.GeomMeshVariant` | {py:class}`~motrixsim.write.GeomShapeOverride` |
| Friction | — | {py:class}`~motrixsim.write.GeomFrictionOverride` |
| Contact impedance | — | {py:class}`~motrixsim.write.GeomContactImpedanceOverride` |
| Contact response | — | {py:class}`~motrixsim.write.GeomContactResponseOverride` |
| Pair collision | {py:class}`~motrixsim.query.GeomPairCollision` | — |

:::

:::{tab-item} Site

| Operation | Query (`mx.query`) | Write (`mx.write`) |
| --- | --- | --- |
| World position | {py:class}`~motrixsim.query.SitePosition` | — |
| World quaternion | {py:class}`~motrixsim.query.SiteRotation` | — |

:::

:::{tab-item} Sensor

| Operation | Query (`mx.query`) | Write (`mx.write`) |
| --- | --- | --- |
| Sensor values | {py:class}`~motrixsim.query.SensorValues` | — |

:::

::::

## Run the Minimal Example

After completing [installation](../getting_started/installation.md), run from the repository root:

```sh
uv run python examples/performance/batch_io.py
```

Complete example: [`examples/performance/batch_io.py`](../../../../examples/performance/batch_io.py). It uses only the CPU, requires no renderer, and downloads no models.

### 1. Create the Model, Plans, and Programs

The example MJCF contains one hinge joint and one motor:

```{literalinclude} ../../../../examples/performance/batch_io.py
:language: python
:start-after: "# tag::model[]"
:end-before: "# end::model[]"
```

Import the dependencies and set the environment count, then run the code snippets on this page in order:

```python
import motrixsim as mx
import numpy as np

worlds = 2048
```

The complete script sets the environment count with `--worlds`, which defaults to 2048.

```{literalinclude} ../../../../examples/performance/batch_io.py
:language: python
:dedent:
:start-after: "# tag::setup[]"
:end-before: "# end::setup[]"
```

- `compile_query()` takes a mapping of field names to query sources and returns a `QueryPlan`. For example, `JointPosition(["hinge"])` selects the joint to read; names are resolved at compile time.
- `compile_write()` takes a mapping of field names to write targets and returns a `WritePlan`. The example uses `BodyJointPosition` to write a single-DoF joint position and `ActuatorCtrls` to write motor controls.
- `allocate(data)` allocates buffers based on `data.shape` and returns an executable Program. Compile and allocate outside the loop.
- `forward_kinematic=True` runs forward kinematics after writing, refreshing position-dependent derived state. Use a separate control-only write plan for per-step control updates.

### 2. Fill Inputs and Execute

```{literalinclude} ../../../../examples/performance/batch_io.py
:language: python
:dedent:
:start-after: "# tag::execute[]"
:end-before: "# end::execute[]"
```

`writer["q"][:] = 0.25` updates the Program's input buffer; `writer.execute(data)` scatters that buffer into simulation state. `reader.execute(data)` gathers current state into its output buffer. Assertions verify a joint position of `0.25` and motor control of `0.5` in every environment, then print `[PASS]`.

### 3. Reuse Programs in a Control Loop

```{literalinclude} ../../../../examples/performance/batch_io.py
:language: python
:dedent:
:start-after: "# tag::loop[]"
:end-before: "# end::loop[]"
```

A separate control writer updates only motor controls each step; the earlier position writer serves initialization and state resets. The loop follows read → compute controls → write → step, then checks that the state contains only finite values.

## Buffer Layout and Lifetime

Mapping iteration order determines field layout and the execution order of write fields. `program.buffer` is a contiguous NumPy array with shape `(*data.shape, plan.total_width)`. In this example:

| Object | Shape | Meaning |
| --- | --- | --- |
| `reader.buffer` | `(2048, 3)` | One column each for position, velocity, and control |
| `reader["q"]` | `(2048, 1)` | One joint position per environment |
| `writer.buffer` | `(2048, 2)` | One column each for position and control |

`program["field"]` is a zero-copy view into the buffer. Assign to write views using `[:]` or `[...]`. Read views are overwritten by subsequent executions; use `.copy()` to preserve historical observations. Individual field views may have strided rows; use `np.ascontiguousarray()` when a downstream interface requires contiguous storage.

Query plans deduplicate storage for identical query sources, so those field views share memory. Inspect each field's `name`, `shape`, `offset`, and `size` through `plan.fields`. Write plans reject duplicate writes to the same underlying channel.

A Plan is bound to the model used for compilation. A Program owns a buffer allocated for a specific batch shape. Reuse or rebuild these objects according to what changes:

| Scenario | Action |
| --- | --- |
| Change the model | Compile a new Plan for the new model, then call `plan.allocate(data)` to create a Program |
| Keep the same model and change the batch shape | Reuse the Plan and call `plan.allocate(new_data)` to create a Program for the new batch shape |
| Use another `SceneData` with the same model and batch shape | Reuse the Program and call `program.execute(new_data)` |

After creating a new Program, get field views from the new object, for example `q = reader["q"]`. Each field view references its owning Program's buffer.

The CPU interface supports a single environment with `batch=()` and one-dimensional environment batches with `batch=(N,)`.

## Advanced: Update Selected Environments

```{literalinclude} ../../../../examples/performance/batch_io.py
:language: python
:dedent:
:start-after: "# tag::selection[]"
:end-before: "# end::selection[]"
```

`env_ids` selects environment indices along the first dimension. Input and output buffers retain the full batch shape, and selected environments use their original row indices. This example first sets every position to `0.25` and every control to `0.5`, then updates the first and last environment, leaving other positions at `0.25`.

When reading with `env_ids`, only selected output rows are refreshed; other rows retain their previous values. Call `reader.execute(data)` to refresh all environments.

## Measure the Performance Benefit

The example compares two equivalent read paths:

1. Call component getters for each field separately, packing results into a preallocated contiguous observation array.
2. Call a reused `QueryProgram.execute()` to produce observations with the same layout.

For each combination, it checks equal results and warms up both paths 30 times. It runs seven rounds of 1,000 calls per path, alternates timing order, and reports the median of the seven round-level mean times per call. Component objects, query plans, and observation buffers are created before timing. Compilation, allocation, physics stepping, and writing are excluded.

```sh
uv run python examples/performance/batch_io.py --worlds 2048 --iterations 1000
```

Read microbenchmark results from one run on an AMD Ryzen 7 9700X (2048 environments):

| API combination (fields added cumulatively) | Output width per environment | Component getters + packing | QueryProgram | Time ratio (component / Program) |
| --- | ---: | ---: | ---: | ---: |
| Joint position and velocity | 2 | 25.70 μs | 26.02 μs | 0.99× |
| Add controls | 3 | 34.86 μs | 27.61 μs | 1.26× |
| Add link position and quaternion | 10 | 109.73 μs | 35.65 μs | 3.08× |
| Add link linear and angular velocity | 16 | 180.04 μs | 50.05 μs | 3.60× |

Output width is the number of floating-point values per environment. The example adds observation types for the same joint, motor, and link. The two-field combination has similar timings, while adding pose and velocity queries shows a larger benefit from combined execution.

Performance benefits vary with field count, environment count, query types, and scheduling overhead. Evaluate your target workload by measuring Program execution time and complete simulation-loop time separately.

```{figure} ../../_static/images/performance/batch_io_en.svg
:alt: Grouped bars for four API combinations: component and QueryProgram times are 25.70/26.02, 34.86/27.61, 109.73/35.65, and 180.04/50.05 microseconds.
:width: 100%

Read and packing times for 2048 environments; lower is better.
```

## Usage Notes

- **State refresh**: Queries read existing state. For position-derived observations, enable `forward_kinematic=True` in position-writing plans or explicitly call `mx.forward_kinematic(model, data)` after relevant state changes. The placement of stepping and observation determines the observed simulation instant.
- **State reset**: `compile_write(..., reset=True)` restores selected environments to the model's initial state before each execution applies writes. Runtime parameter overrides are also restored by default; pass `reset_overrides=False` to preserve randomized overrides. Solver caches and sensor outputs are retained; update state after resetting as required by your observations.
- **Valid inputs**: Fill each field according to its shape and physical meaning. Write buffers are initially zero, so initialize every field before execution, especially constrained values such as rotation quaternions.
- **Query prerequisites**: Queries such as contact forces require the corresponding model report to be enabled. Consult the API reference for each field's selection rules, units, and prerequisites.

## API Reference

- {py:meth}`~motrixsim.SceneModel.compile_query` and {py:meth}`~motrixsim.SceneModel.compile_write`: compilation entry points and reset options.
- [Batch I/O module](../../api_reference/batch_io.md): query sources, write targets, Plans, Programs, and field metadata.
