# 💾 Data

{bdg-success-line}`CPU: fully supported` {bdg-success-line}`GPU: fully supported`

In the previous chapter, we learned that [`SceneModel`](scene_model.md) is used to describe the static physical model. This chapter focuses on the creation and usage of `SceneData`.

## Basic Concepts

`SceneData` is the **dynamic data container** in the MotrixSim simulation system, storing all variables that change during runtime. These data include not only joint positions and velocities, but also the spatial positions and orientations of objects, sensor values, and more.

To read joint and link state together on the CPU, see {ref}`Simulation Stepping and Observation Timing <step-observation-timing>`.

## Creating Data

### Basic Creation

```{literalinclude} ../../../../examples/getting_started/falling_ball.py
:language: python
:dedent:
:start-after: "# tag::create_data[]"
:end-before:  "# end::create_data[]"
```

For the complete example, see [`examples/getting_started/falling_ball.py`](../../../../examples/getting_started/falling_ball.py).

### Multiple Data Instances

MotrixSim supports creating multiple independent data instances based on the same `SceneModel`. Each data instance is isolated and can be updated independently, making it suitable for scenarios such as parallel simulation in multiple environments.

For more details, see the [`Parallel Simulation`](./parallel.md) section.

## State Access

### Direct Array Access

`SceneData` provides direct access to system state arrays:

```python
pos = data.dof_pos
vel = data.dof_vel
```

For detailed `SceneData` attributes, see: [**API Quick Reference - SceneData**](../../api_reference/api_quick_reference.md#scenedata-state-data)

### Access via Components

Combined with the Named Access of `SceneModel`, you can access or set specific states through component objects:

```{literalinclude} ../../../../examples/physics/body.py
:language: python
:dedent:
:start-after: "# tag::access_body[]"
:end-before:  "# end::access_body[]"
```

For the complete example, see [`examples/physics/body.py`](../../../../examples/physics/body.py).

To collect fixed observations or update multiple targets each step, see [Batch Reading and Writing Simulation Data](../performance/batch_io.md) for reusable compiled read/write plans.

## API Reference

For more APIs related to SceneData, see [`SceneData API`]

[`SceneData API`]: motrixsim.SceneData
