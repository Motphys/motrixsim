# 🧭 Motion Planning

{bdg-success-line}`CPU: fully supported` {bdg-danger-line}`GPU: not supported`

MotrixSim provides a collision-free robotic arm motion planner, [`MotionPlanner`], in the `motrixsim.planner` module. Built on top of [`IkChain`], it combines multi-seed pose inverse kinematics, two-stage RRT-Connect joint-space search, path simplification, velocity/acceleration/jerk-limited time parameterization, and final path collision validation to produce executable collision-free trajectories for joint or Cartesian goals.

```{video} /_static/videos/motion_planning_shelf.mp4
:caption: Franka Panda shelf pick-and-place demo (2x speed, 25.80 s physical execution): zero-via-point direct-pose planning with only two Cartesian goals (grasp and shelf place); cyan lines show the planned end-effector arcs and orange lines trace the closed-loop trajectory.
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

## Prerequisites

Before starting, confirm the following:

- **SDK environment**: Use a CPU MotrixSim SDK build that includes `motrixsim.planner`. This module belongs to the CPU simulation backend and is absent from `motrixsim.gpu`.
- **Background concepts**: Familiarize yourself with loading models and constructing an [`IkChain`] (see [Inverse Kinematics (IK)](ik.md)).
- **Scene assets**: All runnable snippets below use the bundled `examples/assets/franka_emika_panda/scene_pick_cube.xml` scene and can be run directly from the repository root.

## Quick Start: Plan and Execute Your First Trajectory

Run the following minimal loop from the repository root using the bundled Franka Panda scene: load the model, create an `IkChain` and `MotionPlanner`, submit a joint-space goal, and sample/replay the resulting trajectory.

```python
import numpy as np
import motrixsim as mx
from motrixsim import SceneData, step
from motrixsim.ik import IkChain
from motrixsim.planner import JointGoal, MotionPlanner, MotionPlanRequest

# 1. Load the scene and apply the initial keyframe
model = mx.load_model("examples/assets/franka_emika_panda/scene_pick_cube.xml")
model.options.timestep = 0.002
data = SceneData(model)
model.keyframes[0].apply(data)
mx.forward_kinematic(model, data)

# 2. Define the 7-DOF planning chain and create the planner
chain = IkChain(
    model,
    end_link="hand",
    start_link="link0",
    end_effector_offset=[0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 1.0],
)
planner = MotionPlanner(
    chain,
    max_velocity=1.0,
    max_acceleration=4.0,
    max_iterations=5000,
    seed=42,
)

# 3. Submit a joint-space goal and plan
goal_q = np.array([0.3, -0.4, 0.0, -2.0, 0.0, 1.6, 0.8], dtype=np.float32)
result = planner.plan(data, MotionPlanRequest(JointGoal(goal_q.tolist())))
assert result.success and result.trajectory is not None

traj = result.trajectory
print(
    f"Plan OK: {len(result.waypoints)} waypoints, "
    f"duration {traj.duration_sec:.2f}s, elapsed {result.timings.total_sec * 1e3:.1f}ms"
)

# 4. Sample at 10 ms control intervals and execute in closed-loop physics
samples = traj.sample_positions(sample_dt=0.01, max_points=4096)
for q_cmd in samples:
    ctrls = data.actuator_ctrls.copy()
    ctrls[:7] = np.asarray(q_cmd, dtype=np.float32)
    data.actuator_ctrls = ctrls
    for _ in range(5):  # 5 * 0.002s = 0.01s
        step(model, data)

err = float(np.linalg.norm(chain.get_dof_pos(data) - goal_q, ord=np.inf))
print(f"Final max joint error: {err:.4f} rad")
```

Expected output (planning succeeds with a sub-second trajectory and milliradian-level tracking error):

```text
Plan OK: 2 waypoints, duration 0.72s, elapsed 0.8ms
Final max joint error: 0.0061 rad
```

## Setting Goals: Joint Space vs. End-Effector Pose

[`MotionPlanRequest`] accepts two goal categories via `goal` (both subclasses of [`PlanGoal`]):

| Goal Type | Typical Use Case | Construction |
| --- | --- | --- |
| [`JointGoal`] | Known target joint configuration (e.g., home or preset posture) | `JointGoal(target_q)` |
| [`CartesianGoal`] + [`FreeOrientationGoal`] | Reach a target XYZ position with unconstrained orientation | `CartesianGoal(PointPositionGoal(pos, pos_tol), FreeOrientationGoal())` |
| [`CartesianGoal`] + [`QuaternionOrientationGoal`] | Constrain both position and orientation within tolerances (e.g., top-down grasp) | `CartesianGoal(PointPositionGoal(pos, pos_tol), QuaternionOrientationGoal(quat_xyzw, ori_tol))` |

:::{note}
Quaternions follow MotrixSim's `[qx, qy, qz, qw]` convention. `QuaternionOrientationGoal` tolerances are in radians (rad) and `PointPositionGoal` tolerances are in meters (m).
:::

### Multi-Seed Pose IK and Goal-Tree Roots

When given a [`CartesianGoal`], the planner evaluates multiple IK seeds, filters out colliding solutions, and inserts multiple collision-free goal configurations as goal-tree roots for bidirectional RRT-Connect:

- Per-request IK controls on [`MotionPlanRequest`]:
  - `num_ik_seeds` (default `64`): number of IK seeds evaluated per round;
  - `ik_max_iter` (default `100`): maximum damped least-squares IK iterations per seed;
  - `ik_damping` (default `1e-3`): damping factor.
- Planner-level goal-tree controls on [`MotionPlanner`]:
  - `max_goal_attempts` (default `12`): maximum collision-free IK candidates added as goal-tree roots;
  - `min_goal_candidates` (default `2`): minimum collision-free candidate threshold below which extra IK sampling runs before stage two.

```python
import motrixsim as mx
from motrixsim import SceneData
from motrixsim.ik import IkChain
from motrixsim.planner import (
    CartesianGoal,
    MotionPlanner,
    MotionPlanRequest,
    PointPositionGoal,
    QuaternionOrientationGoal,
)

model = mx.load_model("examples/assets/franka_emika_panda/scene_pick_cube.xml")
data = SceneData(model)
model.keyframes[0].apply(data)
mx.forward_kinematic(model, data)

chain = IkChain(
    model,
    end_link="hand",
    start_link="link0",
    end_effector_offset=[0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 1.0],
)
planner = MotionPlanner(chain, max_velocity=1.0, max_acceleration=4.0, max_goal_attempts=12, seed=42)

# Plan to hover above the cube at [0.65, 0.0, 0.18] with gripper pointing down [-1, 0, 0, 0]
request = MotionPlanRequest(
    CartesianGoal(
        PointPositionGoal([0.65, 0.0, 0.18], 0.01),
        QuaternionOrientationGoal([-1.0, 0.0, 0.0, 0.0], 0.5),
    ),
    num_ik_seeds=64,
    ik_max_iter=100,
    ik_damping=1e-3,
)
res = planner.plan(data, request)
assert res.success and res.diagnostics is not None

d = res.diagnostics
print(
    f"IK converged {d.num_converged_candidates}/{d.num_ik_candidates}, "
    f"collision-free {d.num_collision_free_candidates}, goal roots {d.num_goal_roots}, "
    f"best position error {d.best_position_error:.5f} m"
)
```

## Search Budget, Timeouts, and Trajectory Parameterization

### Two-Stage RRT-Connect Budget and `planning_timeout`

[`MotionPlanner`] exposes the following search and timing parameters:

| Parameter | Default | Description |
| --- | --- | --- |
| `max_iterations` | `5000` | RRT-Connect iteration limit for stage one, shared across all goal candidates. |
| `enable_extra_search` | `True` | Enables failure-only extra IK sampling when no collision-free goal is found and a stage-two search that resumes growing the same search trees. Final path collision validation always runs. |
| `extra_search_iterations` | `50000` | **Cumulative** RRT-Connect iteration limit when resuming after stage one. |
| `min_goal_candidates` | `2` | Runs extra IK sampling before stage two when fewer collision-free goal candidates exist. |
| `step_size` | `0.1` | Joint-space RRT extension step size (rad or m). |
| `goal_bias` | `0.05` | Probability of sampling directly toward a goal configuration. |
| `planning_timeout` | `None` | Wall-clock budget in seconds for one Cartesian planning query, checked at intervals (an active operation may slightly overrun). |
| `seed` | `42` | Deterministic RNG seed. |

:::{important}
**Lowering only `max_iterations` does not necessarily bound stage-two wait time.**

When `enable_extra_search=True` (the default) on Cartesian pose queries, the cumulative RRT-Connect iteration cap is `max(extra_search_iterations, max_iterations)` (still `50000` by default). Reducing `max_iterations` alone can still allow difficult or infeasible queries to spend up to `extra_search_iterations` in stage two.

To bound total query latency, use one of the following:

1. Set `planning_timeout` explicitly (for example, `planning_timeout=0.5`);
2. Set `extra_search_iterations` equal to `max_iterations` (skips stage-two RRT extension while keeping initial IK supplementation);
3. Set `enable_extra_search=False` to run only stage one.
:::

### Trajectory Parameterization: `linear` and `quintic_stop`

After path finding and simplification, the planner converts waypoints into a time-parameterized [`JointTrajectory`]:

| Parameter | Default | Description |
| --- | --- | --- |
| `trajectory_mode` | `"linear"` | `"linear"` builds velocity/acceleration-limited piecewise-linear/trapezoidal timing; `"quintic_stop"` uses rest-to-rest quintic segments at waypoints with continuous acceleration under `max_jerk`. |
| `max_velocity` | `2.0` | Per-joint velocity limit (rad/s or m/s). |
| `max_acceleration` | `10.0` | Per-joint acceleration limit (rad/s² or m/s²). |
| `max_jerk` | `100.0` | Per-joint jerk limit used by `trajectory_mode="quintic_stop"` (rad/s³ or m/s³). |
| `return_end_effector_waypoints` | `False` | When `True`, populates `result.end_effector_waypoints` with sampled end-effector XYZ points for visualization (up to `max_end_effector_waypoints`, default `512`). |
| `return_trajectory_end_effector_waypoints` | `False` | When `True`, populates `result.trajectory_end_effector_waypoints` with one end-effector XYZ point per stored trajectory point. |

The returned [`JointTrajectory`] supports pointwise evaluation (`position_at(t)`, `velocity_at(t)`, `acceleration_at(t)`, `jerk_at(t)`) and batch sampling:

- `sample_positions(sample_dt=..., max_points=...)`: returns uniformly sampled joint positions;
- `sample_positions_and_velocities(sample_dt=..., max_points=...)`: returns [`JointTrajectorySamples`] with `.positions`, `.velocities`, `.len`, and `.dim`.

```python
import motrixsim as mx
from motrixsim import SceneData
from motrixsim.ik import IkChain
from motrixsim.planner import JointGoal, MotionPlanner, MotionPlanRequest

model = mx.load_model("examples/assets/franka_emika_panda/scene_pick_cube.xml")
data = SceneData(model)
model.keyframes[0].apply(data)
mx.forward_kinematic(model, data)

chain = IkChain(model, end_link="hand", start_link="link0", end_effector_offset=[0, 0, 0.1, 0, 0, 0, 1])
goal = MotionPlanRequest(JointGoal([0.3, -0.4, 0.0, -2.0, 0.0, 1.6, 0.8]))

for mode in ("linear", "quintic_stop"):
    planner = MotionPlanner(
        chain,
        max_velocity=1.0,
        max_acceleration=4.0,
        max_jerk=40.0,
        trajectory_mode=mode,
        planning_timeout=2.0,
        seed=42,
    )
    res = planner.plan(data, goal)
    assert res.success and res.trajectory is not None
    traj = res.trajectory
    samples = traj.sample_positions_and_velocities(sample_dt=0.01, max_points=4096)
    print(
        f"mode={mode:12s} duration={traj.duration_sec:.3f}s, "
        f"samples={samples.len}, mid_jerk={traj.jerk_at(traj.duration_sec * 0.5)[0]:.3f}"
    )
```

## Collision Checks, Attached Bodies, and Exclusions

### Static Collision Queries

The planner provides two static configuration collision checks that do not step physics:

- `planner.is_collision_free(data, dof_pos, excluded_geoms=None, excluded_bodies=None)`: returns a boolean for fast filtering.
- `planner.check_collision(data, dof_pos, excluded_geoms=None, excluded_bodies=None)`: returns [`MotionPlanCollisionCheck`] with `collision_free`, `num_contacts`, `num_pairs_tested`, and `first_collision` ([`MotionPlanCollisionPair`] carrying `body_a/b`, `geom_a/b`, and `collider_a/b`).

### Attached Payloads

After grasping an object, call `attach_body()` so its colliders move with the mount link during collision checking while ignoring contact against the gripper links:

```python
planner.attach_body(
    model,
    body_name="obj",
    mount_link_name="hand",
    ignored_gripper_links=["hand", "left_finger", "right_finger"],
    grasp_offset=np.array([0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 1.0], dtype=np.float32),
)
```

Here `grasp_offset` is the object pose expressed in the mount link frame `[x, y, z, qx, qy, qz, qw]`. Check `planner.has_attached_body` to inspect attachment state, and call `planner.detach_body(model)` after releasing the object.

### Persistent vs. Per-Request Exclusions

When approaching a target object or ignoring specific obstacles, exclusions can be specified by geom name, apparent index (`Geom.index`), or `Geom` object at two scopes:

- **Planner-level (persistent until replaced or cleared)**:
  - `planner.set_excluded_bodies(model, body_names)` / `planner.clear_excluded_bodies(model)`
  - `planner.set_excluded_geoms(model, geoms)` / `planner.clear_excluded_geoms(model)`
- **Per-request (applies only to one `plan()` call, unioned with planner-level exclusions)**:
  - `MotionPlanRequest(..., excluded_bodies=[...], excluded_geoms=[...])`

:::{note}
Static geoms under `worldbody` (such as a floor plane or unattached walls) have no named parent body and must be excluded via `set_excluded_geoms` or request-level `excluded_geoms`.
:::

```python
import numpy as np
import motrixsim as mx
from motrixsim import SceneData
from motrixsim.ik import IkChain
from motrixsim.planner import (
    CartesianGoal,
    MotionPlanner,
    MotionPlanRequest,
    PointPositionGoal,
    QuaternionOrientationGoal,
)

model = mx.load_model("examples/assets/franka_emika_panda/scene_pick_cube.xml")
data = SceneData(model)
model.keyframes[0].apply(data)
mx.forward_kinematic(model, data)

chain = IkChain(model, end_link="hand", start_link="link0", end_effector_offset=[0, 0, 0.1, 0, 0, 0, 1])
planner = MotionPlanner(chain, max_velocity=1.0, max_acceleration=4.0, seed=42)

# 1. Static collision query
q0 = chain.get_dof_pos(data)
check = planner.check_collision(data, q0)
print(f"Start collision-free={check.collision_free}, pairs tested={check.num_pairs_tested}")

# 2. Exclude the target cube "obj" for one request only
pre_grasp = MotionPlanRequest(
    CartesianGoal(
        PointPositionGoal([0.65, 0.0, 0.18], 0.01),
        QuaternionOrientationGoal([-1.0, 0.0, 0.0, 0.0], 0.5),
    ),
    excluded_bodies=["obj"],
)
res_approach = planner.plan(data, pre_grasp)
assert res_approach.success

# 3. Attach the cube for transport, then detach
grasp_offset = np.array([0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 1.0], dtype=np.float32)
planner.attach_body(model, "obj", "hand", ["hand", "left_finger", "right_finger"], grasp_offset)
print(f"Attached body active: {planner.has_attached_body}")

res_carry = planner.plan(
    data,
    MotionPlanRequest(
        CartesianGoal(
            PointPositionGoal([0.45, -0.3, 0.18], 0.01),
            QuaternionOrientationGoal([-1.0, 0.0, 0.0, 0.0], 0.5),
        )
    ),
)
assert res_carry.success
planner.detach_body(model)
print(f"After detach: {planner.has_attached_body}")
```

## Failure Diagnostics and Timing Breakdown

`planner.plan()` always returns a structured [`MotionPlanResult`] so failures and bottlenecks can be inspected systematically:

- **Status and reason**: `result.success`, `result.status`, `result.failure_reason`.
- **Collision failure** (`result.collision_failure`, [`CollisionFailure`]): reports `stage`, `first_collision` (`body_a/b`, `geom_a/b`), `segment_index`, and `segment_t` when start, goal, or final path validation detects contact.
- **Search and IK diagnostics** (`result.diagnostics`, [`MotionPlanDiagnostics`]):
  - `num_ik_candidates`, `num_converged_candidates`, `num_collision_free_candidates`, `num_goal_roots`, `num_ik_supplements`;
  - `num_search_stages`, `num_rrt_iterations`, `num_pruned_subtrees`, `connected_goal_index`;
  - `best_position_error`, `best_orientation_error`, `best_ik_residual`;
  - `rejected_collision_candidates`: list of [`RejectedIkCandidateDiagnostics`] entries for IK solutions discarded due to collision.
- **Per-stage timings** (`result.timings`, [`MotionPlanTimings`]): `start_collision_check_sec`, `ik_sec`, `goal_collision_filter_sec`, `path_planning_sec`, `simplification_sec`, `time_parameterization_sec`, `path_validation_sec`, `end_effector_path_sampling_sec`, and `total_sec`.

| Symptom | Fields to Inspect | Recommended Action |
| --- | --- | --- |
| Start configuration in collision | `collision_failure.stage`, `first_collision.geom_a/b` | Ensure gripper links are listed in `attach_body(..., ignored_gripper_links=...)`, or exclude the target object via `excluded_bodies/geoms` during approach. |
| IK converges but no collision-free goal | `diagnostics.num_converged_candidates > 0` with `num_collision_free_candidates == 0`, `rejected_collision_candidates` | Verify the target pose is not penetrating a table or shelf; relax `QuaternionOrientationGoal` tolerance or increase `num_ik_seeds`. |
| Hard queries take too long | `diagnostics.num_search_stages`, `num_rrt_iterations`, `timings.path_planning_sec` | Set `planning_timeout`, or lower `extra_search_iterations` alongside `max_iterations` (lowering only `max_iterations` does not cap stage two). |
| Replay tracking lags behind | Actual joint positions vs. `sample_positions` | Lower `max_velocity` / `max_acceleration`, switch to `trajectory_mode="quintic_stop"`, and add settle steps after replay. |

## Complete Examples and Next Steps

Three full Franka Panda **zero-via-point direct-pose** collision-free motion planning demos are provided under `examples/motion_planning/`. Built on the current CPU SDK's `MotionPlanner(..., trajectory_mode="quintic_stop")` with `IkChain.get_bias_force()` gravity feedforward, none of them hardcode `pre-grasp`, `lift`, or detour waypoints: each phase submits only the target grasp or place `CartesianGoal` and generates smooth 3D obstacle-avoiding curves automatically. Press `Space` to start in window mode (`R` to reset), or pass `--headless` to run the full closed-loop verification without a window.

### Shelf Pick-and-Place

Corresponding to the hero video at the top of this page, this demo uses two direct Cartesian goals to pick a can from a carton, attach it as a payload, and place it upright on the third shelf (supports `--seed <int>` and `--headless`):

```bash
uv run python examples/motion_planning/pick_and_place_panda_demo.py
```

### Tabletop Sorting over Obstacles

Uses 10 direct Cartesian goals (5 items × grasp/place) to carry toys and blocks smoothly over a central obstacle wall of glass bottles, a book rack, and a potted flower into target bowls and a fruit plate (supports `--rounds <N>`, `--seed <int>`, `--shuffle`, and `--headless`):

```bash
uv run python examples/motion_planning/table_sort_panda_demo.py
```

```{video} /_static/videos/motion_planning_table_sort.mp4
:caption: Franka Panda tabletop sorting demo (8x speed, 176.42 s physical execution): zero-via-point direct-pose planning smoothly arcs five items over the central obstacle wall into their target containers.
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

### Washbasin Cup Placement

Uses 6 direct Cartesian goals (3 cups × grasp/place) to pick cups from the side counters, curve past articulated swivel taps without scripted detours, and place each cup upright on the washbasin floor (supports `--rounds <N>`, `--seed <int>`, `--shuffle`, and `--headless`):

```bash
uv run python examples/motion_planning/washbasin_panda_demo.py
```

```{video} /_static/videos/motion_planning_washbasin.mp4
:caption: Franka Panda washbasin cup placement demo (5x speed, 126.96 s physical execution): zero-via-point direct-pose planning generates smooth arcs around the articulated gooseneck taps to place three cups upright inside the sink.
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

### Next Steps

- For full class signatures, parameters, and return types, see the [Python API Reference: `motrixsim.planner`](../../api_reference/planner/index.md).
- For `IkChain` setup and single-pose inverse kinematics, see [Inverse Kinematics (IK)](ik.md).
- For task-space torque control, see [Operational Space Controller (OSC)](osc.md).

[`MotionPlanner`]: motrixsim.planner.MotionPlanner
[`MotionPlanRequest`]: motrixsim.planner.MotionPlanRequest
[`MotionPlanResult`]: motrixsim.planner.MotionPlanResult
[`PlanGoal`]: motrixsim.planner.PlanGoal
[`JointGoal`]: motrixsim.planner.JointGoal
[`CartesianGoal`]: motrixsim.planner.CartesianGoal
[`PointPositionGoal`]: motrixsim.planner.PointPositionGoal
[`FreeOrientationGoal`]: motrixsim.planner.FreeOrientationGoal
[`QuaternionOrientationGoal`]: motrixsim.planner.QuaternionOrientationGoal
[`JointTrajectory`]: motrixsim.planner.JointTrajectory
[`JointTrajectorySamples`]: motrixsim.planner.JointTrajectorySamples
[`MotionPlanCollisionCheck`]: motrixsim.planner.MotionPlanCollisionCheck
[`MotionPlanCollisionPair`]: motrixsim.planner.MotionPlanCollisionPair
[`CollisionFailure`]: motrixsim.planner.CollisionFailure
[`MotionPlanDiagnostics`]: motrixsim.planner.MotionPlanDiagnostics
[`RejectedIkCandidateDiagnostics`]: motrixsim.planner.RejectedIkCandidateDiagnostics
[`MotionPlanTimings`]: motrixsim.planner.MotionPlanTimings
[`IkChain`]: motrixsim.ik.IkChain
