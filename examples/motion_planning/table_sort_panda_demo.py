# Copyright (C) 2020-2026 Motphys Technology Co., Ltd. All Rights Reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
# ==============================================================================

"""Zero-via-point direct-pose Franka Panda tabletop sorting over an obstacle wall (V1 SDK).

Calls ``MotionPlanner.plan()`` with ``trajectory_mode="quintic_stop"`` directly
on target Cartesian grasp and place poses for all 5 items (10 direct goals
total) — no scripted pre-grasp, lift, overhead clearance via-points, or retreat
waypoints. Uses ``IkChain.get_bias_force()`` gravity + actuator-damping
feedforward and verifies obstacle stability.
"""

from __future__ import annotations

import argparse
import math
import random
import time
from collections.abc import Generator
from pathlib import Path

import numpy as np

import motrixsim as mx
from motrixsim import SceneData, step
from motrixsim.ik import IkChain
from motrixsim.planner import (
    CartesianGoal,
    MotionPlanner,
    MotionPlanRequest,
    PointPositionGoal,
    QuaternionOrientationGoal,
)
from motrixsim.render import Color, RenderApp, RenderSettings

ASSETS = Path(__file__).resolve().parents[1] / "assets"
SCENE_XML = ASSETS / "Robotic_Arm/scene_table_sort_panda.xml"

SIM_DT = 0.002
CTRL_DT = 0.01
CTRL_STEPS = round(CTRL_DT / SIM_DT)
ARM_CTRL = slice(0, 7)
GRIPPER_CTRL = 7
GRIPPER_OPEN = 0.04
GRIPPER_CLOSED = 0.0

HOME_Q = np.array(
    [0.0, -0.6, 0.0, -2.4, 0.0, 1.8, np.pi / 4, GRIPPER_OPEN, GRIPPER_OPEN],
    dtype=np.float32,
)

MAX_VELOCITY = 0.5
MAX_ACCELERATION = 1.0
MAX_JERK = 20.0
POS_TOL = 0.001
ORI_TOL = 0.02
SAMPLE_DT = 0.005
PLANNING_TIMEOUT_S = 5.0
PANDA_KP = np.array([4500.0, 4500.0, 3500.0, 3500.0, 2000.0, 2000.0, 2000.0], dtype=np.float64)

MIN_EXEC_SCALE = 2.0
MAX_EE_ANGULAR_RATE = 0.22
MAX_EE_ACCEL = 0.35

TABLE_DOWN_QUAT = [1.0, 0.0, 0.0, 0.0]
INIT_SETTLE_STEPS = 50

TASK_ITEMS = [
    {
        "label": "orange",
        "body": "item_toy_orange_B_toy_orange",
        "grasp_z_offset": 0.005,
        "grasp_quat": TABLE_DOWN_QUAT,
        "place_pos": [-0.235, 0.340, 0.811],
        "place_quat": TABLE_DOWN_QUAT,
        "grip_steps": 40,
        "release_steps": 100,
    },
    {
        "label": "strawberry",
        "body": "item_strawberry_toy_B_strawberry_toy",
        "grasp_z_offset": 0.005,
        "grasp_quat": TABLE_DOWN_QUAT,
        "place_pos": [-0.165, 0.340, 0.808],
        "place_quat": TABLE_DOWN_QUAT,
        "grip_steps": 40,
        "release_steps": 100,
    },
    {
        "label": "pineapple",
        "body": "item_pineapple_toy_B_pineapple_toy",
        "grasp_z_offset": 0.010,
        "grasp_quat": TABLE_DOWN_QUAT,
        "place_pos": [-0.380, 0.360, 0.814],
        "place_quat": TABLE_DOWN_QUAT,
        "grip_steps": 40,
        "release_steps": 100,
    },
    {
        "label": "red block",
        "body": "item_red_B_colour_block",
        "grasp_z_offset": 0.005,
        "grasp_quat": TABLE_DOWN_QUAT,
        "place_pos": [-0.020, 0.240, 0.810],
        "place_quat": TABLE_DOWN_QUAT,
        "grip_steps": 40,
        "release_steps": 100,
    },
    {
        "label": "yellow block",
        "body": "item_yellow_B_colour_block",
        "grasp_z_offset": 0.005,
        "grasp_quat": TABLE_DOWN_QUAT,
        "place_pos": [-0.020, 0.420, 0.810],
        "place_quat": TABLE_DOWN_QUAT,
        "grip_steps": 40,
        "release_steps": 100,
    },
]

TRAIL_MAX_POINTS = 10000
COLOR_PLANNED = Color.rgb(0.0, 0.85, 1.0)
COLOR_ACTUAL = Color.rgb(1.0, 0.58, 0.0)
COLOR_TARGET = Color.rgb(0.2, 1.0, 0.35)
COLOR_PLACE = Color.rgb(0.2, 0.5, 1.0)


def quat_conj(q: np.ndarray) -> np.ndarray:
    return np.array([-q[0], -q[1], -q[2], q[3]], dtype=np.float64)


def quat_mul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    av, aw = a[:3], a[3]
    bv, bw = b[:3], b[3]
    return np.r_[aw * bv + bw * av + np.cross(av, bv), aw * bw - np.dot(av, bv)]


def quat_rotate(q: np.ndarray, v: np.ndarray) -> np.ndarray:
    t = 2.0 * np.cross(q[:3], v)
    return v + q[3] * t + np.cross(q[:3], t)


def relative_pose(parent_pose: np.ndarray, child_pose: np.ndarray) -> np.ndarray:
    """Compute child pose expressed in parent frame: T_parent^{-1} * T_child ([x,y,z,qx,qy,qz,qw])."""
    p_inv_q = quat_conj(parent_pose[3:7])
    rel_pos = quat_rotate(p_inv_q, child_pose[:3] - parent_pose[:3])
    rel_q = quat_mul(p_inv_q, child_pose[3:7])
    rel_q /= max(1e-12, float(np.linalg.norm(rel_q)))
    return np.r_[rel_pos, rel_q]


def quat_angle_rad(a: np.ndarray, b: np.ndarray) -> float:
    return float(2.0 * math.acos(min(1.0, abs(float(np.dot(a, b))))))


def compute_execution_scale(ee_poses: np.ndarray, dt: float) -> float:
    """Scale playback duration to keep EE acceleration and angular rate gentle."""
    scale = MIN_EXEC_SCALE
    if len(ee_poses) >= 3 and dt > 1e-6:
        pos = ee_poses[:, :3]
        quats = ee_poses[:, 3:7]
        v = np.gradient(pos, dt, axis=0)
        a = np.gradient(v, dt, axis=0)
        max_acc = float(np.max(np.linalg.norm(a, axis=1)))
        if max_acc > MAX_EE_ACCEL:
            scale = max(scale, math.sqrt(max_acc / MAX_EE_ACCEL))
        omegas = [quat_angle_rad(quats[i], quats[i + 1]) / dt for i in range(len(quats) - 1)]
        max_omega = max(omegas) if omegas else 0.0
        if max_omega > MAX_EE_ANGULAR_RATE:
            scale = max(scale, max_omega / MAX_EE_ANGULAR_RATE)
    return float(scale)


def _make_planner(chain: IkChain, seed: int) -> MotionPlanner:
    return MotionPlanner(
        chain,
        max_velocity=MAX_VELOCITY,
        max_acceleration=MAX_ACCELERATION,
        max_jerk=MAX_JERK,
        trajectory_mode="quintic_stop",
        max_iterations=5000,
        extra_search_iterations=50000,
        planning_timeout=PLANNING_TIMEOUT_S,
        seed=seed,
        return_end_effector_waypoints=True,
        max_end_effector_waypoints=512,
    )


class TableSortDemo:
    """Zero-via-point Franka Panda tabletop sorting demo."""

    def __init__(self, render: RenderApp | None = None, seed: int = 0):
        self.render = render
        self.seed = seed
        self.model = mx.msd.from_file(str(SCENE_XML)).build()
        self.model.options.timestep = SIM_DT
        self.model.reports.contacting_geoms = True
        self.data = SceneData(self.model)
        self.preview_data = SceneData(self.model)

        self.panda = self.model.get_body(self.model.get_body_index("link0"))
        self.hand_link = self.model.get_link("hand")
        self.chain = IkChain(
            self.model,
            end_link="hand",
            start_link="link0",
            end_effector_offset=[0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 1.0],
        )
        self.planner = _make_planner(self.chain, self.seed)

        self.planned_paths: list[np.ndarray] = []
        self.actual_trail: list[np.ndarray] = []
        self.active_target: np.ndarray | None = None
        self.active_place: np.ndarray | None = None
        self._trail_tick = 0
        self.step_count = 0
        self.completed = False
        self.failure_reason: str | None = None
        self.obstacle_init_pos: dict[str, np.ndarray] = {}

        self._reset_scene()

    def _reset_scene(self) -> None:
        self.data = SceneData(self.model)
        self.panda.set_dof_pos(self.data, HOME_Q, include_floatingbase=False)
        ctrls = self.data.actuator_ctrls.copy()
        ctrls[ARM_CTRL] = HOME_Q[:7]
        ctrls[GRIPPER_CTRL] = GRIPPER_OPEN
        self.data.actuator_ctrls = ctrls
        mx.forward_kinematic(self.model, self.data)
        step(self.model, self.data)
        self.planner.detach_body(self.model)

        self.obstacle_init_pos.clear()
        for bidx in range(self.model.num_bodies):
            b = self.model.get_body(bidx)
            if b.name and b.name.startswith("wall_"):
                self.obstacle_init_pos[b.name] = np.asarray(b.get_pose(self.data)[:3], dtype=np.float64).copy()

        self.planned_paths.clear()
        self.actual_trail.clear()
        self.active_target = None
        self.active_place = None
        self._trail_tick = 0
        self.step_count = 0
        self.completed = False
        self.failure_reason = None

    def _set_arm_target(self, q_cmd: np.ndarray, dq_cmd: np.ndarray | None = None) -> None:
        q64 = np.asarray(q_cmd, dtype=np.float64)
        tau_g = np.asarray(self.chain.get_bias_force(self.data), dtype=np.float64)
        vel_ff = 0.1 * np.asarray(dq_cmd, dtype=np.float64) if dq_cmd is not None else 0.0
        u = (q64 + vel_ff + tau_g / PANDA_KP).astype(np.float32)
        c = self.data.actuator_ctrls.copy()
        c[ARM_CTRL] = u
        self.data.actuator_ctrls = c

    def _set_gripper(self, opening: float) -> None:
        c = self.data.actuator_ctrls.copy()
        c[GRIPPER_CTRL] = opening
        self.data.actuator_ctrls = c

    def _record_trail(self) -> None:
        self._trail_tick += 1
        if self._trail_tick % 2 != 0:
            return
        self.actual_trail.append(np.asarray(self.chain.get_end_effector_pose(self.data)[:3], dtype=np.float32).copy())
        if len(self.actual_trail) > TRAIL_MAX_POINTS:
            del self.actual_trail[0]

    def _step_control(self) -> None:
        for _ in range(CTRL_STEPS):
            step(self.model, self.data)
        self.step_count += 1

    def _wait(self, n_steps: int) -> Generator[None, None, None]:
        for _ in range(n_steps):
            self._step_control()
            yield

    def _sample_ee_poses(self, traj) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        dur = float(traj.duration_sec)
        n5 = max(2, int(math.ceil(dur / SAMPLE_DT)) + 1)
        t5 = np.linspace(0.0, dur, n5, dtype=np.float64)
        q5 = np.array([traj.position_at(float(t)) for t in t5], dtype=np.float64)
        fingers = np.asarray(self.panda.get_joint_dof_pos(self.data)[7:9], dtype=np.float32)
        ee_poses = []
        for row in q5:
            self.panda.set_dof_pos(
                self.preview_data,
                np.r_[row.astype(np.float32), fingers],
                include_floatingbase=False,
            )
            mx.forward_kinematic(self.model, self.preview_data)
            ee_poses.append(np.asarray(self.chain.get_end_effector_pose(self.preview_data), dtype=np.float64))
        return t5, q5, np.asarray(ee_poses, dtype=np.float64)

    def _attach_with_clearance(self, body, body_name: str) -> tuple[np.ndarray, np.ndarray]:
        hand_pose = np.asarray(self.hand_link.get_pose(self.data), dtype=np.float64)
        obj_pose = np.asarray(body.get_pose(self.data), dtype=np.float64)
        grasp_offset = relative_pose(hand_pose, obj_pose)

        cur_q7 = np.asarray(self.chain.get_dof_pos(self.data), dtype=np.float32).tolist()
        attach_offset = grasp_offset.copy()
        for lift_mm in (0.0, 1.0, 2.0, 3.0, 4.0, 5.0):
            lifted = obj_pose.copy()
            lifted[2] += lift_mm * 1e-3
            cand = relative_pose(hand_pose, lifted)
            self.planner.attach_body(
                self.model,
                body_name,
                "hand",
                ["hand", "left_finger", "right_finger"],
                cand.astype(np.float32),
            )
            if self.planner.is_collision_free(self.data, cur_q7):
                attach_offset = cand
                if lift_mm > 0.0:
                    lifted[2] += 1.0e-3
                    cand2 = relative_pose(hand_pose, lifted)
                    self.planner.attach_body(
                        self.model,
                        body_name,
                        "hand",
                        ["hand", "left_finger", "right_finger"],
                        cand2.astype(np.float32),
                    )
                    if self.planner.is_collision_free(self.data, cur_q7):
                        attach_offset = cand2
                break
        return grasp_offset, attach_offset

    def _plan_and_execute(
        self,
        request: MotionPlanRequest,
        phase: str,
        *,
        carry_body=None,
        carry_body_name: str | None = None,
        grasp_offset: np.ndarray | None = None,
        attach_offset: np.ndarray | None = None,
    ) -> Generator[None, None, bool]:
        start_ee_z = float(self.chain.get_end_effector_pose(self.data)[2])

        res = None
        ee_arr = np.zeros((0, 7), dtype=np.float64)
        q5 = np.zeros((0, 7), dtype=np.float64)
        dur = 0.0
        wall_sec = 0.0

        max_attempts = 5 if carry_body is not None else 1
        for attempt in range(max_attempts):
            active_planner = self.planner if attempt == 0 else _make_planner(self.chain, self.seed + 101 * attempt)
            if attempt > 0 and carry_body_name is not None and attach_offset is not None:
                active_planner.attach_body(
                    self.model,
                    carry_body_name,
                    "hand",
                    ["hand", "left_finger", "right_finger"],
                    attach_offset.astype(np.float32),
                )
            t0 = time.perf_counter()
            cand_res = active_planner.plan(self.data, request)
            wall_sec += time.perf_counter() - t0
            if not cand_res.success or cand_res.trajectory is None:
                res = cand_res
                continue

            _, cand_q5, cand_ee = self._sample_ee_poses(cand_res.trajectory)
            if carry_body is not None:
                dep_end = max(3, int(len(cand_ee) * 0.20))
                min_dep_z = float(np.min(cand_ee[:dep_end, 2]))
                if min_dep_z < start_ee_z - 0.0015 and attempt < max_attempts - 1:
                    continue
            res = cand_res
            dur = float(cand_res.trajectory.duration_sec)
            q5 = cand_q5
            ee_arr = cand_ee
            break

        if res is None or not res.success or res.trajectory is None:
            self.failure_reason = (
                f"[{phase}] no feasible plan" if res is None else f"[{phase}] {res.status}: {res.failure_reason}"
            )
            print(f"FAILED {self.failure_reason}", flush=True)
            return False

        traj = res.trajectory
        exec_scale = compute_execution_scale(ee_arr, dur / max(1, len(ee_arr) - 1))
        self.planned_paths.append(ee_arr[:, :3].astype(np.float32))
        print(
            f"[table] [{phase}] OK: {len(res.waypoints)} wps, "
            f"dur={dur:.2f}s (scale={exec_scale:.2f}), wall={wall_sec * 1e3:.1f}ms",
            flush=True,
        )

        exec_dur = dur * exec_scale
        n_exec = max(2, int(math.ceil(exec_dur / CTRL_DT)) + 1)
        for k in range(n_exec):
            t_plan = min(dur, (k * CTRL_DT) / exec_scale)
            q_cmd = np.asarray(traj.position_at(float(t_plan)), dtype=np.float64)
            dq_cmd = np.asarray(traj.velocity_at(float(t_plan)), dtype=np.float64) / exec_scale
            self._set_arm_target(q_cmd, dq_cmd)
            self._step_control()
            yield
            if carry_body is not None and grasp_offset is not None:
                cur_hand = np.asarray(self.hand_link.get_pose(self.data), dtype=np.float64)
                pred_obj = cur_hand[:3] + quat_rotate(cur_hand[3:7], grasp_offset[:3])
                actual_obj = np.asarray(carry_body.get_pose(self.data)[:3], dtype=np.float64)
                if float(np.linalg.norm(actual_obj - pred_obj)) > 0.08:
                    self.failure_reason = f"[{phase}] payload slipped during carry"
                    print(f"FAILED {self.failure_reason}", flush=True)
                    return False

        self._set_arm_target(q5[-1])
        yield from self._wait(50)
        return True

    def _round(self, shuffle: bool = False) -> Generator[None, None, None]:
        self._set_arm_target(HOME_Q[:7])
        yield from self._wait(INIT_SETTLE_STEPS)

        items = list(TASK_ITEMS)
        if shuffle:
            random.Random(self.seed).shuffle(items)

        for item in items:
            label = item["label"]
            body_name = item["body"]
            body = self.model.get_body(self.model.get_body_index(body_name))

            # Phase 1: Direct Cartesian grasp (zero via points).
            live_pos = np.asarray(body.get_pose(self.data)[:3], dtype=np.float64)
            grasp_pos = live_pos + np.array([0.0, 0.0, float(item["grasp_z_offset"])], dtype=np.float64)
            grasp_quat = np.asarray(item["grasp_quat"], dtype=np.float64)
            grasp_quat /= np.linalg.norm(grasp_quat)
            self.active_target = grasp_pos.copy()
            self.active_place = np.asarray(item["place_pos"], dtype=np.float64)

            req_grasp = MotionPlanRequest(
                CartesianGoal(
                    PointPositionGoal(grasp_pos.astype(np.float32).tolist(), POS_TOL),
                    QuaternionOrientationGoal(grasp_quat.astype(np.float32).tolist(), ORI_TOL),
                )
            )
            ok = yield from self._plan_and_execute(req_grasp, phase=f"{label} grasp")
            if not ok:
                return

            # Close gripper and attach held object.
            self._set_gripper(GRIPPER_CLOSED)
            yield from self._wait(int(item["grip_steps"]))
            grasp_offset, attach_offset = self._attach_with_clearance(body, body_name)

            # Phase 2: Direct Cartesian place with attached payload (zero via points).
            place_pos = np.asarray(item["place_pos"], dtype=np.float64)
            place_quat = np.asarray(item["place_quat"], dtype=np.float64)
            place_quat /= np.linalg.norm(place_quat)
            self.active_target = None
            self.active_place = place_pos.copy()

            req_place = MotionPlanRequest(
                CartesianGoal(
                    PointPositionGoal(place_pos.astype(np.float32).tolist(), POS_TOL),
                    QuaternionOrientationGoal(place_quat.astype(np.float32).tolist(), ORI_TOL),
                )
            )
            ok = yield from self._plan_and_execute(
                req_place,
                phase=f"{label} place",
                carry_body=body,
                carry_body_name=body_name,
                grasp_offset=grasp_offset,
                attach_offset=attach_offset,
            )
            if not ok:
                self.planner.detach_body(self.model)
                return

            # Release object and detach payload.
            self._set_gripper(GRIPPER_OPEN)
            self.planner.detach_body(self.model)
            yield from self._wait(int(item["release_steps"]))

            final_pos = np.asarray(body.get_pose(self.data)[:3], dtype=np.float64)
            xy_err = float(np.linalg.norm(final_pos[:2] - place_pos[:2]))
            print(f"  [{label} place] settled xy_err={xy_err * 1000:.1f} mm", flush=True)
            if xy_err > 0.09:
                self.failure_reason = f"{label} placement xy_err={xy_err:.3f} m > 0.09 m"
                print(f"FAILED {self.failure_reason}", flush=True)
                return

        max_obs_disp = 0.0
        for bname, init_p in self.obstacle_init_pos.items():
            cur_p = np.asarray(
                self.model.get_body(self.model.get_body_index(bname)).get_pose(self.data)[:3],
                dtype=np.float64,
            )
            max_obs_disp = max(max_obs_disp, float(np.linalg.norm(cur_p - init_p)))
        print(
            f"[table] max_obstacle_disp={max_obs_disp * 1000:.2f} mm, sim_t={self.step_count * CTRL_DT:.2f}s",
            flush=True,
        )
        self.completed = True

    def _draw_gizmos(self) -> None:
        if self.render is None:
            return
        giz = self.render.gizmos
        for pts in self.planned_paths:
            if len(pts) >= 2:
                stride = max(1, len(pts) // 48)
                sub = pts[::stride]
                if not np.allclose(sub[-1], pts[-1]):
                    sub = np.vstack([sub, pts[-1:]])
                for p0, p1 in zip(sub[:-1], sub[1:]):
                    giz.draw_line(start=p0, end=p1, color=COLOR_PLANNED)
        if len(self.actual_trail) >= 2:
            for p0, p1 in zip(self.actual_trail[:-1], self.actual_trail[1:]):
                giz.draw_line(start=p0, end=p1, color=COLOR_ACTUAL)
        if self.active_target is not None:
            giz.draw_sphere(radius=0.012, pos=self.active_target, color=COLOR_TARGET)
        if self.active_place is not None:
            giz.draw_sphere(radius=0.014, pos=self.active_place, color=COLOR_PLACE)

    def run_headless(self, rounds: int = 1, shuffle: bool = False) -> bool:
        for r in range(rounds):
            if r > 0:
                self._reset_scene()
            for _ in self._round(shuffle=shuffle):
                self._record_trail()
            if not self.completed:
                return False
        print(
            f"[table] completed={self.completed}, steps={self.step_count}, sim_t={self.step_count * CTRL_DT:.2f}s",
            flush=True,
        )
        return True

    def run(self, shuffle: bool = False) -> None:
        assert self.render is not None
        self.render.launch(
            self.model,
            render_settings=RenderSettings(False, True, False, False, False, True),
        )
        self.render.system_camera.set_view([-0.18, 0.0, 0.90], 1.78, -30.0, 195.0)
        print("Press Space to start direct-pose tabletop sorting, R to reset.", flush=True)

        seq: Generator[None, None, None] | None = None
        while not self.render.is_closed:
            t0 = time.perf_counter()
            if self.render.input.is_key_just_pressed("space") and seq is None:
                if self.completed or self.failure_reason is not None:
                    self._reset_scene()
                seq = self._round(shuffle=shuffle)
            if self.render.input.is_key_just_pressed("r"):
                self._reset_scene()
                seq = None

            if seq is not None:
                try:
                    next(seq)
                    self._record_trail()
                except StopIteration:
                    seq = None

            self._draw_gizmos()
            self.render.sync(self.data)
            rem = CTRL_DT - (time.perf_counter() - t0)
            if rem > 0:
                time.sleep(rem)


def main() -> None:
    parser = argparse.ArgumentParser(description="Zero-via-point Franka Panda tabletop sorting demo.")
    parser.add_argument("--seed", type=int, default=0, help="Deterministic planner RNG seed.")
    parser.add_argument("--rounds", type=int, default=1, help="Number of sorting rounds in headless mode.")
    parser.add_argument("--shuffle", action="store_true", help="Randomize item sorting order.")
    parser.add_argument("--headless", action="store_true", help="Run full closed-loop check without a window.")
    args = parser.parse_args()

    if args.headless:
        demo = TableSortDemo(render=None, seed=args.seed)
        if not demo.run_headless(rounds=args.rounds, shuffle=args.shuffle):
            raise SystemExit(1)
        return

    with RenderApp() as render:
        demo = TableSortDemo(render=render, seed=args.seed)
        demo.run(shuffle=args.shuffle)


if __name__ == "__main__":
    main()
