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

"""Arm path of a UR5e + Robotiq 2F-85 (used by ``sensors/gripper_tactile_grasp.py``): joint targets
for a gripper pointing down that moves on straight lines above a grasp point, solved with inverse
kinematics before the arm moves."""

from collections.abc import Sequence

import numpy as np
from scipy.spatial.transform import Rotation

import motrixsim as mx
from motrixsim import ik


def smoothstep(s: float) -> float:
    """Minimum-jerk blend from 0 to 1 on s in [0, 1]."""
    s = min(max(s, 0.0), 1.0)
    return s * s * s * (10.0 - 15.0 * s + 6.0 * s * s)


HOME = np.array([-1.5708, -1.5708, 1.5708, -1.5708, -1.5708, 0.0])  # UR5e joints, gripper pointing down
# Gripper pointing down with the pads facing world ±x; the gripper is symmetric, so both signs of
# the pad axis are valid and the shorter joint path wins.
GRASP_QUATS = [
    Rotation.from_matrix([[0, 1, 0], [1, 0, 0], [0, 0, -1]]).as_quat(),
    Rotation.from_matrix([[0, -1, 0], [-1, 0, 0], [0, 0, -1]]).as_quat(),
]
JOINT_LO = np.array([-2 * np.pi, -2 * np.pi, -np.pi, -2 * np.pi, -2 * np.pi, -2 * np.pi])
JOINT_HI = -JOINT_LO


class ArmPath:
    """Arm joint targets at every step from the start of the run (home while settling).

    ``phases`` lists (name, duration [s], target, ...) where target is None (stay) or the height of
    the TCP above the grasp point. The phase named ``approach`` interpolates in joint space from home
    to an IK solution at its target height (the one with the least joint travel over the whole path);
    every later move interpolates the TCP on a straight line at fixed orientation and tracks it with
    warm-started IK. ``tcp_offset`` is the TCP in the gripper base frame (x, y, z, qx, qy, qz, qw)."""

    def __init__(self, model: mx.SceneModel, grasp_point: np.ndarray, dt: float, phases: Sequence[tuple], tcp_offset):
        self.model, self.dt, self.phases = model, dt, phases
        self.data = mx.SceneData(model)
        self.chain = ik.IkChain(model, end_link="gripper_base", start_link="base", end_effector_offset=tcp_offset)
        self.solver = ik.DlsSolver(max_iter=200, step_size=0.5, tolerance=1e-5, damping=1e-3)
        self.grasp_point = grasp_point
        above = next(p[2] for p in phases if p[0] == "approach")

        best = None
        for quat in GRASP_QUATS:
            self.quat = quat
            for q_above in self._solutions(self._target(above)):
                try:
                    path = self._build(q_above)
                except RuntimeError:
                    continue
                travel = np.abs(np.diff(path, axis=0)).sum()
                if best is None or travel < best[0]:
                    best = (travel, path)
        if best is None:
            raise RuntimeError("no IK solution tracks the whole path within the joint limits")
        self.path = best[1].astype(np.float32)

    def _target(self, height: float) -> np.ndarray:
        return np.concatenate([self.grasp_point + [0.0, 0.0, height], self.quat]).astype(np.float32)

    def _solutions(self, target: np.ndarray) -> list[np.ndarray]:
        """Distinct IK solutions from the home pose and random seeds."""
        rng = np.random.default_rng(0)
        found = []
        for seed in [HOME] + [rng.uniform(JOINT_LO / 2, JOINT_HI / 2) for _ in range(20)]:
            q = self._ik(seed, target)
            if q is not None and all(np.linalg.norm(q - f) > 0.2 for f in found):
                found.append(q)
        return found

    def _ik(self, seed: np.ndarray, target: np.ndarray) -> np.ndarray | None:
        q = np.array(self.data.dof_pos)
        q[:6] = seed
        self.data.set_dof_pos(q, self.model)
        mx.forward_kinematic(self.model, self.data)
        solution = self.solver.solve(self.chain, self.data, target)
        q = np.array(solution[2:])
        if solution[1] > 1e-4 or np.any(q < JOINT_LO) or np.any(q > JOINT_HI):
            return None
        return q

    def _build(self, q_above: np.ndarray) -> np.ndarray:
        q, height, path = HOME, None, []
        for name, duration, target, *_ in self.phases:
            n = round(duration / self.dt)
            q0 = q
            for i in range(1, n + 1):
                s = smoothstep(i / n)
                if name == "approach":
                    q = q0 + s * (q_above - q0)
                elif target is not None and height is not None:
                    q = self._ik(q, self._target(height + s * (target - height)))
                    if q is None:
                        raise RuntimeError(f"IK tracking failed in phase {name}")
                path.append(q)
            if target is not None:
                height = target
        return np.array(path)

    def __call__(self, step: int) -> np.ndarray:
        return self.path[min(step, len(self.path) - 1)]
