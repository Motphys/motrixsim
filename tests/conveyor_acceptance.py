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

"""Physics-only conveyor acceptance: laps, safety and load-response evidence.

Run from the repository root with a surface-capable SDK:
    python tests/conveyor_acceptance.py --seconds 180 --laps 5
"""

import argparse
import importlib.util
import json
import math
from pathlib import Path

import numpy as np

DEMO_PATH = Path(__file__).resolve().parents[1] / "examples/physics/conveyor.py"


def load_demo():
    spec = importlib.util.spec_from_file_location("conveyor_demo", DEMO_PATH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


HALF_LENGTH = 3.0
RADIUS = 1.5
SPEED = 0.65
DT = 0.002
LENGTH = 4 * HALF_LENGTH + 2 * math.pi * RADIUS


def path_coordinate(x, y):
    """Counter-clockwise stadium centreline projection, in metres."""
    if x > HALF_LENGTH:
        angle = math.atan2(y, x - HALF_LENGTH)
        return 2 * HALF_LENGTH + RADIUS * (angle + math.pi / 2)
    if x < -HALF_LENGTH:
        angle = math.atan2(y, x + HALF_LENGTH)
        if angle < math.pi / 2:
            angle += math.tau
        return 4 * HALF_LENGTH + math.pi * RADIUS + RADIUS * (angle - math.pi / 2)
    return x + HALF_LENGTH if y < 0 else 2 * HALF_LENGTH + math.pi * RADIUS + HALF_LENGTH - x


def path_distance(x, y):
    if abs(x) <= HALF_LENGTH:
        return abs(abs(y) - RADIUS)
    return abs(math.hypot(abs(x) - HALF_LENGTH, y) - RADIUS)


class AcceptanceMonitor:
    def __init__(self):
        self.demo = load_demo().ConveyorDemo()
        self.model, self.data = self.demo.model, self.demo.data
        self.cargos = self.demo.cargos
        self.time = self.demo.time
        self.last = np.array([path_coordinate(*cargo.get_pose(self.data)[:2]) for cargo in self.cargos])
        self.previous_positions = np.array([cargo.get_pose(self.data)[:3] for cargo in self.cargos])
        self.inspected_time = 0.0
        self.travel = np.zeros(4)
        self.last_progress = np.zeros(4)
        self.progress_mark = np.zeros(4)
        self.time = 0.0
        self.effects = {
            "max_low_slip_m_s": 0.0,
            "min_loaded_return_m_s": SPEED,
            "max_station_clear_return_m_s": 0.0,
            "given_loaded_samples": 0,
            "coupled_loaded_samples": 0,
            "min_loaded_contact_torque_nm": 0.0,
            "low_slip_samples": 0,
            "min_given_loaded_cargo_m_s": None,
            "max_given_loaded_cargo_m_s": None,
            "recovery_events": [],
        }
        self.last_effect_sample = -1.0
        self.active_loading = None
        self.pending_recovery = None
        self.given_lift = self.model.joint_dof_pos_indices[self.model.joint_names.index("given_lift")]
        self.coupled_lift = self.model.joint_dof_pos_indices[self.model.joint_names.index("coupled_lift")]

    def metrics(self):
        surface_speed = self.return_speed()
        positions = [cargo.get_pose(self.data) for cargo in self.cargos]
        speeds = [float(cargo.get_linear_velocity(self.data)[0]) for cargo in self.cargos]
        given = [v for p, v in zip(positions, speeds) if p[1] < -1 and abs(p[0] + 1) < 0.4]
        coupled = [-v for p, v in zip(positions, speeds) if p[1] > 1 and abs(p[0] - 1) < 0.4]
        low = [v for p, v in zip(positions, speeds) if p[1] < -1 and -0.3 < p[0] < 2.8]
        given_loaded = bool(given) and float(self.data.dof_pos[self.given_lift]) > 0.015
        coupled_loaded = bool(coupled) and float(self.data.dof_pos[self.coupled_lift]) > 0.015
        if self.time > 1 and self.time - self.last_effect_sample >= 0.0499:
            self.last_effect_sample = self.time
            if low:
                self.effects["max_low_slip_m_s"] = max(self.effects["max_low_slip_m_s"], max(1.15 - v for v in low))
                self.effects["low_slip_samples"] += 1
            if given_loaded:
                self.effects["given_loaded_samples"] += 1
                previous_min = self.effects["min_given_loaded_cargo_m_s"]
                previous_max = self.effects["max_given_loaded_cargo_m_s"]
                self.effects["min_given_loaded_cargo_m_s"] = (
                    min(given) if previous_min is None else min(previous_min, min(given))
                )
                self.effects["max_given_loaded_cargo_m_s"] = (
                    max(given) if previous_max is None else max(previous_max, max(given))
                )
            if coupled_loaded:
                torque = self.demo.contact_torque()
                if not math.isfinite(torque):
                    raise RuntimeError("Invalid return transmission report under load")
                self.effects["min_loaded_contact_torque_nm"] = min(self.effects["min_loaded_contact_torque_nm"], torque)
                self.effects["coupled_loaded_samples"] += 1
                self.effects["min_loaded_return_m_s"] = min(self.effects["min_loaded_return_m_s"], surface_speed)
                if self.active_loading is None:
                    self.active_loading = {"loaded_at_s": self.time, "minimum_speed_m_s": surface_speed}
                self.active_loading["minimum_speed_m_s"] = min(self.active_loading["minimum_speed_m_s"], surface_speed)
                self.pending_recovery = None
            elif not coupled:
                self.effects["max_station_clear_return_m_s"] = max(
                    self.effects["max_station_clear_return_m_s"], surface_speed
                )
                if self.active_loading is not None:
                    self.pending_recovery = self.active_loading
                    self.pending_recovery["cleared_at_s"] = self.time
                    self.active_loading = None
                if self.pending_recovery is not None and surface_speed > 0.60:
                    event = self.pending_recovery
                    if event["minimum_speed_m_s"] < 0.5:
                        event["recovered_at_s"] = self.time
                        event["recovered_speed_m_s"] = surface_speed
                        self.effects["recovery_events"].append(event)
                    self.pending_recovery = None

    def return_speed(self):
        return self.demo.return_speed()

    def advance(self):
        self.demo.advance()
        self.time = self.demo.time

    def inspect(self, strict=True):
        elapsed = self.time - self.inspected_time
        if strict and elapsed > 0.051:
            raise RuntimeError("Safety monitor sampling gap exceeds 51 ms")
        for i, cargo in enumerate(self.cargos):
            pose = np.asarray(cargo.get_pose(self.data))
            if not np.isfinite(pose).all():
                raise RuntimeError(f"cargo {i}: nonfinite pose at {self.time}")
            displacement = np.linalg.norm(pose[:3] - self.previous_positions[i])
            if strict and displacement > 2.0 * elapsed + 0.002:
                raise RuntimeError(f"cargo {i}: discontinuous displacement at {self.time}")
            self.previous_positions[i] = pose[:3]
            coordinate = path_coordinate(*pose[:2])
            delta = (coordinate - self.last[i] + LENGTH / 2) % LENGTH - LENGTH / 2
            self.travel[i] += delta
            self.last[i] = coordinate
            if self.travel[i] - self.progress_mark[i] > 0.1:
                self.last_progress[i] = self.time
                self.progress_mark[i] = self.travel[i]
            # A rotated .32 m square has circumradius .227 m; a .16 m
            # centreline tolerance keeps its entire footprint inside the rails.
            if strict and not (0.07 < pose[2] < 0.16 and path_distance(*pose[:2]) < 0.16):
                raise RuntimeError(f"cargo {i} left conveyor at t={self.time:.2f}: {pose.tolist()}")
            if strict and self.time - self.last_progress[i] > 12:
                raise RuntimeError(
                    f"cargo {i} stalled at t={self.time:.2f}: {pose.tolist()} travel={self.travel.tolist()}"
                )
        self.inspected_time = self.time
        if not np.isfinite(self.data.dof_vel).all():
            raise RuntimeError("Nonfinite velocities")

    def report(self):
        result = {
            "time_s": round(self.time, 3),
            "laps": (self.travel / LENGTH).round(4).tolist(),
            "return_surface_m_s": round(self.return_speed(), 4),
            "contact_torque_nm": self.demo.contact_torque(),
            "positions": [np.asarray(c.get_pose(self.data))[:3].round(4).tolist() for c in self.cargos],
            "effects": self.effects.copy(),
        }
        print(json.dumps(result), flush=True)
        return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=180)
    parser.add_argument("--laps", type=int, default=5)
    parser.add_argument("--report", type=Path)
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0 or args.laps < 1:
        parser.error("seconds must be positive and finite; laps must be at least one")
    monitor = AcceptanceMonitor()
    for step in range(round(args.seconds / DT)):
        monitor.advance()
        if step % 25 == 0:
            monitor.inspect()
            monitor.metrics()
    monitor.inspect()
    result = monitor.report()
    if min(monitor.travel / LENGTH) < args.laps:
        raise RuntimeError(f"Not all cargos completed {args.laps} laps")
    effects = monitor.effects
    if not (
        effects["max_low_slip_m_s"] > 0.2
        and effects["min_loaded_return_m_s"] < 0.5
        and effects["max_station_clear_return_m_s"] > 0.60
        and effects["given_loaded_samples"] > 10
        and effects["coupled_loaded_samples"] > 10
        and effects["min_loaded_contact_torque_nm"] < 0
        and effects["recovery_events"]
        and math.isfinite(effects["min_given_loaded_cargo_m_s"])
        and math.isfinite(effects["max_given_loaded_cargo_m_s"])
    ):
        raise RuntimeError(f"Missing friction/coupling evidence: {effects}")
    if args.report:
        args.report.write_text(json.dumps(result, indent=2) + "\n")
    print("PASS: all free cargos completed physical laps without resets/teleports")


if __name__ == "__main__":
    main()
