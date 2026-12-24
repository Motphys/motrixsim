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

"""Scripted pick and place of an MPM block with the complete Franka Panda.

Run with a viewer, or use --headless for the full 13-second sequence.
The robot comes from examples/assets/franka_emika_panda; no control policy is required.
"""

from __future__ import annotations

import argparse
import json
import time
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from motrixsim import msd
from motrixsim.gpu.coupler.multirate_workspace import MultirateWorkspace
from motrixsim.gpu.data import SceneData
from motrixsim.gpu.simulator.sim_model import SceneModel

if __package__:
    from ._mpm_points import add_material_points, coupling_method
    from .mpm_surface import MpmSurfaceMesh
else:
    from _mpm_points import add_material_points, coupling_method
    from mpm_surface import MpmSurfaceMesh

TIMESTEP = 0.002
DURATION = 13.0
SPACING = 0.004
BLOCK_SHAPE = (8, 10, 8)
TABLE_HEIGHT = 0.28
PICK = np.array([0.42, 0.0, TABLE_HEIGHT + 0.016])
PLACE = np.array([0.52, 0.0, TABLE_HEIGHT + 0.016])
DOMAIN_MIN, DOMAIN_MAX = (0.33, -0.10, 0.24), (0.62, 0.10, 0.50)
# Offline FK/IK waypoints for the asset's gripper site, pointing downward.
# Seven arm joints remain dynamic; these are actuator targets, not pose writes.
APPROACH = (0, -0.44137438, 0, -2.26698929, 0, 1.82561491, 0.78539813)
LOW = (0, -0.35546883, 0, -2.51864231, 0, 2.16317348, 0.78539813)
HIGH = APPROACH
CARRY = (0, -0.13334439, 0, -1.96712686, 0, 1.83378247, 0.78539813)
PLACE_LOW = (0, -0.05373201, 0, -2.20327781, 0, 2.14954580, 0.78539813)
RETREAT = CARRY
# End time, phase, arm target, finger opening (per finger, metres).
WAYPOINTS = (
    (0.0, "settle", APPROACH, 0.04),
    (0.6, "settle", APPROACH, 0.04),
    (2.0, "approach", LOW, 0.04),
    (2.8, "close", LOW, 0.014),
    (4.5, "lift", HIGH, 0.014),
    (7.5, "transport", CARRY, 0.014),
    (9.2, "lower", PLACE_LOW, 0.014),
    (10.2, "release", PLACE_LOW, 0.04),
    (11.8, "retreat", RETREAT, 0.04),
    (DURATION, "settled", RETREAT, 0.04),
)


def scripted_controls(time):
    """Interpolate fixed joint targets; physics determines actual robot motion."""
    previous = WAYPOINTS[0]
    for target in WAYPOINTS[1:]:
        if time <= target[0]:
            u = np.clip((time - previous[0]) / (target[0] - previous[0]), 0, 1)
            blend = u * u * (3 - 2 * u)
            start = np.array([*previous[2], previous[3]])
            end = np.array([*target[2], target[3]])
            return (start + blend * (end - start)).astype(np.float32).reshape(1, 8), target[1]
        previous = target
    return np.array([[*previous[2], previous[3]]], np.float32), previous[1]


def panda_scene(timestep):
    """Adapt a copy of the full asset, merging adjacent fingertip pads into one Box per finger."""
    assets = Path(__file__).resolve().parents[1] / "assets/franka_emika_panda"
    root = ET.parse(assets / "mjx_panda.xml").getroot()
    root.find("compiler").set("meshdir", str(assets / "assets"))
    ET.SubElement(root, "option", timestep=str(timestep), gravity="0 0 -9.81")
    # Reduce static gravity deflection at the centimetre-scale grasp target.
    for actuator in root.findall("actuator/position"):
        actuator.set("kp", str(4 * float(actuator.get("kp"))))
        actuator.set("kv", str(2 * float(actuator.get("kv"))))
    # The demo's deformable collision scope is the table and the two pads.
    # Keep all robot bodies, inertias, joints, actuators and visual meshes.
    for geom in root.iter("geom"):
        geom.set("contype", "0")
        geom.set("conaffinity", "0")
    for name in ("left_finger_pad", "right_finger_pad"):
        geom = root.find(f".//geom[@name='{name}']")
        # One Box approximates the adjacent middle/tip contact pads of the mesh.
        geom.set("size", "0.011 0.011 0.019")
        geom.set("pos", "0 0.011 0.035")
        geom.set("contype", "1")
        geom.set("conaffinity", "1")
        geom.set("friction", "1.5 0 0")
    world = root.find("worldbody")
    ET.SubElement(world, "geom", type="plane", size="2 2 0.02", rgba="0.15 0.18 0.22 1", contype="0", conaffinity="0")
    ET.SubElement(
        world,
        "geom",
        name="table",
        type="plane",
        size="0.23 0.23 0.01",
        pos=f"0.47 0 {TABLE_HEIGHT}",
        rgba="0.55 0.57 0.6 1",
        friction="1.5 0 0",
    )
    ET.SubElement(
        world,
        "geom",
        type="box",
        size="0.23 0.23 0.01",
        pos="0.47 0 0.269",
        rgba="0.4 0.42 0.45 1",
        contype="0",
        conaffinity="0",
    )
    for x in (0.27, 0.67):
        for y in (-0.20, 0.20):
            ET.SubElement(
                world,
                "geom",
                type="box",
                size="0.015 0.015 0.13",
                pos=f"{x} {y} 0.13",
                rgba="0.25 0.27 0.3 1",
                contype="0",
                conaffinity="0",
            )
    keyframes = ET.SubElement(root, "keyframe")
    ET.SubElement(
        keyframes,
        "key",
        name="start",
        qpos=" ".join(map(str, (*APPROACH, 0.04, 0.04))),
        ctrl=" ".join(map(str, (*APPROACH, 0.04))),
    )
    return msd.from_str(ET.tostring(root, encoding="unicode"))


@dataclass
class PickPlaceDemo:
    model: SceneModel
    data: SceneData
    surface: np.ndarray
    steps: int = 0
    phase: str = "settle"

    def step(self):
        controls, self.phase = scripted_controls(self.steps * self.model.low.options.timestep)
        self.data.set_actuator_ctrls(controls)
        self.model.step(self.data)
        self.steps += 1

    def reset(self):
        self.data.reset(self.model)
        self.data.apply_keyframe(self.model.find_keyframe("start"))
        self.model.forward_kinematic(self.data)
        self.model.compute_high_level_data(self.data)
        self.steps, self.phase = 0, "settle"

    def report(self):
        low = self.data.low
        positions = low.domains["particle"].position.numpy()[0]
        joints, velocities = low.domains["forward"].dof_pos.numpy()[0], low.domains["forward"].dof_vel.numpy()[0]
        workspace = low.domains["coupler"].workspace
        loads = (
            workspace.accepted.linear.numpy()[0] / self.model.low.options.timestep
            if isinstance(workspace, MultirateWorkspace)
            else low.domains["force"].link_forces.numpy()[0]
        )
        center = positions.mean(axis=0)
        return {
            "steps": self.steps,
            "time": self.steps * self.model.low.options.timestep,
            "phase": self.phase,
            "status": low.domains["coupler"].status.numpy().tolist(),
            "finite": bool(all(np.isfinite(v).all() for v in (positions, joints, velocities, loads))),
            "particles_in_domain": bool(np.all((positions > DOMAIN_MIN) & (positions < DOMAIN_MAX))),
            "joint_positions": joints.tolist(),
            "finger_gap": float(joints[7] + joints[8]),
            "particle_center": center.tolist(),
            "lift": float(center[2] - PICK[2]),
            "target_error_xy": float(np.linalg.norm(center[:2] - PLACE[:2])),
            "placed_particle_fraction": float(np.mean(np.linalg.norm(positions[:, :2] - PLACE[:2], axis=1) < 0.04)),
            "particle_height_range": [float(positions[:, 2].min()), float(positions[:, 2].max())],
            "particle_extent": np.ptp(positions, axis=0).tolist(),
            "link_forces": loads.tolist(),
            "substeps": self.model.low.coupler.configuration.substeps,
            "coupler": "multirate" if isinstance(workspace, MultirateWorkspace) else "staggered",
            "macro_dt": float(self.model.low.options.timestep),
            "substep_dt": self.model.low.mpm.execution_groups[workspace.binding.group].substep_dt,
            "loads_consumed": workspace.status.consumed.numpy().tolist()
            if isinstance(workspace, MultirateWorkspace)
            else None,
        }


def create_demo(timestep=TIMESTEP, coupler="staggered", *, mesh=None):
    world = panda_scene(timestep)
    x = (np.arange(BLOCK_SHAPE[0]) + 0.5 - BLOCK_SHAPE[0] / 2) * SPACING
    y = (np.arange(BLOCK_SHAPE[1]) + 0.5 - BLOCK_SHAPE[1] / 2) * SPACING
    z = (np.arange(BLOCK_SHAPE[2]) + 0.5) * SPACING
    points = np.stack(np.meshgrid(x, y, z, indexing="ij"), axis=-1).reshape(-1, 3)
    points += (PICK[0], PICK[1], TABLE_HEIGHT)
    world.simulate_option.coupling_method = coupling_method(coupler)
    world.mpm_options = msd.MpmBuildOptions(msd.MpmSimulationDomain(DOMAIN_MIN, DOMAIN_MAX), 0.006)
    add_material_points(
        world,
        "block",
        points,
        constitutive=msd.ConstitutiveModel.fixed_corotated(9000, 0.25),
        density=200,
        volume=SPACING**3,
        friction=1.5,
        priority=2,
    )
    if mesh is not None:
        mesh.configure(world)
    model = SceneModel.from_world(world)
    surface = np.any((points == points.min(axis=0)) | (points == points.max(axis=0)), axis=1)
    demo = PickPlaceDemo(model, SceneData(model), surface)
    demo.reset()
    return demo


def run_headless(demo, steps):
    max_lift, max_force = 0.0, 0.0
    transport_min_lift = float("inf")
    transported = False
    checkpoints = {}
    for _ in range(steps):
        demo.step()
        report = demo.report()
        if any(report["status"]) or not report["finite"] or not report["particles_in_domain"]:
            raise RuntimeError(f"invalid pick and place state: {report}")
        max_lift = max(max_lift, report["lift"])
        max_force = max(max_force, float(np.linalg.norm(report["link_forces"], axis=1).max()))
        if demo.phase == "transport":
            transport_min_lift = min(transport_min_lift, report["lift"])
            transported |= report["target_error_xy"] < 0.025 and report["lift"] > 0.08
        if demo.steps % max(1, round(0.5 / demo.model.low.options.timestep)) == 0:
            checkpoints[str(round(report["time"], 2))] = report["particle_center"]
    report.update(
        max_lift=max_lift,
        max_link_force=max_force,
        transport_min_lift=transport_min_lift if np.isfinite(transport_min_lift) else None,
        transported_at_height=transported,
        checkpoints=checkpoints,
    )
    if report["time"] >= DURATION and (
        max_lift < 0.08
        or not transported
        or transport_min_lift < 0.06
        or report["target_error_xy"] > 0.025
        or report["placed_particle_fraction"] < 0.9
        or abs(report["particle_center"][2] - PLACE[2]) > 0.015
        or report["finger_gap"] < 0.065
    ):
        raise RuntimeError(f"pick and place did not complete: {report}")
    print(json.dumps(report))
    return report


def run_viewer(demo, steps, mesh):
    """Bound physics work per frame; preserve solver dt while slowing playback under load."""
    from motrixsim.gpu.render import Color, RenderApp

    renderer = RenderApp()
    renderer.launch(demo.model)
    renderer.sync(demo.data)
    renderer.system_camera.set_view(lookat=(0.25, 0, 0.4), distance=1.8, elevation=-20, azimuth=135)

    frame_interval = 1 / 60
    physics_budget = 0.6 * frame_interval
    dt = float(demo.model.low.options.timestep)
    previous = time.perf_counter()
    pending = dt
    try:
        while not renderer.is_closed:
            start = time.perf_counter()
            pending += start - previous
            previous = start
            count = 0
            while pending >= dt and count < 8:
                if demo.steps == steps:
                    demo.reset()
                demo.step()
                pending -= dt
                count += 1
                if time.perf_counter() - start >= physics_budget:
                    break
            # Retain fractional time, but do not build an unbounded catch-up queue.
            pending = min(pending, dt)
            mesh.update(demo.data, demo.surface)
            renderer.gizmos.draw_cuboid(
                (0.08, 0.08, 0.001),
                PLACE * (1, 1, 0) + (0, 0, TABLE_HEIGHT),
                (0, 0, 0, 1),
                color=Color.rgb(0.1, 0.8, 0.3),
            )
            renderer.sync(demo.data)
            remaining = frame_interval - (time.perf_counter() - start)
            if remaining > 0:
                time.sleep(remaining)
    finally:
        renderer.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--steps", type=int, help="simulation steps; default is a full 13-second sequence")
    parser.add_argument("--timestep", type=float, default=TIMESTEP)
    parser.add_argument("--coupler", choices=("staggered", "multirate"), default="staggered")
    args = parser.parse_args()
    if (args.steps is not None and args.steps <= 0) or not np.isfinite(args.timestep) or args.timestep <= 0:
        parser.error("steps and timestep must be positive")
    steps = args.steps if args.steps is not None else int(np.ceil(DURATION / args.timestep))
    mesh = None if args.headless else MpmSurfaceMesh([BLOCK_SHAPE])
    demo = create_demo(args.timestep, args.coupler, mesh=mesh)
    if args.headless:
        run_headless(demo, steps)
        return
    run_viewer(demo, steps, mesh)


if __name__ == "__main__":
    main()
