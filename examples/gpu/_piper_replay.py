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


"""Load PiPER joint commands, build the coupled MSD scene and replay it at a fixed timestep."""

import math
import subprocess
import time
import xml.etree.ElementTree as ET
from dataclasses import asdict, dataclass
from pathlib import Path
from unittest.mock import patch

import _piper_sponge as sponge
import numpy as np

from motrixsim import msd
from motrixsim.gpu.data import SceneData
from motrixsim.gpu.mpm import constitutive
from motrixsim.gpu.mpm.types import MPM_CONTACT_STATUS_FAILURE_MASK
from motrixsim.gpu.simulator.sim_model import SceneModel

ASSETS = sponge.ASSETS
# Fixed external view of the arm base, both fingers and the full transport path.
WIDE_CAMERA = {
    "pos": "1.52 -1.65 1.50",
    "xyaxes": "0.67388424 0.73883694 0 -0.24855760 0.22670638 0.94171298",
    "fovy": "34",
}
_PROFILE_STEP_LIMIT = object()
COLUMNS = ("timestamp", *(f"joint_{i}.pos" for i in range(1, 7)), "gripper.pos")
ACTUATORS = (*(f"joint{i}_position" for i in range(1, 7)), "gripper_joint1_position")
JOINTS = (*(f"joint{i}" for i in range(1, 7)), "gripper_joint1", "gripper_joint2")
REPLAY_TABLE_FRICTION = 0.35
# One drive for the full command recording: latency fitted before contact
# and total tendon force limit estimated from the loaded jaw opening.
CALIBRATED_GRIPPER_DRIVE = {"gripper_command_delay": 0.08668, "force_limit": 14.0}
TENDON_GRIPPER_DEFAULTS = {
    "tendon_gripper_drive": True,
    "gripper_kp": 15_000.0,
    "gripper_kv": 350.0,
    "force_limit": 20.0,
}


@dataclass(frozen=True)
class RecordedTrajectory:
    timestamps: np.ndarray
    actions: np.ndarray

    @classmethod
    def load(cls, path: Path):
        with path.open() as stream:
            if tuple(stream.readline().strip().split(",")) != COLUMNS:
                raise ValueError("trajectory requires timestamp, six named joints, and gripper.pos")
            values = np.loadtxt(stream, delimiter=",", ndmin=2)
        if values.shape[0] < 2 or values.shape[1] != 8 or not np.isfinite(values).all():
            raise ValueError("trajectory requires at least two finite eight-column samples")
        timestamps = values[:, 0]
        if timestamps[0] != 0 or np.any(np.diff(timestamps) <= 0):
            raise ValueError("trajectory timestamps must start at zero and strictly increase")
        return cls(timestamps, values[:, 1:])

    @property
    def duration(self):
        return float(self.timestamps[-1])

    def controls(self, seconds: float):
        target = np.empty(7, dtype=np.float32)
        target[:6] = [np.interp(seconds, self.timestamps, column) for column in self.actions[:, :6].T]
        target[-1] = self.gripper_position(seconds)
        return target

    def gripper_position(self, seconds: float):
        # Recorded opening is total gap; the model actuator controls one symmetric finger.
        gap = np.interp(seconds, self.timestamps, self.actions[:, -1])
        return float(np.clip(gap * 0.5, 0.0, 0.05))

    def gripper_velocity(self, seconds: float):
        """Velocity of the interpolated, clipped single-finger position reference."""
        if seconds < 0 or seconds >= self.duration:
            return 0.0
        gap = np.interp(seconds, self.timestamps, self.actions[:, -1])
        index = np.searchsorted(self.timestamps, seconds, side="right") - 1
        velocity = (self.actions[index + 1, -1] - self.actions[index, -1]) / (
            self.timestamps[index + 1] - self.timestamps[index]
        )
        if gap < 0 or gap > 0.1 or (gap == 0 and velocity < 0) or (gap == 0.1 and velocity > 0):
            return 0.0
        return float(0.5 * velocity)

    def arm_velocity(self, seconds: float):
        """Derivative of the six piecewise linear arm position references."""
        if seconds < 0 or seconds >= self.duration:
            return np.zeros(6)
        index = np.searchsorted(self.timestamps, seconds, side="right") - 1
        return (self.actions[index + 1, :6] - self.actions[index, :6]) / (
            self.timestamps[index + 1] - self.timestamps[index]
        )

    def summary(self):
        gap = self.actions[:, -1]
        closed = gap < 0.02
        transitions = np.flatnonzero(np.diff(closed.astype(np.int8))) + 1
        return {
            "samples": len(gap),
            "duration": self.duration,
            "gripper_clipped_recorded_frames": int(np.count_nonzero((gap < 0) | (gap > 0.1))),
            "gripper_20mm_crossings_sec": self.timestamps[transitions].tolist(),
        }


def build_world(
    trajectory: RecordedTrajectory,
    timestep: float,
    mount_height_offset,
    gripper_kp,
    gripper_kv,
    *,
    mount_xy,
    force_limit,
    mount_roll_deg=0.0,
    mount_pitch_deg=0.0,
    finger_friction=sponge.FINGER_FRICTION,
    fixed_camera=None,
    camera_target=msd.RenderTarget.Window,
    camera_resolution=None,
    tendon_gripper_drive=False,
):
    if not math.isfinite(timestep) or timestep <= 0:
        raise ValueError("timestep must be finite and positive")
    root = ET.parse(ASSETS / "scene.xml").getroot()
    if fixed_camera is not None:
        camera = root.find("worldbody/camera[@name='front-cam']")
        camera.attrib.update(fixed_camera)
    root.remove(root.find("include"))
    robot = ET.parse(ASSETS / "piper.xml").getroot()
    root.find("asset").extend(robot.find("asset"))
    root.find("worldbody").extend(robot.find("worldbody"))
    for tag in ("default", "contact", "equality", "actuator"):
        if robot.find(tag) is not None:
            root.append(robot.find(tag))
    root.find("option").set("timestep", str(timestep))
    controls = trajectory.controls(0)
    qpos = [*controls[:6], controls[-1], -controls[-1]]
    keys = ET.SubElement(root, "keyframe")
    ET.SubElement(keys, "key", name="recording_start", qpos=" ".join(map(str, qpos)), ctrl=" ".join(map(str, controls)))
    sponge.configure_contacts(
        root,
        mount_height_offset,
        gripper_kp,
        gripper_kv,
        mount_xy=mount_xy,
        mount_roll_deg=mount_roll_deg,
        mount_pitch_deg=mount_pitch_deg,
        force_limit=force_limit,
        finger_friction=finger_friction,
    )
    if tendon_gripper_drive:
        tendon = ET.SubElement(root, "tendon")
        split = ET.SubElement(tendon, "fixed", name="gripper_split")
        ET.SubElement(split, "joint", joint="gripper_joint1", coef="0.5")
        ET.SubElement(split, "joint", joint="gripper_joint2", coef="-0.5")
        actuator = root.find("actuator/position[@name='gripper_joint1_position']")
        del actuator.attrib["joint"]
        actuator.set("tendon", "gripper_split")
    world = msd.from_str(ET.tostring(root, encoding="unicode"), file_path=str(ASSETS / "scene.xml"))
    camera = next(camera for camera in world.hierarchy.cameras if camera.name == "front-cam")
    camera.render_target = camera_target
    if camera_target == msd.RenderTarget.Image:
        if camera_resolution is None:
            raise ValueError("camera_resolution is required for an offscreen replay camera")
        camera.resolution = list(camera_resolution)
    return world


@dataclass
class PiperReplay:
    model: SceneModel
    data: SceneData
    trajectory: RecordedTrajectory
    control_indices: np.ndarray
    joint_indices: np.ndarray
    surface: sponge.SpongeSurface
    physics_parameters: dict
    domain: msd.MpmSimulationDomain
    steps: int = 0
    gripper_command_delay: float = 0.0
    gripper_feedforward_time: float = 0.0
    arm_feedforward_times: tuple = (0.0,) * 6

    @property
    def seconds(self):
        return self.steps * float(self.model.low.options.timestep)

    def step(self):
        values = np.empty((1, 7), dtype=np.float32)
        targets = self.control_targets(self.seconds)
        values[0, self.control_indices] = targets
        self.data.set_actuator_ctrls(values)
        self.model.step(self.data)
        self.steps += 1

    def control_targets(self, seconds):
        """Apply servo reference dynamics while retaining the recording's clock."""
        targets = self.trajectory.controls(seconds)
        gripper_time = seconds - self.gripper_command_delay
        if self.gripper_command_delay:
            targets[-1] = self.trajectory.gripper_position(gripper_time)
        if self.gripper_feedforward_time:
            # Equivalent to kp*(q_ref-q) + kv*(v_ref-v) before actuator clamps.
            targets[-1] += self.gripper_feedforward_time * self.trajectory.gripper_velocity(gripper_time)
        if any(self.arm_feedforward_times):
            targets[:6] += np.asarray(self.arm_feedforward_times) * self.trajectory.arm_velocity(seconds)
        return targets

    def reset(self):
        self.data.reset(self.model)
        self.data.apply_keyframe(self.model.find_keyframe("recording_start"))
        self.model.forward_kinematic(self.data)
        self.model.compute_high_level_data(self.data)
        self.steps = 0

    def render(self, renderer, wait=False, show_particles=True, particle_stride=1):
        if show_particles:
            self.surface.update_particles(self.data, particle_stride)
        else:
            self.surface.update(self.data)
        renderer.sync(self.data, wait=wait)

    def report(self):
        qpos = self.data.dof_pos.numpy()[0, self.joint_indices]
        velocity = self.data.dof_vel.numpy()
        targets = self.trajectory.controls(self.seconds)
        soft_report = sponge.report_sponge(self.model, self.data, self.surface.initial_positions, self.domain)
        grasp = self.model.get_site("grasp_site").get_position(self.data).numpy()[0]
        soft_report["grasp_center_offset_m"] = (grasp - soft_report["center_m"]).tolist()
        return {
            "grasp_position_m": grasp.tolist(),
            "sponge": soft_report,
            "time": self.seconds,
            "finite": bool(np.isfinite(qpos).all() and np.isfinite(velocity).all() and soft_report["finite"]),
            "arm_target_error_rad": (qpos[:6] - targets[:6]).tolist(),
            "finger_target_error_m": float(qpos[6] - targets[6]),
            "finger_symmetry_error_m": float(qpos[6] + qpos[7]),
            "finger_gap_m": float(qpos[6] - qpos[7]),
            "joint_positions": qpos.tolist(),
        }


def create_replay(
    *,
    trajectory_path,
    sponge_center,
    domain,
    mount_xy,
    mount_height_offset,
    force_limit,
    timestep=sponge.SCENE_TIMESTEP,
    young_modulus=sponge.YOUNG_MODULUS,
    poisson_ratio=sponge.POISSON_RATIO,
    friction=0.1,
    particles_per_cell=16,
    gripper_kp=9500.0,
    gripper_kv=1850.0,
    coupler=sponge.DEFAULT_COUPLER,
    max_substep_dt=_PROFILE_STEP_LIMIT,
    grid_spacing=0.0075,
    mount_roll_deg=0.0,
    mount_pitch_deg=0.0,
    finger_friction=sponge.FINGER_FRICTION,
    fixed_camera=None,
    gripper_velocity_feedforward=False,
    gripper_command_delay=0.0,
    arm_velocity_feedforward_gain=0.0,
    sponge_rest_yaw_rad=None,
    sponge_rest_size=None,
    contact_response=None,
    finger_contact_profile=None,
    camera_target=msd.RenderTarget.Window,
    camera_resolution=None,
    particle_contact_solver=None,
    tendon_gripper_drive=False,
    fixed_corotated_cfl_limit=None,
):
    if contact_response is None:
        contact_response = "particle"
    if contact_response not in sponge.FINGER_RESPONSES:
        raise ValueError(f"unknown finger contact response: {contact_response!r}")
    if coupler != "multirate":
        raise ValueError("the PiPER sponge replay requires multirate coupling")
    if not math.isfinite(gripper_command_delay) or gripper_command_delay < 0:
        raise ValueError("gripper command delay must be finite and nonnegative")
    if not math.isfinite(arm_velocity_feedforward_gain) or not 0 <= arm_velocity_feedforward_gain <= 1:
        raise ValueError("arm velocity feedforward gain must be finite and between zero and one")
    if sponge_rest_yaw_rad is None:
        sponge_rest_yaw_rad = sponge.COARSE_SPONGE_YAW
    if not math.isfinite(sponge_rest_yaw_rad):
        raise ValueError("sponge rest yaw must be finite")
    if max_substep_dt is _PROFILE_STEP_LIMIT:
        max_substep_dt = float(np.float32(sponge.SCENE_TIMESTEP) / np.float32(20))
    trajectory = RecordedTrajectory.load(Path(trajectory_path))
    world = build_world(
        trajectory,
        timestep,
        mount_height_offset,
        gripper_kp,
        gripper_kv,
        mount_xy=mount_xy,
        mount_roll_deg=mount_roll_deg,
        mount_pitch_deg=mount_pitch_deg,
        force_limit=force_limit,
        finger_friction=finger_friction,
        fixed_camera=fixed_camera,
        camera_target=camera_target,
        camera_resolution=camera_resolution,
        tendon_gripper_drive=tendon_gripper_drive,
    )
    rest_size = sponge.SIZE if sponge_rest_size is None else sponge_rest_size
    volume = sponge.add_sponge(
        world,
        young_modulus,
        poisson_ratio,
        friction,
        particles_per_cell,
        coupler,
        max_substep_dt,
        grid_spacing=grid_spacing,
        yaw=sponge_rest_yaw_rad,
        size=rest_size,
        center=sponge_center,
        domain=domain,
        contact_response=contact_response,
        finger_contact_profile=finger_contact_profile,
        particle_contact_solver=particle_contact_solver,
    )
    if fixed_corotated_cfl_limit is None:
        model = SceneModel.from_world(world)
    else:
        # MSD exposes a time-step cap. The GPU compiler applies its own CFL limit too.
        # Restrict the recorded grasp calibration to this build and restore the process default on exit.
        with patch.object(constitutive, "ELASTIC_MAX_CFL", fixed_corotated_cfl_limit):
            model = SceneModel.from_world(world)
    cpu_model = model.core_model
    control_indices = np.array([cpu_model.get_actuator(name).index for name in ACTUATORS])
    joint_indices = np.array([cpu_model.get_joint(name).dof_pos_index for name in JOINTS])
    if cpu_model.num_actuators != 7 or sorted(control_indices.tolist()) != list(range(7)):
        raise ValueError("replay scene must have exactly seven scalar controls")
    surface = sponge.SpongeSurface(model, yaw=sponge_rest_yaw_rad, size=rest_size, center=sponge_center)
    recovery = model.low.mpm.execution_groups[0].contact_material.recovery
    parameters = {
        "young_modulus_pa": young_modulus,
        "poisson_ratio": poisson_ratio,
        "sponge_mass_kg": sponge.MASS,
        "sponge_rest_volume_m3": volume,
        "sponge_density_kg_m3": sponge.MASS / volume,
        "friction": friction,
        "finger_friction": finger_friction,
        "finger_contact_response": contact_response,
        "finger_contact_recovery": asdict(recovery) if recovery is not None else None,
        "particle_contact_solver": asdict(model.low.mpm_contact_response_plan.particle_contact_solver)
        if contact_response == "particle"
        else None,
        "finger_margin_mm": 1000 * cpu_model.get_geom("mpm_finger_mesh_1").margin,
        "particles_per_cell": particles_per_cell,
        "mount_height_offset_m": mount_height_offset,
        "gripper_kp": gripper_kp,
        "gripper_kv": gripper_kv,
        "gripper_velocity_feedforward": gripper_velocity_feedforward,
        "gripper_command_delay_s": gripper_command_delay,
        "arm_velocity_feedforward_gain": arm_velocity_feedforward_gain,
        "coupler": coupler,
        "max_mpm_substep_dt_s": max_substep_dt,
        "mpm_substeps": model.low.mpm.execution_groups[0].fixed_substep_count,
        "mpm_substep_dt_s": model.low.mpm.execution_groups[0].substep_dt,
        "gripper_force_limit_n": force_limit,
        "mount_roll_deg": mount_roll_deg,
        "mount_pitch_deg": mount_pitch_deg,
        "mount_xy_delta_mm": [1000 * x for x in mount_xy],
        "constitutive_model": "Fixed-Corotated",
        "grid_spacing_m": grid_spacing,
        "mpm_finger_geometry": "full collision mesh BVH",
        "rigid_finger_collision_geometry": "closed finger collision meshes",
        "sponge_rest_size_m": list(map(float, rest_size)),
        "sponge_rest_yaw_rad": sponge_rest_yaw_rad,
    }
    if fixed_corotated_cfl_limit is not None:
        parameters["fixed_corotated_cfl_limit"] = fixed_corotated_cfl_limit
    demo = PiperReplay(
        model,
        SceneData(model),
        trajectory,
        control_indices,
        joint_indices,
        surface,
        parameters,
        domain=domain,
        gripper_command_delay=gripper_command_delay,
        gripper_feedforward_time=gripper_kv / gripper_kp if gripper_velocity_feedforward else 0.0,
        arm_feedforward_times=tuple(
            arm_velocity_feedforward_gain * cpu_model.get_actuator(name).kd / cpu_model.get_actuator(name).kp
            for name in ACTUATORS[:6]
        ),
    )
    demo.reset()
    return demo


def run_headless(
    demo: PiperReplay,
    duration: float,
    fps: float,
    video: Path | None = None,
    start_time: float = 0.0,
    show_particles: bool = False,
    particle_stride: int = 1,
    *,
    video_resolution=(960, 540),
):
    """Sample diagnostics at render cadence; advance physics on its original fixed timestep."""
    renderer = None
    writer = None
    maxima = np.zeros(3)
    checkpoints = []
    encoded_frames = 0
    if not math.isfinite(start_time) or start_time < 0 or start_time > demo.trajectory.duration:
        raise ValueError("start_time must be within the recorded trajectory")
    if not math.isfinite(duration) or duration <= 0 or start_time + duration > demo.trajectory.duration:
        raise ValueError("requested window must fit within the recorded trajectory")
    if particle_stride < 1:
        raise ValueError("particle_stride must be positive")
    demo.reset()
    while demo.seconds < start_time - 1.0e-8:
        demo.step()
    try:
        if video is not None:
            from motrixsim.gpu.render import RenderApp

            video.parent.mkdir(parents=True, exist_ok=True)
            width, height = video_resolution
            camera = next(camera for camera in demo.model.cameras if camera.name == "front-cam")
            if camera.render_target != "image":
                raise ValueError("video capture requires an image-target replay camera")
            renderer = RenderApp(headless=True)
            renderer.launch(demo.model)
            camera_handle = renderer.get_camera(camera.index)
            # Allow asynchronous mesh uploads to finish before capturing the first frame.
            for _ in range(360):
                demo.render(renderer, wait=True, show_particles=show_particles, particle_stride=particle_stride)
                time.sleep(0.03)
            command = "ffmpeg -v error -n -f rawvideo -pixel_format rgb24".split()
            command += ["-video_size", f"{width}x{height}", "-framerate", str(fps), "-i", "-"]
            command += "-an -c:v libx264 -preset fast -crf 18 -pix_fmt yuv420p -movflags +faststart".split()
            writer = subprocess.Popen([*command, str(video)], stdin=subprocess.PIPE)
        for frame in range(math.ceil(duration * fps) + 1):
            target_time = start_time + min(frame / fps, duration)
            while demo.seconds < target_time - 1e-8:
                demo.step()
            report = demo.report()
            soft_report = report["sponge"]
            if (
                any(np.ravel(soft_report["coupler_status"]))
                or np.any(np.asarray(soft_report["contact_status"]) & MPM_CONTACT_STATUS_FAILURE_MASK)
                or any(np.ravel(soft_report["material_status"]))
                or not soft_report["particles_in_domain"]
                or soft_report["dropped_particle_count"]
                or soft_report["jacobian_range"][0] <= 0
            ):
                raise RuntimeError(f"invalid sponge state: {report}")
            if not report["finite"]:
                raise RuntimeError(f"nonfinite replay state: {report}")
            errors = [
                np.abs(report["arm_target_error_rad"]).max(),
                abs(report["finger_target_error_m"]),
                abs(report["finger_symmetry_error_m"]),
            ]
            maxima = np.maximum(maxima, errors)
            if frame % max(1, round(fps)) == 0:
                checkpoints.append(report)
            if renderer is not None and frame < math.ceil(duration * fps):
                demo.render(renderer, wait=True, show_particles=show_particles, particle_stride=particle_stride)
                task = camera_handle.capture()
                demo.render(renderer, wait=True, show_particles=show_particles, particle_stride=particle_stride)
                image = task.take_image()
                if image is None:
                    raise RuntimeError("camera capture returned no image")
                pixels = image.pixels[:, :, :3]
                writer.stdin.write(pixels.tobytes())
                encoded_frames += 1
    finally:
        try:
            if writer is not None:
                try:
                    writer.stdin.close()
                finally:
                    returncode = writer.wait()
        finally:
            if renderer is not None:
                renderer.close()
    if writer is not None and returncode:
        raise RuntimeError(f"ffmpeg exited with status {returncode}")
    return {
        **demo.trajectory.summary(),
        "physics_parameters": demo.physics_parameters,
        "trajectory_start_time_s": start_time,
        "output_duration_s": duration,
        "video_frame_count": encoded_frames if video is not None else None,
        "final": demo.report(),
        "diagnostic_fps": fps,
        "sampled_max_arm_target_error_rad": float(maxima[0]),
        "sampled_max_finger_target_error_m": float(maxima[1]),
        "sampled_max_finger_symmetry_error_m": float(maxima[2]),
        "checkpoints": checkpoints,
    }


def run_viewer(demo: PiperReplay, duration: float, *, show_particles=True):
    from motrixsim.gpu.render import RenderApp

    camera = next(camera for camera in demo.model.cameras if camera.name == "front-cam")
    renderer = RenderApp()
    renderer.launch(demo.model)
    renderer.set_active_viewport_camera(camera)
    previous = time.monotonic()
    pending = 0.0
    dt = float(demo.model.low.options.timestep)
    try:
        while not renderer.is_closed:
            start = time.monotonic()
            pending = min(pending + start - previous, 0.25)
            previous = start
            while pending >= dt:
                if demo.seconds >= duration:
                    demo.reset()
                demo.step()
                pending -= dt
            demo.render(renderer, show_particles=show_particles)
            time.sleep(max(0.0, 1 / 30 - (time.monotonic() - start)))
    finally:
        renderer.close()
