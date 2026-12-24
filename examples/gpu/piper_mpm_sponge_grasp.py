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

"""Grasp, move and release an MPM sponge with recorded PiPER commands.

The default trajectory aligns the gripper commands with the phone video.
Use --calibrated-grasp to replay the raw commands with a calibrated actuator.
Use --headless for the full recording or --video replay.mp4 for the phone view.
"""

import argparse
import json
from pathlib import Path

import _piper_replay as replay
import numpy as np

from motrixsim import msd

# Fitted to table edges and gripper landmarks in VID_20261110_120024.mp4 at 16:9.
CAMERA = {
    "pos": "1.55494878 -1.18631609 1.46473242",
    "xyaxes": "0.35946218 0.93260186 0.03226003 -0.51142241 0.16797068 0.84275321",
    "fovy": "35.10050951",
}
# 30 Hz video motion correlation between the phone and the recorded front camera.
PHONE_START_FRAME = 356
PHONE_FRAMES = 448

# Benchmarked with the original particle contact solver and the measured sponge mass.
_DEFAULT_SUBSTEPS = 5
_DEFAULT_CFL_LIMIT = 0.795
RECORDED_TRAJECTORY = replay.ASSETS / "test4_120024.csv"


def _create_default_replay(parameters, calibrated_grasp=False):
    timestep = np.float32(replay.sponge.SCENE_TIMESTEP)
    max_substep_dt = float(np.nextafter(np.float32(float(timestep) / _DEFAULT_SUBSTEPS), np.float32(np.inf)))
    parameters = {
        **parameters,
        "trajectory_path": replay.ASSETS / "test4_120024_aligned.csv",
        "grid_spacing": 0.01615826017523913,
        "particles_per_cell": 30,
        "max_substep_dt": max_substep_dt,
        **replay.TENDON_GRIPPER_DEFAULTS,
        "friction": replay.REPLAY_TABLE_FRICTION,
        "mount_height_offset": -0.014,
        "gripper_velocity_feedforward": False,
        "contact_response": parameters.get("contact_response", "particle"),
    }
    if calibrated_grasp:
        parameters.update(trajectory_path=RECORDED_TRAJECTORY, **replay.CALIBRATED_GRIPPER_DRIVE)
        if parameters["contact_response"] in ("particle", "compliant"):
            parameters.setdefault("finger_contact_profile", "velocity")
    if parameters["contact_response"] == "particle":
        parameters.setdefault(
            "particle_contact_solver", msd.MpmParticleContactSolverOptions(iterations=6, relaxation=1.15)
        )
    return replay.create_replay(**parameters, fixed_corotated_cfl_limit=_DEFAULT_CFL_LIMIT)


def create_replay(
    calibration_profile=None,
    *,
    calibrated_grasp=False,
    video=False,
    wide_camera=False,
    contact_response=None,
    finger_contact_profile=None,
    particle_contact_solver=None,
):
    parameters = dict(
        trajectory_path=RECORDED_TRAJECTORY,
        gripper_velocity_feedforward=True,
        # Clear the table during the recorded 6-7 s approach before pinching.
        mount_height_offset=-0.018,
        mount_roll_deg=6.0,
        force_limit=8.0,
        mount_xy=(0.002, -0.0013),
        fixed_camera=replay.WIDE_CAMERA if wide_camera else CAMERA,
        sponge_center=np.array([0.748, -0.837, 0.883], dtype=np.float32),
        # Preserve the grid origin and give the full mesh replay room on the approach side.
        domain=msd.MpmSimulationDomain((0.62, -1.0225, 0.845), (0.94, -0.7475, 1.09)),
        camera_target=msd.RenderTarget.Image if video else msd.RenderTarget.Window,
        camera_resolution=(960, 540) if video else None,
    )
    specification = None
    if calibrated_grasp and calibration_profile is not None:
        raise ValueError("select either calibrated_grasp or a calibration profile file")
    if calibration_profile is not None:
        calibration_profile = Path(calibration_profile).resolve()
        specification = json.loads(calibration_profile.read_text())
        overrides = specification["replay_parameters"].copy()
        # Older profiles may carry settings for the former detector and sponge material.
        overrides.pop("finger_edge_tolerance_cells", None)
        overrides.pop("pad_margin", None)
        overrides.pop("sls_branch", None)
        if "domain" in overrides:
            overrides["domain"] = msd.MpmSimulationDomain(*overrides["domain"])
        if "trajectory_path" in overrides:
            overrides["trajectory_path"] = calibration_profile.parent / overrides["trajectory_path"]
        parameters.update(overrides)
    if contact_response is not None:
        parameters["contact_response"] = contact_response
    if finger_contact_profile is not None:
        parameters["finger_contact_profile"] = finger_contact_profile
    if particle_contact_solver is not None:
        parameters["particle_contact_solver"] = particle_contact_solver
    if specification is None:
        return _create_default_replay(parameters, calibrated_grasp)
    demo = replay.create_replay(**parameters)
    demo.physics_parameters["calibration_profile"] = str(calibration_profile)
    demo.physics_parameters["joint_validation_status"] = specification["validation_status"]
    return demo


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--video", type=Path, help="Record at 30 FPS, using the phone window or the full trajectory with --wide-camera"
    )
    display = parser.add_mutually_exclusive_group()
    display.add_argument("--surface", dest="particles", action="store_false", help="Show the textured sponge (default)")
    display.add_argument("--particles", action="store_true", help="Inspect the material points in the viewer or video")
    parser.set_defaults(particles=False)
    parser.add_argument("--wide-camera", action="store_true", help="Use the fixed wide view of the arm and table")
    parser.add_argument("--contact-response", choices=replay.sponge.FINGER_RESPONSES)
    parser.add_argument("--finger-contact-profile", choices=replay.sponge.FINGER_CONTACT_PROFILES)
    parser.add_argument(
        "--calibrated-grasp",
        action="store_true",
        help="Use raw commands and the drive fitted on the original recording",
    )
    parser.add_argument("--headless", action="store_true", help="Run the full trajectory without the viewer")
    parser.add_argument("--report", type=Path, help="Write the headless replay measurements")
    parser.add_argument(
        "--calibration-profile", type=Path, help="Apply a JSON parameter candidate and report its status"
    )
    args = parser.parse_args()
    demo = create_replay(
        args.calibration_profile,
        video=args.video is not None,
        calibrated_grasp=args.calibrated_grasp,
        wide_camera=args.wide_camera,
        contact_response=args.contact_response,
        finger_contact_profile=args.finger_contact_profile,
    )
    if args.video is None and not args.headless and args.report is None:
        replay.run_viewer(demo, demo.trajectory.duration, show_particles=args.particles)
        return
    phone_window = args.video is not None and not args.wide_camera
    result = replay.run_headless(
        demo,
        PHONE_FRAMES / 30 if phone_window else demo.trajectory.duration,
        30,
        video=args.video,
        start_time=PHONE_START_FRAME / 30 if phone_window else 0.0,
        show_particles=args.particles,
        video_resolution=(960, 540),
    )
    if args.headless or args.report:
        print(json.dumps(result["final"], indent=2))
    if args.report:
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text(json.dumps(result, indent=2) + "\n")


if __name__ == "__main__":
    main()
