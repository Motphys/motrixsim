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

from pathlib import Path

import numpy as np

from motrixsim import SceneData, forward_kinematic, load_model, run, step
from motrixsim.render import Color, RenderApp, RenderClosedError, RenderSettings

ASSETS = Path(__file__).resolve().parents[1] / "assets"

SLIDE_AMPLITUDE = 1.5  # car stroke amplitude (m)
HINGE_RATE = 3.6  # constant disc spin rate (rad/s)
CUBE_DROP_OFFSET = np.array([0.35, 0.0, 0.6])  # cube drop point relative to the car
CUBE_DROP_HEIGHT = 0.5  # cube drop height above the disc
CAR_RESET_X = -1.35  # car position at which the cube is re-dropped
PRINT_INTERVAL = 60  # frames between console sensor summaries
VEL_SCALE = 0.15  # velocimeter arrow scale (m per m/s)


def main():
    # Create render window for visualization
    with RenderApp() as render:
        # The scene description file
        path = ASSETS / "site_and_sensor.xml"
        # Load the scene model
        model = load_model(path)
        # Create the render instance of the model with high-quality GI enabled.
        render_settings = RenderSettings.quality()
        render_settings.enable_ssgi = True
        render.launch(model, render_settings=render_settings)
        # Create the physics data of the model
        data = SceneData(model)

        render.system_camera.set_view(lookat=[0.0, 0.2, 0.6], distance=6.5, elevation=-25.0, azimuth=90.0)

        # tag::site_access[]
        # ----------Try to access site----------
        # How many sites are in the model?
        num_sites = model.num_sites
        # Site objects
        sites = model.sites
        # Site names
        site_names = model.site_names
        print(f"num_sites : {num_sites}, site_names : {site_names}")

        # Get site by name
        car_imu = model.get_site("car_imu")
        print(f"car_imu's site index : {car_imu.index}")
        print(f"The car_imu site is on : [{car_imu.parent_link.name}] link")
        print(f"car_imu's local position : {car_imu.local_pos}")
        print(f"car_imu's local rotation : {car_imu.local_quat}")
        print(f"car_imu's world pose : {car_imu.get_pose(data)}")
        # ----------End----------
        # end::site_access[]
        # How many sensors are in the model?
        num_sensors = model.num_sensors
        print(f"num_sensors : {num_sensors}")

        act = model.get_actuator("actuator_slider")
        spin = model.get_actuator("actuator_hinge")
        bar_sites = [model.get_site(name) for name in ("imu_0", "imu_1", "imu_2")]
        car_link = model.get_link("car")
        cube_fb = model.get_body("free_cube").floatingbase

        def reset_cube():
            # Drop the cube at a fixed offset from the car so every cycle starts alike.
            drop_pos = np.asarray(car_link.get_position(data)) + CUBE_DROP_OFFSET
            drop_pos[2] += CUBE_DROP_HEIGHT
            cube_fb.set_translation(data, drop_pos)
            cube_fb.set_rotation(data, [0.0, 0.0, 0.0, 1.0])
            cube_fb.set_global_linear_velocity(data, np.zeros(3))
            cube_fb.set_global_angular_velocity(data, np.zeros(3))

        # Start at the stroke end and place the cube through the same reset path.
        model.get_joint("slider").set_dof_pos(data, np.array([CAR_RESET_X]))
        act.set_ctrl(data, -SLIDE_AMPLITUDE)
        forward_kinematic(model, data)
        reset_cube()

        frame = 0
        armed = False

        def phys_step():
            # The car sweeps back and forth and the disc spins at a constant rate.
            nonlocal armed
            act.set_ctrl(data, -SLIDE_AMPLITUDE * np.cos(0.6 * frame * model.options.timestep))
            spin.set_ctrl(data, HINGE_RATE)
            step(model, data)
            # Re-drop the cube each time the car reaches the reset end of its stroke.
            if float(np.asarray(car_link.get_position(data))[0]) <= CAR_RESET_X:
                if armed:
                    reset_cube()
                    armed = False
            else:
                armed = True

        def render_step():
            nonlocal frame
            # tag::get_sensor_value[]
            # Read all IMU sensors in one batched call, then split by 3-value rows.
            imu = np.asarray(model.get_sensor_values(
                ["vel_0", "vel_1", "vel_2", "acc_0", "acc_1", "acc_2", "gyro_0", "gyro_1", "gyro_2"], data
            )).reshape(3, 3, 3)
            car_imu_values = np.asarray(model.get_sensor_values(["vel_3", "acc_3", "gyro_3"], data)).reshape(3, 3)
            # end::get_sensor_value[]

            # Summarize the sensor readings every PRINT_INTERVAL frames.
            if frame % PRINT_INTERVAL == 0 and frame > 0:
                print(f"t = {frame * model.options.timestep:5.1f}s")
                for i, name in enumerate(("imu_0", "imu_1", "imu_2")):
                    v, a, w = imu[i]
                    print(f"  {name}: v [{v[0]:+.2f} {v[1]:+.2f} {v[2]:+.2f}]"
                          f" |a| {np.linalg.norm(a):6.2f} |w| {np.linalg.norm(w):4.2f}")
                v, a, w = car_imu_values
                print(f"  car_imu: v [{v[0]:+.2f} {v[1]:+.2f} {v[2]:+.2f}]"
                      f" |a| {np.linalg.norm(a):6.2f} |w| {np.linalg.norm(w):4.2f}")

            # Draw each site's velocimeter reading as an arrow anchored at the site.
            for site, row in zip(bar_sites, imu):
                v = row[0]
                if np.linalg.norm(v) > 1e-3:
                    site_pos = np.asarray(site.get_position(data))
                    render.gizmos.draw_arrow(site_pos, site_pos + v * VEL_SCALE, color=Color.rgb(1, 0.9, 0.2))

            # tag::contact_sensor_gizmos[]
            # Get contact sensor data: [found, then 12 values per contact point]
            contact_data = np.asarray(model.get_sensor_value("box_floor_contact", data))
            num_contacts = int(contact_data[0])

            # Process each contact point
            for i in range(num_contacts):
                # Each contact has 12 values
                offset = 1 + i * 12

                # Extract force components (scalars, not vectors!)
                force_normal_mag = contact_data[offset + 0]  # Normal force magnitude
                force_tangent0_mag = contact_data[offset + 1]  # Tangent 0 force magnitude
                force_tangent1_mag = contact_data[offset + 2]  # Tangent 1 force magnitude

                # Extract contact position
                contact_pos = contact_data[offset + 3 : offset + 6]

                # Extract normal vector
                normal = contact_data[offset + 6 : offset + 9]

                # Extract first tangent vector
                tangent0 = contact_data[offset + 9 : offset + 12]

                # Compute second tangent vector: tangent1 = normal x tangent0
                tangent1 = np.cross(normal, tangent0)

                # Scale force magnitudes for visualization
                force_scale = 0.01

                # Compute force vectors for visualization
                normal_force_end = contact_pos + normal * force_normal_mag * force_scale
                tangent0_force_end = contact_pos + tangent0 * force_tangent0_mag * force_scale
                tangent1_force_end = contact_pos + tangent1 * force_tangent1_mag * force_scale

                # Draw contact point (small white sphere)
                render.gizmos.draw_sphere(0.02, contact_pos, color=Color.rgb(1, 1, 1))

                # Draw normal force arrow (green - perpendicular to surface)
                render.gizmos.draw_arrow(contact_pos, normal_force_end, color=Color.rgb(0, 1, 0))

                # Draw tangent 0 force arrow (red - friction direction 0)
                render.gizmos.draw_arrow(contact_pos + normal * 0.01, tangent0_force_end, color=Color.rgb(1, 0, 0))

                # Draw tangent 1 force arrow (blue - friction direction 1)
                render.gizmos.draw_arrow(contact_pos + normal * 0.01, tangent1_force_end, color=Color.rgb(0, 0, 1))
            # end::contact_sensor_gizmos[]

            frame += 1
            # Sync render objects from physic world
            render.sync(data)

        try:
            run.render_loop(model.options.timestep, 30, phys_step, render_step)
        except RenderClosedError:
            pass


if __name__ == "__main__":
    main()
