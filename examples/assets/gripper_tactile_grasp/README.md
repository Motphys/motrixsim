# UR5e + Robotiq 2F-85 (MJCF)

Scenes and robot model of the tactile grasp example
[`examples/sensors/gripper_tactile_grasp.py`](../../sensors/gripper_tactile_grasp.py).

## Contents

-   `scene_ball.xml`, `scene_block.xml`: the scenes of the example (the robot, the floor, the lights and the
    object to grasp).
-   `ur5e_2f85.xml`: a Robotiq 2F-85 mounted on the flange of a Universal Robots UR5e. The gripper's
    silicone pads are replaced by a tactile gel box and a contact sensor on each pad, its actuator is a
    torque on the driver tendon, and every robot body is gravity compensated.
-   `assets/`: the UR5e meshes (`*.obj`) and the 2F-85 base mount (`base_mount.stl`). The other 2F-85
    meshes are shared with [`../stanford_tidybot/assets/2f85/`](../stanford_tidybot/assets/2f85/).

## Source

The model and meshes are taken from [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie):
[`universal_robots_ur5e`](https://github.com/google-deepmind/mujoco_menagerie/tree/main/universal_robots_ur5e)
and [`robotiq_2f85`](https://github.com/google-deepmind/mujoco_menagerie/tree/main/robotiq_2f85). The meshes
are unchanged.

## License

The UR5e model is released under a BSD-3-Clause License ([LICENSE-universal_robots_ur5e](LICENSE-universal_robots_ur5e))
and the Robotiq 2F-85 model under a BSD-2-Clause License ([LICENSE-robotiq_2f85](LICENSE-robotiq_2f85)).
