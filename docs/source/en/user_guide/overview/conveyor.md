# 📦 Modeling conveyor belts

{bdg-success-line}`CPU supported`

On an automated production line, friction between the belt and the cargo moves goods from one station to the next. When a carton transfers to a faster belt, it initially slips against the surface as it accelerates. If motor torque is limited, resistance to the carton’s motion can also slow the belt.

```{video} /_static/videos/conveyor_loop.mp4
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

In the video, cartons move from the blue constant-speed section onto the green low-friction belt, round the orange bend and return along the rollers on the opposite side.

## Choose a conveyor model

MotrixSim offers two conveyor models. Both use contact friction to move cargo and both allow the cargo to slip relative to the belt. The choice depends on **whether resistance to cargo motion should affect belt speed**.

| Model | What determines belt speed | When to use it |
| --- | --- | --- |
| **Prescribed surface velocity** | Set a linear or angular velocity with `surfacevel`. The surface maintains that velocity as the load changes. | The speed is known and you want to study cargo motion during sorting, robotic picking, transfers between belts or turns. |
| **Dynamically coupled surface** | Use `transmission/surface` to couple the surface to a drive shaft. Shaft speed sets the actual belt speed, and contact torque feeds back to the shaft. | You want to assess drive performance during startup under heavy load, slowdown when cargo meets resistance or recovery after the load clears. |

You can combine both models on one line. In the video, the blue and green straight sections and the orange bends use prescribed surface velocities (sections 1–4). The purple return section uses a dynamically coupled surface (section 5) to show how belt speed changes as a carton lifts the overhead roller.

The XML excerpts come from the [conveyor loop model](../../../../examples/assets/conveyor/closed_loop.xml). Material and mesh names refer to its `asset` definitions.

## 1. Define a straight belt

For a straight belt running at a prescribed speed, use a fixed collision geometry to support the cargo and set its linear surface velocity with `surfacevel`. The geometry stays in place while contact friction moves the cargo.

Both `surfacevel` and surface transmissions are MotrixSim extensions to MJCF, so use `<motrix>` as the root element. See {ref}`Root Tags in the MJCF Reference <mujoco>`.

Add a fixed box `geom` under `worldbody`. Its top face supports the cargo. In your own scene, omit `material` or use a material you have defined.

```xml
<geom name="outbound_belt" type="box"
      pos="-1.75 -1.5 -0.05" size="1.25 0.45 0.05"
      material="outbound_rubber" surfacevel="0.65 0 0 0 0 0" />
```

Set the height of the belt surface, then choose the direction of travel:

- **Dimensions and position:** `size` gives the half-extents of the box. This belt is 2.5 m long, 0.9 m wide and 0.1 m thick. Its center is at −0.05 m, placing its top face at `z = 0`.
- **Velocity:** the first three entries of `surfacevel` specify linear velocity along X, Y and Z in m/s. The last three specify angular velocity about those axes in rad/s. Here the belt runs along +X at 0.65 m/s. To reverse it, change the first entry to `-0.65` and place the cargo at the new inlet.

Set `surfacevel` on the collision geometry that touches the cargo. Scrolling a texture changes the appearance; contact friction provides the driving force.

```{figure} /_static/images/conveyor_straight.webp
:alt: Carton on the blue straight belt between fixed rails

Use the fixed rails as a reference for carton motion. The yellow arrow shows the prescribed direction of travel and the cyan arrow shows actual carton velocity.
```

## 2. Add cargo to the conveyor

Add a separate `body` under `worldbody` with a `freejoint` and a collision geometry. This excerpt shows the physical components of the first carton, omitting its visual meshes.

```xml
<body name="cargo_0" pos="-2 -1.5 0.115">
  <freejoint />
  <inertial pos="0 0 0" mass="2" diaginertia="0.0237333333333 0.0237333333333 0.0341333333333" />
  <geom name="cargo_0_collision" type="box" size="0.16 0.16 0.1"
        mass="2" rgba="0 0 0 0" group="3" />
</body>
```

The carton and belt share the same Y coordinate. The bottom of the carton starts at `0.115 − 0.1 = 0.015 m`, or 1.5 cm above the belt. The model pairs a transparent collision box with visual meshes. If you use the box alone, omit `rgba="0 0 0 0"` and `group="3"` to make it visible.

The `freejoint` lets the carton translate and rotate freely. The physics engine computes its position and velocity from gravity and contact forces. At startup, the carton lands on the belt and initially slips relative to it as friction accelerates it along +X. Collisions with other cartons and loads from overhead rollers also affect its motion.

If the carton lands but fails to accelerate, check that the two geometries can collide and that their contact has sliding friction.

## 3. Join straight sections with different speeds

Add a second box `geom` downstream and set its surface velocity and friction independently.

```xml
<geom name="low_belt" type="box"
      pos="1.25 -1.5 -0.05" size="1.75 0.45 0.05"
      surfacevel="1.15 0 0 0 0 0" friction="0.012 0.005 0.0001"
      priority="1" material="low_rubber" />
```

Align the ends and top faces of adjoining belts to avoid gaps or steps at the seam. Here the first belt ends at `x = −1.75 + 1.25 = −0.5 m`, the second starts at `x = 1.25 − 1.75 = −0.5 m`, and both top faces lie at `z = 0`.

```{figure} /_static/images/conveyor_seam.webp
:alt: Straight belt junction and cartons entering the low-friction section

Beyond the seam, the yellow arrow shows the target speed of the faster belt. The shorter cyan arrow shows that the carton is still catching up.
```

The second section raises the belt speed from 0.65 to 1.15 m/s and sets the sliding friction coefficient (the first entry of `friction`) to 0.012. The belt’s `priority="1"` exceeds the carton’s default priority, so the contact uses the belt’s friction parameters. The low coefficient limits the tangential friction force. The carton slips along the belt as it gradually approaches the new speed.

Check the transfer using **slip = belt speed − cargo velocity along the belt**. If the cargo is still moving too slowly at the outlet, increase sliding friction or lengthen the acceleration section.

## 4. Build a bend with a rotating surface

On a bend, the direction of travel follows the tangent at each contact point. Divide the bend into convex annular wedges, give them a common origin at the bend center and assign the same angular velocity to each. This is the first wedge of the right-hand semicircle:

```xml
<geom name="east_wedge_0" type="mesh" mesh="east_wedge_0" pos="3 0 0"
      surfacevel="0 0 0 0 0 0.4333333333" rgba="0 0 0 0" group="3" />
```

1. **Choose the center and radius.** The center here is `(3, 0, 0)` and the centerline radius is 1.5 m. Define the vertices of all 32 meshes relative to that center. Placing each origin at its own wedge center would make the surface velocities rotate about separate points.
2. **Calculate angular velocity.** Divide the centerline speed by the radius: `0.65 / 1.5 ≈ 0.4333 rad/s`. Put this value in the sixth entry for rotation about +Z. At the inlet on the −Y side of the center, the tangent points along +X. At the outlet on the +Y side, it points along −X.
3. **Guide the cargo with fixed rails.** At the same angular velocity, the outer edge moves faster than the inner edge. Here the incoming belt runs at 1.15 m/s and the bend centerline at 0.65 m/s. The carton may briefly slip at the transition and drift outward due to inertia. Place fixed rails along both edges to limit lateral drift and guide the carton onto the next straight section.

```{figure} /_static/images/conveyor_turn.webp
:alt: Overhead view of cartons between the rails of the semicircular bend

Compare cartons at different points on the orange bend. They turn about a common center, and each yellow arrow follows the local tangent.
```

## 5. Couple the surface to a drive shaft

With limited motor torque, resistance to cargo motion can slow the belt. Use `transmission/surface` to couple one continuous contact surface to a shaft in both directions: shaft speed determines surface speed, and contact forces apply torque to the shaft.

1. **Create a shaft-driven surface.** Under `worldbody`, add a fixed box `geom` named `return_belt`. Set `pos="0 1.5 -0.05"` and `size="3 0.39 0.05"` to align its top face with the bend. Omit `surfacevel` because the shaft determines the surface speed.
2. **Define the drive shaft.** Add a hinge joint named `drive_joint` to a separate `body` and set `axis="0 -1 0"`. Reflect the inertia of the rollers and other driven components onto the shaft. The total axial inertia here is 0.0975 kg·m².
3. **Add the surface transmission and torque-limited actuator.** Place `<transmission>` and `<actuator>` alongside `<worldbody>` under `<motrix>`. Both `joint` attributes refer to the same shaft joint:

```xml
<transmission>
  <surface name="return_drive_port" geom="return_belt" joint="drive_joint"
           motion="translation" axis="-1 0 0" ratio="0.1" />
</transmission>
<actuator>
  <velocity name="return_motor" joint="drive_joint" kv="2"
            forcelimited="true" forcerange="-0.45 0.45" />
</actuator>
```

The `axis` on `surface` specifies the direction of motion in the surface’s local frame. With `ratio="0.1"`, each radian of shaft rotation moves the surface 0.1 m along −X. Setting `forcelimited="true"` applies the `forcerange` limits, capping motor torque at ±0.45 N·m.

The only actuator in this model is `return_motor`. Before each physics step, the example sets `self.data.actuator_ctrls` to `[6.5]`. This commands a shaft speed of 6.5 rad/s, corresponding to a target belt speed of `6.5 × 0.1 = 0.65 m/s`. When maintaining that speed requires more torque than the motor can supply, the shaft slows down and the actual belt speed drops.

### Animate the rollers separately

The 46 return rollers are visual only. Give each one a jointless `mocap="true"` body directly under `worldbody`. Set `contype="0" conaffinity="0" mass="0"` on its visual geometries. Each render frame, keep the roller centers fixed and use `mocap.set_pose()` to update orientation. The rotation about +Y is `−actual shaft angle × 0.1 / 0.065`, where 0.065 m is the roller radius.

```{figure} /_static/images/conveyor_rollers.webp
:alt: Metal rollers below the carton and the passive overhead roller

The continuous contact surface supports the carton. As the overhead roller applies a load, the visual rollers slow down with the shaft.
```

This approximation retains load feedback at the shaft. To study vibration as cartons cross gaps between rollers, model individual roller collision shapes instead.

## Optional: inspect the conveyor loop example

[conveyor.py](../../../../examples/physics/conveyor.py) combines these sections into a continuous loop. Follow the [example setup instructions](examples.md) to prepare the repository and Git LFS. From the repository root, run the following commands in your MotrixSim environment. On macOS, replace `python` with `mxpython`.

```bash
git lfs pull --include="examples/assets/conveyor/meshes/*.glb,examples/assets/conveyor/textures/*"
python examples/physics/conveyor.py
```

```{figure} /_static/images/conveyor.webp
:alt: A blue prescribed-speed belt, green low-friction belt, orange bends and purple powered rollers form a loop

Yellow arrows show target velocities and cyan arrows show actual carton velocities. At 1.62 s, slip on the green belt is 1.150 − 0.190 = 0.960 m/s.
```

Use the live panel on the right to compare two effects:

- **Load and belt speed:** As a carton lifts the overhead roller on the purple return section, resistance increases and the torque-limited motor can no longer hold the shaft speed: `Drive shaft`, the drive shaft speed, and `Return surface`, the return belt speed, drop. After the carton passes, the belt speed recovers to about 0.65 m/s.
- **Friction and slip:** Record `Low-friction slip`, the slip on the low-friction section, during the first 2 seconds of simulation. In `examples/assets/conveyor/closed_loop.xml`, increase the sliding friction coefficient of `low_belt` from `0.012` to `0.12`. Run again and compare the same interval. Slip approaches zero sooner with higher friction. The panel shows `nan` when the sampling region is empty.

```{figure} /_static/images/conveyor_friction.webp
:width: 360px
:alt: The green belt panel shows a carton speed of 1.150 m/s and slip of 0.000 m/s

At the same belt speed but with higher friction, the carton has caught up by 1.70 s. The panel reads 0.000 m/s of slip.
```

Restore the coefficient to `0.012` when finished.
