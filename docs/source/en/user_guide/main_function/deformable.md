# 🧽 Deformable Body Simulation

{bdg-danger-line}`CPU unsupported` {bdg-success-line}`GPU supported`

MotrixSim simulates elastic and plastic deformation as well as interactions between deformable and rigid bodies. Use [MSD](model_building.md) to define a deformable body’s geometry and material properties and to specify how it couples to rigid bodies.

(deformable-example)=
```{figure} /_static/images/deformable/cushion.jpg
:alt: Five boxes resting on cushions, with greater compression on the left
:width: 760px
:align: center
```

(deformable-modeling)=
## Building a Deformable Body with MSD

This tutorial uses a single box and the Material Point Method (MPM) to simulate how the cushion deforms on impact. Save the five code blocks below in order in a file named `cushion.py`. Run the script to print the height of the box center in the terminal.

### 1. Create a floor and a free box

Read the MJCF string into an editable `msd.World` with `msd.from_str`. The box has a side length of 0.18 m and a mass of 1 kg. Its center starts 0.65 m above the floor. The `freejoint` lets it translate and rotate freely.

```python
import numpy as np

from motrixsim import msd
from motrixsim.gpu import SceneData, SceneModel

world = msd.from_str("""
<mujoco>
  <option timestep="0.004" gravity="0 0 -9.81"/>
  <worldbody>
    <geom type="plane" size="2 2 0.02" friction="0.6 0 0"/>
    <body name="box" pos="0 0 0.65">
      <freejoint/>
      <geom type="box" size="0.09 0.09 0.09" mass="1" friction="0.6 0 0"/>
    </body>
  </worldbody>
</mujoco>
""")
```

### 2. Set the domain and coupling method

Configure the background grid for the Material Point Method on the same `world`. The bounds use world coordinates and the grid spacing is 0.04 m. Enable two-way coupling so that the reaction from the cushion affects the box.

```python
world.mpm_options = msd.MpmBuildOptions(
    msd.MpmSimulationDomain((-0.6, -0.6, -0.12), (0.6, 0.6, 1.0)),
    spacing=0.04,
)
world.simulate_option.coupling_method = msd.CouplingMethod.Staggered
```

### 3. Define the cushion with material points

Divide the 0.4 m × 0.4 m × 0.2 m cushion into 20 × 20 × 10 cubes. Place a material point at each center. The first layer sits at `dx / 2` so the material volume it represents starts at the floor.

```python
dx = 0.02
xy = (np.arange(20) - 9.5) * dx
z = (np.arange(10) + 0.5) * dx
points = np.stack(np.meshgrid(xy, xy, z, indexing="ij"), axis=-1).reshape(-1, 3)
indices = np.arange(len(points), dtype=np.uint32)
world.assets.flexes["cushion"] = msd.Flex(points, 0, indices)
```

`msd.Flex` stores reusable geometry. The second argument, `0`, selects point elements. Each element references one vertex. The zero-based `indices` array references all 4,000 points in the order they appear in `points`.

### 4. Assign a material and create an instance

Set the constitutive model, density and friction with `msd.DeformableMaterial`. Each point represents a rest volume of `dx**3`. The total mass is `4000 × 300 × 0.02³ = 9.6 kg`.

```python
material = msd.DeformableMaterial(
    msd.ConstitutiveModel.fixed_corotated(youngs_modulus=5000, poisson_ratio=0.25),
    density=300,
    friction=[0.6, 0, 0],
)
properties = msd.MpmMaterialPointOptions(msd.MpmRestVolume.uniform(dx**3))
world.hierarchy.deformable_bodies.append(
    msd.DeformableBody(
        "cushion",
        material,
        name="cushion",
        priority=2,
        mpm=msd.MpmBodyOptions(material_points=properties),
    )
)
```

The first argument to `DeformableBody` references geometry in `world.assets.flexes`. The `name` argument identifies the instance in the scene. Append the instance to `world.hierarchy.deformable_bodies` to include the cushion in the model. The `priority` value affects the selection of contact material properties.

### 5. Build the GPU model and step the simulation

`SceneModel.from_world` builds the GPU model. `SceneData` holds the mutable state. Each step advances time by 0.004 s. In the pose array, `[0, 2]` selects the z coordinate of the first simulation instance.

```python
model = SceneModel.from_world(world)
data = SceneData(model)
box = model.get_body("box")
print(f"Material points: {len(points)}")
for step in range(1, 151):
    model.step(data)
    if step in (1, 80, 100, 150):
        height = box.get_pose(data).numpy()[0, 2]
        print(f"Step {step:3d}   box center z = {height:.4f} m")
```

Follow the [installation guide](../getting_started/installation.md#install-from-repository) to set up GPU support, then run `uv run --extra gpu python cushion.py` in the directory containing the file.

```{figure} /_static/images/deformable/cushion-result.jpg
:alt: Terminal output showing 4,000 material points and the height of the box center falling and then rising
:width: 560px

The height of the box center falls and then rises as the box rebounds off the cushion.
```

Check that the script reports 4,000 material points. Height readings may vary slightly across GPUs. To explore rebound, keep the point positions and density fixed and adjust Young’s modulus in the [material model](#deformable-materials).

(deformable-materials)=
## Choosing a Material Model

In the [cushion tutorial](#deformable-modeling), `msd.DeformableMaterial` combines a constitutive model, density and contact friction. The constitutive model determines how the material deforms under load and how much it recovers when unloaded. Choose a model for the behavior you want to reproduce, then tune its parameters.

### Compare material responses

The two examples use `msd.ConstitutiveModel` to define an elastomer and plasticine. Both blocks hit the same obstacle at the same initial velocity. Compare how much deformation remains after impact.

| Simulation | Model and example | What to observe |
| --- | --- | --- |
| ![Elastic block rebounding](/_static/images/examples/thumbs/mpm_elastomer_box_impact.jpg) | [Elastomer](../../../../examples/gpu/mpm_elastomer_box_impact.py) · `fixed_corotated` | Watch the shape recover after compression. `youngs_modulus` sets stiffness in Pa. |
| ![Plasticine deforming at the edge](/_static/images/examples/thumbs/mpm_plasticine_box_impact.jpg) | [Plasticine](../../../../examples/gpu/mpm_plasticine_box_impact.py) · `plasticine` | Look for permanent deformation after unloading. `yield_strain` sets the strain threshold for plastic deformation. |

In [mpm_materials_comparison.py](../../../../examples/gpu/mpm_materials_comparison.py), the same three-rib press compresses and releases two identical deformable ducks: the teal Stable Neo-Hookean sample springs back to shape, while the terracotta Plasticine sample keeps three permanent grooves.

```bash
uv run --extra gpu python examples/gpu/mpm_materials_comparison.py
```

```{video} /_static/videos/mpm_materials_comparison.mp4
:poster: /_static/images/examples/thumbs/mpm_materials_comparison.jpg
:preload: none
:caption: Stable Neo-Hookean hyperelasticity (left) vs. Plasticine elastoplasticity (right) under the same press
:playsinline:
:muted:
:width: 100%
```

### Comparing Young’s moduli

The five cushions in [mpm_youngs_comparison.py](../../../../examples/gpu/mpm_youngs_comparison.py) have the same dimensions, density and Poisson’s ratio. From left to right, their Young’s moduli are 3, 5, 8, 12 and 30 kPa.

```{figure} /_static/images/examples/thumbs/mpm_youngs_comparison.jpg
:alt: Five identical boxes falling onto cushions with different stiffnesses
:width: 560px

Under the same impact, cushions with a lower Young’s modulus compress more.
```

In the [cushion tutorial](#deformable-modeling), change `youngs_modulus` from `5000` to `10000` and leave the other parameters unchanged. Rerun the script to see how the stiffer cushion affects the height of the box.

(deformable-grid)=
## Simulation Domain and Background Grid

In MPM, **material points** move with the body and carry mass, velocity and deformation. At each substep, the solver transfers mass and momentum to a background grid, updates motion on the grid and transfers the results back to the points.

In the [cushion tutorial](#deformable-modeling), `dx` determines how many points sample the cushion. The `world.mpm_options.spacing` value sets the grid cell size.

### Choose a sampling density

| Setting | Tutorial value | Effect |
| --- | --- | --- |
| Material point spacing `dx` | 0.02 m | A uniform lattice of 4,000 points fills a 0.4 m × 0.4 m × 0.2 m volume. |
| Rest volume per point | 0.000008 m³ | Together with density, this sets the mass of each point. Use `dx**3` for a uniform cubic lattice. |
| Grid spacing `spacing` | 0.04 m | Initially, a full cell inside the cushion contains about 2 × 2 × 2 points. |

To isolate grid resolution, change only `spacing`. To increase the number of material points while preserving shape and mass, update the counts along each axis, the point spacing and the rest volume together. Halving `dx` doubles the count along each axis and divides the rest volume per point by eight.

### Leave room for motion

The two arguments of `msd.MpmSimulationDomain` are the lower and upper bounds in world coordinates, in meters. The cushion initially spans −0.2 m to 0.2 m horizontally. The tutorial uses −0.6 m to 0.6 m on both x and y to allow for lateral expansion under compression.

The domain defines the extent of the grid. Add floor geometry to support the cushion. Allow for the full trajectories of the material points and leave space for neighboring grid nodes. If points leave the grid, check their world coordinates, initial velocities and the domain bounds.

### Choose storage and substeps

- `msd.MpmGridBackend.Dense` is the default. Start here when checking a small scene.
- `msd.MpmGridBackend.Sparse` manages the grid in blocks. When material occupies a small part of the domain, compare memory use at the same resolution.
- `max_substep_dt` limits the duration of a material substep in seconds. The backend also applies stability limits. Check the substep count after changing grid spacing or material stiffness.

(deformable-coupling)=
## Rigid–Deformable Coupling and Contact

When the box compresses the cushion, the cushion pushes back on the box. The coupling method determines when the box receives this reaction. The contact sampling location determines where the solver evaluates contact. Set both before building the model.

### Coupling methods

Set `world.simulate_option.coupling_method` to choose a two-way coupling method. Set it to `None` to disable two-way coupling.

| `msd.CouplingMethod` | Update order |
| --- | --- |
| `Staggered` | Each substep advances the rigid body first, then the deformable body. The rigid body receives the reaction from the deformable body at the next substep. |
| `Multirate` | The rigid boundary stays fixed while the deformable body advances through its substeps. The solver accumulates the reactions and updates the rigid body once per simulation step. |

### Contact sampling locations

Use `contact_method` in `msd.MpmBuildOptions` to specify where the MPM solver evaluates contact.

- `msd.MpmContactMethod.Grid` (default) evaluates contact at background grid nodes.
- `msd.MpmContactMethod.Particle` evaluates contact at material points. The [stack of boxes and cushions](../../../../examples/gpu/mpm_box_stack.py) uses this method.

### Falling box results

The [falling box example](../../../../examples/gpu/rigid_mpm_coupling.py) uses staggered coupling by default. The table shows measurements for both coupling methods under the same initial conditions. Both runs evaluated contact at grid nodes for 600 steps of 0.004 s each, with two material substeps per step.

| Height of the box center (m) | Staggered | Multirate |
| --- | ---: | ---: |
| Minimum `min_box_height` | 0.202 | 0.205 |
| Rebound peak `rebound_peak_height` | 0.332 | 0.328 |

With these settings, the box center dropped about 3 mm lower and rebounded about 4 mm higher with staggered coupling than with multirate coupling.

:::{dropdown} Reproduce the measurements

Run both commands from the repository root.

```bash
uv run --extra gpu python examples/gpu/rigid_mpm_coupling.py \
    --coupler staggered --headless --steps 600
uv run --extra gpu python examples/gpu/rigid_mpm_coupling.py \
    --coupler multirate --headless --steps 600
```

Check that the JSON output shows `true` for `finite` and `[0]` for `status`. The `box_height` field gives the height of the box center at the final step. To assess cushion compression, check `min_cushion_center_height`, the lowest mean height of the central region of the cushion’s top surface.

```{figure} /_static/images/deformable/compare.jpg
:alt: Terminal output for staggered and multirate coupling
:width: 480px

Selected JSON fields from both runs.
```
:::

### Silicone wrecking ball coupling

In [mpm_jelly_wrecking_ball.py](../../../../examples/gpu/mpm_jelly_wrecking_ball.py), a hyperelastic silicone wrecking ball swings into a 22-piece rigid tower of boxes, cylinders, and ellipsoids. On impact, the soft ball compresses and reverses the pendulum arm while transferring momentum to topple the tower.

```bash
uv run --extra gpu python examples/gpu/mpm_jelly_wrecking_ball.py
```

```{video} /_static/videos/mpm_jelly_wrecking_ball.mp4
:poster: /_static/images/examples/thumbs/mpm_jelly_wrecking_ball.jpg
:preload: none
:caption: Two-way rigid–deformable coupling between a hyperelastic silicone wrecking ball and a rigid tower of boxes, cylinders, and ellipsoids
:playsinline:
:muted:
:width: 100%
```

### Power twister multi-material coupling

In [mpm_power_twister.py](../../../../examples/gpu/mpm_power_twister.py), three elastic power twisters—blue, silver, and gold in increasing order of stiffness—demonstrate contact and interaction between multiple deformable bodies. The simulation first bends all three under the same load to highlight how different materials deform, then sequentially crosses pairs against each other to bend together; contacting surfaces separate cleanly without sticking or interpenetrating, and all three rebound smoothly once released.

```bash
uv run --extra gpu python examples/gpu/mpm_power_twister.py
```

```{video} /_static/videos/mpm_power_twister.mp4
:poster: /_static/images/examples/thumbs/mpm_power_twister.jpg
:preload: none
:caption: Three elastic power twisters of increasing stiffness compared under equal bending load, followed by sequential cross-bending and elastic rebound
:playsinline:
:muted:
:width: 100%
```

(deformable-visualization)=
## Visualizing Deformable Bodies

The [falling box example](../../../../examples/gpu/rigid_mpm_coupling.py) and the beam example use surface material points as vertices of a triangle mesh. The vertices stay connected as the object deforms. At initialization, [mpm_surface.py](../../../../examples/gpu/mpm_surface.py) configures surfaces and materials with `msd.DeformableRenderConfig`. Each frame, it updates vertex positions and normals from the material points and writes the mesh data to `data.render_deformable_geometry`.

```{figure} /_static/images/deformable/cushion-frames.jpg
:alt: The full box and cushion before contact, at maximum compression and on rebound
:width: 760px

As the box lands, the cushion dips in the middle and bulges at the sides, then springs back.
```

```{figure} /_static/images/examples/thumbs/mpm_beam_support.jpg
:alt: Two beams bending under different support conditions
:width: 520px

In the [beam example](../../../../examples/gpu/mpm_beam_support.py), both ends sag when the support is at the center. The middle sags when the supports are at the ends.
```

### Inspect a robotic grasp

[The PiPER sponge grasp example](../overview/examples.md#mpm-grasping) shows a textured sponge by default. The example reads the sponge’s render mesh and texture coordinates, binds the mesh to material points and updates the vertex positions as the points move. Use `--particles` to inspect the distribution of material points along the same trajectory.

```{figure} /_static/images/examples/thumbs/piper_mpm_sponge_grasp.jpg
:alt: The PiPER gripper releasing the sponge just above the table
:width: 520px

Once the gripper opens, the compressed sides of the sponge gradually regain their shape.
```
