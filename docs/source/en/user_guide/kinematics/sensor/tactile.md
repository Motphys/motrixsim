# Tactile Sensor

<p class="motphys-pro-license-note">🔒 This feature requires a commercial or academic license that includes the <code>tactile</code> entitlement. <a class="pro-license-btn">Contact Motphys</a></p>

{bdg-success-line}`CPU: fully supported` {bdg-danger-line}`GPU: not supported`

The tactile sensor models an elastic gel pad on a fingertip: when an object presses into the gel, it computes, step by step, the 3-D displacement of every point of the gel surface and outputs it as a displacement field, to sense the shape of a contact, its pressure distribution and slip. The feature is released with each official MotrixSim release as the separate Python package `motrixsim-tactile`; its version matches MotrixSim Core and it has an exact dependency on that Core version. Simulation uses the MotrixSim CPU version, while tactile computation runs on an NVIDIA GPU. The tactile sensor is currently in beta, and its API and outputs may change in later versions.

```{video} /_static/videos/gripper_tactile_grasp.mp4
:nocontrols:
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

The video shows one full episode of the example in "Running the Grasp Example" below: a UR5e picks up a ball with a 2F-85 gripper, lifts it, holds it and puts it down. On the right, the window shows the normal force of each pad and the normal (colour) and tangential (arrows) displacement of the two gel surfaces as the episode runs.

```{video} /_static/videos/braille_tactile_reading.mp4
:nocontrols:
:autoplay:
:playsinline:
:muted:
:loop:
:width: 100%
```

The video shows the example in "Running the Braille Example" below: the gel on a fingertip slides over a heading in a braille book. On the right, the window shows the displacement of the gel, puts the fields together into a row of dots and reads the text "Evolution Beyond Physics".

## Overview

The tactile sensor takes the output of an MJCF [contact sensor](contact.md) as input: the scene declares a contact sensor between the gel and the object, and the tactile sensor turns those contact points into the displacement of the whole gel surface. The displacement field has two parts:

-   **Normal displacement**: how deep the gel surface is pressed in; it shows the shape of the contact and the pressure distribution.
-   **Tangential displacement**: how far the gel surface is dragged along the contact; it shows friction and shear. It accumulates over time, so the sensor is advanced at a fixed interval.

One sensor computes B parallel environments at once; each environment outputs 3 channels on a 48 × 64 grid, in mm.

| Sensor                       | Source                      | Output                                                 | Typical use                                          |
| ---------------------------- | --------------------------- | ------------------------------------------------------ | ---------------------------------------------------- |
| [Touch sensor](touch.md)     | MJCF `<touch>`              | total normal force in a site, 1 scalar                 | detect contact, measure how hard                     |
| [Contact sensor](contact.md) | MJCF `<contact>`            | force, position, normal, ... of each contact           | analyse forces per contact point                     |
| Tactile sensor               | `motrixsim-tactile` package | displacement field of the gel surface `[B, 3, 48, 64]` | images of contact shape, pressure distribution, slip |

## Requirements and Installation

### System Requirements

-   Linux x86_64 with an NVIDIA GPU and a CUDA 12 driver;
-   Python 3.10 – 3.13;
-   the CPU version of MotrixSim 1.0.0 or later (`import motrixsim`). The GPU version (`motrixsim.gpu`) does not provide contact sensor values, so it does not support the tactile sensor yet.
-   a commercial or academic license that includes the `tactile` entitlement and covers the installed MotrixSim version. Not every commercial or academic license includes this entitlement; the first Community Trial release does not include it.

### Choose an Installation Path

| Your goal                                  | Installation path                                                              |
| ------------------------------------------ | ------------------------------------------------------------------------------ |
| Use the tactile sensor in your own project | {ref}`Path 1: Install in Your Project <tactile-install-from-pypi>`              |
| Run the grasp and braille examples in the repository | {ref}`Path 2: Run the Example in the Repository <tactile-install-from-repository>` |

(tactile-install-from-pypi)=

### Path 1: Install in Your Project

After installing MotrixSim as in {ref}`Path 1: Install from PyPI <install-from-pypi>`, run from the project root:

```bash
uv add motrixsim-tactile
```

::::{dropdown} Other package managers

Run the appropriate command in your project environment:

| Tool      | Installation command                      |
| --------- | ----------------------------------------- |
| pip 23.0+ | `python -m pip install motrixsim-tactile` |
| pdm       | `pdm add motrixsim-tactile`               |
| poetry    | `poetry add motrixsim-tactile`            |

In the verification command below, replace `uv run python` with `python` in an activated pip virtual environment, or with `pdm run python` / `poetry run python` in the corresponding project.

::::

(tactile-install-from-repository)=

### Path 2: Run the Example in the Repository

After cloning the repository as in {ref}`Path 2: Clone the Repository and Run Examples <install-from-repository>`, run from the repository root:

```bash
uv sync --extra tactile
```

### Activate and Verify the License

`motrixsim-tactile` shares the licensing service and local license state with MotrixSim Core. If this machine is already activated through Core with `mxlicense activate`, you do not need to activate it again for the tactile package. Check the current license first:

```bash
uv run mxlicense status
```

The feature list should include `tactile`. For a new license, follow the MotrixSim Core activation flow with `mxlicense activate`. After purchasing or adding the `tactile` entitlement, run `uv run mxlicense refresh`, then create the sensor again.

### Verify the Runtime Environment

```bash
uv run python -c "import motrixsim_tactile as tactile; print(tactile.is_available())"
```

`is_available()` checks only environmental conditions such as the runtime C ABI and visible CUDA devices; it does not check the license. After it prints `True`, run the [Minimal workflow](#minimal-workflow) below. Successfully creating `TactileSensor` and completing `step()` verifies the environment, license and computation path.

Common problems:

| Symptom                                         | Check and fix                                                                    |
| ----------------------------------------------- | -------------------------------------------------------------------------------- |
| No matching package found                       | check that the system is Linux x86_64 and that Python is 3.10 – 3.13             |
| `is_available()` returns `False`                | print `tactile.unavailable_reason()` for the reason, e.g. no visible CUDA device |
| `import motrixsim_tactile` raises `ImportError` | run from the project directory where it is installed, or reinstall as the error says |
| creation raises `PermissionError`               | run `uv run mxlicense status`; confirm that the license includes `tactile` and covers this version. After a license update, run `uv run mxlicense refresh` |
| creation or `step()` raises `RuntimeError`       | the licensing service may be temporarily unreachable or an online recheck may be incomplete. Restore network access and retry; `step()` resumes after a later license check succeeds |
| creation or `step()` raises `OSError`            | check that the local license store is readable and writable, then retry as directed by the exception |

`tactile.build_info()` returns the package, runtime and CUDA versions; store it with your training runs to reproduce them.

## Configuring the Scene

The tactile sensor has two requirements on the scene. `SceneInputs` checks both when it is created and raises a `ValueError` that gives the reason.

**1. The gel is a box geom with its `+z` face towards the object.** The box's local frame is the tactile frame: the x axis runs along the columns of the tactile image, the y axis along its rows, and the `+z` face is the undeformed gel surface. The box `size` holds half extents; create the sensor from it:

-   sensing area `sensor_size_m` = (2 × `size[0]`, 2 × `size[1]`);
-   thickness `gel_box_thickness_m` = 2 × `size[2]`.

The thickness places the gel surface; the gel's elastic response comes from the calibration built into the sensor.

**2. A contact sensor connects the gel and the object**, with these attributes:

| Attribute  | Value                                          | Description                                        |
| ---------- | ---------------------------------------------- | -------------------------------------------------- |
| **geom1**  | name of the gel geom                           | gel first: the contact normal points from the gel to the object |
| **geom2**  | name of the object geom                        | the object touching the gel                        |
| **data**   | `"found force torque dist pos normal tangent"` | all 7 items, 16 values per contact                 |
| **num**    | `4`                                            | always 4                                           |
| **reduce** | `"none"`                                       | no reduction                                       |

The scene below holds a 40 × 40 × 4 mm gel in the air with its `+z` face up, and drops a 1 kg ball onto it. Save it as `gel_ball.xml`:

```xml
<mujoco model="gel_ball">
  <option timestep="0.002"/>
  <worldbody>
    <!-- Gel: a 40 x 40 x 4 mm box, +z face up -->
    <geom name="gel" type="box" size="0.02 0.02 0.002" pos="0 0 0.05"/>
    <body name="ball" pos="0 0 0.08">
      <freejoint/>
      <geom name="object" type="sphere" size="0.01" mass="1.0"/>
    </body>
  </worldbody>
  <sensor>
    <contact name="gel_contact" geom1="gel" geom2="object"
             data="found force torque dist pos normal tangent" num="4" reduce="none"/>
  </sensor>
</mujoco>
```

## Basic Usage

### Minimal workflow

Run this program in the directory of `gel_ball.xml`. It creates a sensor, simulates 1 second and reads the result of the last step:

```python
import numpy as np
import motrixsim as mx
import motrixsim_tactile as tactile

model = mx.load_model("gel_ball.xml")
data = mx.SceneData(model)

with tactile.TactileSensor(
    1,                                          # number of environments B
    tactile_timestep_s=model.options.timestep,  # one tactile step per physics step
    sensor_size_m=(0.04, 0.04),                 # 2 × size[0], 2 × size[1], metres
    gel_box_thickness_m=0.004,                  # 2 × size[2], metres
) as sensor:
    inputs = tactile.SceneInputs(
        model, sensor, gel_geom="gel", object_geom="object", contact_sensor="gel_contact"
    )
    sensor.set_object_primitive(*tactile.primitive_from_geom(inputs.object_geom))

    for _ in range(500):
        mx.step(model, data)
        result = sensor.step(*inputs.read(data))

    disp = result.to_host()
    print("OK:", result.status[0] == tactile.EnvStatus.OK)
    print("shape:", disp.shape)
    print(f"min normal displacement: {np.nanmin(disp[0, 2]):.3f} mm")
```

The program:

1. **Creates the sensor**: a `TactileSensor` serves one gel/object pair; its sensing area and thickness come from the `size` of the gel box.
2. **Binds the scene**: `SceneInputs` keeps the names of the gel, the object and the contact sensor, and checks the scene.
3. **Registers the object shape**: `primitive_from_geom` reads the shape and size of a sphere or box geom for `set_object_primitive`.
4. **Steps**: after every `mx.step`, passes the result of `inputs.read(data)` to `sensor.step` as it is.
5. **Reads the result**: checks the status, then takes the displacement field. Leaving the `with` block releases the sensor.

Once the ball rests on the gel, the output is:

```text
OK: True
shape: (1, 3, 48, 64)
min normal displacement: -0.365 mm
```

### Return values and status codes

`result.to_host()` returns a `numpy.ndarray[float32]` of shape `(B, 3, 48, 64)`, in mm: 3 channels, 48 rows along the gel y axis and 64 columns along the gel x axis, on a grid that spans the sensing area evenly:

-   channel 0: tangential displacement along the gel x axis;
-   channel 1: tangential displacement along the gel y axis;
-   channel 2: normal displacement, negative into the gel.

`result.status` gives the status of each environment, shape `[B]`; compare it with `tactile.EnvStatus`:

| Status                                                  | Handling                                                                                              |
| ------------------------------------------------------- | ----------------------------------------------------------------------------------------------------- |
| `OK`, `NO_CONTACT`                                      | valid. `NO_CONTACT` means the contact covers no grid node, e.g. a contact smaller than the grid spacing |
| `PATCH_TOO_LARGE`, `INVALID_INPUT`, `NUMERICAL_FAILURE` | invalid for this step: the displacement is NaN and the history has been reset. End the episode and discard the transition |
| `BATCH_ERROR`                                           | the whole batch failed and `step()` raises `StepError`. Call `sensor.recover_all()` before continuing |

`result.valid` marks which environments are valid, and `result.all_valid` is `True` when all are.

### Using the result on the GPU

The result stays on the GPU. To use the displacement as a policy observation, hand it to PyTorch through DLPack:

```python
import torch

obs = torch.from_dlpack(result.displacement).clone()  # [B, 3, 48, 64], cuda
```

`result.displacement` is a view of the sensor's internal buffer, which the next `step()` overwrites. Call `from_dlpack` on the default CUDA stream; to read the tensor on another stream after the import, synchronize before the next `step()`, or `.clone()` it first.

### Multiple environments and episode resets

The sensor has as many environments as the `SceneData`:

```python
data = mx.SceneData(model, batch=(B,))
sensor = tactile.TactileSensor(B, tactile_timestep_s=model.options.timestep, ...)
```

When some environments are reset, clear their tangential history with `sensor.reset(env_ids)`, where `env_ids` is an array of environment indices; without an argument it resets all environments.

### Common API

`TactileSensor` parameters:

| Parameter               | Type           | Default    | Description                                                                                          |
| ----------------------- | -------------- | ---------- | ---------------------------------------------------------------------------------------------------- |
| **batch**               | int            | -          | number of environments B                                                                             |
| **tactile_timestep_s**  | float          | required   | seconds between two tactile steps; the physics timestep when stepped once per physics step           |
| **device**              | int            | 0          | CUDA device ordinal                                                                                  |
| **sensor_size_m**       | (float, float) | 60 × 60 mm | gel sensing area (width, height) in metres, centred on the gel surface                               |
| **large_contact**       | bool           | True       | solve contacts larger than the solver patch on a stretched lattice; `False` returns `PATCH_TOO_LARGE` |
| **gel_box_thickness_m** | float          | 4 mm       | thickness of the gel box in the scene, metres                                                        |

Other methods:

| Method                                                   | Description                                                                                                                   |
| -------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------- |
| `set_object_mesh(vertices_m, triangles, backend="mesh")` | register a closed, consistently wound triangle mesh without self-intersections for other shapes; `backend="sdf"` is faster, a voxel approximation |
| `set_tactile_timestep(timestep_s)`                       | change the time between two tactile steps when the stepping interval changes                                                  |
| `recover_all()`                                          | recover after a whole-batch failure; resets every environment                                                                 |

## Running the Grasp Example

The example [`gripper_tactile_grasp.py`](../../../../../examples/sensors/gripper_tactile_grasp.py) uses the tactile sensor in a full grasping task: a UR5e arm with a Robotiq 2F-85 gripper, with a 37.5 × 22 × 2 mm gel on each finger pad, picks up a 5 cm ball, lifts it, holds it, puts it down and lets go.

After installing as in {ref}`Path 2: Run the Example in the Repository <tactile-install-from-repository>`, run from the repository root:

```bash
uv run python examples/sensors/gripper_tactile_grasp.py                  # ball
uv run python examples/sensors/gripper_tactile_grasp.py --object block   # 7 cm block
uv run python examples/sensors/gripper_tactile_grasp.py --headless       # no window, prints a summary
```

```{figure} /_static/images/examples/thumbs/gripper_tactile_grasp.jpg
:alt: A UR5e holding a ball, with the normal force plot of both pads and the gel displacement maps on the right

The window during the hold phase (t = 6.92 s): on the left, the UR5e holds the ball with the 2F-85; top right, the normal force of both pads over time, steady at about 20 N once the grip is closed; bottom right, the normal displacement (colour, deepest at the contact centre) and tangential displacement (arrows, ×60) of the left and right gels.
```

The example changes two things in the minimal workflow to keep a single environment with a window in real time:

-   **Lower tactile rate**: the physics runs at 250 Hz, and the tactile sensor advances once every `TACTILE_STEPS = 10` physics steps, at 25 Hz. `tactile_timestep_s` is the time between two tactile steps, `DT * TACTILE_STEPS`.
-   **Both pads solved in parallel**: each finger pad has its own sensor, and a thread per pad calls `step()`. `step()` releases Python's global interpreter lock while it waits for the GPU, so both pads are solved while the physics goes on, and the results are collected at the next tactile step.

The code below is condensed from `run()` and `_episode()` of the example, without the gripper control and the recording; `DT`, `SENSOR_SIZE`, `GEL_THICKNESS` and `target` are the example's physics timestep, gel size and object description:

```python
from concurrent.futures import ThreadPoolExecutor

PADS = ("left", "right")

# One sensor per pad, batch 1; gel sensing area 37.5 × 22 mm, 2 mm thick
sensors = {
    side: tactile.TactileSensor(
        1, tactile_timestep_s=DT * TACTILE_STEPS, sensor_size_m=SENSOR_SIZE, gel_box_thickness_m=GEL_THICKNESS
    )
    for side in PADS
}
inputs = {
    side: tactile.SceneInputs(
        model, sensors[side], gel_geom=f"{side}_gel", object_geom="object", contact_sensor=f"{side}_gel_contact"
    )
    for side in PADS
}
for sensor in sensors.values():
    sensor.set_object_primitive(target.kind, target.size)

def solve(sensor, arrays):
    result = sensor.step(*arrays)
    return int(result.status[0]), result.to_host()[0]  # status, displacement [3, 48, 64], mm

pool = ThreadPoolExecutor(len(PADS))

# Every tactile step: read the current contact and solve it in the background
arrays = {side: inputs[side].read(data) for side in PADS}
pending = {side: pool.submit(solve, sensors[side], arrays[side]) for side in PADS}

# Next tactile step: collect the results
results = {side: pending[side].result() for side in PADS}
```

The gels and their contact sensors are defined in [`ur5e_2f85.xml`](../../../../../examples/assets/gripper_tactile_grasp/ur5e_2f85.xml) as `left_gel`, `right_gel` and `left_gel_contact`, `right_gel_contact`. The pad normal force in the window is the sum of the normal components of the contacts in the contact sensor output (`pad_force` in the example).

After a `--headless` run, the summary should be close to:

| Object | Normal force per pad while held | Deepest normal displacement | Status while held |
| ------ | ------------------------------- | --------------------------- | ----------------- |
| Ball   | about 19.6 N                    | about −0.70 mm              | all `OK`          |
| Block  | about 20.2 N                    | about −0.42 mm              | all `OK`          |

While the gripper closes and opens, `NO_CONTACT` appears: the contact does not cover a grid node yet.

## Running the Braille Example

The example [`braille_tactile_reading.py`](../../../../../examples/sensors/braille_tactile_reading.py) uses the tactile sensor to feel fine surface detail: a 16 × 12 × 2 mm gel on a fingertip is pushed onto a braille book with 1 N, slides along the heading "Evolution Beyond Physics" and reads the line.

```{figure} /_static/images/examples/thumbs/braille_tactile_reading.jpg
:alt: The gel of a fingertip on a braille book, with the gel displacement map and the text read so far on the right

On the left, the braille book and the fingertip; top right, the current normal displacement (colour) and tangential displacement (arrows, ×150) of the gel, where each bright spot is a braille dot pressed into it; bottom right, the normal displacement along the line put together into a row of dots, with the text read so far.
```

Installation is the same as for the grasp example. Run from the repository root:

```bash
uv run python examples/sensors/braille_tactile_reading.py                          # read the heading
uv run python examples/sensors/braille_tactile_reading.py --text "Hello" "World"   # other text, 1 to 3 lines
uv run python examples/sensors/braille_tactile_reading.py --headless               # no window, prints a summary
```

The braille dots are 1.5 mm wide and 0.5 mm high. A sphere or a box cannot represent them, so the example registers a triangle mesh with `set_object_mesh`:

```python
with tactile.TactileSensor(
    1,
    tactile_timestep_s=DT * TACTILE_STEPS,
    sensor_size_m=(GEL[0] / 1e3, GEL[1] / 1e3),
    gel_box_thickness_m=GEL[2] / 1e3,
) as sensor:
    inputs = tactile.SceneInputs(model, sensor, gel_geom="gel", object_geom="page", contact_sensor="gel_contact")
    sensor.set_object_mesh(*page_mesh(a.text))
```

For objects with fine surface detail:

-   **Mesh coordinates**: vertices are in metres, in the local frame of the object geom. `page_mesh()` in the example builds a closed mesh with a dot at each braille position.
-   **The gel size sets the resolution**: the 48 × 64 grid spans the sensing area. On a 16 × 12 mm gel the nodes are about 0.25 mm apart and each dot covers several of them; on a larger gel the nodes are sparser and small dots are missed.
-   **Physical and tactile shapes are set separately**: for the physics the example uses `page`, a flat box as high as the dot tops, and for the tactile sensor the mesh above. The box carries the push of the fingertip, and the mesh determines the displacement of the gel.

The example checks the row of dots at the standard braille positions: where the gel was pressed in deeper than a threshold there is a dot, and the dots of a cell are looked up as a letter. After a `--headless` run, `read` in the summary should match the input text:

```text
'read': ['Evolution Beyond Physics']
```

## Limitations and Notes

1. **The absolute scale of the displacement is not calibrated**: with the default calibration, use the displacement for relative comparison, between contacts or over time; its absolute values may differ from a real gel.
2. **One-way coupling**: the tactile result is an observation output; the forces on the object and its slip come from MotrixSim's contact model.
3. **Sensing area size**: the default calibration is for a 60 × 60 mm gel. Other sizes stretch the calibration laterally, and the accuracy varies with the size; mesh objects with `backend="sdf"` support only a 60 × 60 mm gel.
4. **The API may change**: `motrixsim-tactile` is in beta, and its API may change in later versions.
