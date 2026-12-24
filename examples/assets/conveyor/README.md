# Native conveyor closed loop

[conveyor.py](<../../physics/conveyor.py>) runs a continuous production-line loop
using native `geom@surfacevel` for prescribed-speed belts and bends, plus a
return surface coupled to a torque-limited shaft through `transmission/surface`.
Four free 2 kg cartons circulate through two 6 m straight sections and two
radius-1.5 m semicircular bends, driven by frictional contact and constrained
by inner/outer guide rails.
The runtime advances physics at a fixed 2 ms timestep without resetting or
assigning carton poses or velocities.

## Contents

- [Run](#run)
- [Contact and drive mechanisms](#contact-and-drive-mechanisms)
- [Telemetry and physical acceptance](#telemetry-and-physical-acceptance)
- [Visual assets and lighting](#visual-assets-and-lighting)
- [Supplied assets and regression tests](#supplied-assets-and-regression-tests)
- [Runtime compatibility and source layout](#runtime-compatibility-and-source-layout)

## Run

Activate a Python environment with NumPy and a MotrixSim build supporting
`geom@surfacevel`, `transmission/surface` and surface transmission reports.
The demo checks these capabilities before loading the scene.

Fetch the committed meshes and textures with Git LFS, then launch from the
repository root:

```bash
git lfs pull --include='examples/assets/conveyor/meshes/*.glb,examples/assets/conveyor/textures/*'
python examples/physics/conveyor.py
```

The window runs continuously until closed. Observe cartons passing through the
blue prescribed-speed section, green low-friction section, orange semicircular
bends and purple powered roller return. The outbound straight has only the blue
and green sections; the green section feeds directly into the bend.
Yellow target-speed arrows and cyan carton-velocity arrows show slip. The
dashboard shows current transport speeds, slip, loading state and simulated time.
On macOS, use `mxpython` instead of `python` for windowed rendering.
Running the supplied scene uses local assets and requires neither Blender nor
asset downloads beyond the Git LFS checkout.

For finite rendering or a final-frame screenshot:

```bash
# Offscreen rendering still requires a working graphics adapter.
python examples/physics/conveyor.py --headless --seconds 2

# Capture an actual window frame after four simulated seconds.
python examples/physics/conveyor.py \
  --seconds 4 --screenshot /tmp/conveyor-loop.png
```

`--seconds` limits simulated duration; the default windowed mode is continuous.
`--headless` requires a positive duration.
`--screenshot` requires a positive duration and windowed mode, and saves the
final frame without changing physics state. Renderer mouse controls remain
available in the window.

## Contact and drive mechanisms

### Straight belts and low-friction slip

The blue outbound section spans x=-3..-0.5 m (2.5 m long) and prescribes
0.65 m/s. Its passive loading roller remains at x=-1 m and resists passing
cartons while the belt's external speed boundary stays fixed.

The green low-friction section spans x=-0.5..3 m (3.5 m long) and prescribes
1.15 m/s with friction 0.012 and priority 1. Cartons enter slower and slip while
accelerating over this finite section. Slip statistics sample cartons within
-0.3 < x < 2.8 m. The green section feeds directly into the bend, whose
centreline surface speed is 0.65 m/s. Carton motion across this speed transition
is determined by contact friction and guide rails; carton velocity is not
assigned, and slip-free speed matching is not assumed. Both sections retain
the same dark chassis without colored side-frame overlays.

### Powered roller return

The purple return uses one fixed 6 m × 0.78 m box for contact. Its surface
moves along −X at 0.1 m per radian of `drive_joint` rotation. The transmission
feeds contact torque back to the shaft. The velocity actuator targets 6.5 rad/s
with gain 2 and a torque limit of ±0.45 N·m (4.5 N equivalent traction).
The shaft inertia includes 46 solid rollers reflected through their speed ratio:
`0.04 + 46 × (0.25 × 0.065² / 2) × (0.1 / 0.065)² = 0.0975 kg·m²`.

The 46 visual cylinders are non-colliding mocap bodies. Each render frame sets
their angle about +Y to `−shaft_angle × 0.1 / 0.065`. The continuous surface omits individual roller gaps. The overhead
loading rollers retain physical hinges and can slow the return under load.

### Semicircular rotating-surface approximation

Each bend consists of 32 convex annular wedges whose geom origins share the
bend centre. `surfacevel` prescribes 0.4333 rad/s about that common origin,
giving 0.65 m/s at the centreline, slower than the incoming green belt's
1.15 m/s prescribed speed. Speed varies across the
width. This is a guided rotating-surface approximation, not a constant-speed
path field or a deformable belt. The low-friction static guide rails use
friction 0.06 and priority 1.

### Passive loading rollers

Each gravity-loaded roller has a vertical slide with 2 kg total moving mass,
a freely rotating hinge with 0.04 N m s/rad damping, and frictional contact.
Cartons lift these overhead rollers as they pass. These passive loading
rollers are distinct from the powered supporting rollers along the return.

The authored assembly is split into fixed portal/slide rails, lifting bearing
housings/carriage/damper casing, and rotating rubber drum/shaft/endcaps. Each
visual mesh follows its own rigid body with collision disabled and zero mass.
The 0.8 kg Y-axis cylinder retains inertia `(0.03906, 0.009, 0.03906)` kg m²;
the lifting carriage remains 1.2 kg with its explicit inertia. Mechanical covers
are visual details; the physical loading comes from gravity, damping and contact.

## Telemetry and physical acceptance

The demonstration displays surface and carton speeds, slip, signed shaft contact torque,
loading state and simulated time. It accepts `--seconds`, `--headless` and
`--screenshot`; physical acceptance and JSON reporting use a separate test entry
point.

Run the physics-only acceptance test from the repository root with a compatible
MotrixSim build; it needs no window or GPU renderer:

```bash
python tests/conveyor_acceptance.py \
  --seconds 180 --laps 5 --report /tmp/conveyor-loop-check.json
```

The defaults are 180 simulated seconds and at least five laps per carton.
`--report` optionally writes the final JSON metrics. The test checks continuous
transport within the conveyor bounds, finite states and forward progress. It
also verifies low-friction slip, loaded return slowdown and subsequent speed
recovery. These checks apply to the supplied carton spacing, speeds and loads;
the report records the actual outcome for the runtime being tested.

## Visual assets and lighting

Blender-authored meshes supply beveled chassis members, bearings, end guards,
gearmotor, controller, fasteners and cartons with tape and shipping labels.
Visual meshes have collision disabled and zero mass; primitive contact shapes,
explicit inertias, friction, damping and torque limits define the physics.
Static outbound end idlers are visual details.

Procedural rubber grain, grooves, chevrons and a splice scroll with each
blue and green prescribed-speed belt sections. The curved belt visuals remain
static. Albedo detail adds no collision relief,
normal/displacement map or belt deformation. Rubber is nonmetallic with
roughness 0.82; visible cardboard uses roughness 0.84. Powdercoat remains
distinct from bare metal, with authored metallic/roughness values independent
of contact friction.

The default reflection environment is Poly Haven's **Empty Warehouse 01**
2K HDRI (CC0, Sergej Majboroda), bundled locally. Source, license and checksum
are recorded in the [texture notes](<textures/README.md>). The runtime prefilters
`envhdr` with explicit `envmapintensity=1400`, a scene-specific setting rather
than a Blender world-strength conversion. A warm shadow-casting directional key,
a cooler shadowless fill and modest headlight ambient light illuminate the scene.
Directional shadow maps use 4096 resolution, with SSAO and ACES tone mapping.
These authored lighting choices are not calibrated laboratory illumination.

## Supplied assets and regression tests

The supplied [closed_loop.xml](<closed_loop.xml>) defines the scene, materials
and references to the committed GLB meshes. These Blender-authored meshes
preserve the original coordinates and per-corner normals, without face reduction
or meshopt compression. The GLB files contain geometry without embedded materials;
MJCF assigns the materials. Meshes are stored with Git LFS; the warehouse HDRI
remains a separately sourced asset.

Run the asset and loop regression tests from the repository root without Blender
or a compatible MotrixSim runtime:

```bash
uv run python -m unittest discover -s tests -p 'test_conveyor*.py'
```

These tests check the supplied scene, assets and runtime source contracts. The physics acceptance
command above separately verifies simulated transport and drive effects.

## Runtime compatibility and source layout

The self-contained runtime entry point is `examples/physics/conveyor.py`,
including the camera/HUD, procedural texture, capability check and asset paths.
The scene and ready-to-use GLB/texture assets are supplied in this directory.
Physics acceptance lives in `tests/conveyor_acceptance.py`; source and asset
regression tests live under `tests/test_conveyor*.py`.
