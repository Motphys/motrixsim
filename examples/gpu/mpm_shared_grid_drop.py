"""Drop eight PCA-partitioned material strips onto a flat floor.

The default 0.007 m grid and 0.0035 m particle spacing give exactly 8 particles
per cell, with a 30% finer grid to reduce the artificial contact gap. Partition
6,400 particles into eight 5 x 32 x 5 = 800-particle strips, each measuring
0.0175 x 0.112 x 0.0175 m (6.4:1 aspect ratio, 5 x 5 cross-section).
These defaults balance contact and surface detail with real-time GPU speed in
1,500-step RTX 5070 Ti benchmarks.

The floor margin clamps grid layer k=5 just above z=0; layers k=4..7 share one
4x4x4 sparse Z block (bz=1), keeping resting stencils off block boundaries.
Collision detection_margin=0.0 skips unnecessary detection-only floor contacts.

Run without arguments for the viewer, or with --headless --steps 1500.
Use --grid-spacing 0.01 to compare against the default 0.007 m background grid.
Use --mixed (or --constitutive mixed) to alternate elastic and plasticine strips.
Multiple bodies automatically use multi-field continuum contact on one shared grid.
Select --grid sparse (or --sparse) for block-sparse storage. The scalar_volume
and tensor_sls models currently require --grid dense.
Headless timing excludes one warmup step, reset, and report readbacks.
"""

import argparse
import json
from time import perf_counter

import numpy as np
import warp as wp

from motrixsim import msd
from motrixsim.gpu.build import _ExperimentalBuildInputs
from motrixsim.gpu.data import SceneData
from motrixsim.gpu.mpm import (
    COMPOSED_MATERIAL_MODEL_KEY,
    ScalarVolumetricRelaxation,
    TensorSLSBranch,
    mpm_constitutive_models,
)
from motrixsim.gpu.mpm.constitutive import MPM_STATUS_FAILURE_MASK
from motrixsim.gpu.mpm.types import MPM_CONTACT_STATUS_FAILURE_MASK
from motrixsim.gpu.simulator.sim_model import SceneModel
from motrixsim.gpu.unified_collision.config import CollisionConfig

if __package__:
    from ._mpm_points import add_material_points
else:
    from _mpm_points import add_material_points

TIMESTEP = 0.001
SPACING = 0.0035
DEFAULT_GRID_SPACING = 0.007
PARTICLE_COUNTS_XYZ = (20, 32, 10)
STRIP_COLUMNS = 4
STRIP_LAYERS = 2
STRIP_COUNT = STRIP_COLUMNS * STRIP_LAYERS
DROP_BOTTOM_Z = 0.08
STRIP_GAP_MID = 0.008  # About 1.15 default grid cells.
STRIP_GAP_Z = 0.0175  # 2.5 default grid cells, equal to one strip's height.
# Half the 0.0255 m column pitch places the upper strips over the lower seams.
UPPER_LAYER_OFFSET = 0.01275
HEIGHT_STAGGER = 0.0105  # 1.5 default grid cells.
FRICTION = 0.2
LOOP_STEPS = 1500

STRIP_COLORS = (
    (1.0, 0.25, 0.25),
    (1.0, 0.65, 0.1),
    (1.0, 0.95, 0.2),
    (0.3, 0.9, 0.25),
    (0.1, 0.9, 0.95),
    (0.25, 0.45, 1.0),
    (0.7, 0.35, 1.0),
    (1.0, 0.35, 0.75),
)
CONSTITUTIVE_MODELS = {
    "fixed_corotated": msd.ConstitutiveModel.fixed_corotated(3000.0, 0.4),
    "plasticine": msd.ConstitutiveModel.plasticine(8000.0, 0.35, yield_strain=0.07),
    "scalar_volume": msd.ConstitutiveModel.fixed_corotated(5000.0, 0.2),
    "tensor_sls": msd.ConstitutiveModel.fixed_corotated(5000.0, 0.2),
}
BRANCHES = {
    "scalar_volume": ScalarVolumetricRelaxation(relaxation_ratio=2.0, relaxation_time=0.01),
    "tensor_sls": TensorSLSBranch(
        shear_stiffness=2000.0, bulk_stiffness=3000.0, shear_relaxation_time=0.01, bulk_relaxation_time=0.01
    ),
}


MIXED_STRIP_MODELS = ("fixed_corotated", "plasticine") * (STRIP_COUNT // 2)


def simulation_domain(grid_spacing):
    """Keep floor-resting stencil layers k=4..7 inside sparse Z block bz=1."""
    z_clamp = min(0.002, 0.3 * grid_spacing)
    # The compiler pads by one cell, giving origin.z = z_clamp - 5 * grid_spacing.
    lower_z = z_clamp - 4.0 * grid_spacing
    return msd.MpmSimulationDomain((-0.40, -0.40, lower_z), (0.40, 0.40, 0.28))


def floor_contact_margin(grid_spacing):
    """Clamp k=5 at z_clamp while leaving k=6 free, even on finer custom grids."""
    z_clamp = min(0.002, 0.3 * grid_spacing)
    return z_clamp + min(0.0005, 0.25 * grid_spacing)


def build_drop_scene(
    *,
    grid_backend="dense",
    grid_spacing=DEFAULT_GRID_SPACING,
    constitutive="fixed_corotated",
):
    """Build eight bindings and return global surface particle indices per strip."""
    if constitutive == "mixed":
        strip_models = MIXED_STRIP_MODELS
    elif constitutive in CONSTITUTIVE_MODELS:
        strip_models = (constitutive,) * STRIP_COUNT
    else:
        raise ValueError(f"Unknown constitutive model: {constitutive}")
    floor_margin = floor_contact_margin(grid_spacing)

    axes = [(np.arange(n, dtype=np.float32) + 0.5 - n / 2) * SPACING for n in PARTICLE_COUNTS_XYZ]
    points = np.stack(np.meshgrid(*axes, indexing="ij"), axis=-1).reshape(-1, 3)
    centered = points.astype(np.float64) - points.mean(axis=0, dtype=np.float64)
    _, eigenvectors = np.linalg.eigh(centered.T @ centered / (len(points) - 1))
    principal_axes = eigenvectors[:, ::-1].copy()
    # Canonicalize all three eigenvector signs to keep strip/color order reproducible.
    for axis in principal_axes.T:
        if axis[np.argmax(np.abs(axis))] < 0:
            axis *= -1
    u_major, u_mid, u_minor = principal_axes.T
    projected = np.column_stack((centered @ u_major, centered @ u_mid, centered @ u_minor))
    # Keep all 32 particles along u_major; split the 20 x 10 cross-section into 4 columns and 2 layers.
    # Each strip has 5 x 32 x 5 = 800 points: 0.0175 x 0.112 x 0.0175 m including particle volumes.
    columns = np.split(np.argsort(projected[:, 1], kind="stable"), STRIP_COLUMNS)
    slices = [np.split(column[np.argsort(projected[column, 2], kind="stable")], STRIP_LAYERS) for column in columns]

    xml = f"""
    <mujoco><option timestep="{TIMESTEP}" gravity="0 0 -9.81"/>
      <worldbody>
        <geom name="floor" type="plane" size="1 1 0.02" margin="{floor_margin}"
              friction="{FRICTION} 0 0" rgba="0.24 0.29 0.35 1"/>
      </worldbody>
    </mujoco>"""
    world = msd.from_str(xml)
    world.mpm_options = msd.MpmBuildOptions(
        simulation_domain(grid_spacing),
        spacing=grid_spacing,
        max_substep_dt=0.00025,
        grid_backend={"dense": msd.MpmGridBackend.Dense, "sparse": msd.MpmGridBackend.Sparse}[grid_backend],
    )
    branches = {}
    surfaces = []
    particle_offset = 0
    # Particle centers sit half a spacing above the physical bottom of the formation.
    drop_lift = DROP_BOTTOM_Z + SPACING / 2 - points[:, 2].min()
    for index, strip_model in enumerate(strip_models):
        layer, column = divmod(index, STRIP_COLUMNS)
        selection = slices[column][layer]
        strip_points = points[selection].copy()
        local = projected[selection]
        surface = np.any(
            np.isclose(local, local.min(axis=0), rtol=0, atol=SPACING * 1e-4)
            | np.isclose(local, local.max(axis=0), rtol=0, atol=SPACING * 1e-4),
            axis=1,
        )
        mid_shift = (column - (STRIP_COLUMNS - 1) / 2) * STRIP_GAP_MID + (layer - 0.5) * UPPER_LAYER_OFFSET
        strip_points += (mid_shift * u_mid + layer * STRIP_GAP_Z * u_minor).astype(np.float32)
        strip_points[:, 2] += drop_lift + (column % 2) * HEIGHT_STAGGER
        name = f"strip_{index}"
        add_material_points(
            world,
            name,
            strip_points,
            density=300.0,
            volume=SPACING**3,
            constitutive=CONSTITUTIVE_MODELS[strip_model],
            friction=FRICTION,
            priority=2,
        )
        if strip_model in BRANCHES:
            branches[name] = BRANCHES[strip_model]
        # Authoring concatenates bindings in this order; cache indices for rendering.
        surfaces.append(particle_offset + np.flatnonzero(surface))
        particle_offset += len(selection)

    # Keep the floor's contact margin without a detection-only shell.
    inputs = _ExperimentalBuildInputs(collision=CollisionConfig(detection_margin=0.0), viscoelastic=branches)
    return SceneModel._from_cmodel_experimental(world.build(), inputs), tuple(surfaces)


def grid_stats(mpm):
    groups = mpm.model.execution_groups
    config = mpm.model.grid_configs[groups[0].grid_config_index]
    bodies = groups[0].multi_field_bodies
    if len({body.constitutive_model for body in bodies}) > 1:
        model_key = "mixed"
    else:
        model_key = next(
            key for key, model in mpm_constitutive_models.snapshot() if model is groups[0].constitutive_model
        )
        if model_key == COMPOSED_MATERIAL_MODEL_KEY:
            # Tensor SLS stores named strain components; the scalar branch stores floats.
            model_key = "tensor_sls" if mpm.material_states[0].history.numpy().dtype.names else "scalar_volume"
    logical = sum(mpm.model.grid_configs[group.grid_config_index].node_count for group in groups)
    allocated = sum(group.grid_nodes.count for group in groups)
    sparse = groups[0].sparse_block_capacity is not None
    stats = {
        "constitutive": model_key,
        "continuum_contact": "multi_field" if len(groups[0].multi_field_bodies) > 1 else "none",
        "binding_count": len(mpm.model.bindings),
        "particle_count": mpm.model.particle_count,
        "execution_group_count": len(groups),
        "grid_backend": "sparse" if sparse else "dense",
        "grid_spacing_m": config.spacing,
        "grid_dimensions": config.node_dimensions,
        "substeps_per_step": groups[0].fixed_substep_count,
        "logical_nodes": logical,
        "allocated_nodes": allocated,
        "allocated_node_percent": round(100 * allocated / logical, 2),
        "grid_mass_momentum_bytes": mpm.grid_mass.capacity + mpm.grid_momentum.capacity,
        "grid_auxiliary_bytes": mpm.grid_auxiliary_bytes,
        "p2g_shadow_bytes": 0 if mpm.p2g_shadow is None else mpm.p2g_shadow.capacity,
    }
    active_counts = mpm.active_grid_block_counts.numpy()[0] if sparse else None
    mass = mpm.grid_mass.numpy()[0]
    nodes_with_mass = 0
    for index, group in enumerate(groups):
        valid_nodes = group.grid_nodes.count
        if sparse:
            # Inactive pool slots can retain mass from an earlier substep.
            valid_nodes = int(active_counts[index]) * (valid_nodes // group.sparse_block_capacity)
        start = group.grid_nodes.start
        nodes_with_mass += int(np.count_nonzero(mass[start : start + valid_nodes] > 0))
    stats["nodes_with_mass"] = nodes_with_mass
    if sparse:
        stats.update(
            sparse_active_blocks=int(active_counts.sum()),
            sparse_block_capacity=sum(group.sparse_block_capacity for group in groups),
        )
    return stats


def _memory_size(size):
    if size >= 1024**2:
        return f"{size / 1024**2:.2f} MiB"
    if size >= 1024:
        return f"{size / 1024:.1f} KiB"
    return f"{size} B"


def print_drop_report(stats, *, as_json=False):
    if as_json:
        print(json.dumps(stats), flush=True)
        return

    heading = f"MPM strip drop | {stats['constitutive']} | {stats['grid_backend']} grid | step {stats['steps']:,}"
    if "time_s" in stats:
        heading += f" ({stats['time_s']:.3f} s)"
    dimensions = " × ".join(map(str, stats["grid_dimensions"]))
    group_label = "execution group" if stats["execution_group_count"] == 1 else "execution groups"
    grid_label = "grid" if stats["execution_group_count"] == 1 else "grids"
    lines = [
        heading,
        f"  Continuum contact {stats['continuum_contact']}, {stats['binding_count']} bindings in "
        f"{stats['execution_group_count']} {group_label}",
        f"  Particles         {stats['particle_count']:,} in {stats['binding_count']} strips",
        f"  Integration       {stats['substeps_per_step']} substeps per {TIMESTEP:g} s step",
        f"  Grid size         {dimensions} per group at {stats['grid_spacing_m']:g} m spacing "
        f"({stats['logical_nodes']:,} total logical nodes)",
        f"  Node storage      {stats['allocated_nodes']:,} allocated "
        f"({stats['allocated_node_percent']:g}% of {grid_label}), "
        f"{stats['nodes_with_mass']:,} with mass",
    ]
    if "sparse_active_blocks" in stats:
        lines.append(
            f"  Sparse block pool {stats['sparse_active_blocks']:,} active out of "
            f"{stats['sparse_block_capacity']:,} reserved"
        )
    lines.append(
        f"  Grid memory       {_memory_size(stats['grid_mass_momentum_bytes'])} for mass and momentum, "
        f"{_memory_size(stats['grid_auxiliary_bytes'])} for auxiliary arrays, "
        f"{_memory_size(stats['p2g_shadow_bytes'])} for the P2G buffer"
    )
    if "particle_z_range_m" in stats:
        low, high = stats["particle_z_range_m"]
        lines.append(f"  Particle height   {low:.4f} to {high:.4f} m")
        low, high = stats["volume_ratio_range"]
        lines.append(f"  Volume ratio      {low:.4f} to {high:.4f} (current / initial)")
    if "wall_time_s" in stats:
        lines.append(
            f"  Runtime           {stats['wall_time_s']:.3f} s wall, {stats['mean_step_ms']:.3f} ms/step, "
            f"{stats['realtime_factor']:.2f}x real time (warmup/reset/report excluded)"
        )
    print("\n".join(lines), flush=True)


def report(data, steps, *, domain):
    mpm = data.low.domains["mpm"]
    positions = data.low.domains["particle"].position.numpy()[0]
    deformation = mpm.deformation_gradient.numpy()[0]
    volume_ratio = np.linalg.det(deformation)
    failures = {
        "status_failures": int(np.count_nonzero(mpm.status.numpy() & MPM_STATUS_FAILURE_MASK)),
        "contact_failures": int(np.count_nonzero(mpm.contact_status.numpy() & MPM_CONTACT_STATUS_FAILURE_MASK)),
        "out_of_grid_errors": int(np.count_nonzero(mpm.out_of_grid_status.numpy())),
        "out_of_domain_particles": int(
            np.count_nonzero(np.any((positions < domain.lower_bound) | (positions > domain.upper_bound), axis=1))
        ),
    }
    if (
        not all(np.isfinite(values).all() for values in (positions, deformation, volume_ratio))
        or np.any(volume_ratio <= 0)
        or any(failures.values())
    ):
        raise RuntimeError(f"Invalid strip drop state at step {steps}: {failures}")
    for index, state in enumerate(mpm.material_states):
        if state is None:
            continue
        history = state.history.numpy()[0]
        fields = (history,) if history.dtype.names is None else (history[name] for name in history.dtype.names)
        if not all(np.isfinite(values).all() for values in fields):
            raise RuntimeError(f"Nonfinite material history in group {index} at step {steps}")
        if history.shape[-2:] == (3, 3):
            # Plasticine stores the inverse plastic deformation gradient.
            inverse_plastic_volume = np.linalg.det(history)
            if not np.isfinite(inverse_plastic_volume).all() or np.any(inverse_plastic_volume <= 0):
                raise RuntimeError(f"Invalid plastic history in group {index} at step {steps}")
    return {
        "steps": steps,
        "time_s": steps * TIMESTEP,
        "particle_bounds_m": [positions.min(axis=0).tolist(), positions.max(axis=0).tolist()],
        "particle_z_range_m": [float(positions[:, 2].min()), float(positions[:, 2].max())],
        "volume_ratio_range": [float(volume_ratio.min()), float(volume_ratio.max())],
        **failures,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--grid", choices=("dense", "sparse"), default=None, help="MPM grid storage (default: dense)")
    parser.add_argument("--sparse", action="store_true", help="Convenience alias for --grid sparse")
    parser.add_argument(
        "--grid-spacing",
        type=float,
        default=DEFAULT_GRID_SPACING,
        help="Positive MPM background grid spacing in meters (default: %(default)s)",
    )
    parser.add_argument("--constitutive", choices=(*CONSTITUTIVE_MODELS, "mixed"), default=None)
    parser.add_argument(
        "--mixed",
        action="store_true",
        help="Alias for --constitutive mixed (4 elastic and 4 plasticine strips)",
    )
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--steps", type=int, default=LOOP_STEPS, help="Number of steps in headless mode")
    parser.add_argument("--json", action="store_true", help="Print the simulation report as JSON")
    args = parser.parse_args()
    if args.steps < 1:
        parser.error("--steps must be positive")
    if not np.isfinite(args.grid_spacing) or args.grid_spacing <= 0:
        parser.error("--grid-spacing must be a finite positive float")
    if args.sparse and args.grid == "dense":
        parser.error("--grid dense conflicts with --sparse; use --grid sparse or omit --sparse")
    if args.mixed and args.constitutive not in (None, "mixed"):
        parser.error("--mixed conflicts with --constitutive; use --mixed or --constitutive mixed")
    constitutive = "mixed" if args.mixed else (args.constitutive or "fixed_corotated")
    grid_backend = "sparse" if args.sparse else (args.grid or "dense")
    if grid_backend == "sparse" and constitutive in ("scalar_volume", "tensor_sls"):
        parser.error("scalar_volume and tensor_sls currently require --grid dense")

    model, surface_indices = build_drop_scene(
        grid_backend=grid_backend,
        grid_spacing=args.grid_spacing,
        constitutive=constitutive,
    )
    data = SceneData(model)
    if args.headless:
        # Compile/capture and warm up once, then reset so --steps is the measured trajectory.
        model.step(data)
        wp.synchronize()
        data.reset(model)
        wp.synchronize()
        started = perf_counter()
        for _ in range(args.steps):
            model.step(data)
        wp.synchronize()
        wall_time = perf_counter() - started
        # Only read back after timing; per-step reports would serialize CUDA Graph replay.
        summary = report(data, args.steps, domain=simulation_domain(args.grid_spacing))
        summary.update(grid_stats(data.low.domains["mpm"]))
        summary.update(
            wall_time_s=wall_time,
            realtime_factor=args.steps * TIMESTEP / wall_time,
            mean_step_ms=1000 * wall_time / args.steps,
        )
        print_drop_report(summary, as_json=args.json)
        return

    from motrixsim.gpu.render import Color, RenderApp

    renderer = RenderApp()
    renderer.launch(model)
    renderer.system_camera.set_view(lookat=(0, 0, 0.06), distance=0.40, elevation=-24.0, azimuth=40.0)
    colors = tuple(Color.rgb(*rgb) for rgb in STRIP_COLORS)
    # RenderGizmos has no batched sphere API; cache the bound method for all strips.
    draw_sphere = renderer.gizmos.draw_sphere
    sphere_radius = 0.60 * SPACING
    steps = 0

    def frame(index, count):
        nonlocal steps
        for _ in range(count):
            if steps == LOOP_STEPS:
                data.reset(model)
                steps = 0
            model.step(data)
            steps += 1
        if index == 0:
            print_drop_report({"steps": steps, **grid_stats(data.low.domains["mpm"])}, as_json=args.json)
        positions = data.low.domains["particle"].position.numpy()[0]
        for indices, color in zip(surface_indices, colors, strict=True):
            for position in positions[indices]:
                draw_sphere(sphere_radius, position, color=color)
        return data

    renderer.render_loop(frame)


if __name__ == "__main__":
    main()
