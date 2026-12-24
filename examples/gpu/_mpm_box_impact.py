# Copyright (C) 2020-2026 Motphys Technology Co., Ltd. All Rights Reserved.
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
# http://www.apache.org/licenses/LICENSE-2.0

"""Shared geometry, diagnostics and viewer for the elastomer and plasticine impact examples."""

import argparse
import json

import numpy as np

from motrixsim import msd
from motrixsim.gpu.data import SceneData
from motrixsim.gpu.mpm.constitutive import MPM_STATUS_FAILURE_MASK
from motrixsim.gpu.mpm.types import MPM_CONTACT_STATUS_FAILURE_MASK
from motrixsim.gpu.simulator.sim_model import SceneModel

if __package__:
    from ._mpm_points import add_material_points
    from .mpm_scene import load_mpm_world
    from .mpm_surface import MpmSurfaceMesh
else:
    from _mpm_points import add_material_points
    from mpm_scene import load_mpm_world
    from mpm_surface import MpmSurfaceMesh

TIMESTEP = 0.001
SPACING = 0.005
PARTICLE_COUNTS_XYZ = (16, 32, 16)
ORIGINAL_BOTTOM_Z = 0.25
LOOP_STEPS = 2000


def build_box_impact(name, constitutive, *, friction, sparse, mesh=None):
    center_x = -0.20
    speed_x = 1.6
    center = np.array((center_x, 0.0, 0.29), dtype=np.float32)
    axes = [(np.arange(n, dtype=np.float32) + 0.5 - n / 2) * SPACING for n in PARTICLE_COUNTS_XYZ]
    points = center + np.stack(np.meshgrid(*axes, indexing="ij"), axis=-1).reshape(-1, 3)

    original_half_width = 0.08
    # Scale the original mid-height obstacle while keeping its base on the floor.
    flight_time = -(center_x + original_half_width) / speed_x
    box_height = 0.6 * (ORIGINAL_BOTTOM_Z + original_half_width - 0.5 * 9.81 * flight_time**2)
    surface = np.any((points == points.min(axis=0)) | (points == points.max(axis=0)), axis=1)
    xml = f"""
    <mujoco><option timestep="{TIMESTEP}" gravity="0 0 -9.81"/>
      <worldbody>
        <geom name="floor" type="plane" size="1 1 0.02" friction="{friction} 0 0" rgba="0.24 0.29 0.35 1"/>
        <geom name="obstacle" type="box" pos="0.06 0 {box_height / 2}"
              size="0.06 0.07 {box_height / 2}" friction="{friction} 0 0" rgba="0.88 0.42 0.12 1"/>
      </worldbody>
    </mujoco>"""
    world = load_mpm_world(xml, mesh=mesh)
    world.mpm_options = msd.MpmBuildOptions(
        msd.MpmSimulationDomain((-1.0, -0.4, -0.1), (1.0, 0.4, 0.54)),
        spacing=0.02,
        max_substep_dt=0.00015,
        grid_backend=msd.MpmGridBackend.Sparse if sparse else msd.MpmGridBackend.Dense,
    )
    add_material_points(
        world,
        name,
        points,
        constitutive=constitutive,
        density=300.0,
        volume=SPACING**3,
        friction=friction,
        priority=2,
        velocity=msd.DeformableInitialVelocity.uniform([speed_x, 0.0, 0.0]),
    )
    return SceneModel.from_world(world), surface


def grid_stats(mpm):
    # Read the compiled grid dimensions and current pool allocation for the run report.
    group = mpm.model.execution_groups[0]
    config = mpm.model.grid_configs[group.grid_config_index]
    capacity = group.sparse_block_capacity
    allocated = group.grid_nodes.count
    stats = {
        "grid_backend": "dense" if capacity is None else "sparse",
        "grid_dimensions": config.node_dimensions,
        "logical_nodes": config.node_count,
        "allocated_nodes": allocated,
        "allocated_node_percent": round(100 * allocated / config.node_count, 2),
        "grid_mass_momentum_bytes": mpm.grid_mass.capacity + mpm.grid_momentum.capacity,
        "grid_auxiliary_bytes": mpm.grid_auxiliary_bytes,
        "p2g_shadow_bytes": 0 if mpm.p2g_shadow is None else mpm.p2g_shadow.capacity,
    }
    valid_nodes = allocated
    if capacity is not None:
        active = int(mpm.active_grid_block_counts.numpy()[0, 0])
        stats.update(sparse_active_blocks=active, sparse_block_capacity=capacity)
        # Inactive pool slots can still contain mass from a previous substep.
        valid_nodes = active * (allocated // capacity)
    mass = mpm.grid_mass.numpy()[0, :valid_nodes]
    stats["nodes_with_mass"] = int(np.count_nonzero(mass > 0))
    return stats


def _memory_size(size):
    if size >= 1024**2:
        return f"{size / 1024**2:.2f} MiB"
    if size >= 1024:
        return f"{size / 1024:.1f} KiB"
    return f"{size} B"


def print_impact_report(name, stats, *, as_json=False):
    # Render the same runtime measurements as text or JSON.
    if as_json:
        print(json.dumps(stats), flush=True)
        return

    heading = f"{name.title()} box impact | {stats['grid_backend']} grid | step {stats['steps']:,}"
    if "time_s" in stats:
        heading += f" ({stats['time_s']:.3f} s)"
    dimensions = " × ".join(map(str, stats["grid_dimensions"]))
    lines = [
        heading,
        f"  Grid size         {dimensions} ({stats['logical_nodes']:,} logical nodes)",
        f"  Node storage      {stats['allocated_nodes']:,} allocated ({stats['allocated_node_percent']:g}% of grid), "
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
        if "volume_ratio_range" in stats:
            low, high = stats["volume_ratio_range"]
            lines.append(f"  Volume ratio      {low:.4f} to {high:.4f} (current / initial)")
        if "mean_plastic_deviatoric_log_strain_norm" in stats:
            strain = stats["mean_plastic_deviatoric_log_strain_norm"]
            lines.append(f"  Mean deviatoric plastic log-strain norm  {strain:.4f}")
    print("\n".join(lines), flush=True)


def report(data, steps, name):
    mpm = data.low.domains["mpm"]
    positions = data.low.domains["particle"].position.numpy()[0]
    if name == "elastomer":
        gradient = mpm.deformation_gradient.numpy()[0]
    else:
        # Plasticine stores the inverse plastic deformation gradient.
        gradient = mpm.material_states[0].history.numpy()[0]
    determinant = np.linalg.det(gradient)
    if (
        not np.isfinite(positions).all()
        or not np.isfinite(determinant).all()
        or np.any(determinant <= 0)
        or np.any(mpm.status.numpy() & MPM_STATUS_FAILURE_MASK)
        or np.any(mpm.contact_status.numpy() & MPM_CONTACT_STATUS_FAILURE_MASK)
        or np.any(mpm.out_of_grid_status.numpy())
    ):
        raise RuntimeError(f"Invalid {name} state at step {steps}")
    stats = {
        "steps": steps,
        "time_s": steps * TIMESTEP,
        "particle_z_range_m": [float(positions[:, 2].min()), float(positions[:, 2].max())],
    }
    if name == "elastomer":
        stats["volume_ratio_range"] = [float(determinant.min()), float(determinant.max())]
    else:
        # Inverting the plastic deformation preserves the norm of deviatoric log strain.
        log_stretch = np.log(np.linalg.svd(gradient, compute_uv=False))
        deviator = log_stretch - log_stretch.mean(axis=1, keepdims=True)
        stats["mean_plastic_deviatoric_log_strain_norm"] = float(np.linalg.norm(deviator, axis=1).mean())
    return stats


def run_impact(name, build_impact_scene, description):
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument("--sparse", action="store_true", help="Use a block-sparse MPM grid (default: dense)")
    parser.add_argument("--json", action="store_true", help="Print the simulation report as JSON")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--steps", type=int, default=LOOP_STEPS, help="Number of steps in headless mode")
    args = parser.parse_args()
    if args.steps < 1:
        parser.error("--steps must be positive")

    colors = {"elastomer": (0.08, 0.68, 0.83), "plasticine": (0.94, 0.27, 0.42)}
    mesh = None if args.headless else MpmSurfaceMesh([PARTICLE_COUNTS_XYZ], colors=[colors[name]])
    model, surface = build_impact_scene(sparse=args.sparse, mesh=mesh)
    data = SceneData(model)
    if args.headless:
        for step in range(1, args.steps + 1):
            model.step(data)
            summary = report(data, step, name)
        summary.update(grid_stats(data.low.domains["mpm"]))
        print_impact_report(name, summary, as_json=args.json or name != "elastomer")
        return

    from motrixsim.gpu.render import RenderApp

    renderer = RenderApp()
    renderer.launch(model)
    renderer.system_camera.set_view(lookat=(0, 0, 0.18), distance=0.95, elevation=-17.0, azimuth=82.0)
    steps = 0

    def frame(_index, count):
        nonlocal steps
        for _ in range(count):
            if steps == LOOP_STEPS:
                data.reset(model)
                steps = 0
            model.step(data)
            steps += 1
        if _index == 0:
            print_impact_report(name, {"steps": steps, **grid_stats(data.low.domains["mpm"])}, as_json=args.json)
        mesh.update(data, surface)
        return data

    renderer.render_loop(frame)
