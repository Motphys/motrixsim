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

"""Launch a free rigid sphere along +X into an upright, floor-supported MPM wall.

Compare Fixed-Corotated and Stable Neo-Hookean elasticity with identical loading.
The wall starts unstressed and has open space behind it. Elastomer bends and
bulges on impact, while plasticine retains shear strain.
"""

from __future__ import annotations

import argparse
import json
import sys
from contextlib import redirect_stdout
from dataclasses import dataclass, field
from math import isfinite
from time import perf_counter
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    import numpy as np

    from motrixsim.gpu.data import SceneData
    from motrixsim.gpu.simulator.sim_model import SceneModel


# User-tunable impact parameters, also exposed through the CLI.
DEFAULT_SPHERE_MASS = 0.75  # kg
DEFAULT_SPHERE_SPEED = 3.5  # m/s along +X
SPHERE_RADIUS = 0.09  # m
SPHERE_INITIAL_POS = (-0.31, 0.0, 0.24)  # m; contact after about 0.055 s

# A 2 ms rigid exchange interval gives two plasticine substeps and one elastomer substep.
TIMESTEP = 0.002
LOOP_STEPS = 1100
PARTICLE_SPACING = 0.0125
# Four layers through X; 3,136 particles and 1,784 surface vertices.
PARTICLE_COUNTS_XYZ = (4, 28, 28)
GRID_SPACING = 0.025
# Offset the grid so its first node above z=0 lies at z=0.004 m. The floor
# contact skin supports that node and keeps interpolated particles above z=0.
DOMAIN_LOWER = (-0.8, -1.0, -0.096)
# Plasticine can carry fragments several metres along +X over the full loop.
DOMAIN_UPPER = (6.4, 1.0, 1.2)
SPARSE_BLOCK_CAPACITY = 320  # ample room for fragmentation and impact overrides
FLOOR_CONTACT_MARGIN = 0.005  # m; MPM grid contact envelope
SPHERE_FLOOR_MARGIN = 0.007  # m; keep the rigid sphere above the supported grid layer
# Physical presets shared by both elastic models; moduli are in Pa and density in kg/m^3.
MATERIAL_PRESETS = {
    "elastomer": {
        "youngs_modulus": 3000.0,
        "poisson_ratio": 0.45,
        "density": 1000.0,
        "friction": 0.2,
    },
    "plasticine": {
        "youngs_modulus": 8000.0,
        "poisson_ratio": 0.35,
        "density": 300.0,
        "friction": 0.2,
        "yield_strain": 0.1,
    },
}
COLORS = {
    "elastomer": ((0.12, 0.65, 0.95), (0.22, 0.88, 0.57)),
    "plasticine": ((0.87, 0.36, 0.22), (0.72, 0.35, 0.82)),
}


def material_preset(material, elasticity):
    from motrixsim import msd

    preset = MATERIAL_PRESETS[material]
    parameters = {key: value for key, value in preset.items() if key not in ("density", "friction")}
    elastic = msd.ElasticModel.FixedCorotated if elasticity == "corotated" else msd.ElasticModel.StableNeoHookean
    if material == "plasticine":
        return msd.ConstitutiveModel.plasticine(**parameters, elastic_model=elastic)
    if elasticity == "corotated":
        return msd.ConstitutiveModel.fixed_corotated(**parameters)
    return msd.ConstitutiveModel.stable_neo_hookean(**parameters)


def build_impact_scene(
    material="elastomer",
    elasticity="corotated",
    grid_backend="sparse",
    *,
    sphere_mass=DEFAULT_SPHERE_MASS,
    sphere_speed=DEFAULT_SPHERE_SPEED,
    mesh=None,
):
    import numpy as np

    # Runtime imports initialize Warp; defer them until main's JSON redirection is active.
    if __package__:
        from ._mpm_points import add_material_points
        from .mpm_scene import load_mpm_world
    else:
        from _mpm_points import add_material_points
        from mpm_scene import load_mpm_world
    from motrixsim import msd
    from motrixsim.gpu.data import SceneData
    from motrixsim.gpu.simulator.sim_model import SceneModel

    constitutive = material_preset(material, elasticity)
    friction = MATERIAL_PRESETS[material]["friction"]
    density = MATERIAL_PRESETS[material]["density"]
    axes = [(np.arange(n, dtype=np.float32) + 0.5) * PARTICLE_SPACING for n in PARTICLE_COUNTS_XYZ]
    axes[0] -= PARTICLE_COUNTS_XYZ[0] * PARTICLE_SPACING / 2
    axes[1] -= PARTICLE_COUNTS_XYZ[1] * PARTICLE_SPACING / 2
    points = np.stack(np.meshgrid(*axes, indexing="ij"), axis=-1).reshape(-1, 3)
    xml = f"""
    <mujoco><option timestep="{TIMESTEP}" gravity="0 0 -9.81"/>
      <worldbody>
        <geom name="floor" type="plane" size="1 1 0.02" margin="{FLOOR_CONTACT_MARGIN}" friction="{friction} 0 0"
              rgba="0.24 0.29 0.35 1"/>
        <body name="sphere" pos="{" ".join(map(str, SPHERE_INITIAL_POS))}"><freejoint/>
          <geom name="sphere_surface" type="sphere" size="{SPHERE_RADIUS}" mass="{sphere_mass}"
                friction="{friction} 0 0" rgba="0.98 0.72 0.12 1"/>
        </body>
      </worldbody>
      <contact>
        <pair geom1="floor" geom2="sphere_surface" margin="{SPHERE_FLOOR_MARGIN}"
              solref="0.002 1" solimp="0.99 0.99 0.001 0.5 2" friction="{friction} {friction} 0 0 0"/>
      </contact>
    </mujoco>"""
    world = load_mpm_world(xml, mesh=mesh)
    # CFL selects material substeps. Exchange the net impulse once per scene step.
    world.simulate_option.coupling_method = msd.CouplingMethod.Multirate
    world.mpm_options = msd.MpmBuildOptions(
        msd.MpmSimulationDomain(DOMAIN_LOWER, DOMAIN_UPPER),
        GRID_SPACING,
        grid_backend={"sparse": msd.MpmGridBackend.Sparse, "dense": msd.MpmGridBackend.Dense}[grid_backend],
        sparse_block_capacity=SPARSE_BLOCK_CAPACITY if grid_backend == "sparse" else None,
    )
    add_material_points(
        world,
        "wall",
        points,
        constitutive=constitutive,
        density=density,
        volume=PARTICLE_SPACING**3,
        friction=friction,
        priority=2,
    )
    model = SceneModel.from_world(world)
    parameters = constitutive.value
    if "elastic_model" in parameters:
        parameters["elastic_model"] = "fixed_corotated" if elasticity == "corotated" else "stable_neo_hookean"
    surface = np.any((points == points.min(axis=0)) | (points == points.max(axis=0)), axis=1)
    # Track the same front-face material patch even after bending or fragmentation.
    center_surface = (points[:, 0] == points[:, 0].min()) & (
        np.linalg.norm(points[:, 1:] - (0.0, PARTICLE_COUNTS_XYZ[2] * PARTICLE_SPACING / 2), axis=1) < 0.04
    )
    metadata = {
        "material": material,
        "elasticity": elasticity,
        "material_parameters": {"density": density, "friction": friction, **parameters},
        "coupler": "multirate",
        "particle_count": len(points),
        "surface_vertex_count": int(np.count_nonzero(surface)),
        "wall_size_m": [n * PARTICLE_SPACING for n in PARTICLE_COUNTS_XYZ],
        "particle_spacing_m": PARTICLE_SPACING,
        "grid_spacing_m": GRID_SPACING,
        "domain_lower_m": list(DOMAIN_LOWER),
        "domain_upper_m": list(DOMAIN_UPPER),
        "floor_contact_margin_m": FLOOR_CONTACT_MARGIN,
        "sphere_floor_margin_m": SPHERE_FLOOR_MARGIN,
        "sphere_radius_m": SPHERE_RADIUS,
        "sphere_diameter_m": 2.0 * SPHERE_RADIUS,
        "sphere_mass_kg": sphere_mass,
        "sphere_initial_pos_m": list(SPHERE_INITIAL_POS),
        "sphere_initial_speed_mps": sphere_speed,
        "timestep": TIMESTEP,
        "substep_dt": model.low.mpm.execution_groups[0].substep_dt,
        "fixed_substep_count": model.low.mpm.execution_groups[0].fixed_substep_count,
    }
    demo = Demo(model, SceneData(model), surface, center_surface, float(points[center_surface, 0].mean()), metadata)
    demo.reset()
    return demo


def grid_stats(mpm):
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
        "sparse_active_blocks": None,
        "sparse_block_capacity": capacity,
    }
    if capacity is not None:
        stats.update(
            sparse_active_blocks=int(mpm.active_grid_block_counts.numpy()[0, 0]),
            sparse_block_capacity=capacity,
        )
    return stats


@dataclass
class Demo:
    model: SceneModel
    data: SceneData
    surface: np.ndarray
    center_surface: np.ndarray
    rest_center_x: float
    metadata: dict
    steps: int = 0
    min_sphere_vx: float = DEFAULT_SPHERE_SPEED
    max_sphere_x: float = SPHERE_INITIAL_POS[0]
    max_lateral_span_yz_m: float = 0.0
    max_center_deflection_x_m: float = 0.0
    min_particle_z_m: float = PARTICLE_SPACING / 2
    min_sphere_floor_clearance_m: float = SPHERE_INITIAL_POS[2] - SPHERE_RADIUS
    trajectory_volume_ratio_range: list = field(default_factory=lambda: [1.0, 1.0])
    measurement_samples: int = 0
    peak_sparse_active_blocks: int = 0
    latest: dict = field(default_factory=dict)

    def step(self, measure=True):
        self.model.step(self.data)
        self.steps += 1
        if measure:
            self.measure()

    def measure(self, positions=None):
        """Sample diagnostics; headless calls every macro step to catch all failures."""
        import numpy as np

        from motrixsim.gpu.mpm.constitutive import MPM_STATUS_FAILURE_MASK
        from motrixsim.gpu.mpm.types import MPM_CONTACT_STATUS_FAILURE_MASK

        particle = self.data.low.domains["particle"]
        mpm = self.data.low.domains["mpm"]
        rigid = self.data.low.domains["forward"].dof_kinematics
        if positions is None:
            positions = particle.position.numpy()[0]
        velocities = particle.velocity.numpy()[0]
        rigid_positions = rigid.pos.numpy()[0]
        rigid_velocities = rigid.vel.numpy()[0]
        deformation = mpm.deformation_gradient.numpy()[0]
        volume_ratio = np.linalg.det(deformation)
        state = mpm.material_states[0]
        history = None if state is None else state.history
        arrays = [positions, velocities, rigid_positions, rigid_velocities, deformation, mpm.affine_c.numpy()]
        if history is not None:
            inverse_plastic = history.numpy()
            arrays.extend((inverse_plastic, np.linalg.det(inverse_plastic)))
            if np.any(arrays[-1] <= 0):
                raise RuntimeError(f"Invalid plastic history at step {self.steps}")
        failures = {
            "status_failures": int(np.count_nonzero(mpm.status.numpy() & MPM_STATUS_FAILURE_MASK)),
            "contact_failures": int(np.count_nonzero(mpm.contact_status.numpy() & MPM_CONTACT_STATUS_FAILURE_MASK)),
            "out_of_grid_errors": int(np.count_nonzero(mpm.out_of_grid_status.numpy())),
            "coupling_failures": int(np.count_nonzero(self.data.low.domains["coupler"].status.numpy())),
        }
        finite = all(np.isfinite(array).all() for array in arrays) and np.isfinite(volume_ratio).all()
        if not finite or np.any(volume_ratio <= 0) or any(failures.values()):
            raise RuntimeError(f"Invalid state at step {self.steps}: finite={finite}, {failures}")
        if positions[:, 2].min() < 0 or rigid_positions[2] < SPHERE_RADIUS:
            raise RuntimeError(f"Floor penetration at step {self.steps}")
        speed = float(rigid_velocities[0])
        self.min_sphere_vx = min(self.min_sphere_vx, speed)
        self.max_sphere_x = max(self.max_sphere_x, float(rigid_positions[0]))
        self.max_lateral_span_yz_m = max(self.max_lateral_span_yz_m, float(np.ptp(positions[:, 1:], axis=0).max()))
        deflection = float(positions[self.center_surface, 0].mean()) - self.rest_center_x
        self.max_center_deflection_x_m = max(self.max_center_deflection_x_m, deflection)
        self.min_particle_z_m = min(self.min_particle_z_m, float(positions[:, 2].min()))
        self.min_sphere_floor_clearance_m = min(
            self.min_sphere_floor_clearance_m, float(rigid_positions[2]) - SPHERE_RADIUS
        )
        self.trajectory_volume_ratio_range[0] = min(self.trajectory_volume_ratio_range[0], float(volume_ratio.min()))
        self.trajectory_volume_ratio_range[1] = max(self.trajectory_volume_ratio_range[1], float(volume_ratio.max()))
        if mpm.model.execution_groups[0].sparse_block_capacity is not None:
            self.peak_sparse_active_blocks = max(
                self.peak_sparse_active_blocks, int(mpm.active_grid_block_counts.numpy()[0, 0])
            )
        self.measurement_samples += 1
        self.latest = {
            "measurement_samples": self.measurement_samples,
            "steps": self.steps,
            "time_s": self.steps * TIMESTEP,
            "finite": bool(finite),
            **failures,
            "min_sphere_vx": self.min_sphere_vx,
            "final_sphere_vx": speed,
            "max_sphere_x": self.max_sphere_x,
            "final_sphere_pos_m": rigid_positions[:3].tolist(),
            "min_sphere_floor_clearance_m": self.min_sphere_floor_clearance_m,
            "min_particle_z_m": self.min_particle_z_m,
            "center_deflection_x_m": deflection,
            "max_center_deflection_x_m": self.max_center_deflection_x_m,
            "max_lateral_span_yz_m": self.max_lateral_span_yz_m,
            "trajectory_volume_ratio_range": self.trajectory_volume_ratio_range.copy(),
            "particle_x_range_m": [float(positions[:, 0].min()), float(positions[:, 0].max())],
            # det(F) is total volume change, including plastic deformation.
            "volume_ratio_range": [float(volume_ratio.min()), float(volume_ratio.max())],
            "particle_z_range_m": [float(positions[:, 2].min()), float(positions[:, 2].max())],
        }

    def report(self):
        import numpy as np

        mpm = self.data.low.domains["mpm"]
        stats = {**self.metadata, **grid_stats(mpm), **self.latest}
        stats["peak_sparse_active_blocks"] = (
            self.peak_sparse_active_blocks if stats["grid_backend"] == "sparse" else None
        )
        state = mpm.material_states[0]
        if state is not None and self.steps:
            # Retained plastic history distinguishes a lasting crater from elastic compression.
            inverse_plastic = state.history.numpy()[0]
            plastic_j = 1.0 / np.linalg.det(inverse_plastic)
            log_stretch = np.log(np.linalg.svd(inverse_plastic, compute_uv=False))
            deviator = log_stretch - log_stretch.mean(axis=1, keepdims=True)
            stats["plastic_volume_ratio_range"] = [float(plastic_j.min()), float(plastic_j.max())]
            stats["max_plastic_deviatoric_log_strain_norm"] = float(np.linalg.norm(deviator, axis=1).max())
        return stats

    def reset(self):
        import numpy as np

        self.data.reset(self.model)
        # Freejoint DOFs are [vx, vy, vz, wx, wy, wz], not spatial-vector order.
        launch = np.array([[self.metadata["sphere_initial_speed_mps"], 0, 0, 0, 0, 0]], dtype=np.float32)
        self.data.set_dof_vel(launch)
        np.testing.assert_array_equal(self.data.low.domains["forward"].dof_kinematics.vel.numpy(), launch)
        self.steps = 0
        self.min_sphere_vx = self.metadata["sphere_initial_speed_mps"]
        self.max_sphere_x = SPHERE_INITIAL_POS[0]
        self.max_lateral_span_yz_m = (PARTICLE_COUNTS_XYZ[1] - 1) * PARTICLE_SPACING
        self.max_center_deflection_x_m = 0.0
        self.min_particle_z_m = PARTICLE_SPACING / 2
        self.min_sphere_floor_clearance_m = SPHERE_INITIAL_POS[2] - SPHERE_RADIUS
        self.trajectory_volume_ratio_range = [1.0, 1.0]
        self.peak_sparse_active_blocks = 0
        self.measurement_samples = 0
        self.latest = {}


def print_impact_report(stats):
    """Keep every JSON field visible in the human-readable report as well."""

    def format_value(value):
        if isinstance(value, float):
            return f"{value:.4f}"
        if isinstance(value, dict):
            return ", ".join(f"{key}={format_value(item)}" for key, item in value.items())
        if isinstance(value, (list, tuple)):
            return "[" + ", ".join(format_value(item) for item in value) + "]"
        return str(value)

    print(f"Sphere / upright wall | {stats['material']} | {stats['elasticity']} | {stats['grid_backend']}")
    for key, value in stats.items():
        # Small integration intervals need more precision than lengths and velocities.
        formatted = f"{value:.7g}" if key in ("timestep", "substep_dt") else format_value(value)
        print(f"  {key:42s} {formatted}")


def material_description(name, preset):
    labels = {"youngs_modulus": "E", "poisson_ratio": "nu"}
    units = {"youngs_modulus": " Pa", "density": " kg/m^3"}
    values = ", ".join(f"{labels.get(key, key)}={value:g}{units.get(key, '')}" for key, value in preset.items())
    return f"{name.capitalize()} ({values})"


def parse_args():
    parser = argparse.ArgumentParser(
        description=__doc__,
        epilog="Compare --elastomer --corotated with --elastomer --neo-hookean at the same --steps. "
        "Lengths are in metres; deflection follows the original front-center material patch. "
        "Headless validates every step, then replays without readbacks to time steady-state physics.",
    )
    for title, dest, choices, descriptions in (
        (
            "material skeleton",
            "material",
            tuple(MATERIAL_PRESETS),
            tuple(material_description(name, preset) for name, preset in MATERIAL_PRESETS.items()),
        ),
        (
            "grid backend",
            "grid_backend",
            ("sparse", "dense"),
            ("Block-sparse grid with a fixed pool", "Full logical grid allocation"),
        ),
        ("elastic model", "elasticity", ("corotated", "neo-hookean"), ("Fixed-Corotated", "Stable Neo-Hookean")),
    ):
        group = parser.add_argument_group(title).add_mutually_exclusive_group()
        for index, (choice, description) in enumerate(zip(choices, descriptions, strict=True)):
            group.add_argument(
                f"--{choice}",
                dest=dest,
                action="store_const",
                const=choice,
                help=description + (" (default)" if index == 0 else ""),
            )
        parser.set_defaults(**{dest: choices[0]})
    impact = parser.add_argument_group("impact parameters")
    impact.add_argument(
        "--sphere-mass",
        type=float,
        default=DEFAULT_SPHERE_MASS,
        help=f"Sphere mass in kg (default: {DEFAULT_SPHERE_MASS:g})",
    )
    impact.add_argument(
        "--sphere-speed",
        type=float,
        default=DEFAULT_SPHERE_SPEED,
        help=f"Initial horizontal velocity along +X in m/s (default: {DEFAULT_SPHERE_SPEED:g})",
    )
    execution = parser.add_argument_group("execution")
    execution.add_argument("--headless", action="store_true", help="Run without the viewer and emit a final report")
    execution.add_argument(
        "--steps",
        type=int,
        default=LOOP_STEPS,
        help=f"Positive headless step count (default: {LOOP_STEPS}, {LOOP_STEPS * TIMESTEP:g} s)",
    )
    execution.add_argument("--json", action="store_true", help="Emit one final JSON report; diagnostics go to stderr")
    args = parser.parse_args()
    if args.steps < 1:
        parser.error("--steps must be positive")
    if not isfinite(args.sphere_mass) or args.sphere_mass <= 0:
        parser.error("--sphere-mass must be a positive finite number")
    if not isfinite(args.sphere_speed) or args.sphere_speed <= 0:
        parser.error("--sphere-speed must be a positive finite number")
    return args


def run(args):
    color = COLORS[args.material][args.elasticity == "neo-hookean"]
    mesh = None
    if not args.headless:
        if __package__:
            from .mpm_surface import MpmSurfaceMesh
        else:
            from mpm_surface import MpmSurfaceMesh

        mesh = MpmSurfaceMesh([PARTICLE_COUNTS_XYZ], colors=[color])
    demo = build_impact_scene(
        args.material,
        args.elasticity,
        args.grid_backend,
        sphere_mass=args.sphere_mass,
        sphere_speed=args.sphere_speed,
        mesh=mesh,
    )
    print_impact_report(demo.report())
    if args.headless:
        import warp as wp

        for _ in range(args.steps):
            demo.step()
        stats = demo.report()
        # Replay the same trajectory with warmed kernels/graphs. Diagnostic readbacks
        # and CPU determinants are excluded, as in the viewer's physics loop.
        demo.reset()
        wp.synchronize()
        started = perf_counter()
        for _ in range(args.steps):
            demo.step(measure=False)
        wp.synchronize()
        elapsed = perf_counter() - started
        demo.measure()
        stats.update(steady_state_wall_time_s=elapsed, steady_state_realtime_factor=args.steps * TIMESTEP / elapsed)
        return stats

    from motrixsim.gpu.render import RenderApp

    renderer = RenderApp()
    renderer.launch(demo.model)
    renderer.system_camera.set_view(lookat=(0.12, 0, 0.16), distance=1.15, elevation=-20, azimuth=-55)

    def frame(_index, count):
        for _ in range(count):
            if demo.steps == LOOP_STEPS:
                demo.reset()
            demo.step(measure=False)
        mesh.update(demo.data, demo.surface)
        return demo.data

    renderer.render_loop(frame)
    demo.measure()
    return demo.report()


def main():
    args = parse_args()
    # Warp's initialization/compilation messages must not contaminate JSON stdout.
    with redirect_stdout(sys.stderr if args.json else sys.stdout):
        import warp as wp

        if args.json:
            wp.config.log_level = wp.LOG_WARNING
        stats = run(args)
    if args.json:
        print(json.dumps(stats, allow_nan=False), flush=True)
    else:
        print_impact_report(stats)


if __name__ == "__main__":
    main()
