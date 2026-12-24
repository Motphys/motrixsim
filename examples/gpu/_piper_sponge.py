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


"""Scene-owned sponge authoring and fixed-topology surface binding."""

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import warp as wp
from _mpm_points import add_material_points, coupling_method

from motrixsim import msd
from motrixsim.gpu.mpm.mesh_sampling import sample_closed_mesh
from motrixsim.gpu.mpm.surface.bind import bind_gpu, make_particle_buckets
from motrixsim.gpu.mpm.surface.skin import skin_kernel
from motrixsim.gpu.render import DeformableGeometryFrame, DeformableGeometryGroup

ASSETS = Path(__file__).resolve().parents[1] / "assets/piper_sponge"
CENTER = np.array([0.7586562845989492, -0.7816991173785983, 0.883], dtype=np.float32)
SIZE = np.array([0.10, 0.07, 0.02], dtype=np.float32)
MASS = 0.0037
FINGER_FRICTION = 1.1
_FINGER_RECOVERY = dict(recovery_time=0.04, max_speed=0.1, slop=0.00025, coupled_only=True)
FINGER_CONTACT_PROFILES = {
    "velocity": None,
    "baseline": msd.MpmContactRecovery(**_FINGER_RECOVERY, normal_frequency_hz=80.0),
    "phone-aligned": msd.MpmContactRecovery(
        recovery_time=0.002, max_speed=0.1, slop=0.00025, coupled_only=True, normal_frequency_hz=800.0
    ),
    "firm": msd.MpmContactRecovery(
        recovery_time=0.01, max_speed=0.4, slop=0.00025, coupled_only=True, normal_frequency_hz=800.0
    ),
}
FINGER_RESPONSES = {
    "velocity": None,
    "hard": msd.MpmContactRecovery(**_FINGER_RECOVERY),
    "compliant": FINGER_CONTACT_PROFILES["baseline"],
    "particle": FINGER_CONTACT_PROFILES["firm"],
}
COARSE_SPONGE_YAW = 0.06 - np.deg2rad(3.88)
BIND_K = 8
DEFAULT_COUPLER = "multirate"
SCENE_TIMESTEP = 0.002
YOUNG_MODULUS = 30_000.0
POISSON_RATIO = 0.1


# Both rendering modes share the scene buffers. Only one group is visible per frame.
_SPONGE_SURFACE = "sponge"
_SPONGE_MESH = "sponge_visual_mesh"
_PARTICLE_SURFACE = "particles"
_OCTAHEDRON_VERTICES = np.concatenate((np.eye(3), -np.eye(3))).astype(np.float32)
_OCTAHEDRON_FACES = np.array(
    [[0, 1, 2], [1, 3, 2], [3, 4, 2], [4, 0, 2], [1, 0, 5], [3, 1, 5], [4, 3, 5], [0, 4, 5]], dtype=np.uint32
)


def _rest_vertices(vertices, yaw, size, center):
    """Apply the same measured dimensions and pose to the physical and visual meshes."""
    size = np.asarray(size, dtype=np.float32)
    if size.shape != (3,) or not np.isfinite(size).all() or np.any(size <= 0):
        raise ValueError("sponge dimensions must contain three positive finite lengths")
    lower, upper = vertices.min(axis=0), vertices.max(axis=0)
    vertices = (vertices - (lower + upper) * 0.5) * (size / (upper - lower))
    cosine, sine = np.cos(yaw), np.sin(yaw)
    rotation = np.array([[cosine, -sine, 0], [sine, cosine, 0], [0, 0, 1]], dtype=np.float32)
    return vertices @ rotation.T + np.asarray(center, dtype=np.float32)


def load_physics_mesh(yaw=0.06, size=SIZE):
    """Read welded OBJ position indices for MPM sampling before the Core model exists."""
    vertices, faces = [], []
    for line in (ASSETS / "sponge/V_sponge.obj").read_text().splitlines():
        fields = line.split()
        if not fields:
            continue
        if fields[0] == "v":
            vertices.append([float(value) for value in fields[1:4]])
        elif fields[0] == "f":
            polygon = [int(part.split("/", 1)[0]) - 1 for part in fields[1:]]
            for i in range(1, len(polygon) - 1):
                faces.append([polygon[0], polygon[i], polygon[i + 1]])
    positions = _rest_vertices(np.asarray(vertices, dtype=np.float32), yaw, size, CENTER)
    return positions, np.asarray(faces, dtype=np.int32)


def load_render_mesh(core_model, *, yaw, size, center):
    """Keep Core's vertex splits and renderer-space UVs together with their triangle indices."""
    mesh = core_model.get_mesh_asset(_SPONGE_MESH)
    if mesh.uvs is None:
        raise ValueError(f"{_SPONGE_MESH} requires UV0 for the sponge material")
    positions = _rest_vertices(mesh.positions, yaw, size, center)
    uvs = np.ascontiguousarray(mesh.uvs, dtype=np.float32)
    faces = np.ascontiguousarray(mesh.triangles, dtype=np.uint32)
    return positions, uvs, faces


def configure_contacts(
    root,
    mount_height_offset,
    gripper_kp,
    gripper_kv,
    *,
    force_limit,
    mount_xy,
    mount_roll_deg=0.0,
    mount_pitch_deg=0.0,
    finger_friction=FINGER_FRICTION,
):
    """Keep rigid finger materials independent of the MPM contact material."""
    if not math.isfinite(mount_height_offset):
        raise ValueError("mount height offset must be finite")
    if not math.isfinite(gripper_kp) or gripper_kp <= 0 or not math.isfinite(gripper_kv) or gripper_kv < 0:
        raise ValueError("gripper kp must be positive and kv non-negative, both finite")
    mount = root.find("worldbody/body[@name='world']")
    position = np.fromstring(mount.get("pos"), sep=" ")
    position[2] += mount_height_offset
    # Fixed translation fitted to the pre-contact pinch point in the front camera.
    position += (-0.0030140863456727153, 0.002916007535504978, 0.008)
    if np.shape(mount_xy) != (2,) or not np.all(np.isfinite(mount_xy)):
        raise ValueError("mount XY offset must contain two finite coordinates")
    position[:2] += mount_xy
    mount.set("pos", " ".join(map(str, position)))
    if not math.isfinite(mount_roll_deg):
        raise ValueError("mount roll must be finite")
    if mount_roll_deg:
        # Apply the world-X correction to the authored MJCF orientation (w, x, y, z).
        w, x, y, z = np.fromstring(mount.get("quat"), sep=" ")
        half_roll = math.radians(mount_roll_deg) / 2
        c, s = math.cos(half_roll), math.sin(half_roll)
        orientation = (c * w - s * x, c * x + s * w, c * y - s * z, c * z + s * y)
        mount.set("quat", " ".join(map(str, orientation)))
    if not math.isfinite(mount_pitch_deg):
        raise ValueError("mount pitch must be finite")
    if mount_pitch_deg:
        w, x, y, z = np.fromstring(mount.get("quat"), sep=" ")
        half_pitch = math.radians(mount_pitch_deg) / 2
        c, s = math.cos(half_pitch), math.sin(half_pitch)
        orientation = (c * w - s * y, c * x + s * z, c * y + s * w, c * z - s * x)
        mount.set("quat", " ".join(map(str, orientation)))
    actuator = root.find("actuator/position[@name='gripper_joint1_position']")
    actuator.set("kp", str(gripper_kp))
    actuator.set("kv", str(gripper_kv))
    if not math.isfinite(force_limit) or force_limit <= 0:
        raise ValueError("gripper force limit must be positive and finite")
    actuator.set("forcerange", f"{-force_limit} {force_limit}")
    for geom in root.iter("geom"):
        geom.set("contype", "0")
        geom.set("conaffinity", "0")
    table = root.find(".//geom[@name='white_table_surface']")
    # Group 4 reuses each finger's collision mesh with the MPM material.
    # Group 2 owns the rigid finger–table contacts.
    table.set("contype", "2")
    table.set("conaffinity", "3")
    for i in (1, 2):
        body = root.find(f".//body[@name='gripper_link{i}']")
        original = body.find(f"geom[@name='gripper_link{i}_collision']")
        original.set("contype", "2")
        original.set("conaffinity", "2")
        ET.SubElement(
            body,
            "geom",
            original.attrib,
            name=f"mpm_finger_mesh_{i}",
            mass="0",
            rgba="0 0 0 0",
            contype="4",
            conaffinity="1",
            priority="3",
            friction=f"{finger_friction} 0 0",
        )
    body = root.find("worldbody/body[@name='sponge_reference']")
    root.find("worldbody").remove(body)


def add_sponge(
    world,
    young_modulus,
    poisson_ratio,
    friction,
    particles_per_cell,
    coupler,
    max_substep_dt,
    *,
    grid_spacing,
    yaw,
    size,
    center,
    domain,
    contact_response="velocity",
    finger_contact_profile=None,
    particle_contact_solver=None,
):
    world.simulate_option.coupling_method = coupling_method(coupler)
    vertices, faces = load_physics_mesh(yaw, size)
    positions, volume = sample_closed_mesh(vertices - CENTER, faces, grid_spacing, particles_per_cell)
    positions += center
    recovery = FINGER_RESPONSES[contact_response]
    if finger_contact_profile is not None:
        if contact_response not in ("compliant", "particle") or finger_contact_profile not in FINGER_CONTACT_PROFILES:
            raise ValueError("a finger contact profile requires compliant grid or particle contact")
        recovery = FINGER_CONTACT_PROFILES[finger_contact_profile]
    world.mpm_options = msd.MpmBuildOptions(
        domain,
        grid_spacing,
        max_substep_dt=max_substep_dt,
        contact_method=msd.MpmContactMethod.Particle if contact_response == "particle" else msd.MpmContactMethod.Grid,
        particle_contact_solver=particle_contact_solver,
    )
    add_material_points(
        world,
        "sponge",
        positions,
        density=MASS / volume,
        volume=volume / len(positions),
        constitutive=msd.ConstitutiveModel.fixed_corotated(young_modulus, poisson_ratio),
        friction=friction,
        priority=2,
        recovery=recovery,
    )
    surface = msd.DeformableSurfaceSpec()
    surface.name = _SPONGE_SURFACE
    surface.render_mesh = _SPONGE_MESH
    surface.material = "sponge_surface_material"
    particles = msd.DeformableSurfaceSpec()
    particles.name = _PARTICLE_SURFACE
    config = msd.DeformableRenderConfig()
    # Core takes the maximum of the authored mesh capacity and these particle requirements.
    config.vertex_capacity = len(positions) * len(_OCTAHEDRON_VERTICES)
    config.index_capacity = len(positions) * _OCTAHEDRON_FACES.size
    config.surfaces = [surface, particles]
    world.visual.deformable_render = config

    return volume


class SpongeSurface:
    """Bind the authored visual mesh once; refresh world-space surface from current MPM state."""

    def __init__(self, model, *, yaw, size, center):
        positions, self.uvs, self.faces = load_render_mesh(model.core_model, yaw=yaw, size=size, center=center)
        self.indices = self.faces.reshape(-1)
        self.rest_vertices = wp.array(positions, dtype=wp.vec3)
        self.rest_particles = model.low.particle.initial_position
        self.initial_positions = model.low.particle.initial_position_host.copy()
        grid_spacing = model.low.mpm.grid_view(0).spacing
        radius = 3 * grid_spacing
        self.bind_idx, self.bind_w = bind_gpu(
            positions,
            self.rest_particles,
            K=BIND_K,
            radius=radius,
            buckets=make_particle_buckets(self.rest_particles.numpy(), radius),
        )
        self.particle_sides = wp.zeros(model.low.particle.particle_count, dtype=wp.int32)
        self.vertex_sides = wp.zeros(len(positions), dtype=wp.int32)
        self.skin_sides = wp.zeros(len(positions), dtype=wp.int32)
        self.skinned = wp.zeros(len(positions), dtype=wp.vec3)

        count = len(self.initial_positions)
        self.particle_offsets = _OCTAHEDRON_VERTICES * (0.2 * grid_spacing)
        self.particle_normals = np.tile(_OCTAHEDRON_VERTICES, (count, 1)).reshape(-1)
        offsets = np.arange(count, dtype=np.uint32)[:, None, None] * len(_OCTAHEDRON_VERTICES)
        self.particle_indices = (_OCTAHEDRON_FACES + offsets).reshape(-1)
        # The textured sponge requires a shared UV stream even in the particle-only frame.
        self.particle_uvs = np.zeros((count * len(_OCTAHEDRON_VERTICES), 2), dtype=np.float32)

    def update_particles(self, data, stride=1):
        """Show material points as solid octahedra, with the skinned surface absent."""
        centers = data.low.domains["particle"].position.numpy()[0, ::stride]
        positions = (centers[:, None] + self.particle_offsets[None]).reshape(-1, 3)
        indices = self.particle_indices[: len(centers) * _OCTAHEDRON_FACES.size]
        data.render_deformable_geometry = DeformableGeometryFrame(
            positions.reshape(-1),
            self.particle_normals[: positions.size],
            indices,
            [DeformableGeometryGroup(_PARTICLE_SURFACE, 0, len(indices))],
            uvs=self.particle_uvs[: len(positions)],
        )
        return positions

    def update(self, data):
        wp.launch(
            skin_kernel,
            len(self.uvs),
            inputs=[
                self.skinned,
                self.rest_vertices,
                self.bind_idx,
                self.bind_w,
                data.low.domains["particle"].position[0],
                self.rest_particles,
                data.low.domains["mpm"].deformation_gradient[0],
                self.particle_sides,
                self.vertex_sides,
                self.skin_sides,
                0,
                len(self.uvs),
                BIND_K,
            ],
        )
        positions = self.skinned.numpy()
        normals = np.zeros_like(positions)
        triangle = positions[self.faces]
        face_normals = np.cross(triangle[:, 1] - triangle[:, 0], triangle[:, 2] - triangle[:, 0])
        for corner in range(3):
            np.add.at(normals, self.faces[:, corner], face_normals)
        lengths = np.linalg.norm(normals, axis=1, keepdims=True)
        normals /= np.maximum(lengths, 1e-12)
        data.render_deformable_geometry = DeformableGeometryFrame(
            positions.reshape(-1),
            normals.reshape(-1),
            self.indices,
            [DeformableGeometryGroup(_SPONGE_SURFACE, 0, len(self.indices))],
            uvs=self.uvs,
        )
        return positions


def recovery_metrics(positions, reference):
    """Remove rigid motion before measuring residual shape change with particle correspondences."""
    current = positions - positions.mean(axis=0)
    rest = reference - reference.mean(axis=0)
    left, _, right = np.linalg.svd(current.T @ rest)
    if np.linalg.det(left @ right) < 0:
        left[:, -1] *= -1
    alignment = left @ right
    aligned = current @ alignment
    affine = np.linalg.lstsq(rest, current, rcond=None)[0]
    return {
        "shape_error_rms_m": float(np.sqrt(np.mean(np.sum((aligned - rest) ** 2, axis=1)))),
        "tilt_deg": float(np.degrees(np.arccos(np.clip(alignment[2, 2], -1, 1)))),
        "rigid_yaw_change_deg": float(np.degrees(np.arctan2(alignment[1, 0], alignment[0, 0]))),
        "affine_principal_stretches": np.linalg.svd(affine, compute_uv=False).tolist(),
        "aligned_extent_ratio": (np.ptp(aligned, axis=0) / np.ptp(rest, axis=0)).tolist(),
    }


def material_volume_metrics(deformation, rest_volumes):
    """Measure compression from material volumes, independently of pose and the visual mesh."""
    jacobians = np.linalg.det(deformation)
    return {
        "jacobian_range": [float(jacobians.min()), float(jacobians.max())],
        "material_volume_ratio": float(np.dot(rest_volumes, jacobians) / np.sum(rest_volumes)),
        "jacobian_quantiles": np.quantile(jacobians, [0.05, 0.5, 0.95]).tolist(),
    }


def report_sponge(model, data, reference, domain):
    particles = data.low.domains["particle"]
    mpm = data.low.domains["mpm"]
    positions = particles.position.numpy()[0]
    deformation = mpm.deformation_gradient.numpy()[0]
    status = data.low.domains["coupler"].status.numpy()
    return {
        "finite": bool(np.isfinite(positions).all() and np.isfinite(deformation).all()),
        "coupler_status": status.tolist(),
        "material_status": mpm.status.numpy().tolist(),
        "contact_status": mpm.contact_status.numpy().tolist(),
        "dropped_particle_count": int(np.count_nonzero(mpm.p2g_dropped.numpy())),
        "particle_count": len(positions),
        "center_m": positions.mean(axis=0).tolist(),
        "rest_center_m": reference.mean(axis=0).tolist(),
        "extent_m": np.ptp(positions, axis=0).tolist(),
        "height_range_m": [float(positions[:, 2].min()), float(positions[:, 2].max())],
        **material_volume_metrics(deformation, model.low.mpm.rest_volume.numpy()),
        "local_min_stretch_quantiles": np.quantile(
            np.linalg.svd(deformation, compute_uv=False)[:, -1], [0.05, 0.5, 0.95]
        ).tolist(),
        "particles_in_domain": bool(np.all((positions > domain.lower_bound) & (positions < domain.upper_bound))),
        "coupler": model.low.coupler.strategy.__class__.__name__,
        "substeps": model.low.coupler.configuration.substeps,
        **recovery_metrics(positions, reference),
    }
