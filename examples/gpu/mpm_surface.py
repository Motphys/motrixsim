# Copyright (C) 2020-2026 Motphys Technology Co., Ltd. All Rights Reserved.
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
# http://www.apache.org/licenses/LICENSE-2.0

"""Render the outer layer of structured MPM particle lattices."""

import numpy as np

from motrixsim import msd
from motrixsim.gpu import render


def _lattice_faces(shape):
    """Return outward-wound triangles and the number of boundary particles."""
    lattice = np.arange(np.prod(shape)).reshape(shape)
    faces = []
    for axis in range(3):
        # The two in-plane axes are ordered so their cross product points along +axis.
        sides = lattice.transpose(axis, (axis + 1) % 3, (axis + 2) % 3)
        for side in (0, -1):
            face = sides[side]
            a, b, c, d = face[:-1, :-1], face[1:, :-1], face[1:, 1:], face[:-1, 1:]
            triangles = np.stack((a, b, c, a, c, d), axis=-1).reshape(-1, 3)
            faces.append(triangles if side == -1 else triangles[:, [0, 2, 1]])
    # Sorted particle indices match the order selected by each example's surface mask.
    particles, indices = np.unique(np.concatenate(faces), return_inverse=True)
    return indices.reshape(-1, 3), len(particles)


class MpmSurfaceMesh:
    """Share one render buffer across bodies with fixed particle connectivity."""

    def __init__(self, shapes, *, colors=None):
        triangles = []
        self.groups = []
        surfaces = []
        vertex_count = index_count = 0
        for index, shape in enumerate(shapes):
            faces, count = _lattice_faces(shape)
            triangles.append(faces + vertex_count)
            surface = msd.DeformableSurfaceSpec()
            surface.name = f"surface_{index}"
            surfaces.append(surface)
            self.groups.append(render.DeformableGeometryGroup(surface.name, index_count, faces.size))
            vertex_count += count
            index_count += faces.size
        self.triangles = np.concatenate(triangles)
        self.indices = self.triangles.ravel().astype(np.uint32)

        self.colors = colors if colors is not None else [(0.10, 0.62, 0.88)] * len(surfaces)
        self.config = msd.DeformableRenderConfig()
        self.config.vertex_capacity = vertex_count
        self.config.index_capacity = index_count
        self.config.surfaces = surfaces

    def configure(self, world):
        """Bind each surface to its own scene material before building the GPU model."""
        surfaces = self.config.surfaces
        for surface, rgb in zip(surfaces, self.colors, strict=True):
            material = msd.Material()
            material.name = f"mpm_{surface.name}"
            material.color = [*rgb, 1.0]
            material.roughness = 0.64
            material.metallic = 0.0
            world.assets.materials[material.name] = material
            surface.material = material.name
        self.config.surfaces = surfaces
        world.visual.deformable_render = self.config

    def update(self, data, surface):
        positions = data.low.domains["particle"].position.numpy()[0, surface]
        data.render_deformable_geometry = self.frame(positions)

    def frame(self, positions):
        """Build a frame from current surface particle positions in world space."""
        positions = np.ascontiguousarray(positions, dtype=np.float32)
        vertices = positions[self.triangles]
        face_normals = np.cross(vertices[:, 1] - vertices[:, 0], vertices[:, 2] - vertices[:, 0])
        # Sum area-weighted face normals at each vertex for smooth shading.
        normals = np.column_stack(
            [
                np.bincount(self.indices, weights=np.repeat(component, 3), minlength=len(positions))
                for component in face_normals.T
            ]
        )
        lengths = np.linalg.norm(normals, axis=1, keepdims=True)
        np.divide(normals, lengths, out=normals, where=lengths > 0)
        return render.DeformableGeometryFrame(
            positions.ravel(),
            normals.astype(np.float32).ravel(),
            self.indices,
            self.groups,
        )
