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

"""Shared toast baseline for material-response and cutting examples."""

from math import prod

import numpy as np

DIMENSIONS = (0.13, 0.13, 0.12)
MASS = 0.45
VOLUME = prod(DIMENSIONS)
DENSITY = MASS / VOLUME
YOUNGS_MODULUS = 30000.0
POISSON_RATIO = 0.2
FRICTION_COEFFICIENT = 0.4
GRID_SPACING = 0.01
PARTICLES_PER_CELL = 8
SCENE_TIMESTEP = 0.002
RELAXATION_RATIO = 64.0
RELAXATION_TIME = 0.0003


def sample_points(spacing=GRID_SPACING, particles_per_cell=PARTICLES_PER_CELL):
    """Sample cell centers over the exact loaf dimensions, centered in x/y."""
    dimensions = np.asarray(DIMENSIONS)
    point_spacing = spacing / (2 if particles_per_cell == 8 else 1)
    counts = np.ceil(dimensions / point_spacing).astype(int)
    axes = [(np.arange(n) + 0.5) * size / n for n, size in zip(counts, dimensions, strict=True)]
    points = np.stack(np.meshgrid(*axes, indexing="ij"), axis=-1).reshape(-1, 3)
    points[:, :2] -= dimensions[:2] / 2
    return points.astype(np.float32)
