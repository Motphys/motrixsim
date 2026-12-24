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

"""Keep the displayed silicone skin continuous at the UV seam, flange and rigid contacts."""

import numpy as np
from _mpm_studio import unit
from scipy.ndimage import gaussian_filter

U, V = 192, 96


def ball_vertices(design) -> np.ndarray:
    """Place the longitude seam behind the ball and the poles on the hinge axis."""
    lon = np.arange(U) * (2 * np.pi / U)
    lat = (np.arange(V + 1) / V - 0.5)[:, None] * np.pi
    x = np.cos(lat) * np.cos(lon)
    y = np.broadcast_to(np.sin(lat), x.shape)
    z = np.cos(lat) * np.sin(lon)
    sphere = np.stack((x, y, z), axis=-1).reshape(-1, 3)
    local = sphere * (design.radius - 0.003)
    return (local @ design.axis().T + design.ball_center()).astype(np.float32)


def ball_surface(vertices, contacts):
    # Weld the longitude seam and polar normals before splitting UVs.
    p = vertices.reshape(V + 1, U, 3)
    p = gaussian_filter(p, (1.05, 1.12, 0), mode=("reflect", "wrap", "nearest"))
    p[0] = p[0].mean(0)
    p[-1] = p[-1].mean(0)
    p = contacts.clear_skin(p)
    dv = np.gradient(p, axis=0)
    du = np.roll(p, -1, axis=1) - np.roll(p, 1, axis=1)
    n = unit(np.cross(dv, du))
    n[0] = unit(n[1].mean(0))
    n[-1] = unit(n[-2].mean(0))
    n = unit(gaussian_filter(n, (1.0, 1.2, 0), mode=("nearest", "wrap", "nearest")))
    return np.concatenate([p, p[:, :1]], axis=1), np.concatenate([n, n[:, :1]], axis=1)


def fit_plate(p, center, r):
    # Follow the crown, using a smooth weighted fit to the annulus under the bell.
    coords = (p[:, :-1].reshape(-1, 3) - center) @ r
    coords = coords[coords[:, 2] > 0.12].astype(float)
    d2 = (coords[:, :2] ** 2).sum(1)
    keep = d2 < 0.24**2
    x, y, z = coords[keep].T
    rr = d2[keep]
    weight = np.exp(-((rr / 0.028) ** 2) * 2.35)
    basis = np.column_stack([np.ones_like(x), x, y])
    a, b, d = np.linalg.solve((basis * weight[:, None]).T @ basis, basis.T @ (weight * (z + rr * 1.30)))
    g = np.array([b, d])
    g *= min(1.0, 0.39 / max(1.0e-7, np.linalg.norm(g)))
    n = unit(np.array([-g[0], -g[1], 1.0]))
    # A sliding gland above the dished plate stays coaxial with the shank.
    e1 = unit(np.cross([0.0, 1.0, 0.0], n))
    t = np.stack([e1, np.cross(n, e1), n], axis=-1)
    return center + r[:, 2] * (a + 0.016), r @ t
