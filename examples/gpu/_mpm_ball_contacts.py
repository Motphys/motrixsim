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

"""Contact shading and corrections for the displayed mesh of the wrecking ball."""

import numpy as np
import warp as wp
from _mpm_ball_surface import U, V
from scipy.ndimage import gaussian_filter


@wp.kernel
def _contact_tone(
    a: wp.array(dtype=float),
    b: wp.array(dtype=float),
    centers: wp.array(dtype=wp.vec3),
    axes: wp.array(dtype=wp.quat),
    half: wp.array(dtype=wp.vec3),
    kinds: wp.array(dtype=int),
    albedo: wp.array3d(dtype=wp.uint8),
    out: wp.array3d(dtype=wp.uint8),
):
    j, i = wp.tid()
    x = a[i]
    y = b[j]
    p = wp.vec3(x, y, 0.0)
    occlusion = float(0.0)
    if x > -2.0 and x < 7.8 and y > -3.0 and y < 3.1:
        for k in range(centers.shape[0]):
            v = p - centers[k]
            h = half[k]
            d2 = wp.dot(v, v)
            if d2 < 0.93:
                q = wp.quat_rotate_inv(axes[k], v)
                gap = float(0.0)
                if kinds[k] == 0:
                    gap = wp.length(wp.max(wp.abs(q) - h, wp.vec3(0.0)))
                elif kinds[k] == 1:
                    gap = wp.length(
                        wp.vec2(
                            wp.max(wp.length(wp.vec2(q[0], q[1])) - h[0], 0.0),
                            wp.max(wp.abs(q[2]) - h[2], 0.0),
                        )
                    )
                else:
                    gap = wp.max(0.0, wp.length(wp.cw_div(q, h)) - 1.0) * h[2]
                occlusion += (0.46 * wp.exp(-gap * 58.0) + 0.22 * wp.exp(-gap * 9.8)) * (
                    1.0 - wp.smoothstep(0.34, 0.93, d2)
                )
    factor = wp.max(0.32, wp.exp(-occlusion))
    for c in range(3):
        out[j, i, c] = wp.uint8(factor * float(albedo[j, i, c]) + 0.5)


@wp.func
def _weight(distance: float):
    t = wp.max(1.0 + distance / 0.004, 0.0)
    return t * t


@wp.func
def _support_offset(a: wp.vec3, b: wp.vec3, c: wp.vec3, kind: int, h: wp.vec3, bias: wp.vec3):
    """Support the entire triangle on one plane, returning the outward correction for vertex a."""
    lo, hi = wp.min(a, wp.min(b, c)), wp.max(a, wp.max(b, c))
    gap = wp.max(lo, -hi) - h
    separation = wp.max(gap[0], wp.max(gap[1], gap[2]))
    if separation >= 0.009:
        return wp.vec3(0.0)

    mid = (a + b + c) / 3.0
    normal = wp.vec3(0.0)
    support = float(0.0)
    if kind == 0:
        # Blend the adjacent face normals across a 4 mm strip near each box edge.
        sign = wp.vec3(wp.sign(mid[0]), wp.sign(mid[1]), wp.sign(mid[2]))
        distances = wp.min(wp.cw_mul(lo, sign), wp.cw_mul(hi, sign)) - h + 0.008 * wp.cw_mul(sign, bias)
        d = distances - wp.vec3(wp.max(distances[0], wp.max(distances[1], distances[2])))
        weights = wp.vec3(_weight(d[0]), _weight(d[1]), _weight(d[2]))
        normal = wp.normalize(wp.cw_mul(weights, sign))
        support = wp.dot(wp.abs(normal), h)
    elif kind == 1:
        radial = wp.normalize(wp.vec3(mid[0], mid[1], 0.0))
        side = wp.min(wp.dot(a, radial), wp.min(wp.dot(b, radial), wp.dot(c, radial))) - h[0]
        sign_z = wp.sign(mid[2])
        cap = wp.min(lo[2] * sign_z, hi[2] * sign_z) - h[2]
        edge = wp.max(side, cap)
        normal = wp.normalize(radial * _weight(side - edge) + wp.vec3(0.0, 0.0, sign_z * _weight(cap - edge)))
        support = h[0] * wp.length(wp.vec2(normal[0], normal[1])) + h[2] * wp.abs(normal[2])
    else:
        normal = wp.normalize(wp.cw_div(mid, wp.cw_mul(h, h)))
        support = wp.length(wp.cw_mul(normal, h))

    depth = support - wp.dot(a, normal) + 0.0004
    blend = wp.max(0.0022 - wp.abs(depth), 0.0)
    offset = wp.max(depth, 0.0) + blend * blend / 0.0088
    return wp.abs(normal) * (offset * wp.smoothstep(0.0, 0.008, 0.009 - separation))


@wp.kernel
def _envelope(
    vertices: wp.array(dtype=wp.vec3),
    neighbors: wp.array2d(dtype=int),
    center: wp.vec3,
    centers: wp.array(dtype=wp.vec3),
    axes: wp.array(dtype=wp.quat),
    half: wp.array(dtype=wp.vec3),
    kinds: wp.array(dtype=int),
    delta: wp.array(dtype=wp.vec3),
):
    # Each thread gathers the six incident triangles on the welded latitude/longitude grid.
    i = wp.tid()
    change = wp.vec3(0.0)
    for k in range(centers.shape[0] - 1):
        a = wp.quat_rotate_inv(axes[k], vertices[i] - centers[k])
        margin = wp.abs(a) - half[k]
        if wp.max(margin[0], wp.max(margin[1], margin[2])) > 0.03:
            continue
        bias = wp.quat_rotate_inv(axes[k], center - centers[k])
        shift = wp.vec3(0.0)
        for j in range(6):
            u = neighbors[i, j]
            v = neighbors[i, (j + 1) % 6]
            if u >= 0 and v >= 0:
                b = wp.quat_rotate_inv(axes[k], vertices[u] - centers[k])
                c = wp.quat_rotate_inv(axes[k], vertices[v] - centers[k])
                shift = wp.max(shift, _support_offset(a, b, c, kinds[k], half[k], bias))
        signs = wp.vec3(wp.sign(a[0]), wp.sign(a[1]), wp.sign(a[2]))
        change += wp.quat_rotate(axes[k], wp.cw_mul(signs, shift))
    delta[i] = change


class BlockContacts:
    """Use one copy of the rigid transforms for ground shadows and silicone surface contacts."""

    def __init__(self, parts, x, y, rgb):
        self.x = wp.array(x, dtype=float)
        self.y = wp.array(y, dtype=float)
        self.base = wp.array(rgb, dtype=wp.uint8)
        self.out = wp.empty_like(self.base)
        # The bolted base only contributes to the floor texture.
        self.positions = np.array([p.center for p in parts] + [(0, 1.64, 0.032)], dtype=np.float32)
        self.rotations = np.tile(np.array([0.0, 0.0, 0.0, 1.0], np.float32), (len(parts) + 1, 1))
        self.centers = wp.empty(len(self.positions), dtype=wp.vec3)
        self.axes = wp.empty(len(self.rotations), dtype=wp.quat)
        sizes = [p.half for p in parts] + [(0.373, 0.392, 0.032)]
        self.half = wp.array(np.array(sizes, dtype=np.float32), dtype=wp.vec3)
        kinds = [("box", "cylinder", "ellipsoid").index(p.kind) for p in parts] + [0]
        self.kinds = wp.array(kinds, dtype=int)

        ids = np.arange((V + 1) * U, dtype=np.int32).reshape(V + 1, U)
        right, left = np.roll(ids, -1, axis=1), np.roll(ids, 1, axis=1)
        ring = np.stack([right, ids + U, left + U, left, ids - U, right - U], axis=-1)
        ring[ring >= ids.size] = -1
        self.neighbors = wp.array(ring.reshape(-1, 6), dtype=int)
        self.vertices = wp.empty(ids.size, dtype=wp.vec3)
        self.delta = wp.empty_like(self.vertices)

    def update(self, poses: np.ndarray) -> np.ndarray:
        self.positions[:-1] = poses[:, :3]
        self.rotations[:-1] = poses[:, 3:]
        self.centers.assign(self.positions)
        self.axes.assign(self.rotations)
        wp.launch(
            _contact_tone,
            self.base.shape[:2],
            inputs=[self.x, self.y, self.centers, self.axes, self.half, self.kinds, self.base, self.out],
        )
        return self.out.numpy()

    def envelope(self, points: np.ndarray) -> np.ndarray:
        flat = points.reshape(-1, 3)
        center = (flat.min(0) + flat.max(0)) * 0.5
        self.vertices.assign(flat)
        wp.launch(
            _envelope,
            len(flat),
            inputs=[
                self.vertices,
                self.neighbors,
                wp.vec3(*center),
                self.centers,
                self.axes,
                self.half,
                self.kinds,
                self.delta,
            ],
        )
        return self.delta.numpy().reshape(points.shape)

    def clear_skin(self, points: np.ndarray) -> np.ndarray:
        delta = self.envelope(points)
        if not np.any(delta):
            return points
        # Spread the correction across neighbors, then recheck the relaxed contact patch.
        for _ in range(2):
            relaxed = gaussian_filter(delta, (0.9, 1.05, 0.0), mode=("nearest", "wrap", "nearest"))
            delta = 0.36 * delta + 0.64 * relaxed
            delta += self.envelope(points + delta)
        corrected = points + delta
        return corrected + self.envelope(corrected)
