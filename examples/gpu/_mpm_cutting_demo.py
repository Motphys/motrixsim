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

"""Shared execution and display helpers for the cutting demos."""

import numpy as np
import warp as wp


def visible_particle_indices(points, cut_planes, point_spacing):
    """Keep the outer surface and both layers flanking each prescribed cut."""
    visible = np.any((points == points.min(axis=0)) | (points == points.max(axis=0)), axis=1)
    for plane_x in cut_planes:
        visible |= np.abs(points[:, 0] - plane_x) < point_spacing
    return np.flatnonzero(visible)


def capture_cutting_step(demo, gravity):
    """Warm kernels, restore initial state, then capture the fixed transfer loop.

    Scene-step pose prescriptions, one-shot side assignments and initialize /
    finalize stay outside the graph. The captured kernels read current device
    pose and material arrays on every replay, including after a demo reset.
    """
    if not demo.data.device.is_cuda:
        return None
    demo.step()
    demo.reset()
    with wp.ScopedCapture(device=demo.data.device) as capture:
        demo.cutting.run_step(
            gravity, after_p2g=demo._detect_and_lower_contacts, after_grid_update=demo._apply_contact_response
        )
    return capture.graph
