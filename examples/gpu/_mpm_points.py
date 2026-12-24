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

"""Declare a set of equal-volume MPM material points in an MSD world."""

import numpy as np

from motrixsim import msd


def coupling_method(name):
    if name == "staggered":
        return msd.CouplingMethod.Staggered
    if name == "multirate":
        return msd.CouplingMethod.Multirate
    raise ValueError(f"unknown coupler {name!r}")


def add_material_points(
    world,
    name,
    points,
    *,
    constitutive,
    density,
    volume,
    friction,
    priority,
    velocity=None,
    recovery=None,
):
    """Keep point indices, initial velocities and rest volumes in the same order."""
    world.assets.flexes[name] = msd.Flex(points, 0, np.arange(len(points), dtype=np.uint32))
    material = msd.DeformableMaterial(constitutive, density=density, friction=[friction, 0, 0])
    properties = msd.MpmMaterialPointOptions(msd.MpmRestVolume.uniform(volume))
    world.hierarchy.deformable_bodies.append(
        msd.DeformableBody(
            name,
            material,
            name=name,
            priority=priority,
            initial_velocity=velocity,
            mpm=msd.MpmBodyOptions(
                material_points=properties,
                recovery=recovery,
            ),
        )
    )
