# Copyright (C) 2020-2026 Motphys Technology Co., Ltd. All Rights Reserved.
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
# http://www.apache.org/licenses/LICENSE-2.0

"""Launch a fixed-corotated elastic block horizontally over the near edge of a low fixed box.

Run without arguments for the viewer, or with --headless --steps 750.
Add --sparse to use a block-sparse MPM grid in either mode.
"""

from motrixsim import msd

if __package__:
    from ._mpm_box_impact import build_box_impact, run_impact
else:
    from _mpm_box_impact import build_box_impact, run_impact


def build_impact_scene(*, sparse: bool = False, mesh=None):
    return build_box_impact(
        "elastomer",
        msd.ConstitutiveModel.fixed_corotated(
            youngs_modulus=5000.0,  # Pa
            poisson_ratio=0.2,
        ),
        friction=0.2,
        sparse=sparse,
        mesh=mesh,
    )


def main():
    run_impact("elastomer", build_impact_scene, __doc__)


if __name__ == "__main__":
    main()
