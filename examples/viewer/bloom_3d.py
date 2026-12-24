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

"""Interactive demo of the 3D bloom post-processing effect.

Loads the bundled ``bloom_3d.xml`` scene — a velocity-driven carousel of
high-emissive spheres spinning over a dark reflective floor — and opens the
interactive viewer. The scene enables the MPEX ``visual/bloom`` extension:
bright HDR regions bloom into soft halos while the carousel rotates, and ACES
tonemapping keeps the highlight roll-off filmic.

Run from the repository root:

    uv run python examples/viewer/bloom_3d.py
"""

from __future__ import annotations

from pathlib import Path

ASSETS_DIR = (Path(__file__).parent / ".." / "assets").resolve()
SCENE_PATH = ASSETS_DIR / "bloom_3d.xml"


def main() -> None:
    import motrixsim as mx

    print(f"Loading scene: {SCENE_PATH}")
    model = mx.load_model(str(SCENE_PATH))
    data = mx.SceneData(model)
    # Drive the carousel through its velocity servo so the glowing halos
    # sweep through the frame.
    model.get_actuator("spin-drive").set_ctrl(data, 0.8)
    print("Launching interactive viewer (drag scene files in, orbit with the mouse)...")
    mx.viewer.launch(model, data, play=True)


if __name__ == "__main__":
    main()
