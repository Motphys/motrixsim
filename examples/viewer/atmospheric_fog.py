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

"""Interactive demo of the atmospheric fog visual effect.

Loads the bundled ``atmospheric_fog.xml`` scene — a sunset avenue with pillars
receding into the distance under a gradient sky — and opens the interactive
viewer. The scene uses the MPEX ``visual/fog`` extension in atmospheric mode:
distance extinction thins far geometry while the directional-light inscattering
lobe paints a warm glow toward the sun.

Run from the repository root:

    uv run python examples/viewer/atmospheric_fog.py

or with the fog disabled for comparison:

    uv run python examples/viewer/atmospheric_fog.py --clear
"""

from __future__ import annotations

import argparse
import xml.etree.ElementTree as ET
from pathlib import Path

ASSETS_DIR = (Path(__file__).parent / ".." / "assets").resolve()
SCENE_PATH = ASSETS_DIR / "atmospheric_fog.xml"


def clear_fog(scene_path: Path) -> str:
    """Return the scene as an MJCF string with the MPEX ``visual/fog`` element removed.

    Pass the result to ``mx.msd.from_str`` with ``file_path=scene_path`` so the
    ``<include>`` and relative texture paths keep resolving against the scene's
    own directory.
    """
    tree = ET.parse(scene_path)
    root = tree.getroot()
    for visual in root.iter("visual"):
        for fog in visual.findall("fog"):
            visual.remove(fog)
    return ET.tostring(root, encoding="unicode")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--clear",
        action="store_true",
        help="disable the fog entirely so the raw scene can be compared",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    import motrixsim as mx

    if args.clear:
        print("Loading scene: atmospheric_fog.xml (fog removed, in-memory MJCF)")
        model = mx.msd.from_str(clear_fog(SCENE_PATH), file_path=str(SCENE_PATH)).build()
    else:
        print(f"Loading scene: {SCENE_PATH}")
        model = mx.load_model(str(SCENE_PATH))
    data = mx.SceneData(model)
    print("Launching interactive viewer (drag scene files in, orbit with the mouse)...")
    mx.viewer.launch(model, data)


if __name__ == "__main__":
    main()
