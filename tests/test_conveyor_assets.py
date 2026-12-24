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

"""Asset contract checks; use unittest so Blender and the SDK are not required."""

import json
import math
import struct
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1] / "examples/assets/conveyor"
RUNTIME = Path(__file__).resolve().parents[1] / "examples/physics"


def read_glb(path):
    data = path.read_bytes()
    magic, version, length = struct.unpack_from("<4sII", data)
    assert (magic, version, length) == (b"glTF", 2, len(data))
    size, kind = struct.unpack_from("<I4s", data, 12)
    assert kind == b"JSON"
    document = json.loads(data[20 : 20 + size])
    binary_offset = 20 + size
    binary_size, kind = struct.unpack_from("<I4s", data, binary_offset)
    assert kind == b"BIN\x00"
    binary = data[binary_offset + 8 : binary_offset + 8 + binary_size]
    return document, binary


def accessor_values(document, binary, index):
    accessor = document["accessors"][index]
    view = document["bufferViews"][accessor["bufferView"]]
    width = {"SCALAR": 1, "VEC3": 3}[accessor["type"]]
    code = {5126: "f", 5125: "I", 5123: "H"}[accessor["componentType"]]
    fmt = "<" + code * width
    stride = view.get("byteStride", struct.calcsize(fmt))
    start = view.get("byteOffset", 0) + accessor.get("byteOffset", 0)
    return [struct.unpack_from(fmt, binary, start + i * stride) for i in range(accessor["count"])]


class VisualAssetTests(unittest.TestCase):
    def setUp(self):
        self.root = ET.parse(ROOT / "closed_loop.xml").getroot()

    def test_visual_meshes_never_change_collision_or_mass(self):
        meshes = [geom for geom in self.root.findall(".//geom[@type='mesh']") if "_wedge_" not in geom.get("name", "")]
        self.assertGreater(len(meshes), 30)
        for geom in meshes:
            with self.subTest(geom=geom.get("name")):
                self.assertEqual(geom.get("contype"), "0")
                self.assertEqual(geom.get("conaffinity"), "0")
                self.assertEqual(geom.get("mass"), "0")

    def test_cargo_mass_and_inertia_are_explicit(self):
        for index in range(4):
            body = self.root.find(f"worldbody/body[@name='cargo_{index}']")
            inertial = body.find("inertial")
            mass = 2
            x, y, z = (0.32, 0.32, 0.2)
            self.assertEqual(float(inertial.get("mass")), mass)
            expected = [mass * (y * y + z * z) / 12, mass * (x * x + z * z) / 12, mass * (x * x + y * y) / 12]
            for actual, want in zip(map(float, inertial.get("diaginertia").split()), expected):
                self.assertAlmostEqual(actual, want, places=10)
            collider = body.find("geom[@type='box']")
            self.assertEqual(float(collider.get("mass")), mass)
            self.assertEqual(collider.get("rgba"), "0 0 0 0")

    def test_blender_and_runtime_share_material_values(self):
        manifest = json.loads((ROOT / "meshes" / "manifest.json").read_text())
        for mesh in manifest["meshes"].values():
            document, binary = read_glb(ROOT / "meshes" / mesh["file"])
            primitive = document["meshes"][0]["primitives"][0]
            vertices = accessor_values(document, binary, primitive["attributes"]["POSITION"])
            self.assertEqual(len(vertices), mesh["vertices"])
            self.assertEqual(document["accessors"][primitive["indices"]]["count"], mesh["triangles"] * 3)
            actual_bounds = [[fn(v[axis] for v in vertices) for axis in range(3)] for fn in (min, max)]
            for authored, actual in zip(mesh["bounds"], actual_bounds):
                for expected, value in zip(authored, actual):
                    self.assertAlmostEqual(expected, value, places=6)
            material = self.root.find(f"asset/material[@name='industrial_{mesh['material']}']")
            self.assertEqual(list(map(float, material.get("rgba").split())), mesh["rgba"])
            self.assertAlmostEqual(float(material.get("metallic")), mesh["metallic"])
            self.assertAlmostEqual(float(material.get("roughness")), mesh["roughness"])
            if mesh["file"].startswith("conveyor_"):
                self.assertLessEqual(mesh["bounds"][1][2], 0)

    def test_glb_assets_preserve_normals_and_triangle_indices(self):
        paths = set((ROOT / "meshes").glob("*.glb"))
        self.assertGreater(len(paths), 20)
        self.assertEqual(list((ROOT / "meshes").glob("*.obj")), [])
        for path in paths:
            with self.subTest(asset=path.name):
                document, binary = read_glb(path)
                self.assertNotIn("materials", document)
                self.assertNotIn("extensionsRequired", document)
                self.assertEqual(len(document["meshes"]), 1)
                primitive = document["meshes"][0]["primitives"][0]
                self.assertNotIn("material", primitive)
                positions = accessor_values(document, binary, primitive["attributes"]["POSITION"])
                normals = accessor_values(document, binary, primitive["attributes"]["NORMAL"])
                indices = accessor_values(document, binary, primitive["indices"])
                self.assertGreater(len(positions), 0)
                self.assertEqual(len(positions), len(normals))
                self.assertEqual(len(indices) % 3, 0)
                self.assertTrue(all(0 <= i[0] < len(positions) for i in indices))
                self.assertTrue(all(math.isfinite(v) for p in positions for v in p))
                for normal in normals:
                    self.assertAlmostEqual(sum(v * v for v in normal), 1, places=5)


if __name__ == "__main__":
    unittest.main()
