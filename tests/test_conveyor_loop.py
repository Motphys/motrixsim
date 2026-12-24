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

"""Structural regression of the closed-loop scene, independent of the SDK."""

import ast
import math
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1] / "examples/assets/conveyor"
RUNTIME = Path(__file__).resolve().parents[1] / "examples/physics"


class ClosedLoopTests(unittest.TestCase):
    def setUp(self):
        self.root = ET.parse(ROOT / "closed_loop.xml").getroot()

    def test_old_runtime_is_rejected_before_xml_loading(self):
        import types

        tree = ast.parse((RUNTIME / "conveyor.py").read_text())
        guard = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "require_native_surfaces")
        namespace = {}
        exec(compile(ast.Module(body=[guard], type_ignores=[]), "<guard>", "exec"), namespace)
        old = types.SimpleNamespace(msd=types.SimpleNamespace())
        with self.assertRaisesRegex(RuntimeError, "native surfacevel"):
            namespace["require_native_surfaces"](old)

    def test_scene_has_key_and_fill_lights(self):
        self.assertEqual(len(self.root.findall("worldbody/light")), 2)

    def test_tread_chevrons_point_in_scroll_direction(self):
        import numpy as np

        tree = ast.parse((RUNTIME / "conveyor.py").read_text())
        helper = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "rubber_tread")
        namespace = {"np": np}
        exec(compile(ast.Module(body=[helper], type_ignores=[]), "<tread>", "exec"), namespace)
        tread = namespace["rubber_tread"]()
        self.assertEqual(tread.shape, (128, 512, 3))
        self.assertEqual(tread.dtype, np.uint8)
        np.testing.assert_array_equal(tread, namespace["rubber_tread"]())
        # The same chevron has its apex ahead of its wings in image +X.
        self.assertEqual(int(tread[64, 260, 0]), 235)
        self.assertEqual(int(tread[32, 228, 0]), 235)
        self.assertEqual(int(tread[96, 228, 0]), 235)
        self.assertNotEqual(int(tread[32, 292, 0]), 235)

    def test_four_free_cargos_and_no_pose_control(self):
        bodies = self.root.findall("worldbody/body")
        cargos = [body for body in bodies if body.get("name", "").startswith("cargo_")]
        self.assertEqual(len(cargos), 4)
        self.assertTrue(all(body.find("freejoint") is not None for body in cargos))
        self.assertEqual(len(self.root.findall("actuator/*")), 1)
        for name in ("given", "coupled"):
            loader = self.root.find(f"worldbody/body[@name='{name}_loader']")
            self.assertEqual(loader.find("joint").get("type"), "slide")
            roller = loader.find("body")
            self.assertEqual(roller.find("joint").get("type"), "hinge")
            self.assertEqual(float(roller.find("joint").get("damping")), 0.04)
        tree = ast.parse((RUNTIME / "conveyor.py").read_text())
        forbidden = {"reset", "set_dof_pos", "set_dof_vel", "add_external_force"}
        for node in ast.walk(tree):
            if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute):
                self.assertNotIn(node.func.attr, forbidden)

    def test_loader_parts_follow_the_correct_rigid_bodies(self):
        world = self.root.find("worldbody")
        for name in ("given", "coupled"):
            carriage = world.find(f"body[@name='{name}_loader']")
            rotor = carriage.find("body")
            for parent, assembly in ((world, "static"), (carriage, "carriage"), (rotor, "rotor")):
                parts = [
                    g for g in parent.findall("geom") if g.get("name", "").startswith(f"{name}_visual_{assembly}_")
                ]
                self.assertGreater(len(parts), 1)
                for g in parts:
                    self.assertEqual(g.get("contype"), "0")
                    self.assertEqual(g.get("conaffinity"), "0")
                    self.assertEqual(g.get("mass"), "0")
            inertia = rotor.find("inertial")
            self.assertEqual(float(inertia.get("mass")), 0.8)
            self.assertEqual(list(map(float, inertia.get("diaginertia").split())), [0.03906, 0.009, 0.03906])
            contact = rotor.find("geom[@type='cylinder']")
            self.assertEqual(contact.get("size"), ".15 .36")
            self.assertEqual(contact.get("rgba"), "0 0 0 0")

    def test_return_rollers_are_mocap_visuals_only(self):
        self.assertEqual(len(self.root.findall("worldbody/body[@mocap='true']")), 46)
        for index in range(46):
            body = self.root.find(f"worldbody/body[@name='return_roller_{index}']")
            self.assertEqual(body.get("mocap"), "true")
            self.assertIsNone(body.find("joint"))
            self.assertIsNone(body.find("inertial"))
            self.assertEqual(len(body.findall("geom")), 1)
            cylinder = body.find("geom[@type='cylinder']")
            self.assertEqual(list(map(float, cylinder.get("size").split())), [0.065, 0.39])
            for geom in body.findall("geom"):
                for attr in ("mass", "contype", "conaffinity"):
                    self.assertEqual(geom.get(attr), "0")
        for geom in self.root.findall("worldbody/geom"):
            self.assertFalse(geom.get("name", "").startswith("station_"))
            self.assertNotIn("_visual_side_", geom.get("name", ""))

    def test_material_layer_references_resolve(self):
        textures = {t.get("name") for t in self.root.findall("asset/texture")}
        for layer in self.root.findall("asset/material/layer"):
            self.assertIn(layer.get("texture"), textures)

    def test_rotation_is_about_shared_bend_origins(self):
        world = self.root.find("worldbody")
        for side, center in (("east", [3, 0, 0]), ("west", [-3, 0, 0])):
            wedges = [geom for geom in world.findall("geom") if geom.get("name", "").startswith(side + "_wedge_")]
            self.assertEqual(len(wedges), 32)
            for geom in wedges:
                self.assertEqual(list(map(float, geom.get("pos").split())), center)
                velocity = list(map(float, geom.get("surfacevel").split()))
                self.assertEqual(velocity[:5], [0] * 5)
                self.assertAlmostEqual(velocity[5], 0.65 / 1.5, places=8)
                mesh = self.root.find(f"asset/mesh[@name='{geom.get('mesh')}']")
                points = list(map(float, mesh.get("vertex").split()))
                self.assertEqual(min(points[2::3]), -0.1)
                self.assertEqual(max(points[2::3]), 0)
                for x, y in zip(points[0::3], points[1::3]):
                    self.assertTrue(1.049 < math.hypot(x, y) < 1.951)

    def test_collision_guides_and_visual_separation(self):
        rails = [geom for geom in self.root.findall("worldbody/geom") if "_rail_" in geom.get("name", "")]
        self.assertEqual(len(rails), 132)
        for rail in rails:
            self.assertEqual(rail.get("priority"), "1")
            self.assertEqual(rail.get("friction"), "0.06 0.001 0.0001")
            self.assertIsNone(rail.get("surfacevel"))
        for geom in self.root.findall(".//geom"):
            if "_visual_" in geom.get("name", "") or geom.get("name", "").split("_")[-1] in {
                "cardboard",
                "tape",
                "label",
                "ink",
            }:
                self.assertEqual(geom.get("contype"), "0")
                self.assertEqual(geom.get("conaffinity"), "0")
                self.assertEqual(geom.get("mass"), "0")

    def test_monitor_rejects_teleport_and_off_rail_cargo(self):
        # Extract pure monitor functions without importing the optional SDK.
        import types

        import numpy as np

        source = ast.parse((Path(__file__).parent / "conveyor_acceptance.py").read_text())
        keep = [
            node
            for node in source.body
            if isinstance(node, (ast.FunctionDef, ast.ClassDef))
            and node.name in {"path_coordinate", "path_distance", "AcceptanceMonitor"}
        ]
        namespace = {"math": math, "np": np, "HALF_LENGTH": 3.0, "RADIUS": 1.5, "LENGTH": 12 + 3 * math.pi}
        exec(compile(ast.Module(body=keep, type_ignores=[]), "<loop-monitor>", "exec"), namespace)
        loop = namespace["AcceptanceMonitor"].__new__(namespace["AcceptanceMonitor"])
        pose = np.array([0.0, -1.5, 0.1, 0.0, 0.0, 0.0, 1.0])
        loop.cargos = [types.SimpleNamespace(get_pose=lambda data: pose)]
        loop.data = types.SimpleNamespace(dof_vel=np.zeros(1))
        loop.time = 0.05
        loop.inspected_time = 0.0
        loop.previous_positions = np.array([[0.0, -1.5, 0.1]])
        loop.last = np.array([3.0])
        loop.travel = np.zeros(1)
        loop.progress_mark = np.zeros(1)
        loop.last_progress = np.zeros(1)
        pose[0] = 2.0
        with self.assertRaisesRegex(RuntimeError, "discontinuous"):
            loop.inspect()
        pose[:3] = [0.0, -1.92, 0.1]
        loop.previous_positions[0] = pose[:3]
        with self.assertRaisesRegex(RuntimeError, "left conveyor"):
            loop.inspect()

    def test_straight_sections_form_distinct_contiguous_modules(self):
        bounds = []
        for name, length in (("outbound", 2.5), ("low", 3.5)):
            geom = self.root.find(f"worldbody/geom[@name='{name}_belt']")
            centre = float(geom.get("pos").split()[0])
            half_length = float(geom.get("size").split()[0])
            self.assertEqual(2 * half_length, length)
            bounds.append((centre - half_length, centre + half_length))
        self.assertEqual(bounds, [(-3.0, -0.5), (-0.5, 3.0)])
        self.assertIsNone(self.root.find("worldbody/geom[@name='handoff_belt']"))
        self.assertIsNone(self.root.find("asset/material[@name='handoff_rubber']"))
        self.assertIsNone(self.root.find("worldbody/geom[@name='station_4_plaque']"))

    def test_station_and_side_frames_have_no_animated_textures(self):
        for geom in self.root.findall("worldbody/geom"):
            if "_plaque" in geom.get("name", "") or "_visual_side_" in geom.get("name", ""):
                material = self.root.find(f"asset/material[@name='{geom.get('material')}']")
                self.assertIsNone(material.get("texture"))

    def test_explicit_friction_and_finite_drive(self):
        low = self.root.find("worldbody/geom[@name='low_belt']")
        self.assertEqual(low.get("friction"), "0.012 0.005 0.0001")
        self.assertEqual(low.get("priority"), "1")
        self.assertEqual(low.get("surfacevel"), "1.15 0 0 0 0 0")
        return_belt = self.root.find("worldbody/geom[@name='return_belt']")
        self.assertEqual(return_belt.get("size"), "3 0.39 0.05")
        self.assertEqual(return_belt.get("pos"), "0 1.5 -0.05")
        self.assertIsNone(return_belt.get("surfacevel"))
        self.assertNotEqual(return_belt.get("contype"), "0")
        self.assertFalse(self.root.findall("equality/joint"))
        (port,) = self.root.findall("transmission/surface")
        self.assertEqual(port.get("geom"), "return_belt")
        self.assertEqual(port.get("motion"), "translation")
        self.assertEqual(port.get("axis"), "-1 0 0")
        self.assertEqual(float(port.get("ratio")), 0.1)
        drive = self.root.find("worldbody/body[@name='return_drive']")
        self.assertEqual(drive.find("joint").get("name"), port.get("joint"))
        self.assertEqual(drive.find("joint").get("axis"), "0 -1 0")
        inertia = float(drive.find("inertial").get("diaginertia").split()[1])
        self.assertAlmostEqual(inertia, 0.04 + 46 * 0.000528125 * (0.1 / 0.065) ** 2)
        motor = self.root.find("actuator/velocity")
        self.assertEqual(motor.get("joint"), port.get("joint"))
        self.assertEqual(motor.get("forcerange"), "-0.45 0.45")

    def test_roller_visuals_follow_absolute_shaft_angle(self):
        import types
        from unittest.mock import Mock

        import numpy as np

        tree = ast.parse((RUNTIME / "conveyor.py").read_text())
        cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "RollerVisuals")
        namespace = dict(math=math, np=np, ROLLER_COUNT=2, DRIVE_RATIO=0.1, ROLLER_RADIUS=0.065)
        exec(compile(ast.Module(body=[cls], type_ignores=[]), "<rollers>", "exec"), namespace)
        model = Mock(joint_names=["drive_joint"], joint_dof_pos_indices=[1])
        bodies = [Mock(), Mock()]
        model.get_body.side_effect = bodies
        for i, body in enumerate(bodies):
            body.get_pose.return_value = np.array([i, 1.5, -0.065, 0, 0, 0, 1])
        data = types.SimpleNamespace(dof_pos=[0, 0])
        visuals = namespace["RollerVisuals"](model, data)
        for angle in (1.0, 1.0, -0.5, 0.0):
            data.dof_pos[1] = angle
            visuals.update(data)
            half = -angle * 0.1 / (2 * 0.065)
            for i, body in enumerate(bodies):
                pose = body.mocap.set_pose.call_args.args[1]
                np.testing.assert_allclose(pose, [i, 1.5, -0.065, 0, math.sin(half), 0, math.cos(half)])

    def test_effect_statistics_use_real_samples_and_ordered_recovery(self):
        import types

        import numpy as np

        tree = ast.parse((Path(__file__).parent / "conveyor_acceptance.py").read_text())
        cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "AcceptanceMonitor")
        method = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == "metrics")
        namespace = {"math": math}
        exec(compile(ast.Module(body=[method], type_ignores=[]), "<metrics>", "exec"), namespace)
        position = np.array([-1.0, -1.5, 0.1])
        cargo = types.SimpleNamespace(
            get_pose=lambda data: position, get_linear_velocity=lambda data: np.array([0.7, 0, 0])
        )
        effects = dict(
            max_low_slip_m_s=0.0,
            min_loaded_return_m_s=0.65,
            max_station_clear_return_m_s=0.0,
            given_loaded_samples=0,
            coupled_loaded_samples=0,
            min_loaded_contact_torque_nm=0.0,
            low_slip_samples=0,
            min_given_loaded_cargo_m_s=None,
            max_given_loaded_cargo_m_s=None,
            recovery_events=[],
        )
        obj = types.SimpleNamespace(
            data=types.SimpleNamespace(dof_vel=np.array([6.5]), dof_pos=np.array([0.05, 0.0])),
            demo=types.SimpleNamespace(contact_torque=lambda: -0.3),
            return_speed=lambda: 0.1 * float(obj.data.dof_vel[0]),
            given_lift=0,
            coupled_lift=1,
            cargos=[cargo],
            time=2.0,
            last_effect_sample=-1.0,
            effects=effects,
            travel=np.zeros(1),
            active_loading=None,
            pending_recovery=None,
        )
        metrics = namespace["metrics"]
        metrics(obj)
        self.assertEqual(effects["min_given_loaded_cargo_m_s"], 0.7)
        metrics(obj)
        self.assertEqual(effects["given_loaded_samples"], 1)
        self.assertEqual(effects["recovery_events"], [])
        position[:2] = [1.0, 1.5]
        obj.data.dof_pos[1] = 0.05
        obj.data.dof_vel[0] = 3.0
        obj.time = 3.0
        metrics(obj)
        position[:2] = [0.0, 1.5]
        obj.data.dof_pos[1] = 0
        obj.data.dof_vel[0] = 4.0
        obj.time = 4.0
        metrics(obj)
        self.assertEqual(effects["recovery_events"], [])
        obj.data.dof_vel[0] = 6.5
        obj.time = 5.0
        metrics(obj)
        self.assertEqual(effects["min_loaded_contact_torque_nm"], -0.3)
        event = effects["recovery_events"][0]
        self.assertEqual((event["loaded_at_s"], event["cleared_at_s"], event["recovered_at_s"]), (3.0, 4.0, 5.0))

    def test_local_assets_exist(self):
        for asset in self.root.findall("asset/*"):
            if path := asset.get("file"):
                self.assertTrue((ROOT / path).is_file(), path)

    def test_authored_metal_palette_and_hdr_environment(self):
        for name, metallic, roughness in (("alloy", 0.82, 0.29), ("steel", 0.9, 0.23), ("frame", 0.45, 0.34)):
            actual = self.root.find(f"asset/material[@name='industrial_{name}']")
            self.assertAlmostEqual(float(actual.get("metallic")), metallic)
            self.assertAlmostEqual(float(actual.get("roughness")), roughness)
        texture = self.root.find("asset/texture[@type='envhdr']")
        self.assertIsNotNone(texture)
        self.assertGreater(float(self.root.find("visual/map").get("envmapintensity")), 0)
        self.assertTrue((ROOT / texture.get("file")).read_bytes().startswith(b"#?RADIANCE"))


if __name__ == "__main__":
    unittest.main()
