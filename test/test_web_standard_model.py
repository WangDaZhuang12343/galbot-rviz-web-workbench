#!/usr/bin/env python3

import hashlib
import json
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]
STANDARD_ROOT = ROOT / "web" / "standard"


def file_sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        while chunk := stream.read(1024 * 1024):
            digest.update(chunk)
    return digest.hexdigest()


class WebStandardModelTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.manifest = json.loads(
            (STANDARD_ROOT / "manifest.json").read_text(encoding="utf-8")
        )
        cls.standard_robot = ET.parse(
            STANDARD_ROOT / "galbot_one_golf.urdf"
        ).getroot()
        cls.source_robot = ET.parse(ROOT / "galbot_one_golf.urdf").getroot()

    def test_manifest_files_match_size_and_hash(self):
        entries = self.manifest["meshes"]
        self.assertEqual(23, len(entries))
        self.assertEqual(
            self.manifest["total_bytes"],
            sum(entry["bytes"] for entry in entries),
        )
        for entry in entries:
            with self.subTest(link=entry["link"]):
                relative = Path(entry["file"])
                self.assertFalse(relative.is_absolute())
                self.assertNotIn("..", relative.parts)
                mesh = STANDARD_ROOT / relative
                self.assertTrue(mesh.is_file())
                self.assertEqual(entry["bytes"], mesh.stat().st_size)
                self.assertEqual(entry["sha256"], file_sha256(mesh))

    def test_urdf_visuals_use_manifested_standard_meshes(self):
        expected = {entry["file"] for entry in self.manifest["meshes"]}
        actual = {
            mesh.attrib["filename"]
            for mesh in self.standard_robot.findall("link/visual/geometry/mesh")
        }
        self.assertEqual(expected, actual)

    def test_standard_model_preserves_joint_contract(self):
        def signature(element):
            return (
                element.tag,
                tuple(sorted(element.attrib.items())),
                tuple(signature(child) for child in element),
            )

        def joints(robot):
            return {
                joint.attrib["name"]: signature(joint)
                for joint in robot.findall("joint")
            }

        source = joints(self.source_robot)
        standard = joints(self.standard_robot)
        self.assertEqual(source, standard)
        movable = [
            joint
            for joint in self.standard_robot.findall("joint")
            if joint.attrib.get("type") not in ("fixed", "floating")
        ]
        self.assertEqual(21, len(movable))

    def test_license_and_source_revision_are_recorded(self):
        source = self.manifest["official_source"]
        self.assertEqual("Apache-2.0", source["license"])
        self.assertRegex(source["revision"], r"^[0-9a-f]{40}$")
        license_text = (STANDARD_ROOT / "LICENSE").read_text(encoding="utf-8")
        self.assertIn("Apache License", license_text)


if __name__ == "__main__":
    unittest.main()
