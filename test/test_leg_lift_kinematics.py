"""腿部升降离线 URDF 运动学回归测试。"""

from __future__ import annotations

import math
from pathlib import Path
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET


REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "scripts"))

from leg_lift_kinematics import (  # noqa: E402
    JOINT_NAMES,
    LegLiftKinematics,
    LegLiftModelError,
    LegLiftTargetError,
)


class LegLiftKinematicsTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.kinematics = LegLiftKinematics.from_urdf(
            REPO_ROOT / "galbot_one_golf.urdf"
        )

    def test_zero_pose_and_height_range_come_from_root_urdf(self) -> None:
        solution = self.kinematics.solve(self.kinematics.min_height_m)
        self.assertAlmostEqual(0.5254987464303502, solution.height_m, places=10)
        self.assertAlmostEqual(1.1736288957500665, self.kinematics.max_height_m, places=9)
        self.assertEqual({name: 0.0 for name in JOINT_NAMES}, solution.joints)
        self.assertEqual(
            "galbot-leg-lift-urdf-preview-v1",
            self.kinematics.mechanism_version,
        )

    def test_full_lift_range_preserves_xy_attitude_and_joint_limits(self) -> None:
        previous = {name: -math.inf for name in JOINT_NAMES}
        minimum, maximum = self.kinematics.height_range_m
        reference_x, reference_y, _ = self.kinematics.reference_position
        for index in range(101):
            height = minimum + (maximum - minimum) * index / 100.0
            solution = self.kinematics.solve(height)
            pose = self.kinematics.forward(*solution.joints.values())
            self.assertAlmostEqual(reference_x, pose.x_m, places=9)
            self.assertAlmostEqual(reference_y, pose.y_m, places=9)
            self.assertAlmostEqual(height, pose.height_m, places=9)
            self.assertLessEqual(pose.orientation_error_rad, 1e-8)
            for name, value in solution.joints.items():
                limit = self.kinematics.joint_limits[name]
                self.assertGreaterEqual(value, limit.lower)
                self.assertLessEqual(value, limit.upper)
                self.assertGreaterEqual(value, previous[name])
                previous[name] = value

        endpoint = self.kinematics.solve(maximum)
        self.assertLessEqual(endpoint.joint1, 0.9374)
        self.assertAlmostEqual(0.9374, endpoint.joint1, places=9)

    def test_nonfinite_and_out_of_range_targets_are_rejected(self) -> None:
        minimum, maximum = self.kinematics.height_range_m
        for value in (True, math.nan, math.inf, -math.inf, minimum - 0.01, maximum + 0.01):
            with self.subTest(value=value), self.assertRaises(LegLiftTargetError):
                self.kinematics.solve(value)

    def test_incompatible_axis_and_broken_chain_are_rejected(self) -> None:
        for mutation, expected in (
            (("leg_joint2", "axis", "xyz", "1 0 0"), "世界轴"),
            (("leg_joint3", "parent", "link", "wrong_link"), "关节链不连续"),
        ):
            with self.subTest(mutation=mutation), tempfile.TemporaryDirectory() as directory:
                tree = ET.parse(REPO_ROOT / "galbot_one_golf.urdf")
                joint_name, child_tag, attribute, value = mutation
                joint = next(
                    item
                    for item in tree.getroot().findall("joint")
                    if item.get("name") == joint_name
                )
                child = joint.find(child_tag)
                self.assertIsNotNone(child)
                child.set(attribute, value)  # type: ignore[union-attr]
                path = Path(directory) / "invalid.urdf"
                tree.write(path, encoding="utf-8", xml_declaration=True)
                with self.assertRaisesRegex(LegLiftModelError, expected):
                    LegLiftKinematics.from_urdf(path)


if __name__ == "__main__":
    unittest.main()
