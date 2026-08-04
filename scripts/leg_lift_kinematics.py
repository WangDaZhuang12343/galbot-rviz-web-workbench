#!/usr/bin/env python3
"""Offline URDF kinematics for the Galbot three-joint leg lift preview."""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import xml.etree.ElementTree as ET


MECHANISM_VERSION = "galbot-leg-lift-urdf-preview-v1"
JOINT_NAMES = ("leg_joint1", "leg_joint2", "leg_joint3")
ENDPOINT_JOINT = "leg_joint4"
REFERENCE_FRAME = "base_link"
_GEOMETRY_TOLERANCE = 1e-6
_SOLUTION_TOLERANCE = 1e-8


class LegLiftModelError(ValueError):
    """The URDF does not match the supported planar leg mechanism."""


class LegLiftTargetError(ValueError):
    """A requested lift height cannot be represented by the preview model."""


@dataclass(frozen=True)
class JointRange:
    lower: float
    upper: float


@dataclass(frozen=True)
class LegPose:
    x_m: float
    y_m: float
    height_m: float
    orientation_error_rad: float


@dataclass(frozen=True)
class LegLiftSolution:
    height_m: float
    joint1: float
    joint2: float
    joint3: float
    position_error_m: float
    orientation_error_rad: float

    @property
    def joints(self) -> dict[str, float]:
        return dict(zip(JOINT_NAMES, (self.joint1, self.joint2, self.joint3)))


@dataclass(frozen=True)
class _UrdfJoint:
    name: str
    joint_type: str
    parent: str
    child: str
    origin: tuple[tuple[float, ...], ...]
    axis: tuple[float, float, float] | None
    limit: JointRange | None


def _finite(value: str | float, label: str) -> float:
    try:
        result = float(value)
    except (TypeError, ValueError) as exc:
        raise LegLiftModelError(f"{label} 不是有效数字") from exc
    if not math.isfinite(result):
        raise LegLiftModelError(f"{label} 不是有限数")
    return result


def _vector(text: str | None, label: str, default: str) -> tuple[float, float, float]:
    parts = (text if text is not None else default).split()
    if len(parts) != 3:
        raise LegLiftModelError(f"{label} 必须包含 3 个数字")
    return tuple(_finite(value, label) for value in parts)  # type: ignore[return-value]


def _identity() -> tuple[tuple[float, ...], ...]:
    return (
        (1.0, 0.0, 0.0, 0.0),
        (0.0, 1.0, 0.0, 0.0),
        (0.0, 0.0, 1.0, 0.0),
        (0.0, 0.0, 0.0, 1.0),
    )


def _multiply(
    left: tuple[tuple[float, ...], ...],
    right: tuple[tuple[float, ...], ...],
) -> tuple[tuple[float, ...], ...]:
    return tuple(
        tuple(sum(left[row][k] * right[k][column] for k in range(4)) for column in range(4))
        for row in range(4)
    )


def _origin_transform(node: ET.Element, label: str) -> tuple[tuple[float, ...], ...]:
    origin = node.find("origin")
    xyz = _vector(origin.get("xyz") if origin is not None else None, f"{label}.xyz", "0 0 0")
    roll, pitch, yaw = _vector(
        origin.get("rpy") if origin is not None else None,
        f"{label}.rpy",
        "0 0 0",
    )
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    # URDF rpy is a fixed-axis Rz(yaw) * Ry(pitch) * Rx(roll) rotation.
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, xyz[0]),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, xyz[1]),
        (-sp, cp * sr, cp * cr, xyz[2]),
        (0.0, 0.0, 0.0, 1.0),
    )


def _axis_rotation(axis: tuple[float, float, float], angle: float) -> tuple[tuple[float, ...], ...]:
    x, y, z = axis
    cosine = math.cos(angle)
    sine = math.sin(angle)
    complement = 1.0 - cosine
    return (
        (
            cosine + x * x * complement,
            x * y * complement - z * sine,
            x * z * complement + y * sine,
            0.0,
        ),
        (
            y * x * complement + z * sine,
            cosine + y * y * complement,
            y * z * complement - x * sine,
            0.0,
        ),
        (
            z * x * complement - y * sine,
            z * y * complement + x * sine,
            cosine + z * z * complement,
            0.0,
        ),
        (0.0, 0.0, 0.0, 1.0),
    )


def _position(transform: tuple[tuple[float, ...], ...]) -> tuple[float, float, float]:
    return transform[0][3], transform[1][3], transform[2][3]


def _transform_vector(
    transform: tuple[tuple[float, ...], ...], vector: tuple[float, float, float]
) -> tuple[float, float, float]:
    return tuple(
        sum(transform[row][column] * vector[column] for column in range(3))
        for row in range(3)
    )  # type: ignore[return-value]


def _distance(first: tuple[float, ...], second: tuple[float, ...]) -> float:
    return math.sqrt(sum((left - right) ** 2 for left, right in zip(first, second)))


def _parse_joint(node: ET.Element) -> _UrdfJoint:
    name = node.get("name", "").strip()
    joint_type = node.get("type", "").strip()
    parent_node = node.find("parent")
    child_node = node.find("child")
    if not name or not joint_type or parent_node is None or child_node is None:
        raise LegLiftModelError("URDF 关节缺少 name、type、parent 或 child")
    parent = parent_node.get("link", "").strip()
    child = child_node.get("link", "").strip()
    if not parent or not child:
        raise LegLiftModelError(f"关节 {name} 的 parent 或 child 为空")

    axis: tuple[float, float, float] | None = None
    limit: JointRange | None = None
    if joint_type != "fixed":
        axis_node = node.find("axis")
        if axis_node is None:
            raise LegLiftModelError(f"关节 {name} 缺少 axis")
        axis = _vector(axis_node.get("xyz"), f"{name}.axis", "1 0 0")
        length = math.sqrt(sum(value * value for value in axis))
        if abs(length - 1.0) > _GEOMETRY_TOLERANCE:
            raise LegLiftModelError(f"关节 {name} 的 axis 必须是单位向量")
        axis = tuple(value / length for value in axis)  # type: ignore[assignment]
        limit_node = node.find("limit")
        if limit_node is None or "lower" not in limit_node.attrib or "upper" not in limit_node.attrib:
            raise LegLiftModelError(f"关节 {name} 缺少 lower 或 upper 限位")
        lower = _finite(limit_node.get("lower", ""), f"{name}.lower")
        upper = _finite(limit_node.get("upper", ""), f"{name}.upper")
        if lower > upper:
            raise LegLiftModelError(f"关节 {name} 的 lower 大于 upper")
        limit = JointRange(lower, upper)

    return _UrdfJoint(
        name=name,
        joint_type=joint_type,
        parent=parent,
        child=child,
        origin=_origin_transform(node, name),
        axis=axis,
        limit=limit,
    )


class LegLiftKinematics:
    """Solve a fixed-X/Y, fixed-attitude leg lift from the repository URDF."""

    mechanism_version = MECHANISM_VERSION
    joint_names = JOINT_NAMES
    endpoint = "leg_joint4_origin"
    reference_frame = REFERENCE_FRAME

    def __init__(
        self,
        *,
        urdf_path: Path,
        base_transform: tuple[tuple[float, ...], ...],
        joints: tuple[_UrdfJoint, _UrdfJoint, _UrdfJoint, _UrdfJoint],
    ) -> None:
        self.urdf_path = urdf_path
        self._base_transform = base_transform
        self._joints = joints
        self.joint_limits = {
            joint.name: joint.limit for joint in joints[:3] if joint.limit is not None
        }

        transforms: list[tuple[tuple[float, ...], ...]] = []
        transform = base_transform
        for joint in joints:
            transform = _multiply(transform, joint.origin)
            transforms.append(transform)
        positions = tuple(_position(item) for item in transforms)
        axes = tuple(
            _transform_vector(transform, joint.axis or (0.0, 0.0, 0.0))
            for transform, joint in zip(transforms[:3], joints[:3])
        )
        expected_axes = ((0.0, 1.0, 0.0), (0.0, -1.0, 0.0), (0.0, 1.0, 0.0))
        for joint, actual, expected in zip(joints[:3], axes, expected_axes):
            if _distance(actual, expected) > _GEOMETRY_TOLERANCE:
                raise LegLiftModelError(
                    f"关节 {joint.name} 的世界轴不满足 +Y/-Y/+Y 平面机构假设"
                )
        if max(abs(point[1] - positions[0][1]) for point in positions) > _GEOMETRY_TOLERANCE:
            raise LegLiftModelError("leg_joint1 到 leg_joint4 的原点不共 X-Z 平面")

        self._p1, self._p2, self._p3, self._reference_position = positions
        self._reference_rotation = tuple(tuple(row[:3]) for row in transforms[3][:3])
        first_vector = (
            self._p2[0] - self._p1[0],
            self._p2[2] - self._p1[2],
        )
        second_vector = (
            self._p3[0] - self._p2[0],
            self._p3[2] - self._p2[2],
        )
        self._terminal_vector = (
            self._reference_position[0] - self._p3[0],
            self._reference_position[1] - self._p3[1],
            self._reference_position[2] - self._p3[2],
        )
        self._length1 = math.hypot(*first_vector)
        self._length2 = math.hypot(*second_vector)
        if min(self._length1, self._length2) <= _GEOMETRY_TOLERANCE:
            raise LegLiftModelError("腿部前两段长度必须大于零")
        self._alpha1 = math.atan2(first_vector[1], first_vector[0])
        self._alpha2 = math.atan2(second_vector[1], second_vector[0])
        self._delta0 = self._alpha2 - self._alpha1
        if not -math.pi < self._delta0 < 0.0:
            raise LegLiftModelError("零位必须位于受支持的负肘构型")
        self._target_x = self._p3[0] - self._p1[0]

        for name, joint_range in self.joint_limits.items():
            if not joint_range.lower - _SOLUTION_TOLERANCE <= 0.0 <= joint_range.upper + _SOLUTION_TOLERANCE:
                raise LegLiftModelError(f"关节 {name} 的零位不在限位内")

        self.min_height_m = self._reference_position[2]
        geometric_z = math.sqrt(
            max(0.0, (self._length1 + self._length2) ** 2 - self._target_x**2)
        )
        geometric_max = self._p1[2] + self._terminal_vector[2] + geometric_z
        if geometric_max <= self.min_height_m:
            raise LegLiftModelError("腿部机构没有向上的可行升降区间")
        self.max_height_m = self._find_max_height(geometric_max)

        zero_solution = self.solve(self.min_height_m)
        if max(abs(value) for value in zero_solution.joints.values()) > _SOLUTION_TOLERANCE:
            raise LegLiftModelError("URDF 零位与腿部升降解析模型不一致")

    @classmethod
    def from_urdf(cls, urdf_path: str | Path) -> "LegLiftKinematics":
        path = Path(urdf_path).resolve(strict=True)
        try:
            root = ET.parse(path).getroot()
        except ET.ParseError as exc:
            raise LegLiftModelError(f"URDF XML 无效：{exc}") from exc
        if root.tag != "robot":
            raise LegLiftModelError("URDF 根标签必须是 robot")

        joints: dict[str, _UrdfJoint] = {}
        by_child: dict[str, _UrdfJoint] = {}
        for node in root.findall("joint"):
            joint = _parse_joint(node)
            if joint.name in joints:
                raise LegLiftModelError(f"URDF 关节名称重复：{joint.name}")
            if joint.child in by_child:
                raise LegLiftModelError(f"URDF link 存在多个父关节：{joint.child}")
            joints[joint.name] = joint
            by_child[joint.child] = joint

        missing = [name for name in (*JOINT_NAMES, ENDPOINT_JOINT) if name not in joints]
        if missing:
            raise LegLiftModelError(f"URDF 缺少腿部关节：{', '.join(missing)}")
        chain = tuple(joints[name] for name in (*JOINT_NAMES, ENDPOINT_JOINT))
        for joint in chain:
            if joint.joint_type != "revolute":
                raise LegLiftModelError(f"关节 {joint.name} 必须是 revolute")
        for previous, following in zip(chain, chain[1:]):
            if previous.child != following.parent:
                raise LegLiftModelError(
                    f"关节链不连续：{previous.name} -> {following.name}"
                )

        upstream: list[_UrdfJoint] = []
        current_link = chain[0].parent
        visited: set[str] = set()
        while current_link != REFERENCE_FRAME:
            if current_link in visited:
                raise LegLiftModelError("base_link 到 leg_joint1 的关节链存在循环")
            visited.add(current_link)
            joint = by_child.get(current_link)
            if joint is None:
                raise LegLiftModelError(
                    f"无法从 {REFERENCE_FRAME} 到达 {chain[0].name}"
                )
            if joint.joint_type != "fixed":
                raise LegLiftModelError(
                    f"腿部基座上游关节 {joint.name} 必须是 fixed"
                )
            upstream.append(joint)
            current_link = joint.parent

        base_transform = _identity()
        for joint in reversed(upstream):
            base_transform = _multiply(base_transform, joint.origin)
        return cls(urdf_path=path, base_transform=base_transform, joints=chain)  # type: ignore[arg-type]

    @property
    def height_range_m(self) -> tuple[float, float]:
        return self.min_height_m, self.max_height_m

    @property
    def reference_position(self) -> tuple[float, float, float]:
        return self._reference_position

    def _angles_for_height(self, height_m: float) -> tuple[float, float, float]:
        target_z = height_m - self._p1[2] - self._terminal_vector[2]
        cosine_delta = (
            self._target_x**2
            + target_z**2
            - self._length1**2
            - self._length2**2
        ) / (2.0 * self._length1 * self._length2)
        if cosine_delta < -1.0 - _SOLUTION_TOLERANCE or cosine_delta > 1.0 + _SOLUTION_TOLERANCE:
            raise LegLiftTargetError("目标高度超出腿部几何可达范围")
        cosine_delta = min(1.0, max(-1.0, cosine_delta))
        delta = -math.acos(cosine_delta)
        direction = math.atan2(target_z, self._target_x)
        theta1 = direction - math.atan2(
            self._length2 * math.sin(delta),
            self._length1 + self._length2 * math.cos(delta),
        )
        joint1 = self._alpha1 - theta1
        joint2 = delta - self._delta0
        joint3 = joint2 - joint1
        return tuple(0.0 if abs(value) < 1e-12 else value for value in (joint1, joint2, joint3))  # type: ignore[return-value]

    def _within_limits(self, angles: tuple[float, float, float]) -> bool:
        return all(
            self.joint_limits[name].lower
            <= value
            <= self.joint_limits[name].upper
            for name, value in zip(JOINT_NAMES, angles)
        )

    def _find_max_height(self, geometric_max: float) -> float:
        previous = self._angles_for_height(self.min_height_m)
        seen_invalid = False
        for index in range(1, 257):
            height = self.min_height_m + (
                geometric_max - self.min_height_m
            ) * index / 256.0
            angles = self._angles_for_height(height)
            if any(current + _SOLUTION_TOLERANCE < last for current, last in zip(angles, previous)):
                raise LegLiftModelError("腿部升降分支在可达区间内不是单调的")
            valid = self._within_limits(angles)
            if seen_invalid and valid:
                raise LegLiftModelError("腿部升降限位没有形成连续区间")
            seen_invalid = seen_invalid or not valid
            previous = angles

        if self._within_limits(self._angles_for_height(geometric_max)):
            return geometric_max
        lower = self.min_height_m
        upper = geometric_max
        for _ in range(80):
            middle = (lower + upper) / 2.0
            if self._within_limits(self._angles_for_height(middle)):
                lower = middle
            else:
                upper = middle
        return lower

    def forward(self, joint1: float, joint2: float, joint3: float) -> LegPose:
        values = tuple(float(value) for value in (joint1, joint2, joint3))
        if not all(math.isfinite(value) for value in values):
            raise LegLiftTargetError("腿部关节角必须是有限数")
        transform = self._base_transform
        for joint, value in zip(self._joints[:3], values):
            transform = _multiply(transform, joint.origin)
            transform = _multiply(transform, _axis_rotation(joint.axis or (0.0, 0.0, 1.0), value))
        transform = _multiply(transform, self._joints[3].origin)
        position = _position(transform)

        relative_trace = 0.0
        for row in range(3):
            for column in range(3):
                relative_trace += self._reference_rotation[row][column] * transform[row][column]
        cosine_angle = min(1.0, max(-1.0, (relative_trace - 1.0) / 2.0))
        return LegPose(
            x_m=position[0],
            y_m=position[1],
            height_m=position[2],
            orientation_error_rad=math.acos(cosine_angle),
        )

    def solve(self, height_m: float) -> LegLiftSolution:
        if isinstance(height_m, bool):
            raise LegLiftTargetError("目标高度必须是数字")
        try:
            target = float(height_m)
        except (TypeError, ValueError) as exc:
            raise LegLiftTargetError("目标高度必须是数字") from exc
        if not math.isfinite(target):
            raise LegLiftTargetError("目标高度必须是有限数")
        if target < self.min_height_m - _SOLUTION_TOLERANCE or target > self.max_height_m + _SOLUTION_TOLERANCE:
            raise LegLiftTargetError(
                f"目标高度 {target:.6f} m 超出范围 "
                f"[{self.min_height_m:.6f}, {self.max_height_m:.6f}] m"
            )
        target = min(self.max_height_m, max(self.min_height_m, target))
        angles = self._angles_for_height(target)
        if not self._within_limits(angles):
            raise LegLiftTargetError("目标高度对应关节角超出 URDF 限位")
        pose = self.forward(*angles)
        position_error = math.hypot(
            pose.x_m - self._reference_position[0],
            pose.y_m - self._reference_position[1],
        )
        height_error = abs(pose.height_m - target)
        if (
            position_error > _SOLUTION_TOLERANCE
            or height_error > _SOLUTION_TOLERANCE
            or pose.orientation_error_rad > _SOLUTION_TOLERANCE
        ):
            raise LegLiftModelError("腿部解析解未通过 URDF 正向运动学复核")
        return LegLiftSolution(
            height_m=target,
            joint1=angles[0],
            joint2=angles[1],
            joint3=angles[2],
            position_error_m=position_error,
            orientation_error_rad=pose.orientation_error_rad,
        )

    def evaluate(self, joint1: float, joint2: float, joint3: float) -> tuple[LegPose, float, bool]:
        pose = self.forward(joint1, joint2, joint3)
        position_error = math.hypot(
            pose.x_m - self._reference_position[0],
            pose.y_m - self._reference_position[1],
        )
        on_manifold = (
            position_error <= _SOLUTION_TOLERANCE
            and pose.orientation_error_rad <= _SOLUTION_TOLERANCE
        )
        return pose, position_error, on_manifold
