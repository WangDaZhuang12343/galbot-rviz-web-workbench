#!/usr/bin/env python3
"""Validate GUI joint states and optionally expose a guarded trajectory output."""

from __future__ import annotations

import csv
from dataclasses import dataclass
import json
import math
from pathlib import Path
import time
from typing import Mapping, Sequence
import xml.etree.ElementTree as ET

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


@dataclass(frozen=True)
class JointLimit:
    lower: float | None
    upper: float | None
    velocity: float | None
    commandable: bool = True


@dataclass(frozen=True)
class ValidatedSample:
    names: tuple[str, ...]
    positions: tuple[float, ...]
    velocities: tuple[float, ...]
    efforts: tuple[float, ...]
    ignored_names: tuple[str, ...] = ()

    def position_map(self) -> dict[str, float]:
        return dict(zip(self.names, self.positions))


class SampleValidationError(ValueError):
    """An incoming joint sample is unsafe or structurally invalid."""


def _finite_float(value: str | float, label: str) -> float:
    try:
        result = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{label} 不是有效数字") from exc
    if not math.isfinite(result):
        raise ValueError(f"{label} 不是有限数")
    return result


def parse_joint_limits(robot_description: str) -> dict[str, JointLimit]:
    """Parse finite position and velocity limits from a URDF string."""
    try:
        robot = ET.fromstring(robot_description)
    except ET.ParseError as exc:
        raise ValueError(f"robot_description 不是有效 URDF：{exc}") from exc
    if robot.tag != "robot":
        raise ValueError(f"URDF 根标签应为 robot，实际为 {robot.tag}")

    result: dict[str, JointLimit] = {}
    for joint in robot.findall("joint"):
        joint_type = joint.attrib.get("type", "").strip()
        if joint_type == "fixed":
            continue
        name = joint.attrib.get("name", "").strip()
        if not name:
            raise ValueError("URDF 中存在无名称的可动关节")
        if name in result:
            raise ValueError(f"URDF 中的关节名称重复：{name}")

        limit = joint.find("limit")
        if limit is None:
            raise ValueError(f"关节 {name} 缺少 limit")
        velocity_text = limit.attrib.get("velocity")
        velocity = (
            _finite_float(velocity_text, f"{name}.velocity")
            if velocity_text is not None
            else None
        )
        if velocity is not None and velocity <= 0.0:
            raise ValueError(f"关节 {name} 的速度上限必须大于 0")

        if joint_type == "continuous":
            lower = None
            upper = None
        else:
            if "lower" not in limit.attrib or "upper" not in limit.attrib:
                raise ValueError(f"关节 {name} 缺少 lower 或 upper 限位")
            lower = _finite_float(limit.attrib["lower"], f"{name}.lower")
            upper = _finite_float(limit.attrib["upper"], f"{name}.upper")
            if lower > upper:
                raise ValueError(f"关节 {name} 的 lower 大于 upper")

        result[name] = JointLimit(
            lower=lower,
            upper=upper,
            velocity=velocity,
            commandable=joint.find("mimic") is None and velocity is not None,
        )

    if not result:
        raise ValueError("URDF 中没有可动关节")
    return result


def _validated_optional_values(
    values: Sequence[float],
    names: Sequence[str],
    keep_indices: Sequence[int],
    label: str,
) -> tuple[float, ...]:
    if not values:
        return ()
    if len(values) != len(names):
        raise SampleValidationError(
            f"{label} 数量 {len(values)} 与 name 数量 {len(names)} 不一致"
        )
    converted = tuple(float(value) for value in values)
    if not all(math.isfinite(value) for value in converted):
        raise SampleValidationError(f"{label} 包含 NaN 或 Infinity")
    return tuple(converted[index] for index in keep_indices)


def validate_sample(
    limits: Mapping[str, JointLimit],
    names: Sequence[str],
    positions: Sequence[float],
    velocities: Sequence[float] = (),
    efforts: Sequence[float] = (),
    *,
    reject_unknown: bool = False,
) -> ValidatedSample:
    """Validate one JointState-like sample and remove unknown joint names."""
    if not names:
        raise SampleValidationError("关节状态没有 name")
    if len(names) != len(positions):
        raise SampleValidationError(
            f"position 数量 {len(positions)} 与 name 数量 {len(names)} 不一致"
        )
    if any(not name for name in names):
        raise SampleValidationError("关节状态包含空名称")
    if len(set(names)) != len(names):
        raise SampleValidationError("关节状态包含重复名称")

    converted_positions = tuple(float(value) for value in positions)
    if not all(math.isfinite(value) for value in converted_positions):
        raise SampleValidationError("position 包含 NaN 或 Infinity")

    keep_indices = [index for index, name in enumerate(names) if name in limits]
    if not keep_indices:
        raise SampleValidationError("关节状态中没有 URDF 已知关节")
    ignored_names = tuple(name for name in names if name not in limits)
    if reject_unknown and ignored_names:
        raise SampleValidationError(
            f"关节状态包含 URDF 未知关节：{', '.join(ignored_names)}"
        )

    known_names: list[str] = []
    known_positions: list[float] = []
    for index in keep_indices:
        name = names[index]
        position = converted_positions[index]
        joint_limit = limits[name]
        if joint_limit.lower is not None and position < joint_limit.lower:
            raise SampleValidationError(
                f"{name}={position:.6f} 低于下限 {joint_limit.lower:.6f}"
            )
        if joint_limit.upper is not None and position > joint_limit.upper:
            raise SampleValidationError(
                f"{name}={position:.6f} 高于上限 {joint_limit.upper:.6f}"
            )
        known_names.append(name)
        known_positions.append(position)

    return ValidatedSample(
        names=tuple(known_names),
        positions=tuple(known_positions),
        velocities=_validated_optional_values(
            velocities, names, keep_indices, "velocity"
        ),
        efforts=_validated_optional_values(efforts, names, keep_indices, "effort"),
        ignored_names=ignored_names,
    )


class CommandRateLimiter:
    """Keep a baseline and limit each commanded joint by its URDF velocity."""

    def __init__(
        self,
        limits: Mapping[str, JointLimit],
        velocity_scale: float,
        max_interval: float,
    ) -> None:
        if not math.isfinite(velocity_scale) or not 0.0 < velocity_scale <= 1.0:
            raise ValueError("velocity_scale 必须在 (0, 1] 内")
        if not math.isfinite(max_interval) or max_interval <= 0.0:
            raise ValueError("max_interval 必须大于 0")
        self._limits = dict(limits)
        self._velocity_scale = velocity_scale
        self._max_interval = max_interval
        self._positions: dict[str, float] | None = None
        self._last_time: float | None = None

    @property
    def armed(self) -> bool:
        return self._positions is not None

    def arm(self, baseline: Mapping[str, float], now: float) -> None:
        if not baseline:
            raise ValueError("解锁基线不能为空")
        if not math.isfinite(now):
            raise ValueError("解锁时间必须是有限数")
        checked: dict[str, float] = {}
        for name, value in baseline.items():
            if name not in self._limits:
                continue
            if not self._limits[name].commandable:
                continue
            position = float(value)
            if not math.isfinite(position):
                raise ValueError(f"解锁基线 {name} 不是有限数")
            limit = self._limits[name]
            if limit.lower is not None and position < limit.lower:
                raise ValueError(f"解锁基线 {name} 低于关节下限")
            if limit.upper is not None and position > limit.upper:
                raise ValueError(f"解锁基线 {name} 高于关节上限")
            checked[name] = position
        if not checked:
            raise ValueError("解锁基线没有 URDF 已知关节")
        self._positions = checked
        self._last_time = now

    def disarm(self) -> None:
        self._positions = None
        self._last_time = None

    def step(self, target: Mapping[str, float], now: float) -> dict[str, float] | None:
        if self._positions is None or self._last_time is None:
            return None
        if not math.isfinite(now):
            raise ValueError("命令时间必须是有限数")
        elapsed = max(0.0, min(now - self._last_time, self._max_interval))
        result = dict(self._positions)
        for name, raw_target in target.items():
            if name not in result or name not in self._limits:
                continue
            desired = float(raw_target)
            if not math.isfinite(desired):
                raise ValueError(f"目标 {name} 不是有限数")
            limit = self._limits[name]
            if limit.velocity is None:
                continue
            max_delta = limit.velocity * self._velocity_scale * elapsed
            delta = max(-max_delta, min(desired - result[name], max_delta))
            next_position = result[name] + delta
            if limit.lower is not None:
                next_position = max(limit.lower, next_position)
            if limit.upper is not None:
                next_position = min(limit.upper, next_position)
            result[name] = next_position
        self._positions = result
        self._last_time = now
        return dict(result)


class CsvRecorder:
    def __init__(self, path: str, joint_names: Sequence[str]) -> None:
        self._handle = None
        self._writer = None
        self._joint_names = tuple(joint_names)
        if not path:
            return
        output = Path(path).expanduser()
        if not output.parent.is_dir():
            raise ValueError(f"CSV 目录不存在：{output.parent}")
        needs_header = not output.exists() or output.stat().st_size == 0
        expected_header = (
            "ros_stamp_sec",
            "ros_stamp_nanosec",
            *self._joint_names,
        )
        if not needs_header:
            with output.open("r", encoding="utf-8", newline="") as existing:
                actual_header = tuple(next(csv.reader(existing), ()))
            if actual_header != expected_header:
                raise ValueError(f"CSV 表头与当前机器人关节不一致：{output}")
        self._handle = output.open("a", encoding="utf-8", newline="")
        self._writer = csv.writer(self._handle)
        if needs_header:
            self._writer.writerow(expected_header)
            self._handle.flush()

    @property
    def enabled(self) -> bool:
        return self._writer is not None

    def write(self, stamp, sample: ValidatedSample) -> None:
        if self._writer is None or self._handle is None:
            return
        positions = sample.position_map()
        self._writer.writerow(
            (
                stamp.sec,
                stamp.nanosec,
                *(positions.get(name, "") for name in self._joint_names),
            )
        )
        self._handle.flush()

    def close(self) -> None:
        handle = self._handle
        self._handle = None
        self._writer = None
        if handle is not None:
            handle.close()


class JointStateBridge(Node):
    def __init__(
        self,
        *,
        parameter_overrides: Sequence[Parameter] | None = None,
    ) -> None:
        super().__init__(
            "joint_state_bridge", parameter_overrides=list(parameter_overrides or ())
        )

        def declare_read_only(name: str, value) -> None:
            self.declare_parameter(
                name, value, ParameterDescriptor(read_only=True)
            )

        declare_read_only("robot_description", "")
        declare_read_only("input_topic", "galbot/joint_states_gui")
        declare_read_only(
            "validated_topic",
            "galbot/joint_workbench/validated_joint_states",
        )
        declare_read_only(
            "command_topic",
            "galbot/joint_workbench/trajectory_preview",
        )
        declare_read_only("status_topic", "galbot/joint_workbench/status")
        declare_read_only(
            "enable_service", "galbot/joint_workbench/enable_preview"
        )
        declare_read_only("allow_trajectory_output", False)
        declare_read_only("command_joints", "")
        declare_read_only("reject_unknown_joints", True)
        declare_read_only("velocity_scale", 0.2)
        declare_read_only("max_rate_interval", 0.1)
        declare_read_only("input_timeout", 0.5)
        declare_read_only("trajectory_duration", 0.2)
        declare_read_only("csv_path", "")

        robot_description = str(
            self.get_parameter("robot_description").get_parameter_value().string_value
        )
        self._limits = parse_joint_limits(robot_description)
        self._state_joint_order = tuple(self._limits)
        commandable_joints = {
            name for name, limit in self._limits.items() if limit.commandable
        }
        command_joints_value = str(self.get_parameter("command_joints").value)
        self._command_joint_order = tuple(
            name.strip() for name in command_joints_value.split(",") if name.strip()
        )
        if len(self._command_joint_order) != len(set(self._command_joint_order)):
            raise ValueError("command_joints 不能包含重复关节")
        invalid_command_joints = set(self._command_joint_order) - commandable_joints
        if invalid_command_joints:
            raise ValueError(
                "command_joints 包含未知、fixed 或 mimic 关节："
                + ", ".join(sorted(invalid_command_joints))
            )
        self._command_joint_set = set(self._command_joint_order)
        self._allow_trajectory_output = bool(
            self.get_parameter("allow_trajectory_output").value
        )
        self._reject_unknown_joints = bool(
            self.get_parameter("reject_unknown_joints").value
        )
        velocity_scale = float(self.get_parameter("velocity_scale").value)
        max_rate_interval = float(self.get_parameter("max_rate_interval").value)
        self._input_timeout = float(self.get_parameter("input_timeout").value)
        if not math.isfinite(self._input_timeout) or self._input_timeout <= 0.0:
            raise ValueError("input_timeout 必须大于 0")
        self._trajectory_duration = float(
            self.get_parameter("trajectory_duration").value
        )
        if (
            not math.isfinite(self._trajectory_duration)
            or self._trajectory_duration < max_rate_interval
            or self._trajectory_duration > 60.0
        ):
            raise ValueError(
                "trajectory_duration 必须位于 [max_rate_interval, 60.0] 秒，"
                "避免轨迹隐含速度越限或持续时间异常"
            )
        self._limiter = CommandRateLimiter(
            self._limits, velocity_scale, max_rate_interval
        )
        self._recorder = CsvRecorder(
            str(self.get_parameter("csv_path").value), self._state_joint_order
        )

        input_topic = str(self.get_parameter("input_topic").value)
        validated_topic = str(self.get_parameter("validated_topic").value)
        command_topic = str(self.get_parameter("command_topic").value)
        status_topic = str(self.get_parameter("status_topic").value)
        enable_service = str(self.get_parameter("enable_service").value)
        resolved_topics = {
            self.resolve_topic_name(topic)
            for topic in (input_topic, validated_topic, command_topic, status_topic)
        }
        if len(resolved_topics) != 4:
            raise ValueError(
                "input_topic、validated_topic、command_topic 和 status_topic 必须互不相同"
            )

        self._validated_publisher = self.create_publisher(
            JointState, validated_topic, 10
        )
        self._command_publisher = self.create_publisher(
            JointTrajectory, command_topic, 10
        )
        status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._status_publisher = self.create_publisher(String, status_topic, status_qos)
        self._subscription = self.create_subscription(
            JointState, input_topic, self._on_joint_state, 10
        )
        self._enable_server = self.create_service(
            SetBool, enable_service, self._on_enable_output
        )
        self._status_timer = self.create_timer(0.2, self._on_status_timer)

        self._last_sample: ValidatedSample | None = None
        self._last_sample_time: float | None = None
        self._accepted_count = 0
        self._rejected_count = 0
        self._last_error = ""
        self._last_ignored_names: tuple[str, ...] = ()
        self._last_preview: dict[str, float] | None = None
        self._publish_status()
        self.get_logger().info(
            f"关节桥接已启动：{len(self._limits)} 个可动关节，"
            f"轨迹预览许可={'开' if self._allow_trajectory_output else '关'}，当前未解锁"
        )

    def _now_seconds(self) -> float:
        return time.monotonic()

    def _on_joint_state(self, message: JointState) -> None:
        try:
            sample = validate_sample(
                self._limits,
                message.name,
                message.position,
                message.velocity,
                message.effort,
                reject_unknown=self._reject_unknown_joints,
            )
        except (SampleValidationError, TypeError, ValueError) as exc:
            self._rejected_count += 1
            self._last_error = str(exc)
            self._limiter.disarm()
            self._last_preview = None
            self._last_sample = None
            self._last_sample_time = None
            self.get_logger().warning(f"已拒绝关节状态：{exc}")
            self._publish_status()
            return

        validated = JointState()
        validated.header = message.header
        if validated.header.stamp.sec == 0 and validated.header.stamp.nanosec == 0:
            validated.header.stamp = self.get_clock().now().to_msg()
        validated.name = list(sample.names)
        validated.position = list(sample.positions)
        validated.velocity = list(sample.velocities)
        validated.effort = list(sample.efforts)
        self._validated_publisher.publish(validated)

        self._last_sample = sample
        sample_time = self._now_seconds()
        self._last_sample_time = sample_time
        self._accepted_count += 1
        self._last_error = ""
        self._last_ignored_names = sample.ignored_names
        try:
            self._recorder.write(validated.header.stamp, sample)
        except (OSError, csv.Error) as exc:
            self._limiter.disarm()
            self._last_preview = None
            self._last_sample = None
            self._last_sample_time = None
            self._last_error = f"CSV 记录失败，轨迹预览已锁定：{exc}"
            try:
                self._recorder.close()
            except OSError:
                pass
            self.get_logger().error(self._last_error)
            self._publish_status()
            return

        after_recording = self._now_seconds()
        if after_recording - sample_time > self._input_timeout:
            self._limiter.disarm()
            self._last_preview = None
            self._last_error = "CSV 写入阻塞超过输入时限，轨迹预览已锁定"
            self.get_logger().warning(self._last_error)
            self._publish_status()
            return

        missing_command_joints = self._command_joint_set - set(sample.names)
        if self._limiter.armed and missing_command_joints:
            self._limiter.disarm()
            self._last_preview = None
            self._last_error = (
                f"有效状态缺少 {len(missing_command_joints)} 个命令关节，轨迹输出自动锁定"
            )
            self.get_logger().warning(self._last_error)
            self._publish_status()
            return

        limited = self._limiter.step(sample.position_map(), sample_time)
        if limited is not None and self._last_preview is not None:
            changed = any(
                abs(limited[name] - self._last_preview[name]) > 1.0e-12
                for name in limited
            )
            if changed:
                self._publish_command(limited)
                self._last_preview = dict(limited)

    def _publish_command(self, positions: Mapping[str, float]) -> None:
        trajectory = JointTrajectory()
        trajectory.header.stamp = self.get_clock().now().to_msg()
        trajectory.joint_names = [
            name for name in self._command_joint_order if name in positions
        ]
        point = JointTrajectoryPoint()
        point.positions = [positions[name] for name in trajectory.joint_names]
        seconds = int(self._trajectory_duration)
        point.time_from_start.sec = seconds
        point.time_from_start.nanosec = int(
            (self._trajectory_duration - seconds) * 1_000_000_000
        )
        trajectory.points = [point]
        self._command_publisher.publish(trajectory)

    def _on_enable_output(self, request: SetBool.Request, response: SetBool.Response):
        if not request.data:
            self._limiter.disarm()
            self._last_preview = None
            response.success = True
            response.message = "轨迹预览输出已锁定"
            self._publish_status()
            return response
        if not self._allow_trajectory_output:
            response.success = False
            response.message = "启动参数 allow_trajectory_output=false，拒绝解锁"
            return response
        if not self._command_joint_order:
            response.success = False
            response.message = "command_joints 为空，拒绝解锁"
            return response
        if self._last_sample is None:
            response.success = False
            response.message = "尚未收到有效关节状态，拒绝解锁"
            return response

        now = self._now_seconds()
        if (
            self._last_sample_time is None
            or now - self._last_sample_time > self._input_timeout
        ):
            response.success = False
            response.message = "最近的有效关节状态已超时，拒绝解锁"
            return response
        missing_command_joints = self._command_joint_set - set(self._last_sample.names)
        if missing_command_joints:
            response.success = False
            response.message = (
                f"关节状态缺少 {len(missing_command_joints)} 个命令关节，拒绝解锁"
            )
            return response

        if self._limiter.armed:
            response.success = True
            response.message = "轨迹预览已经解锁，保持现有限速基线"
            return response

        baseline = {
            name: self._last_sample.position_map()[name]
            for name in self._command_joint_order
        }
        self._limiter.arm(baseline, now)
        self._last_preview = dict(baseline)
        response.success = True
        response.message = (
            f"轨迹预览已解锁，以当前 {len(baseline)} 个关节为 GUI 基线"
        )
        self._publish_status()
        return response

    def _on_status_timer(self) -> None:
        if self._limiter.armed:
            now = self._now_seconds()
            if (
                self._last_sample_time is None
                or now - self._last_sample_time > self._input_timeout
            ):
                self._limiter.disarm()
                self._last_preview = None
                self._last_error = "关节状态输入超时，轨迹预览自动锁定"
                self.get_logger().warning(self._last_error)
        self._publish_status()

    def _publish_status(self) -> None:
        message = String()
        message.data = json.dumps(
            {
                "allow_trajectory_output": self._allow_trajectory_output,
                "preview_unlocked": self._limiter.armed,
                "command_joints": list(self._command_joint_order),
                "accepted_samples": self._accepted_count,
                "rejected_samples": self._rejected_count,
                "last_error": self._last_error,
                "ignored_joint_names": list(self._last_ignored_names),
                "csv_recording": self._recorder.enabled,
            },
            ensure_ascii=False,
            separators=(",", ":"),
        )
        self._status_publisher.publish(message)

    def destroy_node(self) -> bool:
        self._limiter.disarm()
        self._last_preview = None
        try:
            self._recorder.close()
        except OSError as exc:
            self.get_logger().error(f"关闭 CSV 记录文件失败：{exc}")
        return super().destroy_node()


def main(args: Sequence[str] | None = None) -> None:
    rclpy.init(args=args)
    node: JointStateBridge | None = None
    try:
        node = JointStateBridge()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
