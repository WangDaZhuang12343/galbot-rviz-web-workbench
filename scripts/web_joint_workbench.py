#!/usr/bin/env python3
"""Serve the local, simulation-only Galbot joint web workbench."""

from __future__ import annotations

import argparse
from collections import deque
import csv
from dataclasses import dataclass
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
import json
import mimetypes
from pathlib import Path
import threading
import time
from typing import Any, Mapping, Sequence
from urllib.parse import unquote, urlsplit

from joint_state_bridge import (
    JointLimit,
    SampleValidationError,
    parse_joint_limits,
    validate_sample,
)
from leg_lift_kinematics import (
    JOINT_NAMES as LEG_LIFT_JOINT_NAMES,
    LegLiftKinematics,
    LegLiftModelError,
    LegLiftTargetError,
)


DEFAULT_HOST = "127.0.0.1"
DEFAULT_PORT = 9000
MAX_REQUEST_BODY = 64 * 1024
DEFAULT_HISTORY_LIMIT = 1000
MAX_HISTORY_LIMIT = 10_000
LEG_LIFT_PREVIEW_SAMPLES = 129
# Standard visual mesh: base_link plane to the highest head vertex, minus
# the leg_joint4 endpoint height. The linked lift keeps this offset constant.
OVERALL_HEIGHT_OFFSET_M = 0.5138745434130545
PACKAGE_NAME = "galbot_one_golf_description"


class DuplicateJsonKeyError(ValueError):
    """A JSON object contains a duplicate key."""


class RequestError(ValueError):
    def __init__(self, status: int, code: str, message: str) -> None:
        super().__init__(message)
        self.status = status
        self.code = code
        self.message = message


class RevisionConflictError(RuntimeError):
    """A write was based on an older in-memory target-state revision."""

    def __init__(self, current_revision: int, state: dict[str, Any]) -> None:
        super().__init__("状态版本已变化")
        self.current_revision = current_revision
        self.state = state


@dataclass(frozen=True)
class StateSnapshot:
    timestamp: float
    revision: int
    positions: dict[str, float]


def _group_for_joint(name: str) -> str:
    if name.startswith("left_arm_joint"):
        return "left_arm"
    if name.startswith("right_arm_joint"):
        return "right_arm"
    if name.startswith("head_joint"):
        return "head"
    if name.startswith("leg_joint"):
        return "leg"
    return "other"


def _initial_position(limit: JointLimit) -> float:
    value = 0.0
    if limit.lower is not None:
        value = max(value, limit.lower)
    if limit.upper is not None:
        value = min(value, limit.upper)
    return value


def _object_without_duplicates(pairs: Sequence[tuple[str, Any]]) -> dict[str, Any]:
    result: dict[str, Any] = {}
    for key, value in pairs:
        if key in result:
            raise DuplicateJsonKeyError(f"JSON 字段重复：{key}")
        result[key] = value
    return result


def _reject_json_constant(value: str) -> None:
    raise ValueError(f"JSON 不允许非有限数：{value}")


class JointWorkbench:
    """Thread-safe in-memory joint state with no ROS or hardware output path."""

    def __init__(self, urdf_path: Path, history_limit: int = DEFAULT_HISTORY_LIMIT):
        if not 1 <= history_limit <= MAX_HISTORY_LIMIT:
            raise ValueError(
                f"history_limit 必须在 1 到 {MAX_HISTORY_LIMIT} 之间"
            )
        self.urdf_path = urdf_path.resolve(strict=True)
        self.limits = parse_joint_limits(
            self.urdf_path.read_text(encoding="utf-8")
        )
        self.leg_lift = LegLiftKinematics.from_urdf(self.urdf_path)
        self._leg_lift_preview_curve = self._build_leg_lift_preview_curve()
        self.joint_names = tuple(self.limits)
        self._positions = {
            name: _initial_position(limit) for name, limit in self.limits.items()
        }
        self._revision = 0
        self._updated_at = time.time()
        self._history: deque[StateSnapshot] = deque(maxlen=history_limit)
        self._history.append(
            StateSnapshot(self._updated_at, self._revision, dict(self._positions))
        )
        self._lock = threading.RLock()

    @property
    def history_limit(self) -> int:
        return self._history.maxlen or 0

    def joints_payload(self) -> dict[str, Any]:
        with self._lock:
            joints = [
                {
                    "name": name,
                    "group": _group_for_joint(name),
                    "lower": limit.lower,
                    "upper": limit.upper,
                    "velocity": limit.velocity,
                    "value": self._positions[name],
                }
                for name, limit in self.limits.items()
            ]
            return {
                "count": len(joints),
                "revision": self._revision,
                "joints": joints,
            }

    def state_payload(self) -> dict[str, Any]:
        with self._lock:
            return self._state_payload_locked()

    def _state_payload_locked(self) -> dict[str, Any]:
        return {
            "revision": self._revision,
            "updated_at": self._updated_at,
            "positions": dict(self._positions),
            "state_kind": "simulation_target",
            "history_count": len(self._history),
            "history_limit": self.history_limit,
            "ros_connected": False,
            "hardware_output": False,
        }

    def _check_revision_locked(self, base_revision: int | None) -> None:
        if base_revision is not None and base_revision != self._revision:
            raise RevisionConflictError(
                self._revision,
                self._state_payload_locked(),
            )

    def _record_update_locked(self, updated: Sequence[str]) -> dict[str, Any]:
        self._revision += 1
        self._updated_at = time.time()
        self._history.append(
            StateSnapshot(
                self._updated_at,
                self._revision,
                dict(self._positions),
            )
        )
        payload = self._state_payload_locked()
        payload["updated"] = list(updated)
        return payload

    def update(
        self,
        names: Sequence[str],
        values: Sequence[float],
        *,
        base_revision: int | None = None,
    ) -> dict[str, Any]:
        sample = validate_sample(
            self.limits,
            names,
            values,
            reject_unknown=True,
        )
        with self._lock:
            self._check_revision_locked(base_revision)
            for name, value in zip(sample.names, sample.positions):
                self._positions[name] = value
            return self._record_update_locked(sample.names)

    def leg_lift_payload(self) -> dict[str, Any]:
        with self._lock:
            payload = self._leg_lift_payload_locked(
                tuple(self._positions[name] for name in LEG_LIFT_JOINT_NAMES),
                state_kind="simulation_target",
            )
            payload["preview_curve"] = {
                "interpolation": "linear_preview_only",
                "sample_count": len(self._leg_lift_preview_curve),
                "samples": self._leg_lift_preview_curve,
            }
            return payload

    def _build_leg_lift_preview_curve(self) -> list[dict[str, Any]]:
        minimum, maximum = self.leg_lift.height_range_m
        samples = []
        for index in range(LEG_LIFT_PREVIEW_SAMPLES):
            height = minimum + (maximum - minimum) * index / (
                LEG_LIFT_PREVIEW_SAMPLES - 1
            )
            solution = self.leg_lift.solve(height)
            samples.append(
                {
                    "height_m": solution.height_m,
                    "joints": solution.joints,
                }
            )
        return samples

    def _leg_lift_payload_locked(
        self,
        angles: Sequence[float],
        *,
        state_kind: str,
    ) -> dict[str, Any]:
        pose, position_error, on_manifold = self.leg_lift.evaluate(*angles)
        minimum, maximum = self.leg_lift.height_range_m
        return {
            "id": "leg-lift",
            "mechanism_version": self.leg_lift.mechanism_version,
            "mode": "preview_only",
            "state_kind": state_kind,
            "reference_frame": self.leg_lift.reference_frame,
            "endpoint": self.leg_lift.endpoint,
            "unit": "m",
            "revision": self._revision,
            "height_m": pose.height_m,
            "height_range_m": {"min": minimum, "max": maximum},
            "overall_height_m": pose.height_m + OVERALL_HEIGHT_OFFSET_M,
            "overall_height_range_m": {
                "min": minimum + OVERALL_HEIGHT_OFFSET_M,
                "max": maximum + OVERALL_HEIGHT_OFFSET_M,
            },
            "overall_height_definition": {
                "reference": "base_link_plane",
                "target": "standard_visual_mesh_top",
                "offset_m": OVERALL_HEIGHT_OFFSET_M,
                "estimated": True,
            },
            "joints": dict(zip(LEG_LIFT_JOINT_NAMES, angles)),
            "on_manifold": on_manifold,
            "position_error_m": position_error,
            "orientation_error_rad": pose.orientation_error_rad,
            "source": "urdf_kinematics_preview",
            "calibrated": False,
            "calibration": {
                "kind": "offline_urdf_kinematics",
                "calibrated": False,
                "hardware_calibrated": False,
                "description": "离线 URDF 运动学推导，非实机标定",
            },
            "source_detail": {
                "kind": "urdf_kinematics_preview",
                "model": self.urdf_path.name,
                "joint_chain": [*LEG_LIFT_JOINT_NAMES, "leg_joint4"],
            },
            "ros_connected": False,
            "hardware_output": False,
        }

    def set_leg_lift(
        self,
        height_m: float,
        *,
        base_revision: int,
        preview: bool,
    ) -> dict[str, Any]:
        solution = self.leg_lift.solve(height_m)
        angles = tuple(solution.joints[name] for name in LEG_LIFT_JOINT_NAMES)
        sample = validate_sample(
            self.limits,
            LEG_LIFT_JOINT_NAMES,
            angles,
            reject_unknown=True,
        )
        angles = sample.positions
        # Revision comparison, three-axis mutation, history append, and response
        # snapshot share one lock so stale requests can never be replayed midway.
        with self._lock:
            self._check_revision_locked(base_revision)
            if preview:
                return {
                    "committed": False,
                    "mechanism": self._leg_lift_payload_locked(
                        angles,
                        state_kind="simulation_preview",
                    ),
                    "state": self._state_payload_locked(),
                }
            for name, value in zip(LEG_LIFT_JOINT_NAMES, angles):
                self._positions[name] = value
            state = self._record_update_locked(LEG_LIFT_JOINT_NAMES)
            return {
                "committed": True,
                "mechanism": self._leg_lift_payload_locked(
                    angles,
                    state_kind="simulation_target",
                ),
                "state": state,
            }

    def export_csv(self) -> bytes:
        with self._lock:
            history = tuple(self._history)
            joint_names = self.joint_names
        output = io.StringIO(newline="")
        writer = csv.writer(output, lineterminator="\n")
        writer.writerow(("timestamp", "revision", *joint_names))
        for snapshot in history:
            writer.writerow(
                (
                    f"{snapshot.timestamp:.9f}",
                    snapshot.revision,
                    *(snapshot.positions[name] for name in joint_names),
                )
            )
        return output.getvalue().encode("utf-8")


def _parse_base_revision(value: Any, *, required: bool) -> int | None:
    if value is None and not required:
        return None
    if isinstance(value, bool) or not isinstance(value, int) or value < 0:
        requirement = "必填的非负整数" if required else "非负整数"
        raise RequestError(400, "invalid_payload", f"base_revision 必须是{requirement}")
    return value


def _parse_updates(payload: Any) -> tuple[list[str], list[float], int | None]:
    if not isinstance(payload, dict):
        raise RequestError(400, "invalid_payload", "请求体必须是 JSON 对象")
    fields = set(payload)
    if "base_revision" not in payload:
        raise RequestError(
            400,
            "invalid_payload",
            "请求体必须包含 base_revision",
        )
    base_revision = _parse_base_revision(payload["base_revision"], required=True)
    update_fields = fields - {"base_revision"}
    if update_fields == {"joints"}:
        updates = payload["joints"]
        if not isinstance(updates, list) or not updates:
            raise RequestError(
                400, "invalid_payload", "joints 必须是非空数组"
            )
        names: list[str] = []
        values: list[float] = []
        for index, update in enumerate(updates):
            if not isinstance(update, dict) or set(update) != {"name", "value"}:
                raise RequestError(
                    400,
                    "invalid_payload",
                    f"joints[{index}] 必须只包含 name 和 value",
                )
            name = update["name"]
            value = update["value"]
            if not isinstance(name, str) or not name:
                raise RequestError(
                    400, "invalid_payload", f"joints[{index}].name 必须是非空字符串"
                )
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise RequestError(
                    400, "invalid_payload", f"joints[{index}].value 必须是数字"
                )
            names.append(name)
            values.append(float(value))
        return names, values, base_revision

    if update_fields == {"positions"}:
        positions = payload["positions"]
        if not isinstance(positions, dict) or not positions:
            raise RequestError(
                400, "invalid_payload", "positions 必须是非空对象"
            )
        names = []
        values = []
        for name, value in positions.items():
            if not name:
                raise RequestError(400, "invalid_payload", "关节名称不能为空")
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise RequestError(
                    400, "invalid_payload", f"positions.{name} 必须是数字"
                )
            names.append(name)
            values.append(float(value))
        return names, values, base_revision

    raise RequestError(
        400,
        "invalid_payload",
        "请求体必须包含 joints 或 positions 以及 base_revision",
    )


def _parse_leg_lift_request(payload: Any) -> tuple[float, int, bool]:
    if not isinstance(payload, dict):
        raise RequestError(400, "invalid_payload", "请求体必须是 JSON 对象")
    if not {"height_m", "base_revision"} <= set(payload) or not set(payload) <= {
        "height_m",
        "base_revision",
        "preview",
    }:
        raise RequestError(
            400,
            "invalid_payload",
            "请求体必须包含 height_m 和 base_revision，并可选包含 preview",
        )
    height = payload["height_m"]
    if isinstance(height, bool) or not isinstance(height, (int, float)):
        raise RequestError(400, "invalid_payload", "height_m 必须是数字")
    base_revision = _parse_base_revision(payload["base_revision"], required=True)
    preview = payload.get("preview", False)
    if not isinstance(preview, bool):
        raise RequestError(400, "invalid_payload", "preview 必须是布尔值")
    assert base_revision is not None
    return float(height), base_revision, preview


def make_handler(workbench: JointWorkbench, repository_root: Path):
    repository_root = repository_root.resolve(strict=True)
    expected_urdf = (repository_root / "galbot_one_golf.urdf").resolve(strict=True)
    if workbench.urdf_path != expected_urdf:
        raise ValueError("工作台 URDF 必须是项目根目录的 galbot_one_golf.urdf")
    web_root = (repository_root / "web").resolve(strict=True)
    meshes_root = (repository_root / "meshes").resolve(strict=True)
    if not web_root.is_dir():
        raise ValueError(f"web 静态资源路径不是目录：{web_root}")
    if not meshes_root.is_dir():
        raise ValueError(f"meshes 模型资源路径不是目录：{meshes_root}")
    urdf_path = workbench.urdf_path

    def asset_targets(installed_root: Path, name: str) -> tuple[Path, ...]:
        targets = [installed_root]
        source_root = (urdf_path.parent / name).resolve(strict=True)
        if not source_root.is_dir():
            raise ValueError(f"{name} 模型资源路径不是目录：{source_root}")
        if source_root not in targets:
            targets.append(source_root)
        return tuple(targets)

    web_targets = asset_targets(web_root, "web")
    meshes_targets = asset_targets(meshes_root, "meshes")

    class WorkbenchHandler(BaseHTTPRequestHandler):
        server_version = "GalbotJointWorkbench/1.0"
        sys_version = ""
        protocol_version = "HTTP/1.1"
        _allowed_origin: str | None = None

        def do_GET(self) -> None:  # noqa: N802
            self._dispatch_get(send_body=True)

        def do_HEAD(self) -> None:  # noqa: N802
            self._dispatch_get(send_body=False)

        def do_POST(self) -> None:  # noqa: N802
            # Closing POST connections prevents an unread rejected body from being
            # interpreted as a second request on the same HTTP/1.1 connection.
            self.close_connection = True
            try:
                self._allowed_origin = self._check_same_origin()
                path = urlsplit(self.path).path
                if path not in ("/api/joints", "/api/mechanisms/leg-lift"):
                    raise RequestError(404, "not_found", "接口不存在")
                content_type = self.headers.get("Content-Type", "")
                if content_type.split(";", 1)[0].strip().lower() != "application/json":
                    raise RequestError(
                        415,
                        "unsupported_media_type",
                        "Content-Type 必须是 application/json",
                    )
                if self.headers.get("Transfer-Encoding"):
                    raise RequestError(
                        400, "unsupported_transfer_encoding", "不支持分块请求体"
                    )
                length_values = self.headers.get_all("Content-Length", [])
                if not length_values:
                    raise RequestError(411, "length_required", "缺少 Content-Length")
                if len(length_values) != 1:
                    raise RequestError(
                        400, "invalid_content_length", "Content-Length 不能重复"
                    )
                length_text = length_values[0]
                try:
                    length = int(length_text)
                except ValueError as exc:
                    raise RequestError(
                        400, "invalid_content_length", "Content-Length 无效"
                    ) from exc
                if length < 0:
                    raise RequestError(
                        400, "invalid_content_length", "Content-Length 无效"
                    )
                if length > MAX_REQUEST_BODY:
                    self.close_connection = True
                    raise RequestError(
                        413,
                        "payload_too_large",
                        f"请求体不能超过 {MAX_REQUEST_BODY} 字节",
                    )
                raw_body = self.rfile.read(length)
                try:
                    payload = json.loads(
                        raw_body.decode("utf-8"),
                        object_pairs_hook=_object_without_duplicates,
                        parse_constant=_reject_json_constant,
                    )
                except (UnicodeDecodeError, json.JSONDecodeError, ValueError) as exc:
                    raise RequestError(400, "invalid_json", f"JSON 无效：{exc}") from exc
                try:
                    if path == "/api/joints":
                        names, values, base_revision = _parse_updates(payload)
                        response = workbench.update(
                            names,
                            values,
                            base_revision=base_revision,
                        )
                    else:
                        height, base_revision, preview = _parse_leg_lift_request(
                            payload
                        )
                        response = workbench.set_leg_lift(
                            height,
                            base_revision=base_revision,
                            preview=preview,
                        )
                except RequestError:
                    raise
                except RevisionConflictError:
                    raise
                except LegLiftTargetError as exc:
                    raise RequestError(
                        422, "invalid_mechanism_target", str(exc)
                    ) from exc
                except LegLiftModelError as exc:
                    raise RequestError(
                        500, "mechanism_model_error", str(exc)
                    ) from exc
                except (
                    SampleValidationError,
                    OverflowError,
                    TypeError,
                    ValueError,
                ) as exc:
                    raise RequestError(
                        422, "invalid_joint_update", str(exc)
                    ) from exc
                self._send_json(200, response)
            except RevisionConflictError as exc:
                self._send_revision_conflict(exc)
            except RequestError as exc:
                self._send_request_error(exc)

        def do_OPTIONS(self) -> None:  # noqa: N802
            try:
                self._allowed_origin = self._check_same_origin()
                if urlsplit(self.path).path not in (
                    "/api/joints",
                    "/api/mechanisms/leg-lift",
                ):
                    raise RequestError(404, "not_found", "接口不存在")
                self.send_response(204)
                self.send_header("Allow", "OPTIONS, POST")
                self.send_header("Access-Control-Allow-Methods", "POST")
                self.send_header("Access-Control-Allow-Headers", "Content-Type")
                self.send_header("Content-Length", "0")
                self._send_common_headers(cache=False)
                self.end_headers()
            except RequestError as exc:
                self._send_request_error(exc)

        def do_PUT(self) -> None:  # noqa: N802
            self._method_not_allowed()

        def do_PATCH(self) -> None:  # noqa: N802
            self._method_not_allowed()

        def do_DELETE(self) -> None:  # noqa: N802
            self._method_not_allowed()

        def _method_not_allowed(self) -> None:
            try:
                self._allowed_origin = self._check_same_origin()
                self.send_response(405)
                self.send_header("Allow", "GET, HEAD, OPTIONS, POST")
                self._send_json_headers(
                    {"error": {"code": "method_not_allowed", "message": "方法不允许"}}
                )
            except RequestError as exc:
                self._send_request_error(exc)

        def _dispatch_get(self, *, send_body: bool) -> None:
            try:
                self._allowed_origin = self._check_same_origin()
                path = urlsplit(self.path).path
                if path == "/health":
                    self._send_json(
                        200,
                        {
                            "status": "ok",
                            "joint_count": len(workbench.joint_names),
                            "ros_connected": False,
                            "hardware_output": False,
                        },
                        send_body=send_body,
                    )
                    return
                if path == "/api/joints":
                    self._send_json(
                        200, workbench.joints_payload(), send_body=send_body
                    )
                    return
                if path == "/api/state":
                    self._send_json(
                        200, workbench.state_payload(), send_body=send_body
                    )
                    return
                if path == "/api/mechanisms/leg-lift":
                    self._send_json(
                        200,
                        workbench.leg_lift_payload(),
                        send_body=send_body,
                    )
                    return
                if path == "/api/export.csv":
                    body = workbench.export_csv()
                    self._send_bytes(
                        200,
                        body,
                        "text/csv; charset=utf-8",
                        send_body=send_body,
                        extra_headers={
                            "Content-Disposition": 'attachment; filename="galbot-joints.csv"'
                        },
                        cache=False,
                    )
                    return
                file_path = self._resolve_static_path(path)
                content_type = mimetypes.guess_type(file_path.name)[0]
                if file_path.suffix == ".urdf":
                    content_type = "application/xml"
                elif file_path.suffix == ".stl":
                    content_type = "model/stl"
                elif file_path.suffix == ".js":
                    content_type = "text/javascript"
                elif file_path.suffix == ".glb":
                    content_type = "model/gltf-binary"
                self._send_file(
                    200,
                    file_path,
                    content_type or "application/octet-stream",
                    send_body=send_body,
                    cache=True,
                )
            except RequestError as exc:
                self._send_request_error(exc, send_body=send_body)

        def _resolve_static_path(self, request_path: str) -> Path:
            try:
                decoded = unquote(request_path, errors="strict")
            except UnicodeError as exc:
                raise RequestError(400, "invalid_path", "路径编码无效") from exc
            if "\x00" in decoded or "\\" in decoded:
                raise RequestError(400, "invalid_path", "路径无效")

            root: Path
            allowed_targets: tuple[Path, ...]
            relative: str
            if decoded in ("/", "/index.html"):
                root, allowed_targets, relative = web_root, web_targets, "index.html"
            elif decoded == "/galbot_one_golf.urdf" or decoded == "/model/galbot_one_golf.urdf":
                return urdf_path
            elif decoded.startswith("/model/meshes/"):
                root, allowed_targets, relative = (
                    meshes_root,
                    meshes_targets,
                    decoded.removeprefix("/model/meshes/"),
                )
            elif decoded.startswith("/meshes/"):
                root, allowed_targets, relative = (
                    meshes_root,
                    meshes_targets,
                    decoded.removeprefix("/meshes/"),
                )
            elif decoded.startswith("/galbot_one_golf_description/meshes/"):
                root, allowed_targets, relative = (
                    meshes_root,
                    meshes_targets,
                    decoded.removeprefix("/galbot_one_golf_description/meshes/"),
                )
            elif decoded.startswith("/web/"):
                root, allowed_targets, relative = (
                    web_root,
                    web_targets,
                    decoded.removeprefix("/web/"),
                )
            elif decoded.startswith("/standard/"):
                root, allowed_targets, relative = (
                    web_root,
                    web_targets,
                    decoded.lstrip("/"),
                )
            else:
                root, allowed_targets, relative = (
                    web_root,
                    web_targets,
                    decoded.lstrip("/"),
                )

            candidate = (root / relative).resolve()
            if not any(
                candidate == target or candidate.is_relative_to(target)
                for target in allowed_targets
            ):
                raise RequestError(403, "path_forbidden", "禁止访问该路径")
            if not candidate.is_file():
                raise RequestError(404, "not_found", "文件不存在")
            return candidate

        def _send_file(
            self,
            status: int,
            path: Path,
            content_type: str,
            *,
            send_body: bool,
            cache: bool,
        ) -> None:
            try:
                source = path.open("rb")
                size = path.stat().st_size
            except OSError as exc:
                raise RequestError(404, "not_found", "文件不存在") from exc
            with source:
                self.send_response(status)
                self.send_header("Content-Type", content_type)
                self.send_header("Content-Length", str(size))
                self._send_common_headers(cache=cache)
                self.end_headers()
                if not send_body:
                    return
                while chunk := source.read(64 * 1024):
                    self.wfile.write(chunk)

        def _check_same_origin(self) -> str | None:
            origin = self.headers.get("Origin")
            if origin is None:
                return None
            host = self.headers.get("Host", "").lower()
            parsed = urlsplit(origin)
            valid = (
                parsed.scheme == "http"
                and parsed.netloc.lower() == host
                and parsed.path == ""
                and not parsed.query
                and not parsed.fragment
                and parsed.username is None
                and parsed.password is None
            )
            if not valid:
                raise RequestError(403, "cross_origin_forbidden", "仅允许同源请求")
            return origin

        def _send_request_error(
            self, error: RequestError, *, send_body: bool = True
        ) -> None:
            self._send_json(
                error.status,
                {"error": {"code": error.code, "message": error.message}},
                send_body=send_body,
            )

        def _send_revision_conflict(self, error: RevisionConflictError) -> None:
            self._send_json(
                409,
                {
                    "error": {
                        "code": "revision_conflict",
                        "message": str(error),
                        "current_revision": error.current_revision,
                    },
                    "state": error.state,
                },
            )

        def _send_json(
            self, status: int, payload: Mapping[str, Any], *, send_body: bool = True
        ) -> None:
            body = json.dumps(
                payload,
                ensure_ascii=False,
                allow_nan=False,
                separators=(",", ":"),
            ).encode("utf-8")
            self._send_bytes(
                status,
                body,
                "application/json; charset=utf-8",
                send_body=send_body,
                cache=False,
            )

        def _send_json_headers(self, payload: Mapping[str, Any]) -> None:
            body = json.dumps(
                payload, ensure_ascii=False, allow_nan=False, separators=(",", ":")
            ).encode("utf-8")
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self._send_common_headers(cache=False)
            self.end_headers()
            self.wfile.write(body)

        def _send_bytes(
            self,
            status: int,
            body: bytes,
            content_type: str,
            *,
            send_body: bool,
            cache: bool,
            extra_headers: Mapping[str, str] | None = None,
        ) -> None:
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            for name, value in (extra_headers or {}).items():
                self.send_header(name, value)
            self._send_common_headers(cache=cache)
            self.end_headers()
            if send_body:
                self.wfile.write(body)

        def _send_common_headers(self, *, cache: bool) -> None:
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Referrer-Policy", "same-origin")
            self.send_header("Cache-Control", "public, max-age=60" if cache else "no-store")
            if self._allowed_origin is not None:
                self.send_header("Access-Control-Allow-Origin", self._allowed_origin)
                self.send_header("Vary", "Origin")

    return WorkbenchHandler


class WorkbenchHttpServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def discover_repository_root() -> Path:
    """Find source-tree assets, then fall back to an installed ament share."""
    source_root = Path(__file__).resolve().parents[1]
    if (source_root / "galbot_one_golf.urdf").is_file():
        return source_root

    try:
        from ament_index_python.packages import get_package_share_directory
    except ImportError as exc:
        raise FileNotFoundError(
            "未找到源码模型，且 ament_index_python 不可用；请通过 --root 指定项目目录"
        ) from exc

    try:
        share_root = Path(get_package_share_directory(PACKAGE_NAME)).resolve()
    except Exception as exc:
        raise FileNotFoundError(
            f"未找到 {PACKAGE_NAME} 的安装目录；请通过 --root 指定项目目录"
        ) from exc
    if not (share_root / "galbot_one_golf.urdf").is_file():
        raise FileNotFoundError(
            f"安装目录缺少 galbot_one_golf.urdf：{share_root}"
        )
    return share_root


def create_server(
    repository_root: Path | None = None,
    host: str = DEFAULT_HOST,
    port: int = DEFAULT_PORT,
    history_limit: int = DEFAULT_HISTORY_LIMIT,
) -> WorkbenchHttpServer:
    repository_root = (repository_root or discover_repository_root()).resolve(
        strict=True
    )
    workbench = JointWorkbench(
        repository_root / "galbot_one_golf.urdf",
        history_limit=history_limit,
    )
    return WorkbenchHttpServer(
        (host, port), make_handler(workbench, repository_root)
    )


def main() -> None:
    parser = argparse.ArgumentParser(description="Galbot 本地关节网页工作台")
    parser.add_argument("--host", default=DEFAULT_HOST)
    parser.add_argument("--port", type=int, default=DEFAULT_PORT)
    parser.add_argument("--history-limit", type=int, default=DEFAULT_HISTORY_LIMIT)
    parser.add_argument(
        "--root",
        "--repository-root",
        dest="root",
        type=Path,
        help="项目源码目录或安装后的包 share 目录",
    )
    args = parser.parse_args()
    server = create_server(
        args.root,
        host=args.host,
        port=args.port,
        history_limit=args.history_limit,
    )
    actual_host, actual_port = server.server_address[:2]
    print(f"Galbot 关节工作台：http://{actual_host}:{actual_port}", flush=True)
    print("仅本机仿真内存数据，不连接 ROS 或实机。", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
