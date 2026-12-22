from __future__ import annotations

import hashlib
import json
import logging
import math
import os
import sqlite3
import threading
import time
import uuid
from copy import deepcopy
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Set, Tuple

from jsonschema import Draft202012Validator

from backend.engine.pathfinder import TerrainUnreachableError
from backend.engine.simulator import CollectionBusy, SimulationEngine
from backend.engine.task_summary import clean_message, terminal_summary
from backend.engine.terminal import VirtualTerminal
from backend.models import (
    CoopCommandRequest, CoopTaskRequest, CoopType, TaskRequest, TaskState, TaskType,
    TerminalType, WaypointAction, WaypointInput,
)

log = logging.getLogger(__name__)

PublishFn = Callable[[str, Dict[str, Any]], None]
COOP_OPERATION = "robot.coop_mission"
DWELL_OPERATION = "navigation.waypoint_dwell"
POSTURE_OPERATION = "robot.posture"
COOP_TERMINALS = ("ugv_01", "dog_01")
POSTURES = {
    "stand": "STAND", "crouch": "CROUCH", "tilt": "TILT_15",
    "STAND": "STAND", "CROUCH": "CROUCH", "TILT_15": "TILT_15",
}
CAPABILITY_SPECS = json.loads(Path(__file__).with_name("platform_v2_capabilities.json").read_text(encoding="utf-8"))


def capability_digest(bundle):
    return hashlib.sha256(canonical_json_bytes(bundle["param_schema"])).hexdigest()


def _dog_waypoint_bundle():
    bundle = deepcopy(CAPABILITY_SPECS[DWELL_OPERATION])
    waypoints = bundle["param_schema"]["properties"]["waypoints"]
    waypoints["description"] = "Ordered waypoints with optional dwell time."
    for key in ("lift_height_m", "gimbal_yaw_deg"):
        del waypoints["items"]["properties"][key]
        del bundle["ui_hints"]["waypoints"]["item_labels"][key]
        for point in waypoints["default"]:
            del point[key]
    bundle["ui_hints"]["waypoints"]["label"] = "多点停泊航点"
    bundle["policy"]["title"] = "机器狗多点停泊 (WAYPOINT_DWELL)"
    return bundle

ALIGN_STATE_CODES: Dict[str, int] = {
    "IDLE": 0,
    "ALIGNING": 1,
    "LOCKED": 2,
}

# 链路等级数值编码（MQTT measurement 的 value 是数值，字符串发不出去）：
# 优=2 / 中=1 / 差=0。link_grade 字符串本身不进 MQTT。
LINK_GRADE_CODES: Dict[str, int] = {
    "优": 2,
    "中": 1,
    "差": 0,
}


def terminal_id_to_node_id(terminal_id: str) -> str:
    return terminal_id.replace("_", "-")


def build_terminal_profile(terminal_id: str, term: VirtualTerminal) -> Dict[str, Any]:
    node_id = terminal_id_to_node_id(terminal_id)
    if term.terminal_type == TerminalType.UGV:
        return {
            "node_id": node_id,
            "device_id": terminal_id,
            "display_name": f"虚拟松灵 UMR 无人车 ({node_id})"[:128],
            "device_display_name": f"虚拟松灵 UMR ({terminal_id})"[:128],
            "model": "Virtual UGV UMR-Class（虚拟终端）"[:128],
            "static_config": {
                "chassis": "松灵 UMR 1:1 (0.82x0.52x0.46 m)",
                "deck": "0.70x0.70 m 外扩拓展载货台",
                "mast": "0.8-2.5 m 电动伸缩升降柱",
                "antenna": "双轴云台平板相控阵天线",
                "payload": "USRP B210 + 工控机",
            },
        }
    return {
        "node_id": node_id,
        "device_id": terminal_id,
        "display_name": f"虚拟四足机器狗 ({node_id})"[:128],
        "device_display_name": f"虚拟四足机器狗 ({terminal_id})"[:128],
        "model": "Virtual Quadruped（虚拟终端）"[:128],
        "static_config": {
            "platform": "四足机器狗 (Quadruped)",
            "mobility": "跨楼梯 / 斜坡 / 窄道全地形通行",
            "capabilities": ["TERRAIN_REACH", "AVOIDANCE_PATROL", "POSTURE_DEMO"],
            "coop_role": "先导协同节点",
        },
    }


def canonical_json_bytes(payload: Dict[str, Any]) -> bytes:
    """Exact platform/v2 canonical serialization for result_id SHA-256."""
    return json.dumps(
        payload,
        sort_keys=True,
        separators=(",", ":"),
        ensure_ascii=True,
        allow_nan=False,
    ).encode("utf-8")


def compute_result_id(result_payload: Dict[str, Any]) -> str:
    return hashlib.sha256(canonical_json_bytes(result_payload)).hexdigest()


DOG_WAYPOINT_BUNDLE = _dog_waypoint_bundle()


@dataclass
class PlatformV2Config:
    enabled: bool = False
    broker_host: str = "127.0.0.1"
    broker_port: int = 1883
    username: Optional[str] = None
    password: Optional[str] = None
    node_id: str = "virtual-robot-node-01"
    display_name: str = "虚拟多终端仿真节点 (V1)"
    yaw_unit: str = "deg"  # "deg" | "rad"
    heartbeat_interval_s: float = 1.0
    measurement_interval_s: float = 1.0
    result_retry_interval_s: float = 2.0

    @classmethod
    def from_env(cls) -> "PlatformV2Config":
        broker = os.getenv("PLATFORM_V2_BROKER", "").strip()
        if not broker:
            return cls(enabled=False)
        if ":" in broker:
            host, port_s = broker.rsplit(":", 1)
            port = int(port_s)
        else:
            host, port = broker, 1883
        return cls(
            enabled=True,
            broker_host=host,
            broker_port=port,
            username=os.getenv("PLATFORM_V2_USERNAME") or None,
            password=os.getenv("PLATFORM_V2_PASSWORD") or None,
            node_id=os.getenv("PLATFORM_V2_NODE_ID", "virtual-robot-node-01").strip(),
            display_name=os.getenv("PLATFORM_V2_DISPLAY_NAME", "虚拟多终端仿真节点 (V1)").strip(),
            yaw_unit=os.getenv("PLATFORM_V2_YAW_UNIT", "deg").strip().lower(),
        )


@dataclass
class _TaskRecord:
    task_id: str
    lease_token: str
    device_id: str
    terminal_id: str
    operation: str
    parameters: Dict[str, Any]
    status: str = "AUTH_PENDING"
    nonce: str = ""
    auth_requested_mono: float = 0.0
    started_mono: Optional[float] = None
    deadline_mono: float = 0.0
    result_payload: Optional[Dict[str, Any]] = None
    result_id: Optional[str] = None
    acked: bool = False
    last_result_sent_mono: float = 0.0
    sample_count: int = 0
    run_id: Optional[str] = None
    control_seq: int = 0
    paused_since_mono: Optional[float] = None
    paused_total_s: float = 0.0
    mission: Optional[_CoopMission] = None


@dataclass
class _CoopMission:
    mission_id: str
    participants: Dict[str, _TaskRecord]
    paused_by: Set[str]
    last_positions: Dict[str, Tuple[float, float, float]]
    distances: Dict[str, float]
    outcome: Optional[Tuple[str, Optional[str]]] = None
    metrics: Optional[Dict[str, Any]] = None


class PlatformV2ProtocolHandler:
    """Single-terminal independent platform/v2 protocol state machine."""

    def __init__(
        self,
        engine: SimulationEngine,
        config: PlatformV2Config,
        publish_fn: PublishFn,
        terminal_id: str = "ugv_01",
        boot_id: Optional[str] = None,
        join_coop: Optional[Callable] = None,
    ) -> None:
        self.engine = engine
        self.config = config
        self._publish = publish_fn
        self.terminal_id = terminal_id
        self.node_id = terminal_id_to_node_id(terminal_id)
        self.device_id = terminal_id
        self.boot_id = boot_id or f"boot-{self.node_id}-{uuid.uuid4().hex[:8]}"
        self._join_coop = join_coop
        self._lock = threading.RLock()

        self._tasks: Dict[str, _TaskRecord] = {}
        self._cancelled_before_exec: Set[Tuple[str, str]] = set()
        self._active_task_id: Optional[str] = None
        self._measurement_seq: Dict[Tuple[str, str], int] = {}
        term = self.engine.get_terminal(self.terminal_id)
        if term.terminal_type == TerminalType.QUADRUPED:
            capabilities = [DOG_WAYPOINT_BUNDLE, CAPABILITY_SPECS[POSTURE_OPERATION]]
        else:
            capabilities = [CAPABILITY_SPECS[DWELL_OPERATION]]
        if join_coop and terminal_id in COOP_TERMINALS:
            capabilities.append(CAPABILITY_SPECS[COOP_OPERATION])
        self._capabilities = {capability_digest(bundle): bundle for bundle in capabilities}
        self._validators = {digest: Draft202012Validator(bundle["param_schema"])
                            for digest, bundle in self._capabilities.items()}

        self._last_heartbeat_mono: float = 0.0
        self._last_measurement_mono: float = 0.0
        self.connected: bool = False

    def topic(self, suffix: str) -> str:
        return f"platform/v2/nodes/{self.node_id}/{suffix}"

    def _profile(self) -> Dict[str, Any]:
        return build_terminal_profile(self.terminal_id, self.engine.get_terminal(self.terminal_id))

    def build_register_payload(self) -> Dict[str, Any]:
        prof = self._profile()
        bundles = self._capabilities
        return {
            "version": 2,
            "kind": "register",
            "node_id": self.node_id,
            "boot_id": self.boot_id,
            "display_name": prof["display_name"],
            "devices": [
                {
                    "device_id": self.device_id,
                    "device_type": "robot",
                    "display_name": prof["device_display_name"],
                    "model": prof["model"],
                    "execution_mode": "software",
                    "operations": ["navigation.goto", *(b["operation"] for b in bundles.values())],
                    "capabilities": [
                        {"operation": b["operation"], "version": b["version"], "schema_sha256": digest,
                         **b["policy"]}
                        for digest, b in bundles.items()
                    ],
                }
            ],
        }

    def build_heartbeat_payload(self) -> Dict[str, Any]:
        return {
            "version": 2,
            "kind": "heartbeat",
            "node_id": self.node_id,
            "boot_id": self.boot_id,
        }

    def on_connected(self, now_mono: Optional[float] = None) -> None:
        now = time.monotonic() if now_mono is None else now_mono
        with self._lock:
            self.connected = True
            self._publish(self.topic("register"), self.build_register_payload())
            self._publish(self.topic("heartbeat"), self.build_heartbeat_payload())
            self._last_heartbeat_mono = now
            self.engine.emit_event(
                "SCENE",
                "PLATFORM_V2_CONNECTED",
                self.terminal_id,
                f"节点 {self.node_id} 已独立接入 platform/v2",
                {"node_id": self.node_id, "terminal_id": self.terminal_id, "boot_id": self.boot_id},
            )

    def on_disconnected(self) -> None:
        with self._lock:
            self.connected = False

    def handle_incoming(self, topic: str, payload: Dict[str, Any], now_mono: Optional[float] = None) -> None:
        now = time.monotonic() if now_mono is None else now_mono
        if topic != self.topic("command"):
            return
        if payload.get("version") != 2 or payload.get("node_id") != self.node_id:
            return

        kind = payload.get("kind")
        with self._lock:
            if kind == "command":
                self._handle_command(payload, now)
            elif kind == "authorization_reply":
                self._handle_auth_reply(payload, now)
            elif kind == "ack":
                self._handle_ack(payload)
            elif kind == "capability_request" and isinstance(payload.get("missing_hashes"), list):
                bundles = self._capabilities
                items = [bundles[key] for key in bundles if key in payload["missing_hashes"]]
                if items:
                    self._publish(self.topic("register"), {
                        "version": 2, "kind": "capability_bundle", "node_id": self.node_id, "items": items,
                    })

    def _matches_device(self, device_id: str) -> bool:
        return device_id in (self.device_id, self.terminal_id)

    def _handle_command(self, payload: Dict[str, Any], now: float) -> None:
        action = payload.get("action")
        task_id = str(payload.get("task_id", ""))
        lease_token = str(payload.get("lease_token", ""))
        device_id = str(payload.get("device_id", ""))
        operation = str(payload.get("operation", ""))
        parameters = payload.get("parameters") or {}
        if not task_id or not lease_token or not self._matches_device(device_id):
            return

        if action in ("pause", "resume"):
            self._handle_control(task_id, lease_token, action, payload.get("control_seq"), now)
            return

        if action == "cancel":
            rec = self._tasks.get(task_id)
            if rec and rec.lease_token != lease_token:
                return
            self._cancelled_before_exec.add((task_id, lease_token))
            if rec and rec.result_payload is None:
                self._stop_and_finish(rec, "CANCELLED", error=None, now=now, never_started=rec.started_mono is None)
            elif rec and rec.result_payload is not None and not rec.acked:
                self._send_result(rec, now)
            return

        if action != "execute":
            return

        existing = self._tasks.get(task_id)
        if existing is not None:
            if (existing.lease_token != lease_token or existing.parameters != parameters
                    or existing.device_id != device_id or existing.operation != operation):
                return
            if existing.result_payload is not None:
                self._send_result(existing, now)
            return

        if not isinstance(parameters, dict):
            return
        if operation != "navigation.goto":
            digest = payload.get("schema_sha256")
            if not isinstance(digest, str) or self._capabilities.get(digest, {}).get("operation") != operation:
                return
            if not self._validators[digest].is_valid(parameters):
                return

        rec = _TaskRecord(
            task_id=task_id,
            lease_token=lease_token,
            device_id=device_id,
            terminal_id=self.terminal_id,
            operation=operation,
            parameters=dict(parameters),
        )
        self._tasks[task_id] = rec
        if self.engine.history:
            try:
                rec.run_id = self.engine.history.start("usrp_infra", operation, self.engine.current_scene.scene_id,
                                                       [self.terminal_id], task_id, "AUTH_PENDING")
            except sqlite3.Error:
                log.exception("无法登记上位导航 %s", task_id)

        if (task_id, lease_token) in self._cancelled_before_exec:
            self._stop_and_finish(rec, "CANCELLED", error=None, now=now, never_started=True)
            return

        rec.nonce = uuid.uuid4().hex[:12]
        rec.auth_requested_mono = now
        self._publish(
            self.topic("authorization"),
            {
                "version": 2,
                "kind": "authorization_request",
                "node_id": self.node_id,
                "task_id": task_id,
                "lease_token": lease_token,
                "nonce": rec.nonce,
            },
        )

    def _handle_auth_reply(self, payload: Dict[str, Any], now: float) -> None:
        task_id = str(payload.get("task_id", ""))
        rec = self._tasks.get(task_id)
        if rec is None or rec.status != "AUTH_PENDING":
            return
        if payload.get("lease_token") != rec.lease_token or payload.get("nonce") != rec.nonce:
            return

        if (task_id, rec.lease_token) in self._cancelled_before_exec:
            self._stop_and_finish(rec, "CANCELLED", error=None, now=now, never_started=True)
            return

        allowed = bool(payload.get("allowed", False))
        remaining_s = float(payload.get("remaining_s", 0.0))
        deadline = rec.auth_requested_mono + remaining_s
        if not allowed or now >= deadline:
            rec.status = "REJECTED"
            self._record_outcome(rec, "REJECTED", "授权拒绝或已过期")
            return

        with self.engine.lock:
            try:
                self.engine.require_collection_free(self.terminal_id)
            except CollectionBusy as exc:
                # This authorized task never acquired the actuators. Leave the
                # unrelated local motion alone and close only the external lease.
                self._stop_and_finish(rec, "FAILED", str(exc), now, never_started=True)
                return
            if self._active_task_id or self.terminal_id in self.engine.external_terms:
                self._stop_and_finish(rec, "FAILED", "节点已有上位任务", now, never_started=True)
                return
            if self.terminal_id in COOP_TERMINALS and self.engine.coordinator.state.active:
                self._stop_and_finish(rec, "FAILED", "节点正在执行车狗协同任务", now, never_started=True)
                return
            rec.deadline_mono = deadline
            if rec.operation == COOP_OPERATION:
                rec.status = "WAITING_PEER"
                self._join_coop(self, rec, now)
            else:
                self._start_task(rec, now)

    def _mark_running(self, rec: _TaskRecord, now: float) -> None:
        rec.started_mono = now
        rec.status = "RUNNING"
        self._active_task_id = rec.task_id
        self.engine.external_terms[self.terminal_id] = rec.task_id
        self._record_outcome(rec, "RUNNING", "授权通过，开始执行")
        self._send_status(rec)

    def _send_status(self, rec: _TaskRecord, seq=None, error=None):
        payload = {
            "version": 2, "kind": "status", "node_id": self.node_id,
            "task_id": rec.task_id, "lease_token": rec.lease_token, "state": rec.status,
        }
        if seq is not None:
            payload.update(control_seq=seq, effective=error is None)
        if error:
            payload["control_error"] = error
        self._publish(self.topic("status"), payload)

    def _handle_control(self, task_id, lease_token, action, seq, now):
        rec = self._tasks.get(task_id)
        if (rec is None or rec.lease_token != lease_token or self._active_task_id != task_id
                or rec.result_payload is not None or now >= rec.deadline_mono
                or type(seq) is not int or seq <= 0 or seq < rec.control_seq):
            return
        if seq == rec.control_seq:
            self._send_status(rec, seq)
            return
        target = "PAUSED" if action == "pause" else "RUNNING"
        with self.engine.lock:
            term = self.engine.get_terminal(self.terminal_id)
            if self.terminal_id in self.engine.external_outcomes:
                return
            if rec.mission:
                mission = rec.mission
                state = self.engine.coordinator.state
                if mission.outcome or not state.active or state.coop_id != mission.mission_id:
                    return
                # Either node can stop the shared mission. A node cannot clear its peer's pause.
                if action == "pause":
                    mission.paused_by.add(self.terminal_id)
                else:
                    mission.paused_by.discard(self.terminal_id)
                paused = bool(mission.paused_by)
                self.engine.execute_coop_command(CoopCommandRequest(command="PAUSE" if paused else "RESUME"))
                actual = "PAUSED" if paused else "RUNNING"
            else:
                if term.task_id != task_id:
                    return
                (term.pause if action == "pause" else term.resume)()
                if term.state not in (TaskState.PAUSED, TaskState.MOVING, TaskState.DWELLING, TaskState.RETURNING):
                    return
                actual = "PAUSED" if term.state == TaskState.PAUSED else "RUNNING"
            self._update_control_state(rec, actual, now)
            if actual != target:
                self._send_status(rec, seq, "协同对端仍处于暂停状态")
                return
        rec.control_seq = seq
        self._record_outcome(rec, rec.status, "已暂停" if action == "pause" else "已继续")
        self._send_status(rec, seq)

    @staticmethod
    def _update_control_state(rec, actual, now):
        if actual == "PAUSED" and rec.paused_since_mono is None:
            rec.paused_since_mono = now
        elif actual == "RUNNING" and rec.paused_since_mono is not None:
            rec.paused_total_s += now - rec.paused_since_mono
            rec.paused_since_mono = None
        rec.status = actual

    def _start_task(self, rec: _TaskRecord, now: float) -> None:
        try:
            req = self._build_task(rec)
            self.engine.assign_task(self.terminal_id, req, external=True)
        except (TerrainUnreachableError, ValueError, TypeError, KeyError) as exc:
            self._stop_and_finish(rec, "FAILED", str(exc), now, never_started=True)
            return
        self._mark_running(rec, now)

    def _build_task(self, rec: _TaskRecord) -> TaskRequest:
        params = rec.parameters
        term = self.engine.get_terminal(self.terminal_id)
        scene = self.engine.current_scene
        if rec.operation == POSTURE_OPERATION:
            hold = float(params["hold_s"])
            if not 0.5 <= hold <= 120:
                raise ValueError("姿态保持时间须为 0.5～120 秒")
            return TaskRequest(
                task_id=rec.task_id, scene_id=scene.scene_id, task_type=TaskType.TERRAIN_REACH,
                waypoints=[WaypointInput(
                    point_id="POSTURE", x=term.pose.x, y=term.pose.y, z=term.pose.z, yaw=term.pose.yaw,
                    floor_idx=term.floor_idx, dwell_sec=hold,
                    action=WaypointAction(posture=POSTURES[params["posture"]]),
                )],
            )
        if rec.operation == DWELL_OPERATION:
            if params.get("stop_on_failure", True) is not True or params.get("frame") != "map":
                raise ValueError("多点停泊要求 map 坐标系，航点失败时中止")
            waypoints = []
            is_car = term.terminal_type == TerminalType.UGV
            for i, point in enumerate(params["waypoints"], start=1):
                floor = point.get("floor_idx", term.floor_idx)
                if not 0 <= floor < len(scene.base_terrain):
                    raise ValueError(f"航点 {i} 的楼层不在当前场景中")
                dwell = point.get("dwell_sec", point.get("dwell_s", 0))
                if "dwell_s" in point and "dwell_sec" in point and dwell != point["dwell_s"]:
                    raise ValueError(f"航点 {i} 的两个停泊时间不一致")
                if not is_car and ("lift_height_m" in point or "gimbal_yaw_deg" in point):
                    raise ValueError("机器狗多点停泊不包含升杆或云台动作")
                x, y = point["x"], point["y"]
                waypoints.append(WaypointInput(
                    point_id=point.get("waypoint_id", f"WP-{i}"), x=x, y=y,
                    z=scene.get_elevation(floor, x, y), floor_idx=floor,
                    yaw=point.get("yaw", 0), dwell_sec=dwell,
                    action=WaypointAction(lift_height=point.get("lift_height_m"),
                                          gimbal_yaw=point.get("gimbal_yaw_deg")),
                ))
            task_type = TaskType.WAYPOINT_DWELL if is_car else TaskType.TERRAIN_REACH
            return TaskRequest(task_id=rec.task_id, scene_id=scene.scene_id, task_type=task_type,
                               waypoints=waypoints, speed_limit_mps=params.get("max_speed_mps"))

        x = float(params["x"])
        y = float(params["y"])
        raw_yaw = float(params["yaw"])
        yaw_deg = math.degrees(raw_yaw) if self.config.yaw_unit == "rad" else raw_yaw
        z = scene.get_elevation(term.floor_idx, x, y)
        named = next((wp for wp in scene.waypoints if wp.get("floor_idx", 0) == term.floor_idx
                      and math.hypot(wp["x"] - x, wp["y"] - y) <= 0.05), None)
        task_type = TaskType.WAYPOINT_DWELL if term.terminal_type == TerminalType.UGV else TaskType.TERRAIN_REACH

        return TaskRequest(
            task_id=rec.task_id,
            scene_id=self.engine.current_scene.scene_id,
            task_type=task_type,
            loop_count=1,
            waypoints=[
                WaypointInput(
                    point_id=named["point_id"] if named else "NAV",
                    name=named.get("name") if named else None,
                    x=x,
                    y=y,
                    z=z,
                    yaw=yaw_deg,
                    floor_idx=term.floor_idx,
                    dwell_sec=0.0,
                )
            ],
        )

    def _handle_ack(self, payload: Dict[str, Any]) -> None:
        task_id = str(payload.get("task_id", ""))
        rec = self._tasks.get(task_id)
        if rec is None or rec.result_id is None:
            return
        if payload.get("lease_token") == rec.lease_token and payload.get("result_id") == rec.result_id:
            rec.acked = True

    def _stop_and_finish(
        self,
        rec: _TaskRecord,
        final_state: str,
        error: Optional[str],
        now: float,
        never_started: bool = False,
    ) -> None:
        term = self.engine.get_terminal(self.terminal_id)
        with self.engine.lock:
            owns_terminal = self._active_task_id == rec.task_id
            outcome = self.engine.external_outcomes.get(self.terminal_id) if owns_terminal else None
            if rec.mission:
                final_state, error = self._finish_mission(rec.mission, *(outcome[:2] if outcome else (final_state, error)))
            if outcome:
                if not rec.mission:
                    final_state, error = outcome[:2]
                metrics = outcome[2].copy()
            else:
                metrics = term.execution_snapshot(rec.task_id)
            if owns_terminal:
                if term.task_id == rec.task_id and term.state not in (TaskState.IDLE, TaskState.ERROR):
                    term.cancel()
                elif term.task_id == rec.task_id and term.state == TaskState.ERROR:
                    term.speed_mps = 0.0
            stopped = never_started or abs(term.speed_mps) < 1e-3
            metrics["task_state"] = term.state.value
            if rec.mission:
                metrics.update(rec.mission.metrics, role=rec.parameters["role"])
                metrics.update(distance_m=round(rec.mission.distances[self.terminal_id], 3),
                               dwell_s=0.0, point_label=None)
            elif rec.operation == POSTURE_OPERATION:
                metrics["requested_posture"] = POSTURES.get(rec.parameters.get("posture"))
        self._update_control_state(rec, "RUNNING", now)
        rec.status = final_state
        elapsed_s = 0.0 if never_started or rec.started_mono is None else round(max(0.0, now - rec.started_mono), 3)
        run_s = round(max(0.0, elapsed_s - rec.paused_total_s), 3)
        metrics["duration_s"] = elapsed_s
        if never_started:
            metrics.update(distance_m=0.0, dwell_s=0.0, point_label=None)
        reason = clean_message(error, rec.task_id)
        if final_state == "CANCELLED" and not reason:
            reason = "上位取消"
        message = terminal_summary(final_state, metrics, reason, rec.task_id)
        prof = self._profile()
        metadata: Dict[str, Any] = {
            "software": True,
            "device_id": self.device_id,
            "samples": rec.sample_count,
            "transport": message,
            "static_config": prof["static_config"],
            "timing": {"clock": "agent_monotonic", "active_s": elapsed_s, "run_s": run_s},
            **metrics,
        }
        result_payload: Dict[str, Any] = {
            "version": 2,
            "kind": "result",
            "node_id": self.node_id,
            "task_id": rec.task_id,
            "lease_token": rec.lease_token,
            "state": final_state,
            "stopped": stopped,
            "metadata": metadata,
            "error": message if final_state in ("FAILED", "CANCELLED") else None,
        }
        rec.result_payload = result_payload
        rec.result_id = compute_result_id(result_payload)
        self._record_outcome(rec, final_state, message,
                             {**metrics, "sample_count": rec.sample_count, "run_s": run_s,
                              "error": reason or None, "message": message})
        if owns_terminal:
            with self.engine.lock:
                self._active_task_id = None
                self.engine.external_terms.pop(self.terminal_id, None)
                self.engine.external_outcomes.pop(self.terminal_id, None)
        if self.connected:
            self._send_result(rec, now)

    def _finish_mission(self, mission, state, error):
        if mission.outcome is None:
            coop = self.engine.coordinator.state
            own_state = coop.coop_id == mission.mission_id
            if own_state:
                for tid in mission.participants:
                    self._sample_mission_distance(mission, self.engine.get_terminal(tid))
            mission.metrics = {
                "coop_id": mission.mission_id,
                "coop_phase": coop.phase if own_state else "INTERRUPTED",
                "distance_between_m": round(coop.distance_m, 3) if own_state else None,
            }
            if own_state and coop.handoff_point:
                mission.metrics.update(handoff_point=coop.handoff_point, final_target=coop.final_target)
            if own_state and coop.active:
                self.engine.execute_coop_command(CoopCommandRequest(command="CANCEL"))
            elif own_state and state != "COMPLETED":
                for tid in mission.participants:
                    term = self.engine.get_terminal(tid)
                    if term.task_id and term.task_id.startswith(mission.mission_id + "_"):
                        if term.state != TaskState.ERROR:
                            term.cancel()
                        else:
                            term.speed_mps = 0.0
            mission.outcome = (state, error)
        return mission.outcome

    @staticmethod
    def _sample_mission_distance(mission, term):
        tid = term.terminal_id
        position = (term.pose.x, term.pose.y, term.pose.z)
        mission.distances[tid] += math.dist(mission.last_positions[tid], position)
        mission.last_positions[tid] = position

    def _record_outcome(self, rec, state, reason, summary=None):
        if rec.run_id:
            try:
                self.engine.history.transition(rec.run_id, state, reason, summary)
            except sqlite3.Error:
                log.exception("暂无法写入上位导航记录 %s", rec.task_id)
                self.engine.history.defer_transition(rec.run_id, state, reason, summary)

    def _send_result(self, rec: _TaskRecord, now: float) -> None:
        if rec.result_payload is None:
            return
        self._publish(self.topic("result"), rec.result_payload)
        rec.last_result_sent_mono = now

    def _publish_measurements(self, now_utc: float) -> None:
        term = self.engine.get_terminal(self.terminal_id)
        stream_id = self._active_task_id or "telemetry"
        metrics: List[Tuple[str, str, float]] = [
            ("battery_pct", "%", round(term.battery_pct, 1)),
            ("pose_x", "m", round(term.pose.x, 3)),
            ("pose_y", "m", round(term.pose.y, 3)),
            ("pose_z", "m", round(term.pose.z, 3)),
            ("pose_yaw", "deg", round(term.pose.yaw, 1)),
            ("speed_mps", "m/s", round(term.speed_mps, 2)),
        ]
        if term.terminal_type == TerminalType.UGV:
            metrics.extend(
                [
                    ("lift_height", "m", round(term.lift_height, 2)),
                    ("gimbal_yaw", "deg", round(term.gimbal_yaw, 1)),
                    ("gimbal_pitch", "deg", round(term.gimbal_pitch, 1)),
                    ("align_state_code", "code", float(ALIGN_STATE_CODES.get(term.align_state, 0))),
                ]
            )
        else:
            metrics.append(("floor_idx", "floor", float(term.floor_idx)))

        # 链路 4 指标（第二阶段 P2-4）：仅挂在 ugv_01 节点下，且仅当双车对准
        # 快照存在时才发；不对准 / 对准关闭时不发，不发陈旧值。等级用数值编码，
        # 因为 measurement 的 value 是数值（沿用 align_state_code 的先例）：
        # 优=2 / 中=1 / 差=0。沿用现有 1 s 间隔、QoS 1，不单独提频。
        pair = self.engine.pair_alignment
        if self.terminal_id == "ugv_01" and pair is not None:
            metrics.extend(
                [
                    ("path_loss_db", "dB", round(pair["path_loss_db"], 2)),
                    ("snr_db", "dB", round(pair["snr_db"], 2)),
                    ("rate_mbps", "Mbps", round(pair["rate_mbps"], 2)),
                    ("link_grade_code", "code", float(LINK_GRADE_CODES.get(pair["link_grade"], 0))),
                ]
            )

        captured_at = round(now_utc, 3)
        if self._active_task_id is not None:
            active_rec = self._tasks.get(self._active_task_id)
            if active_rec is not None and active_rec.status == "RUNNING":
                active_rec.sample_count += len(metrics)
        for metric, unit, value in metrics:
            seq_key = (stream_id, metric)
            seq = self._measurement_seq.get(seq_key, 0)
            self._measurement_seq[seq_key] = seq + 1
            self._publish(
                self.topic("measurement"),
                {
                    "version": 2,
                    "kind": "measurement",
                    "node_id": self.node_id,
                    "device_id": self.device_id,
                    "boot_id": self.boot_id,
                    "stream_id": stream_id,
                    "metric": metric,
                    "unit": unit,
                    "sequence": seq,
                    "value": value,
                    "captured_at": captured_at,
                    "clock_source": "host_utc",
                    "quality": "valid",
                },
            )

    def tick(self, now_mono: Optional[float] = None, now_utc: Optional[float] = None) -> None:
        now = time.monotonic() if now_mono is None else now_mono
        utc = time.time() if now_utc is None else now_utc
        with self._lock:
            if self.connected and now - self._last_heartbeat_mono >= self.config.heartbeat_interval_s:
                self._publish(self.topic("heartbeat"), self.build_heartbeat_payload())
                self._last_heartbeat_mono = now

            if self._active_task_id is not None:
                rec = self._tasks.get(self._active_task_id)
                if rec is None or rec.status not in ("RUNNING", "PAUSED"):
                    self._active_task_id = None
                else:
                    with self.engine.lock:
                        term = self.engine.get_terminal(self.terminal_id)
                        outcome = self.engine.external_outcomes.get(self.terminal_id)
                        if outcome:
                            self._stop_and_finish(rec, outcome[0], outcome[1], now=now)
                        elif rec.mission:
                            self._tick_mission(rec, now)
                        elif now >= rec.deadline_mono:
                            reason = "障碍物阻塞超时" if term.alert and term.alert.code == "PATH_BLOCKED" else "导航执行超时"
                            self._stop_and_finish(rec, "FAILED", error=reason, now=now)
                        elif term.state == TaskState.ERROR:
                            msg = term.alert.message if term.alert else "终端进入故障状态"
                            self._stop_and_finish(rec, "FAILED", error=msg[:500], now=now)
                        elif term.task_id != rec.task_id:
                            self._stop_and_finish(rec, "CANCELLED", error="导航中断，未收到匹配的到点事件", now=now)

            for rec in self._tasks.values():
                if rec.status == "WAITING_PEER" and now >= rec.deadline_mono:
                    self._stop_and_finish(rec, "FAILED", "协同对端未在授权窗口内就绪", now, never_started=True)
                elif self.connected and rec.result_payload is not None and not rec.acked:
                    if now - rec.last_result_sent_mono >= self.config.result_retry_interval_s:
                        self._send_result(rec, now)

            if self.connected and now - self._last_measurement_mono >= self.config.measurement_interval_s:
                self._publish_measurements(utc)
                self._last_measurement_mono = now

    def _tick_mission(self, rec, now):
        mission = rec.mission
        coop = self.engine.coordinator.state
        if mission.outcome:
            self._stop_and_finish(rec, *mission.outcome, now=now)
        elif coop.coop_id != mission.mission_id:
            self._stop_and_finish(rec, "CANCELLED", "协同任务已中断", now=now)
        elif not coop.active:
            finished = coop.phase == "COMPLETED"
            self._stop_and_finish(rec, "COMPLETED" if finished else "FAILED",
                                  None if finished else "协同任务降级停止", now=now)
        elif now >= rec.deadline_mono:
            self._stop_and_finish(rec, "FAILED", "协同任务超时", now=now)
        else:
            self._sample_mission_distance(mission, self.engine.get_terminal(self.terminal_id))
            state = "PAUSED" if coop.phase == "PAUSED" else "RUNNING"
            if rec.status != state:
                self._update_control_state(rec, state, now)
                if self.connected:
                    self._send_status(rec)

    def get_node_status(self) -> Dict[str, Any]:
        with self._lock:
            term = self.engine.get_terminal(self.terminal_id)
            prof = self._profile()
            unacked = [r.task_id for r in self._tasks.values() if r.result_payload and not r.acked]
            return {
                "node_id": self.node_id,
                "terminal_id": self.terminal_id,
                "device_id": self.device_id,
                "display_name": prof["display_name"],
                "model": prof["model"],
                "connected": self.connected,
                "boot_id": self.boot_id,
                "active_task_id": self._active_task_id,
                "unacked_results": unacked,
                "battery_pct": round(term.battery_pct, 1),
                "task_state": term.state.value,
            }


class PlatformV2MultiNodeHandler:
    """Dynamically manages one independent PlatformV2ProtocolHandler per engine terminal."""

    def __init__(
        self,
        engine: SimulationEngine,
        config: PlatformV2Config,
        publish_fn: PublishFn,
        on_node_added: Optional[Callable[[PlatformV2ProtocolHandler], None]] = None,
    ) -> None:
        self.engine = engine
        self.config = config
        self._publish = publish_fn
        self._on_node_added = on_node_added
        self._lock = threading.RLock()
        self.connected: bool = False
        self.nodes: Dict[str, PlatformV2ProtocolHandler] = {}
        self._by_node_id: Dict[str, PlatformV2ProtocolHandler] = {}
        self.sync_terminals(notify_connect=False)

    def sync_terminals(self, notify_connect: bool = True, now_mono: Optional[float] = None) -> List[PlatformV2ProtocolHandler]:
        added: List[PlatformV2ProtocolHandler] = []
        with self._lock:
            for tid in self.engine.terminals:
                if tid in self.nodes:
                    continue
                handler = PlatformV2ProtocolHandler(self.engine, self.config, self._publish,
                                                    terminal_id=tid, join_coop=self._join_coop)
                self.nodes[tid] = handler
                self._by_node_id[handler.node_id] = handler
                added.append(handler)
        if added and notify_connect and self.connected:
            for handler in added:
                if self._on_node_added is not None:
                    self._on_node_added(handler)
                handler.on_connected(now_mono=now_mono)
        return added

    def on_connected(self, now_mono: Optional[float] = None) -> None:
        self.sync_terminals(notify_connect=False)
        with self._lock:
            self.connected = True
            handlers = list(self.nodes.values())
        for handler in handlers:
            handler.on_connected(now_mono=now_mono)

    def on_disconnected(self) -> None:
        with self._lock:
            self.connected = False
            handlers = list(self.nodes.values())
        for handler in handlers:
            handler.on_disconnected()

    def handle_incoming(self, topic: str, payload: Dict[str, Any], now_mono: Optional[float] = None) -> None:
        parts = topic.split("/")
        node_id = parts[3] if len(parts) >= 5 and parts[0] == "platform" and parts[1] == "v2" and parts[2] == "nodes" else str(payload.get("node_id", ""))
        with self._lock:
            handler = self._by_node_id.get(node_id)
            if handler is not None:
                handler.handle_incoming(topic, payload, now_mono=now_mono)

    def tick(self, now_mono: Optional[float] = None, now_utc: Optional[float] = None) -> None:
        self.sync_terminals(notify_connect=True, now_mono=now_mono)
        with self._lock:
            for handler in self.nodes.values():
                handler.tick(now_mono=now_mono, now_utc=now_utc)

    def _join_coop(self, handler, rec, now):
        # v0.18.0 carries reciprocal peer IDs in each child command. Both child
        # leases must be authorized before dispatching the shared engine task.
        peer_tid = COOP_TERMINALS[1] if handler.terminal_id == COOP_TERMINALS[0] else COOP_TERMINALS[0]
        peer = self.nodes[peer_tid]
        if rec.parameters.get("peer_node_id") != peer.node_id:
            handler._stop_and_finish(rec, "FAILED", "协同对端必须是项目的车狗配对节点", now, never_started=True)
            return
        with peer._lock:
            peer_rec = next((p for p in peer._tasks.values()
                             if p.status == "WAITING_PEER" and now < p.deadline_mono
                             and p.parameters.get("peer_node_id") == handler.node_id), None)
            if not peer_rec:
                return
            participants = {handler.terminal_id: rec, peer_tid: peer_rec}
            req = None
            try:
                for tid in participants:
                    self.engine.require_collection_free(tid)
                    term = self.engine.get_terminal(tid)
                    if term.state != TaskState.IDLE or term.task_id or term.estop_active:
                        raise ValueError(f"{tid} 须处于无急停的待命状态")
                req, duration = self._build_coop_task(participants)
                self.engine.assign_coop_task(req)
            except (TerrainUnreachableError, ValueError, TypeError, KeyError) as exc:
                if req and self.engine.coordinator.state.coop_id == req.coop_id:
                    self.engine.execute_coop_command(CoopCommandRequest(command="CANCEL"))
                for tid, item in participants.items():
                    self.nodes[tid]._stop_and_finish(item, "FAILED", str(exc), now, never_started=True)
                return
            positions = {}
            for tid in participants:
                pose = self.engine.get_terminal(tid).pose
                positions[tid] = (pose.x, pose.y, pose.z)
            mission = _CoopMission(req.coop_id, participants, set(), positions,
                                   dict.fromkeys(participants, 0.0))
            deadline = min(now + duration, *(item.deadline_mono for item in participants.values()))
            for tid, item in participants.items():
                item.mission = mission
                item.deadline_mono = deadline
                self.nodes[tid]._mark_running(item, now)

    def _build_coop_task(self, participants):
        car_params, dog_params = (participants[tid].parameters for tid in COOP_TERMINALS)
        mode = CoopType(car_params["coop_mode"])
        if mode.value != dog_params["coop_mode"]:
            raise ValueError("车狗协同模式必须一致")
        if dog_params["role"] != "scout_dog" or car_params["role"] not in (
                ("carrier_ugv",) if mode == CoopType.RELAY_HANDOFF else ("carrier_ugv", "escort")):
            raise ValueError("车狗协同角色与设备类型不匹配")
        shared = dict(dog_params)
        for key, value in car_params.items():
            if key in shared and key not in ("peer_node_id", "role") and shared[key] != value:
                raise ValueError(f"车狗协同参数 {key} 必须一致")
            shared[key] = value
        scene = self.engine.current_scene
        dog = self.engine.get_terminal("dog_01")
        handoff = None
        if mode == CoopType.RELAY_HANDOFF and ("handoff_x" in shared or "handoff_y" in shared):
            x, y = shared["handoff_x"], shared["handoff_y"]
            floor_id = shared.get("handoff_floor", "1F")
            floor = next((int(f["floor_idx"]) for f in scene.floors if f["floor_id"] == floor_id), None)
            if floor is None:
                raise ValueError("交接楼层不在当前场景内")
            handoff = WaypointInput(point_id="HANDOFF", x=x, y=y,
                                    z=scene.get_elevation(floor, x, y), floor_idx=floor)
        target = self._coop_destination(scene, dog, mode, handoff)
        return CoopTaskRequest(
            coop_id=f"PLATFORM_{uuid.uuid4().hex[:12]}", scene_id=scene.scene_id, coop_type=mode,
            target_distance_m=shared.get("follow_distance_m", 5.0), waypoints=[target],
            handoff_waypoint=handoff, speed_limit_mps=shared.get("max_speed_mps"),
        ), float(shared["duration_s"])

    def _coop_destination(self, scene, dog, mode, handoff):
        # The platform does not send a route with this operation. Choose a
        # reachable preset waypoint from the active scene for the dog's goal.
        origin_x, origin_y = (handoff.x, handoff.y) if handoff else (dog.pose.x, dog.pose.y)
        candidates = []
        for raw in scene.waypoints:
            floor = raw.get("floor_idx", 0)
            x, y = raw["x"], raw["y"]
            distance = math.hypot(x - origin_x, y - origin_y)
            if mode == CoopType.ESCORT_TRACK and floor != dog.floor_idx:
                continue
            if 4 <= distance:
                candidates.append((abs(distance - 10), raw, floor))
        for _, raw, floor in sorted(candidates, key=lambda row: row[0]):
            x, y = raw["x"], raw["y"]
            try:
                dog.parking_path(scene, (dog.pose.x, dog.pose.y, dog.floor_idx),
                                 (x, y, floor), self.engine.dynamic_obstacles)
            except TerrainUnreachableError:
                continue
            return WaypointInput(point_id=raw["point_id"], name=raw.get("name"), x=x, y=y,
                                 z=scene.get_elevation(floor, x, y), floor_idx=floor)
        raise ValueError("当前场景没有适合该车狗协同任务的可达航点")

    def get_status_summary(self) -> Dict[str, Any]:
        with self._lock:
            node_statuses = [h.get_node_status() for h in self.nodes.values()]
        active_tasks = {n["terminal_id"]: n["active_task_id"] for n in node_statuses if n["active_task_id"] is not None}
        unacked = [tid for n in node_statuses for tid in n["unacked_results"]]
        return {
            "enabled": self.config.enabled,
            "connected": bool(self.connected and node_statuses and all(n["connected"] for n in node_statuses)),
            "broker": f"{self.config.broker_host}:{self.config.broker_port}" if self.config.enabled else None,
            "devices": [n["device_id"] for n in node_statuses],
            "active_tasks": active_tasks,
            "unacked_results": unacked,
            "nodes": node_statuses,
        }


class PlatformV2MqttBridge:
    """Paho-MQTT QoS 1 transport wrapper managing independent per-terminal nodes."""

    def __init__(self, engine: SimulationEngine, config: Optional[PlatformV2Config] = None) -> None:
        self.config = config or PlatformV2Config.from_env()
        self._client = None
        self.handler = PlatformV2MultiNodeHandler(
            engine,
            self.config,
            self._publish_mqtt,
            on_node_added=self._subscribe_node,
        )

    def _subscribe_node(self, node_handler: PlatformV2ProtocolHandler) -> None:
        if self._client is not None:
            self._client.subscribe(node_handler.topic("command"), qos=1)

    def _publish_mqtt(self, topic: str, payload: Dict[str, Any]) -> None:
        if self._client is None:
            return
        raw = json.dumps(payload, ensure_ascii=False, allow_nan=False).encode("utf-8")
        if len(raw) > 65536:
            return
        self._client.publish(topic, raw, qos=1, retain=False)

    def start(self) -> None:
        if not self.config.enabled:
            return
        import paho.mqtt.client as mqtt

        client = mqtt.Client(
            callback_api_version=mqtt.CallbackAPIVersion.VERSION2,
            client_id=f"vts-v1-bridge-{uuid.uuid4().hex[:8]}",
        )
        if self.config.username:
            client.username_pw_set(self.config.username, self.config.password)

        def _on_connect(cl, userdata, flags, reason_code, properties=None):
            if reason_code == 0:
                self.handler.sync_terminals(notify_connect=False)
                for node_handler in self.handler.nodes.values():
                    cl.subscribe(node_handler.topic("command"), qos=1)
                self.handler.on_connected()

        def _on_disconnect(cl, userdata, disconnect_flags, reason_code, properties=None):
            self.handler.on_disconnected()

        def _on_message(cl, userdata, msg):
            try:
                data = json.loads(msg.payload.decode("utf-8"))
                self.handler.handle_incoming(msg.topic, data)
            except Exception:
                pass

        client.on_connect = _on_connect
        client.on_disconnect = _on_disconnect
        client.on_message = _on_message
        client.reconnect_delay_set(min_delay=1, max_delay=10)
        self._client = client
        client.connect_async(self.config.broker_host, self.config.broker_port, keepalive=30)
        client.loop_start()

    def tick(self) -> None:
        if self.config.enabled:
            self.handler.tick()

    def get_status_summary(self) -> Dict[str, Any]:
        return self.handler.get_status_summary()

    def stop(self) -> None:
        if self._client is not None:
            try:
                self._client.loop_stop()
                self._client.disconnect()
            except Exception:
                pass
            self._client = None
        self.handler.on_disconnected()
