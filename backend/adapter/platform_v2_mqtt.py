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
from dataclasses import dataclass
from typing import Any, Callable, Dict, List, Optional, Set, Tuple

from backend.engine.pathfinder import TerrainUnreachableError
from backend.engine.simulator import CollectionBusy, SimulationEngine
from backend.engine.task_summary import clean_message, terminal_summary
from backend.engine.terminal import VirtualTerminal
from backend.models import TaskRequest, TaskState, TaskType, TerminalType, WaypointInput

log = logging.getLogger(__name__)

PublishFn = Callable[[str, Dict[str, Any]], None]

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
    status: str = "AUTH_PENDING"  # AUTH_PENDING | RUNNING | COMPLETED | CANCELLED | FAILED | REJECTED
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


class PlatformV2ProtocolHandler:
    """Single-terminal independent platform/v2 protocol state machine."""

    def __init__(
        self,
        engine: SimulationEngine,
        config: PlatformV2Config,
        publish_fn: PublishFn,
        terminal_id: str = "ugv_01",
        boot_id: Optional[str] = None,
    ) -> None:
        self.engine = engine
        self.config = config
        self._publish = publish_fn
        self.terminal_id = terminal_id
        self.node_id = terminal_id_to_node_id(terminal_id)
        self.device_id = terminal_id
        self.boot_id = boot_id or f"boot-{self.node_id}-{uuid.uuid4().hex[:8]}"
        self._lock = threading.RLock()

        self._tasks: Dict[str, _TaskRecord] = {}
        self._cancelled_before_exec: Set[str] = set()
        self._active_task_id: Optional[str] = None
        self._measurement_seq: Dict[Tuple[str, str], int] = {}

        self._last_heartbeat_mono: float = 0.0
        self._last_measurement_mono: float = 0.0
        self.connected: bool = False

    def topic(self, suffix: str) -> str:
        return f"platform/v2/nodes/{self.node_id}/{suffix}"

    def _profile(self) -> Dict[str, Any]:
        return build_terminal_profile(self.terminal_id, self.engine.get_terminal(self.terminal_id))

    def build_register_payload(self) -> Dict[str, Any]:
        prof = self._profile()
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
                    "operations": ["navigation.goto"],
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

    def _matches_device(self, device_id: str) -> bool:
        return device_id in (self.device_id, self.terminal_id)

    def _handle_command(self, payload: Dict[str, Any], now: float) -> None:
        action = payload.get("action")
        task_id = str(payload.get("task_id", ""))
        lease_token = str(payload.get("lease_token", ""))
        device_id = str(payload.get("device_id", ""))
        operation = str(payload.get("operation", ""))
        parameters = payload.get("parameters") or {}

        if action == "cancel":
            self._cancelled_before_exec.add(task_id)
            rec = self._tasks.get(task_id)
            if rec and rec.result_payload is None:
                self._stop_and_finish(rec, "CANCELLED", error=None, now=now, never_started=rec.started_mono is None)
            elif rec and rec.result_payload is not None and not rec.acked:
                self._send_result(rec, now)
            return

        if action != "execute":
            return

        existing = self._tasks.get(task_id)
        if existing is not None:
            if existing.parameters != parameters or existing.device_id != device_id or existing.operation != operation:
                return
            if existing.result_payload is not None:
                self._send_result(existing, now)
            return

        if not self._matches_device(device_id) or operation != "navigation.goto":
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

        if task_id in self._cancelled_before_exec:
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

        if task_id in self._cancelled_before_exec:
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
            self._start_navigation(rec, now, deadline)

    def _start_navigation(self, rec: _TaskRecord, now: float, deadline: float) -> None:
        rec.deadline_mono = deadline
        rec.started_mono = now
        rec.status = "RUNNING"
        self._record_outcome(rec, "RUNNING", "授权通过，执行导航")

        self._publish(
            self.topic("status"),
            {
                "version": 2,
                "kind": "status",
                "node_id": self.node_id,
                "task_id": rec.task_id,
                "lease_token": rec.lease_token,
                "state": "RUNNING",
            },
        )

        params = rec.parameters
        x = float(params["x"])
        y = float(params["y"])
        raw_yaw = float(params["yaw"])
        yaw_deg = math.degrees(raw_yaw) if self.config.yaw_unit == "rad" else raw_yaw
        term = self.engine.get_terminal(self.terminal_id)
        scene = self.engine.current_scene
        z = scene.get_elevation(term.floor_idx, x, y)
        named = next((wp for wp in scene.waypoints if wp.get("floor_idx", 0) == term.floor_idx
                      and math.hypot(wp["x"] - x, wp["y"] - y) <= 0.05), None)
        task_type = TaskType.WAYPOINT_DWELL if term.terminal_type == TerminalType.UGV else TaskType.TERRAIN_REACH

        req = TaskRequest(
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
        try:
            self.engine.assign_task(self.terminal_id, req, external=True)
            self._active_task_id = rec.task_id
            self.engine.external_terms[self.terminal_id] = rec.task_id
        except (TerrainUnreachableError, ValueError) as exc:
            self._stop_and_finish(rec, "FAILED", error=str(exc), now=now, never_started=True)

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
            if outcome:
                final_state, error, metrics = outcome
                metrics = metrics.copy()
            else:
                metrics = term.execution_snapshot(rec.task_id)
            if owns_terminal:
                if term.task_id == rec.task_id and term.state not in (TaskState.IDLE, TaskState.ERROR):
                    term.cancel()
                elif term.task_id == rec.task_id and term.state == TaskState.ERROR:
                    term.speed_mps = 0.0
            stopped = never_started or abs(term.speed_mps) < 1e-3
            metrics["task_state"] = term.state.value
        rec.status = final_state
        run_s = 0.0 if never_started or rec.started_mono is None else round(max(0.0, now - rec.started_mono), 3)
        metrics["duration_s"] = run_s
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
            "timing": {"clock": "agent_monotonic", "active_s": run_s, "run_s": run_s},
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
            if not self.connected and self.terminal_id not in self.engine.external_outcomes:
                return

            if self.connected and now - self._last_heartbeat_mono >= self.config.heartbeat_interval_s:
                self._publish(self.topic("heartbeat"), self.build_heartbeat_payload())
                self._last_heartbeat_mono = now

            if self._active_task_id is not None:
                rec = self._tasks.get(self._active_task_id)
                if rec is None or rec.status != "RUNNING":
                    self._active_task_id = None
                else:
                    with self.engine.lock:
                        term = self.engine.get_terminal(self.terminal_id)
                        outcome = self.engine.external_outcomes.get(self.terminal_id)
                        if outcome:
                            self._stop_and_finish(rec, outcome[0], outcome[1], now=now)
                        elif now >= rec.deadline_mono:
                            reason = "障碍物阻塞超时" if term.alert and term.alert.code == "PATH_BLOCKED" else "导航执行超时"
                            self._stop_and_finish(rec, "FAILED", error=reason, now=now)
                        elif term.state == TaskState.ERROR:
                            msg = term.alert.message if term.alert else "终端进入故障状态"
                            self._stop_and_finish(rec, "FAILED", error=msg[:500], now=now)
                        elif term.task_id != rec.task_id:
                            self._stop_and_finish(rec, "CANCELLED", error="导航中断，未收到匹配的到点事件", now=now)

            if not self.connected:
                return
            for rec in self._tasks.values():
                if rec.result_payload is not None and not rec.acked:
                    if now - rec.last_result_sent_mono >= self.config.result_retry_interval_s:
                        self._send_result(rec, now)

            if now - self._last_measurement_mono >= self.config.measurement_interval_s:
                self._publish_measurements(utc)
                self._last_measurement_mono = now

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
                handler = PlatformV2ProtocolHandler(self.engine, self.config, self._publish, terminal_id=tid)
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
        handler = self._by_node_id.get(node_id)
        if handler is not None:
            handler.handle_incoming(topic, payload, now_mono=now_mono)

    def tick(self, now_mono: Optional[float] = None, now_utc: Optional[float] = None) -> None:
        self.sync_terminals(notify_connect=True, now_mono=now_mono)
        with self._lock:
            handlers = list(self.nodes.values())
        for handler in handlers:
            handler.tick(now_mono=now_mono, now_utc=now_utc)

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
