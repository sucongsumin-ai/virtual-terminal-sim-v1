from __future__ import annotations

import hashlib
import json
import math
import os
import threading
import time
import uuid
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, List, Optional, Set, Tuple

from backend.engine.pathfinder import TerrainUnreachableError
from backend.engine.simulator import SimulationEngine
from backend.models import TaskRequest, TaskState, TaskType, WaypointInput

PublishFn = Callable[[str, Dict[str, Any]], None]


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
    started_mono: float = 0.0
    deadline_mono: float = 0.0
    result_payload: Optional[Dict[str, Any]] = None
    result_id: Optional[str] = None
    acked: bool = False
    last_result_sent_mono: float = 0.0


class PlatformV2ProtocolHandler:
    """Pure protocol state machine implementing platform/v2 MQTT contract for vts-v1."""

    DEVICE_TO_TERMINAL: Dict[str, str] = {
        "ugv-01": "ugv_01",
        "dog-01": "dog_01",
        "ugv_01": "ugv_01",
        "dog_01": "dog_01",
    }

    TERMINAL_TO_DEVICE: Dict[str, str] = {
        "ugv_01": "ugv-01",
        "dog_01": "dog-01",
    }

    def __init__(
        self,
        engine: SimulationEngine,
        config: PlatformV2Config,
        publish_fn: PublishFn,
        boot_id: Optional[str] = None,
    ) -> None:
        self.engine = engine
        self.config = config
        self._publish = publish_fn
        self.boot_id = boot_id or f"boot-{uuid.uuid4().hex[:10]}"
        self._lock = threading.RLock()

        self._tasks: Dict[str, _TaskRecord] = {}  # keyed by task_id
        self._cancelled_before_exec: Set[str] = set()
        self._active_by_terminal: Dict[str, str] = {}  # terminal_id -> task_id
        self._measurement_seq: Dict[Tuple[str, str, str], int] = {}

        self._last_heartbeat_mono: float = 0.0
        self._last_measurement_mono: float = 0.0
        self.connected: bool = False

    def topic(self, suffix: str) -> str:
        return f"platform/v2/nodes/{self.config.node_id}/{suffix}"

    def build_register_payload(self) -> Dict[str, Any]:
        return {
            "version": 2,
            "kind": "register",
            "node_id": self.config.node_id,
            "boot_id": self.boot_id,
            "display_name": self.config.display_name,
            "devices": [
                {
                    "device_id": "ugv-01",
                    "device_type": "robot",
                    "display_name": "虚拟机器车 (ugv_01)",
                    "model": "Virtual UGV UMR-Class",
                    "execution_mode": "software",
                    "operations": ["navigation.goto"],
                },
                {
                    "device_id": "dog-01",
                    "device_type": "robot",
                    "display_name": "虚拟机器狗 (dog_01)",
                    "model": "Virtual Quadruped",
                    "execution_mode": "software",
                    "operations": ["navigation.goto"],
                },
            ],
        }

    def build_heartbeat_payload(self) -> Dict[str, Any]:
        return {
            "version": 2,
            "kind": "heartbeat",
            "node_id": self.config.node_id,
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
                None,
                f"已接入 platform/v2 ({self.config.node_id})，注册 ugv-01 / dog-01",
                {"node_id": self.config.node_id, "boot_id": self.boot_id},
            )

    def on_disconnected(self) -> None:
        with self._lock:
            self.connected = False

    def handle_incoming(self, topic: str, payload: Dict[str, Any], now_mono: Optional[float] = None) -> None:
        now = time.monotonic() if now_mono is None else now_mono
        if topic != self.topic("command"):
            return
        if payload.get("version") != 2 or payload.get("node_id") != self.config.node_id:
            return

        kind = payload.get("kind")
        with self._lock:
            if kind == "command":
                self._handle_command(payload, now)
            elif kind == "authorization_reply":
                self._handle_auth_reply(payload, now)
            elif kind == "ack":
                self._handle_ack(payload)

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
                self._stop_and_finish(rec, "CANCELLED", error=None, now=now)
            elif rec and rec.result_payload is not None and not rec.acked:
                self._send_result(rec, now)
            return

        if action != "execute":
            return

        # Idempotent duplicate handling & parameter conflict check
        existing = self._tasks.get(task_id)
        if existing is not None:
            if existing.parameters != parameters or existing.device_id != device_id or existing.operation != operation:
                # Parameter conflict for same task_id -> reject cleanly
                return
            if existing.result_payload is not None:
                self._send_result(existing, now)
            return

        terminal_id = self.DEVICE_TO_TERMINAL.get(device_id)
        if terminal_id is None or operation != "navigation.goto":
            return

        rec = _TaskRecord(
            task_id=task_id,
            lease_token=lease_token,
            device_id=device_id,
            terminal_id=terminal_id,
            operation=operation,
            parameters=dict(parameters),
        )
        self._tasks[task_id] = rec

        # Cancel arrived before execute -> never start, immediately finalize as CANCELLED
        if task_id in self._cancelled_before_exec:
            self._stop_and_finish(rec, "CANCELLED", error=None, now=now)
            return

        # Request execution authorization anchored at local monotonic clock
        rec.nonce = uuid.uuid4().hex[:12]
        rec.auth_requested_mono = now
        self._publish(
            self.topic("authorization"),
            {
                "version": 2,
                "kind": "authorization_request",
                "node_id": self.config.node_id,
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
            self._stop_and_finish(rec, "CANCELLED", error=None, now=now)
            return

        allowed = bool(payload.get("allowed", False))
        remaining_s = float(payload.get("remaining_s", 0.0))
        # Anchor deadline to authorization_request send time (never extend from reply receipt)
        deadline = rec.auth_requested_mono + remaining_s
        if not allowed or now >= deadline:
            rec.status = "REJECTED"
            return

        rec.deadline_mono = deadline
        rec.started_mono = now
        rec.status = "RUNNING"

        # Publish RUNNING status before executing on simulation engine
        self._publish(
            self.topic("status"),
            {
                "version": 2,
                "kind": "status",
                "node_id": self.config.node_id,
                "task_id": rec.task_id,
                "lease_token": rec.lease_token,
                "state": "RUNNING",
            },
        )

        # Dispatch navigation.goto onto vts-v1 simulation engine
        params = rec.parameters
        x = float(params["x"])
        y = float(params["y"])
        raw_yaw = float(params["yaw"])
        yaw_deg = math.degrees(raw_yaw) if self.config.yaw_unit == "rad" else raw_yaw
        term = self.engine.get_terminal(rec.terminal_id)
        z = self.engine.current_scene.get_elevation(term.floor_idx, x, y)

        req = TaskRequest(
            task_id=rec.task_id,
            scene_id=self.engine.current_scene.scene_id,
            task_type=TaskType.WAYPOINT_DWELL if rec.terminal_id == "ugv_01" else TaskType.TERRAIN_REACH,
            loop_count=1,
            waypoints=[
                WaypointInput(
                    point_id=f"V2_{rec.task_id[:8]}",
                    name="平台下发目标",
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
            self.engine.assign_task(rec.terminal_id, req)
            self._active_by_terminal[rec.terminal_id] = rec.task_id
        except (TerrainUnreachableError, ValueError) as exc:
            self._stop_and_finish(rec, "FAILED", error=str(exc)[:500], now=now)

    def _handle_ack(self, payload: Dict[str, Any]) -> None:
        task_id = str(payload.get("task_id", ""))
        rec = self._tasks.get(task_id)
        if rec is None or rec.result_id is None:
            return
        if (
            payload.get("lease_token") == rec.lease_token
            and payload.get("result_id") == rec.result_id
        ):
            rec.acked = True

    def _stop_and_finish(
        self,
        rec: _TaskRecord,
        final_state: str,
        error: Optional[str],
        now: float,
    ) -> None:
        term = self.engine.get_terminal(rec.terminal_id)
        # Ensure device is confirmed stopped before publishing result
        if self._active_by_terminal.get(rec.terminal_id) == rec.task_id:
            if term.state not in (TaskState.IDLE, TaskState.ERROR):
                term.cancel()
            elif term.state == TaskState.ERROR:
                term.speed_mps = 0.0
            self._active_by_terminal.pop(rec.terminal_id, None)

        stopped = abs(term.speed_mps) < 1e-3
        rec.status = final_state
        run_s = round(max(0.0, now - rec.started_mono), 3) if rec.started_mono > 0 else 0.0
        result_payload: Dict[str, Any] = {
            "version": 2,
            "kind": "result",
            "node_id": self.config.node_id,
            "task_id": rec.task_id,
            "lease_token": rec.lease_token,
            "state": final_state,
            "stopped": stopped,
            "metadata": {
                "software": True,
                "scene_id": self.engine.current_scene.scene_id,
                "device_id": rec.device_id,
                "final_pose": {
                    "x": round(term.pose.x, 3),
                    "y": round(term.pose.y, 3),
                    "z": round(term.pose.z, 3),
                    "yaw": round(term.pose.yaw, 1),
                },
                "battery_pct": round(term.battery_pct, 1),
                "timing": {
                    "clock": "agent_monotonic",
                    "run_s": run_s,
                },
            },
            "error": error,
        }
        rec.result_payload = result_payload
        rec.result_id = compute_result_id(result_payload)
        self._send_result(rec, now)

    def _send_result(self, rec: _TaskRecord, now: float) -> None:
        if rec.result_payload is None:
            return
        self._publish(self.topic("result"), rec.result_payload)
        rec.last_result_sent_mono = now

    def _publish_measurements(self, now_utc: float) -> None:
        for tid, term in self.engine.terminals.items():
            device_id = self.TERMINAL_TO_DEVICE[tid]
            active_task_id = self._active_by_terminal.get(tid)
            stream_id = active_task_id or "telemetry"
            metrics = [
                ("battery_pct", "%", round(term.battery_pct, 1)),
                ("pose_x", "m", round(term.pose.x, 3)),
                ("pose_y", "m", round(term.pose.y, 3)),
                ("pose_z", "m", round(term.pose.z, 3)),
                ("speed_mps", "m/s", round(term.speed_mps, 2)),
            ]
            for metric, unit, value in metrics:
                seq_key = (device_id, stream_id, metric)
                seq = self._measurement_seq.get(seq_key, 0)
                self._measurement_seq[seq_key] = seq + 1
                self._publish(
                    self.topic("measurement"),
                    {
                        "version": 2,
                        "kind": "measurement",
                        "node_id": self.config.node_id,
                        "device_id": device_id,
                        "boot_id": self.boot_id,
                        "stream_id": stream_id,
                        "metric": metric,
                        "unit": unit,
                        "sequence": seq,
                        "value": value,
                        "captured_at": round(now_utc, 3),
                        "clock_source": "host_utc",
                        "quality": "valid",
                    },
                )

    def tick(self, now_mono: Optional[float] = None, now_utc: Optional[float] = None) -> None:
        now = time.monotonic() if now_mono is None else now_mono
        utc = time.time() if now_utc is None else now_utc
        with self._lock:
            if not self.connected:
                return

            # 1. Heartbeat
            if now - self._last_heartbeat_mono >= self.config.heartbeat_interval_s:
                self._publish(self.topic("heartbeat"), self.build_heartbeat_payload())
                self._last_heartbeat_mono = now

            # 2. Check active RUNNING tasks for completion, error, or deadline expiry
            for tid, task_id in list(self._active_by_terminal.items()):
                rec = self._tasks.get(task_id)
                if rec is None or rec.status != "RUNNING":
                    self._active_by_terminal.pop(tid, None)
                    continue
                term = self.engine.get_terminal(tid)
                if now >= rec.deadline_mono:
                    self._stop_and_finish(rec, "FAILED", error="task deadline exceeded", now=now)
                elif term.state == TaskState.ERROR:
                    msg = term.alert.message if term.alert else "terminal entered ERROR state"
                    self._stop_and_finish(rec, "FAILED", error=msg[:500], now=now)
                elif term.state == TaskState.IDLE and term.task_id is None:
                    self._stop_and_finish(rec, "COMPLETED", error=None, now=now)
                elif term.task_id not in (None, rec.task_id):
                    # Task was preempted (e.g. low battery auto-charge or local override)
                    self._stop_and_finish(rec, "CANCELLED", error="preempted by higher-priority task", now=now)

            # 3. Retransmit unacked results until matching application ACK arrives
            for rec in self._tasks.values():
                if rec.result_payload is not None and not rec.acked:
                    if now - rec.last_result_sent_mono >= self.config.result_retry_interval_s:
                        self._send_result(rec, now)

            # 4. Periodic scalar measurements
            if now - self._last_measurement_mono >= self.config.measurement_interval_s:
                self._publish_measurements(utc)
                self._last_measurement_mono = now

    def get_status_summary(self) -> Dict[str, Any]:
        with self._lock:
            return {
                "enabled": self.config.enabled,
                "connected": self.connected,
                "broker": f"{self.config.broker_host}:{self.config.broker_port}" if self.config.enabled else None,
                "node_id": self.config.node_id,
                "boot_id": self.boot_id,
                "devices": ["ugv-01", "dog-01"],
                "active_tasks": dict(self._active_by_terminal),
                "unacked_results": [r.task_id for r in self._tasks.values() if r.result_payload and not r.acked],
            }


class PlatformV2MqttBridge:
    """Paho-MQTT QoS 1 transport wrapper around PlatformV2ProtocolHandler."""

    def __init__(self, engine: SimulationEngine, config: Optional[PlatformV2Config] = None) -> None:
        self.config = config or PlatformV2Config.from_env()
        self.handler = PlatformV2ProtocolHandler(engine, self.config, self._publish_mqtt)
        self._client = None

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
            client_id=f"{self.config.node_id}-{self.handler.boot_id}",
        )
        if self.config.username:
            client.username_pw_set(self.config.username, self.config.password)

        def _on_connect(cl, userdata, flags, reason_code, properties=None):
            if reason_code == 0:
                cl.subscribe(self.handler.topic("command"), qos=1)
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

    def stop(self) -> None:
        if self._client is not None:
            try:
                self._client.loop_stop()
                self._client.disconnect()
            except Exception:
                pass
            self._client = None
        self.handler.on_disconnected()
