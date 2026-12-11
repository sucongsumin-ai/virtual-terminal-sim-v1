"""MqttBridge：platform/v2 桥接（方案 §5.4）。

沿用现有 platform/v2 主题与 1 Hz 心跳/遥测节律：
platform/v2/nodes/{node_id}/status|measurement|result。
状态上报新增 phase / point_index / point_count / point_id / attempt；
measurement 维持 1 Hz，采集窗口内链路 4 指标只在对准快照存在时发。
命令订阅：只接受 measurement.multi_point_collect /
measurement.dual_align_collect（v1.0-draft），取消/暂停复用既有动作。
默认关闭（mqtt.enabled=false）；无 broker 时只记日志，不阻塞采集。
"""

from __future__ import annotations

import json
import logging
import threading
import time
from typing import Any, Callable, Dict, Optional

log = logging.getLogger("collector.mqtt")

try:
    import paho.mqtt.client as mqtt_client
except ImportError:  # pragma: no cover
    mqtt_client = None

OPERATIONS = ("measurement.multi_point_collect", "measurement.dual_align_collect")


class MqttBridge:
    def __init__(self, config: Dict[str, Any],
                 on_command: Optional[Callable[[Dict[str, Any]], None]] = None) -> None:
        self.config = config
        self.node_id = config.get("node_id", "ugv-01")
        self.on_command = on_command
        self.enabled = bool(config.get("enabled", False))
        self._client = None
        self._connected = False
        self._last_status_mono = 0.0
        self._lock = threading.Lock()

    def topic(self, kind: str) -> str:
        return f"platform/v2/nodes/{self.node_id}/{kind}"

    def start(self) -> bool:
        if not self.enabled:
            log.info("MQTT 桥接未启用（mqtt.enabled=false），CLI/Mock 驱动验收")
            return False
        if mqtt_client is None:
            log.warning("缺少 paho-mqtt，MQTT 桥接无法启动")
            return False
        client = mqtt_client.Client(mqtt_client.CallbackAPIVersion.VERSION2)
        if self.config.get("username"):
            client.username_pw_set(self.config.get("username") or "",
                                   self.config.get("password") or "")
        client.on_connect = self._on_connect
        client.on_message = self._on_message
        client.on_disconnect = self._on_disconnect
        try:
            client.connect(self.config.get("broker", "127.0.0.1"),
                           int(self.config.get("port", 1883)), keepalive=30)
        except Exception as exc:
            log.warning("MQTT 连接失败（%s），继续本地采集：%s", self.config.get("broker"), exc)
            return False
        self._client = client
        client.loop_start()
        return True

    def stop(self) -> None:
        if self._client is not None:
            with _suppress():
                self._client.loop_stop()
                self._client.disconnect()
            self._client = None
        self._connected = False

    # -- 回调 --
    def _on_connect(self, client, userdata, flags, reason_code, properties=None):
        self._connected = reason_code == 0
        if self._connected:
            client.subscribe(self.topic("command"))
            log.info("MQTT 已连接 %s，订阅 %s", self.config.get("broker"), self.topic("command"))

    def _on_disconnect(self, client, userdata, flags, reason_code, properties=None):
        self._connected = False

    def _on_message(self, client, userdata, msg):
        try:
            payload = json.loads(msg.payload.decode("utf-8"))
        except Exception:
            log.warning("MQTT 收到非 JSON 命令，已忽略")
            return
        operation = payload.get("operation")
        if operation not in OPERATIONS:
            log.warning("MQTT 收到未知 operation %r（v1.0-draft 只认 %s），已忽略",
                        operation, OPERATIONS)
            return
        if self.on_command:
            self.on_command(payload)

    # -- 发布 --
    def _publish(self, kind: str, payload: Dict[str, Any]) -> bool:
        if not self.enabled or self._client is None or not self._connected:
            return False
        try:
            self._client.publish(self.topic(kind), json.dumps(payload, ensure_ascii=False), qos=1)
            return True
        except Exception as exc:
            log.warning("MQTT 发布 %s 失败：%s", kind, exc)
            return False

    def publish_status(self, phase: str, point_index: int, point_count: int,
                       point_id: Optional[str], attempt: int) -> bool:
        """状态 1 Hz 节流（调用方每 tick 调，内部限流）。"""
        now = time.monotonic()
        with self._lock:
            if now - self._last_status_mono < 1.0:
                return False
            self._last_status_mono = now
        return self._publish("status", {
            "kind": "status", "node_id": self.node_id,
            "phase": phase, "point_index": point_index, "point_count": point_count,
            "point_id": point_id, "attempt": attempt,
            "timestamp_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        })

    def publish_measurement(self, link: Dict[str, Any], point_id: Optional[str]) -> bool:
        """采集窗口内链路 4 指标（仅对准快照存在时发，不提频、不发陈旧值）。"""
        if link is None:
            return False
        return self._publish("measurement", {
            "kind": "measurement", "node_id": self.node_id, "point_id": point_id,
            "path_loss_db": link.get("path_loss_db"), "snr_db": link.get("snr_db"),
            "rate_mbps": link.get("rate_mbps"), "link_grade": link.get("link_grade"),
            "timestamp_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        })

    def publish_result(self, metadata: Dict[str, Any]) -> bool:
        return self._publish("result", {
            "kind": "result", "node_id": self.node_id, "metadata": metadata,
            "timestamp_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        })


class _suppress:
    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return True
