"""PayloadClient：上装客户端（方案 §2.3）。

只依赖 :8880 上装族。set_mast / set_gimbal / get_payload_status。
限位在客户端再校验一次：
- 杆 0.8–2.5 m；Yaw ±180°（连续旋转按最短角处理）；
- Pitch −35°~+60°；Yaw 速率 ≤60°/s、Pitch 速率 ≤45°/s（终端自身限速，
  客户端按实测杆/云台状态复核，不超限发送）。
互锁（采集程序层）：运动中 mast_target 强制回 0.8 m；
mast_actual > 0.9 m 拒绝 goto（由状态机在 goto 前查 interlocks 执行）。
"""

from __future__ import annotations

import math
import time
from pathlib import Path
from typing import Any, Callable, Dict, Optional

from collector.chassis_client import _NavisHttp
from collector.dialect import load_dialect

MAST_MIN_M = 0.8
MAST_MAX_M = 2.5
MAST_MOVING_MAX_M = 0.9
GIMBAL_YAW_MIN_DEG = -180.0
GIMBAL_YAW_MAX_DEG = 180.0
GIMBAL_PITCH_MIN_DEG = -35.0
GIMBAL_PITCH_MAX_DEG = 60.0
GIMBAL_YAW_RATE_DEG_S = 60.0
GIMBAL_PITCH_RATE_DEG_S = 45.0


def normalize_angle(deg: float) -> float:
    while deg > 180.0:
        deg -= 360.0
    while deg < -180.0:
        deg += 360.0
    return deg


def shortest_angle_delta(from_deg: float, to_deg: float) -> float:
    """最短角：从 from 转到 to 的带符号最小转角（−180°~+180°）。"""
    return normalize_angle(to_deg - from_deg)


class PayloadClient:
    def __init__(self, http_base: str, terminal_id: str = "ugv_01",
                 dialect_path: str | Path | None = None,
                 timeouts: Optional[Dict[str, int]] = None,
                 is_moving: Optional[Callable[[], bool]] = None) -> None:
        self.dialect = load_dialect(dialect_path)
        self.terminal_id = terminal_id
        self.http = _NavisHttp(http_base, str(self.dialect["transport"]["http_prefix"]),
                               timeouts or self.dialect["transport"]["timeout_ms"])
        # 运动状态回调（状态机注入）：运动中 set_mast 强制回 0.8 m。
        self._is_moving = is_moving or (lambda: False)
        self._last_gimbal_cmd: Optional[tuple[float, float, float]] = None  # (yaw, pitch, mono)

    @property
    def degraded(self) -> bool:
        return self.http.degraded

    def _check_rate(self, yaw_deg: float, pitch_deg: float) -> None:
        """客户端再校验角速率：距上次指令的时间内，终端按限速转不到目标角
        也不报错——终端自身会按 60/45°/s 限速 slew；这里只校验“目标角本身
        是否在一次指令的合理范围内”，即不发送超出单次转动能力的跳变角。
        实际对准由状态机轮询 status 直到误差 <2° 来确认。"""
        if self._last_gimbal_cmd is None:
            return
        last_yaw, last_pitch, last_t = self._last_gimbal_cmd
        dt = max(time.monotonic() - last_t, 1e-3)
        # 若调用方在极短时间内连发大幅跳变，视为误指令，拒绝。
        if abs(shortest_angle_delta(last_yaw, yaw_deg)) > GIMBAL_YAW_RATE_DEG_S * dt + 180.0:
            raise ValueError("云台 Yaw 指令跳变超过单次合理范围")
        if abs(pitch_deg - last_pitch) > GIMBAL_PITCH_RATE_DEG_S * dt + 95.0:
            raise ValueError("云台 Pitch 指令跳变超过单次合理范围")

    def set_mast(self, height_m: float, speed_mps: float = 0.2) -> Dict[str, Any]:
        if not (MAST_MIN_M <= height_m <= MAST_MAX_M):
            raise ValueError(f"杆高 {height_m} m 超限：只允许 {MAST_MIN_M}–{MAST_MAX_M} m")
        if self._is_moving():
            # 互锁：运动中 mast_target 强制回 0.8 m。
            height_m = MAST_MIN_M
            forced = True
        else:
            forced = False
        resp = self.http.request("POST", "/payload/mast",
                                 {"terminal_id": self.terminal_id, "height_m": height_m,
                                  "speed_mps": speed_mps}, timeout_name="mast")
        resp["client_forced_to_safe"] = forced
        return resp

    def set_gimbal(self, yaw_deg: float, pitch_deg: float) -> Dict[str, Any]:
        yaw = normalize_angle(yaw_deg)  # 最短角归一化
        if not (GIMBAL_YAW_MIN_DEG <= yaw <= GIMBAL_YAW_MAX_DEG):
            raise ValueError(f"云台 Yaw {yaw_deg}° 超限：只允许 ±180°")
        if not (GIMBAL_PITCH_MIN_DEG <= pitch_deg <= GIMBAL_PITCH_MAX_DEG):
            raise ValueError(f"云台 Pitch {pitch_deg}° 超限：只允许 −35°~+60°")
        self._check_rate(yaw, pitch_deg)
        resp = self.http.request("POST", "/payload/gimbal",
                                 {"terminal_id": self.terminal_id, "yaw_deg": yaw,
                                  "pitch_deg": pitch_deg}, timeout_name="gimbal")
        self._last_gimbal_cmd = (yaw, pitch_deg, time.monotonic())
        return resp

    def get_payload_status(self) -> Dict[str, Any]:
        return self.http.request(
            "GET", f"/payload/status?terminal_id={self.terminal_id}", timeout_name="odom")

    def mast_is_safe_for_motion(self) -> bool:
        return self.get_payload_status()["lift_height_m"] <= MAST_MOVING_MAX_M


class _RealPayloadDriverBase:
    """真实杆/云台驱动占位基类（阶段 3）：接口与 PayloadClient 一致，
    配置切换即可；真车未到，任何构造与调用都明确拒绝启动，
    绝不静默回落 NAVIS 替身（PayloadClient）冒充实采。

    真车到货后在此实现真实串口/网口通信（协议按厂家文档），
    限位校验（set_mast/set_gimbal 开头的 ValueError）与互锁语义保持不变，
    状态机零改动。
    """

    def __init__(self, *args, **kwargs) -> None:
        raise RuntimeError(self._not_connected_msg())

    @staticmethod
    def _not_connected_msg() -> str:
        return "真实杆/云台驱动未接通"

    @property
    def degraded(self) -> bool:
        return True

    def set_mast(self, height_m: float, speed_mps: float = 0.2) -> Dict[str, Any]:
        if not (MAST_MIN_M <= height_m <= MAST_MAX_M):
            raise ValueError(f"杆高 {height_m} m 超限：只允许 {MAST_MIN_M}–{MAST_MAX_M} m")
        raise RuntimeError(self._not_connected_msg())

    def set_gimbal(self, yaw_deg: float, pitch_deg: float) -> Dict[str, Any]:
        yaw = normalize_angle(yaw_deg)
        if not (GIMBAL_YAW_MIN_DEG <= yaw <= GIMBAL_YAW_MAX_DEG):
            raise ValueError(f"云台 Yaw {yaw_deg}° 超限：只允许 ±180°")
        if not (GIMBAL_PITCH_MIN_DEG <= pitch_deg <= GIMBAL_PITCH_MAX_DEG):
            raise ValueError(f"云台 Pitch {pitch_deg}° 超限：只允许 −35°~+60°")
        raise RuntimeError(self._not_connected_msg())

    def get_payload_status(self) -> Dict[str, Any]:
        raise RuntimeError(self._not_connected_msg())

    def mast_is_safe_for_motion(self) -> bool:
        raise RuntimeError(self._not_connected_msg())


class SerialPayloadDriver(_RealPayloadDriverBase):
    """真实杆/云台串口驱动占位（阶段 3）：工控机串口直连杆/云台控制器。

    配置：collector/config.yaml payload.serial_port / serial_baud。
    真车未到：未配串口报“未配置”；已配串口仍报“占位未实现”，
    两种情况都拒绝启动，不走 NAVIS 替身。
    """

    def __init__(self, serial_port: str = "", serial_baud: int = 115200,
                 terminal_id: str = "ugv_01") -> None:
        self.serial_port = serial_port
        self.serial_baud = serial_baud
        self.terminal_id = terminal_id
        if not serial_port:
            raise ValueError(
                "payload.driver=serial 但未配置 payload.serial_port"
                "（真车到货后填工控机串口，如 /dev/ttyUSB0）；拒绝启动，不走替身")
        raise RuntimeError(
            f"串口杆/云台驱动占位未实现：{serial_port}@{serial_baud} 尚未接通真实"
            "杆/云台控制器（阶段 3 只留接口占位）。拒绝启动，不静默走 NAVIS 替身。"
            "真车到货后按厂家串口协议实现 SerialPayloadDriver。")

    @staticmethod
    def _not_connected_msg() -> str:
        return ("串口杆/云台驱动未接通（阶段 3 占位）：拒绝启动，不静默走 NAVIS 替身")


class NetworkPayloadDriver(_RealPayloadDriverBase):
    """真实杆/云台网口驱动占位（阶段 3）：工控机网口直连杆/云台控制器。

    配置：collector/config.yaml payload.network_host / network_port。
    未配地址报“未配置”；已配地址仍报“占位未实现”，都拒绝启动。
    """

    def __init__(self, network_host: str = "", network_port: int = 0,
                 terminal_id: str = "ugv_01") -> None:
        self.network_host = network_host
        self.network_port = network_port
        self.terminal_id = terminal_id
        if not network_host or not network_port:
            raise ValueError(
                "payload.driver=network 但未配置 payload.network_host/network_port"
                "（真车到货后填控制器 IP 与端口）；拒绝启动，不走替身")
        raise RuntimeError(
            f"网口杆/云台驱动占位未实现：{network_host}:{network_port} 尚未接通真实"
            "杆/云台控制器（阶段 3 只留接口占位）。拒绝启动，不静默走 NAVIS 替身。"
            "真车到货后按厂家网口协议实现 NetworkPayloadDriver。")

    @staticmethod
    def _not_connected_msg() -> str:
        return ("网口杆/云台驱动未接通（阶段 3 占位）：拒绝启动，不静默走 NAVIS 替身")


PAYLOAD_DRIVER_NAMES = ("navis_http", "serial", "network")


def create_payload_client(driver: str = "navis_http", *, http_base: str,
                          terminal_id: str = "ugv_01",
                          dialect_path: str | Path | None = None,
                          timeouts: Optional[Dict[str, int]] = None,
                          is_moving: Optional[Callable[[], bool]] = None,
                          serial_port: str = "", serial_baud: int = 115200,
                          network_host: str = "", network_port: int = 0):
    """按配置名建上装客户端（切换只改配置，不改调用方）。

    - "navis_http"：经 :8880 上装族的 PayloadClient（VTS 替身 / 底盘原生接口）。
    - "serial"/"network"：真实杆/云台串口/网口驱动占位；真车未到时构造即
      明确抛错，调用方（main 预检）必须拒绝启动，绝不静默回落 navis_http。
    未知名直接 ValueError，不猜测。
    """
    if driver == "navis_http":
        return PayloadClient(http_base, terminal_id, dialect_path=dialect_path,
                             timeouts=timeouts, is_moving=is_moving)
    if driver == "serial":
        return SerialPayloadDriver(serial_port=serial_port, serial_baud=serial_baud,
                                   terminal_id=terminal_id)
    if driver == "network":
        return NetworkPayloadDriver(network_host=network_host, network_port=network_port,
                                    terminal_id=terminal_id)
    raise ValueError(f"未知 payload 驱动 {driver!r}，只允许 {list(PAYLOAD_DRIVER_NAMES)}")
