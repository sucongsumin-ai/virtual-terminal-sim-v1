"""VTS-V1 精简版 NAVIS 真车替身接口（方案 §2.1，最小子集）。

HTTP :8880（REST）+ WS :9090（/odom 50 Hz、/telemetry 20 Hz）。
只留测量闭环必需的：健康/位姿、导航 goto/cancel/pause/resume、电池/BMS、
急停/安全互锁、上装机构（升杆/云台）、状态。砍掉建图、地图管理、相机流、
定时任务、固件升级、诊断全量导出。

方言：前缀/超时/键名/枚举以 backend/adapter/navis_dialect.yaml 为准，
本模块只做映射，不做决策。互锁在接口层与采集程序层两边一致实现：
- mast_actual > 0.9 m 时拒绝 goto；
- 运动中 mast_target 强制回 0.8 m；
- 采集窗口内禁止 goto 由采集程序层强制（替身不知道窗口）。

处理逻辑集中在 NavisStandin 类（可直接单测）；create_navis_app /
create_navis_ws_app 只是 FastAPI 薄包装。

标为 /test/* 的端点是替身专用的演示快进钩子，不属于 NAVIS 契约：
只用于阶段 1 验收（调倍速、置电量以快进回充等待），真车 NAVIS 没有它们。
"""

from __future__ import annotations

import asyncio
import hashlib
import json
import math
import time
from contextlib import suppress
from typing import Any, Dict, Optional

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from pydantic import BaseModel, Field

from backend.adapter.navis_dialect import load_dialect
from backend.engine.error_injector import PROFILES, ErrorInjector
from backend.engine.terminal import MOVING_LIFT_MAX_M
from backend.models import TaskRequest, TaskState, TaskType, WaypointInput

# 定位协方差占位值（仿真假设）：静止 0.0004 m²、运动 0.0012 m²，
# 均低于 SETTLE 门限 0.0025 m²；定位丢失时 0.01 m²（必然超门限）。
COVARIANCE_STATIONARY_M2 = 0.0004
COVARIANCE_MOVING_M2 = 0.0012
COVARIANCE_LOST_M2 = 0.01

DEFAULT_TERMINAL_ID = "ugv_01"


class GotoRequest(BaseModel):
    terminal_id: str = DEFAULT_TERMINAL_ID
    x: float
    y: float
    yaw: float = 0.0
    timeout_s: float = 120.0


class MastRequest(BaseModel):
    terminal_id: str = DEFAULT_TERMINAL_ID
    height_m: float = Field(ge=0.8, le=2.5)
    speed_mps: float = 0.2  # 占位杆速，待实测替换；替身固定 0.2 m/s


class GimbalRequest(BaseModel):
    terminal_id: str = DEFAULT_TERMINAL_ID
    yaw_deg: Optional[float] = None
    pitch_deg: Optional[float] = None


class EstopRequest(BaseModel):
    terminal_id: str = DEFAULT_TERMINAL_ID
    active: bool = True


class TerminalRequest(BaseModel):
    terminal_id: str = DEFAULT_TERMINAL_ID


class TestBatteryRequest(BaseModel):
    """替身专用快进钩子：置电量（验收回充演示用，真车 NAVIS 没有）。"""
    terminal_id: str = DEFAULT_TERMINAL_ID
    soc_pct: float = Field(ge=1.0, le=100.0)


class TestSpeedRequest(BaseModel):
    speed_multiplier: float = 1.0


class ErrorInjectionRequest(BaseModel):
    """替身专用钩子：误差注入开关/档位（阶段 2，方案 §4.1）。
    只在 VTS 替身侧生效；采集程序与实车链路永远不注入。"""
    enabled: bool = False
    profile: str = "off"
    seed: Optional[int] = None


def _normalize_angle(deg: float) -> float:
    while deg > 180.0:
        deg -= 360.0
    while deg < -180.0:
        deg += 360.0
    return deg


class _YawRateTracker:
    """由连续位姿采样估算角速度（替身无原生角速度上报时用）。"""

    def __init__(self) -> None:
        self._last: Dict[str, tuple[float, float]] = {}

    def angular_vel_radps(self, terminal_id: str, yaw_deg: float) -> float:
        now = time.monotonic()
        prev = self._last.get(terminal_id)
        self._last[terminal_id] = (yaw_deg, now)
        if prev is None:
            return 0.0
        prev_yaw, prev_t = prev
        dt = now - prev_t
        if dt <= 0:
            return 0.0
        return math.radians(_normalize_angle(yaw_deg - prev_yaw)) / dt


def _localization_status(term) -> str:
    if term.alert is not None and term.alert.code == "LOCALIZATION_LOST":
        return "LOST"
    if term.state == TaskState.ERROR:
        return "LOST"
    return "OK"


class NavisStandin:
    """NAVIS 替身处理逻辑（与传输层无关，可直接单测）。"""

    def __init__(self, engine, dialect=None, error_injector=None) -> None:
        self.engine = engine
        self.dialect = dialect or load_dialect()
        self.prefix = str(self.dialect["transport"]["http_prefix"])
        self._tracker = _YawRateTracker()
        # 误差注入器（方案 §4.1–§4.2）：只在替身侧，默认关闭。
        self.error_injector = error_injector or ErrorInjector()

    # -- 内部 --
    def _term(self, terminal_id: str):
        try:
            return self.engine.get_terminal(terminal_id)
        except KeyError as exc:
            raise HTTPException(status_code=404, detail={"code": "NOT_FOUND", "message": str(exc)})

    def _pose(self, terminal_id: str, allow_drop: bool = False) -> Optional[Dict[str, Any]]:
        """真值位姿 →（误差注入）→ 上报位姿。allow_drop=True 时 WS 50 Hz
        通道可丢帧（返回 None）；HTTP 查询永不丢帧。关闭注入时原样返回。"""
        term = self._term(terminal_id)
        status = _localization_status(term)
        if status == "LOST":
            covariance = COVARIANCE_LOST_M2
        elif term.state in (TaskState.MOVING, TaskState.RETURNING):
            covariance = COVARIANCE_MOVING_M2
        else:
            covariance = COVARIANCE_STATIONARY_M2
        pose = {
            "terminal_id": terminal_id,
            "x": round(term.pose.x, 6),
            "y": round(term.pose.y, 6),
            "yaw": round(term.pose.yaw, 6),
            "floor_idx": term.floor_idx,
            "linear_vel": round(term.speed_mps, 6),
            "angular_vel": round(self._tracker.angular_vel_radps(terminal_id, term.pose.yaw), 6),
            "covariance_trace": covariance,
            "localization_status": status,
            "task_state": term.state.value,
            "timestamp_mono_ms": int(time.monotonic() * 1000),
            "timestamp_utc_ms": int(time.time() * 1000),
        }
        return self.error_injector.apply(pose, terminal_id, allow_drop=allow_drop)

    # -- 健康/位姿 --
    def health(self) -> Dict[str, Any]:
        return {"status": "ok", "scene_id": self.engine.current_scene.scene_id,
                "terminal_id": DEFAULT_TERMINAL_ID,
                "battery_profile": self.engine.battery_profile,
                "sim_time_s": round(self.engine.sim_time_s, 2),
                "wall_time_s": round(self.engine.wall_time_s, 2)}

    def pose(self, terminal_id: str = DEFAULT_TERMINAL_ID) -> Dict[str, Any]:
        with self.engine.lock:
            return self._pose(terminal_id)

    def odom(self, terminal_id: str = DEFAULT_TERMINAL_ID) -> Dict[str, Any]:
        """HTTP 版 odom（轮询兜底）；50 Hz 主通道是 WS :9090/odom。"""
        return self.pose(terminal_id)

    # -- 导航 --
    def goto(self, req: GotoRequest) -> Dict[str, Any]:
        term = self._term(req.terminal_id)
        with self.engine.lock:
            if term.estop_active:
                raise HTTPException(status_code=409, detail={
                    "accepted": False, "error_code": "ESTOP_ACTIVE",
                    "message": "急停已触发，请先清除急停"})
            if term.lift_height > MOVING_LIFT_MAX_M:
                raise HTTPException(status_code=409, detail={
                    "accepted": False, "error_code": "MAST_TOO_HIGH",
                    "message": f"杆高 {term.lift_height:.2f} m > {MOVING_LIFT_MAX_M} m，禁止运动"})
            if term.state != TaskState.IDLE or term.task_id is not None:
                raise HTTPException(status_code=409, detail={
                    "accepted": False, "error_code": "TASK_BUSY",
                    "message": f"终端正处于 {term.state.value}，不接受新 goto"})
            task_id = f"NAV_{int(time.time() * 1000)}"
            try:
                self.engine.assign_task(
                    req.terminal_id,
                    TaskRequest(task_id=task_id, task_type=TaskType.WAYPOINT_DWELL,
                                waypoints=[WaypointInput(point_id="NAV_TARGET", x=req.x, y=req.y,
                                                         yaw=req.yaw, dwell_sec=0.0)]),
                    external=True,
                )
            except ValueError as exc:
                raise HTTPException(status_code=400, detail={
                    "accepted": False, "error_code": "INVALID_TARGET", "message": str(exc)})
            return {"accepted": True, "task_id": task_id, "error_code": None}

    def cancel(self, terminal_id: str = DEFAULT_TERMINAL_ID) -> Dict[str, Any]:
        term = self._term(terminal_id)
        with self.engine.lock:
            term.cancel()
            return {"accepted": True, "task_id": None, "error_code": None}

    def pause(self, terminal_id: str = DEFAULT_TERMINAL_ID) -> Dict[str, Any]:
        term = self._term(terminal_id)
        with self.engine.lock:
            term.pause()
            return {"accepted": True, "task_state": term.state.value, "error_code": None}

    def resume(self, terminal_id: str = DEFAULT_TERMINAL_ID) -> Dict[str, Any]:
        term = self._term(terminal_id)
        with self.engine.lock:
            term.resume()
            return {"accepted": True, "task_state": term.state.value, "error_code": None}

    # -- 电池/安全 --
    def battery(self, terminal_id: str = DEFAULT_TERMINAL_ID) -> Dict[str, Any]:
        term = self._term(terminal_id)
        with self.engine.lock:
            extra = term.to_telemetry().extra
            charging = term.state == TaskState.CHARGING
            return {
                "terminal_id": terminal_id,
                "soc_pct": round(term.battery_pct, 2),
                "voltage_v": extra.get("bms_voltage_v"),
                "current_a": extra.get("bms_current_a"),
                "charging": charging,
                "charge_state": "CHARGING" if charging else (
                    "FULL" if term.battery_pct >= 99.9 else "DISCHARGING"),
                "battery_profile": term.battery_profile,
                "sim_time_s": round(self.engine.sim_time_s, 2),
                "wall_time_s": round(self.engine.wall_time_s, 2),
            }

    def estop(self, req: EstopRequest) -> Dict[str, Any]:
        term = self._term(req.terminal_id)
        with self.engine.lock:
            term.set_estop(req.active)
            return {"accepted": True, "terminal_id": req.terminal_id,
                    "estop_active": term.estop_active, "error_code": None}

    def interlocks(self, terminal_id: str = DEFAULT_TERMINAL_ID) -> Dict[str, Any]:
        term = self._term(terminal_id)
        with self.engine.lock:
            moving = term.state in (TaskState.MOVING, TaskState.RETURNING)
            return {
                "terminal_id": terminal_id,
                "mast_moving_lock": term.lift_height > MOVING_LIFT_MAX_M,
                "mast_height_m": round(term.lift_height, 3),
                "moving": moving,
                "estop_active": term.estop_active,
                "goto_allowed": (not term.estop_active
                                 and term.lift_height <= MOVING_LIFT_MAX_M
                                 and term.state == TaskState.IDLE),
            }

    # -- 上装 --
    def set_mast(self, req: MastRequest) -> Dict[str, Any]:
        term = self._term(req.terminal_id)
        with self.engine.lock:
            if term.terminal_type.value != "UGV":
                raise HTTPException(status_code=400, detail={
                    "accepted": False, "error_code": "NOT_UGV", "message": "仅无人车有升降杆"})
            moving = term.state in (TaskState.MOVING, TaskState.RETURNING)
            if moving:
                # 互锁：运动中 mast_target 强制回 0.8 m。
                term.target_lift_height = 0.8
                return {"accepted": True, "terminal_id": req.terminal_id,
                        "height_m": 0.8, "target_height_m": 0.8,
                        "forced_to_safe": True, "error_code": "MAST_FORCED_LOW_WHILE_MOVING"}
            term.target_lift_height = req.height_m
            return {"accepted": True, "terminal_id": req.terminal_id,
                    "height_m": round(term.lift_height, 3),
                    "target_height_m": req.height_m,
                    "forced_to_safe": False, "error_code": None}

    def set_gimbal(self, req: GimbalRequest) -> Dict[str, Any]:
        term = self._term(req.terminal_id)
        with self.engine.lock:
            if term.terminal_type.value != "UGV":
                raise HTTPException(status_code=400, detail={
                    "accepted": False, "error_code": "NOT_UGV", "message": "仅无人车有云台"})
            yaw = _normalize_angle(req.yaw_deg) if req.yaw_deg is not None else None
            pitch = (max(-35.0, min(60.0, req.pitch_deg))
                     if req.pitch_deg is not None else None)
            term.set_gimbal_target(yaw=yaw, pitch=pitch, align_target_id="NAVIS")
            return {"accepted": True, "terminal_id": req.terminal_id,
                    "target_yaw_deg": term.target_gimbal_yaw,
                    "target_pitch_deg": term.target_gimbal_pitch, "error_code": None}

    def payload_status(self, terminal_id: str = DEFAULT_TERMINAL_ID) -> Dict[str, Any]:
        term = self._term(terminal_id)
        with self.engine.lock:
            return {
                "terminal_id": terminal_id,
                "lift_height_m": round(term.lift_height, 3),
                "target_lift_height_m": round(term.target_lift_height, 3),
                "gimbal_yaw_deg": round(term.gimbal_yaw, 2),
                "gimbal_pitch_deg": round(term.gimbal_pitch, 2),
                "target_gimbal_yaw_deg": round(term.target_gimbal_yaw, 2),
                "target_gimbal_pitch_deg": round(term.target_gimbal_pitch, 2),
                "align_state": term.align_state,
                "mast_moving_lock": term.lift_height > MOVING_LIFT_MAX_M,
            }

    # -- 场景/遥测 --
    def scene(self) -> Dict[str, Any]:
        raw = self.engine.current_scene.raw
        digest = hashlib.sha256(json.dumps(raw, sort_keys=True, ensure_ascii=False).encode("utf-8")).hexdigest()
        return {"scene_id": self.engine.current_scene.scene_id,
                "name": self.engine.current_scene.name,
                "sha256": digest,
                "width": self.engine.current_scene.width,
                "height": self.engine.current_scene.height}

    def telemetry(self) -> Dict[str, Any]:
        with self.engine.lock:
            snap = self.engine.get_snapshot()
        return self._attach_error_injection(snap)

    def _attach_error_injection(self, snap: Dict[str, Any]) -> Dict[str, Any]:
        """开关状态进遥测：顶层 error_injection + 各终端 extra.error_injection，
        不许静默注入（方案 §4.1）。"""
        status = self.error_injector.describe()
        snap["error_injection"] = status
        for term in (snap.get("terminals") or {}).values():
            if isinstance(term, dict):
                term.setdefault("extra", {})["error_injection"] = status
        return snap

    # -- 误差注入开关（替身专用钩子，方案 §4.1）--
    def get_error_injection(self) -> Dict[str, Any]:
        return self.error_injector.status()

    def set_error_injection(self, req: ErrorInjectionRequest) -> Dict[str, Any]:
        if req.profile not in PROFILES:
            raise HTTPException(status_code=400, detail={
                "accepted": False, "error_code": "INVALID_PROFILE",
                "message": f"未知档位 {req.profile!r}（off|low|medium|high）"})
        return self.error_injector.configure(enabled=req.enabled,
                                             profile=req.profile, seed=req.seed)

    # -- 替身专用演示快进钩子（不属于 NAVIS 契约，真车没有）--
    def test_battery(self, req: TestBatteryRequest) -> Dict[str, Any]:
        term = self._term(req.terminal_id)
        with self.engine.lock:
            term.set_battery(req.soc_pct, self.engine.current_scene, self.engine.dynamic_obstacles)
            return {"terminal_id": req.terminal_id, "soc_pct": round(term.battery_pct, 2)}

    def test_speed(self, req: TestSpeedRequest) -> Dict[str, Any]:
        with self.engine.lock:
            val = self.engine.set_speed(req.speed_multiplier)
            return {"speed_multiplier": val}

    def test_reset(self) -> Dict[str, Any]:
        with self.engine.lock:
            return self.engine.reset_all()


def create_navis_app(engine, dialect=None, error_injector=None) -> FastAPI:
    """NAVIS HTTP 替身应用（:8880）。与主后端共用同一个 SimulationEngine。"""
    standin = NavisStandin(engine, dialect, error_injector)
    prefix = standin.prefix
    app = FastAPI(title="VTS NAVIS Standin (HTTP :8880)", version="1.0.0")

    app.get(f"{prefix}/health")(standin.health)
    app.get(f"{prefix}/pose")(standin.pose)
    app.get(f"{prefix}/odom")(standin.odom)
    app.post(f"{prefix}/navigation/goto")(standin.goto)

    def _cancel(req: TerminalRequest) -> Dict[str, Any]:
        return standin.cancel(req.terminal_id)

    def _pause(req: TerminalRequest) -> Dict[str, Any]:
        return standin.pause(req.terminal_id)

    def _resume(req: TerminalRequest) -> Dict[str, Any]:
        return standin.resume(req.terminal_id)

    app.post(f"{prefix}/navigation/cancel")(_cancel)
    app.post(f"{prefix}/navigation/pause")(_pause)
    app.post(f"{prefix}/navigation/resume")(_resume)
    app.get(f"{prefix}/battery")(standin.battery)
    app.post(f"{prefix}/estop")(standin.estop)
    app.get(f"{prefix}/safety/interlocks")(standin.interlocks)
    app.post(f"{prefix}/payload/mast")(standin.set_mast)
    app.post(f"{prefix}/payload/gimbal")(standin.set_gimbal)
    app.get(f"{prefix}/payload/status")(standin.payload_status)
    app.get(f"{prefix}/scene")(standin.scene)
    app.get(f"{prefix}/telemetry")(standin.telemetry)
    app.post(f"{prefix}/test/battery")(standin.test_battery)
    app.post(f"{prefix}/test/speed")(standin.test_speed)
    app.post(f"{prefix}/test/reset")(standin.test_reset)
    app.get(f"{prefix}/test/error-injection")(standin.get_error_injection)
    app.post(f"{prefix}/test/error-injection")(standin.set_error_injection)
    return app


def create_navis_ws_app(engine, dialect=None, error_injector=None) -> FastAPI:
    """NAVIS WS 替身应用（:9090）：/odom 50 Hz、/telemetry 20 Hz。"""
    standin = NavisStandin(engine, dialect, error_injector)
    app = FastAPI(title="VTS NAVIS Standin (WS :9090)", version="1.0.0")

    @app.websocket("/odom")
    async def ws_odom(ws: WebSocket) -> None:
        await ws.accept()
        try:
            while True:
                with engine.lock:
                    # WS 通道可丢帧（注入丢定位脉冲时返回 None，不发该帧）。
                    payload = standin._pose(DEFAULT_TERMINAL_ID, allow_drop=True)
                if payload is not None:
                    await ws.send_json(payload)
                await asyncio.sleep(0.02)  # 50 Hz（丢帧也占一拍，不补发）
        except WebSocketDisconnect:
            pass
        except Exception:
            with suppress(Exception):
                await ws.close()

    @app.websocket("/telemetry")
    async def ws_telemetry(ws: WebSocket) -> None:
        await ws.accept()
        try:
            while True:
                with engine.lock:
                    snap = engine.get_snapshot()
                snap = standin._attach_error_injection(snap)
                snap["type"] = "telemetry"
                await ws.send_json(snap)
                await asyncio.sleep(0.05)  # 20 Hz
        except WebSocketDisconnect:
            pass
        except Exception:
            with suppress(Exception):
                await ws.close()

    return app
