"""NAVIS 替身接口测试（方案 §2.1/§2.2/§2.3）。

处理逻辑直接测 NavisStandin 类；WS 50 Hz 与 HTTP 真实端口另起
uvicorn 进程内服务器验证（不用 TestClient：仓库未引入 httpx）。
"""

from __future__ import annotations

import asyncio
import json
import socket
import sys
import threading
import time
import urllib.request
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from backend.adapter.navis_dialect import DialectError, load_dialect, map_pose
from backend.adapter.navis_standin import (
    EstopRequest, GimbalRequest, GotoRequest, MastRequest, NavisStandin,
    create_navis_app, create_navis_ws_app,
)
from backend.engine.simulator import SimulationEngine


def _engine():
    engine = SimulationEngine()
    return engine


def test_pose_fields_match_spec():
    standin = NavisStandin(_engine())
    pose = standin.pose()
    for field in ("x", "y", "yaw", "floor_idx", "linear_vel", "angular_vel",
                  "covariance_trace", "localization_status",
                  "timestamp_mono_ms", "timestamp_utc_ms"):
        assert field in pose, f"pose 缺少 {field}"
    assert pose["localization_status"] == "OK"
    assert pose["covariance_trace"] == 0.0004


def test_goto_cancel_pause_resume():
    engine = _engine()
    standin = NavisStandin(engine)
    resp = standin.goto(GotoRequest(x=6.0, y=7.5, yaw=90.0))
    assert resp["accepted"] is True and resp["task_id"]
    engine.step(0.05)
    assert engine.terminals["ugv_01"].state.value == "MOVING"
    assert standin.pause()["task_state"] == "PAUSED"
    assert standin.resume()["task_state"] == "MOVING"
    standin.cancel()
    assert engine.terminals["ugv_01"].state.value == "IDLE"


def test_goto_rejected_when_task_busy():
    engine = _engine()
    standin = NavisStandin(engine)
    standin.goto(GotoRequest(x=6.0, y=7.5))
    with pytest.raises(Exception) as excinfo:
        standin.goto(GotoRequest(x=8.0, y=7.5))
    assert excinfo.value.status_code == 409
    assert excinfo.value.detail["error_code"] == "TASK_BUSY"


def test_mast_too_high_rejects_goto_and_moving_forces_mast_low():
    engine = _engine()
    standin = NavisStandin(engine)
    term = engine.terminals["ugv_01"]
    term.target_lift_height = 2.2
    for _ in range(200):  # 升杆到 2.2 m（0.2 m/s × 20 Hz 步进）
        engine.step(0.05)
        if term.lift_height >= 2.19:
            break
    assert term.lift_height > 0.9
    with pytest.raises(Exception) as excinfo:
        standin.goto(GotoRequest(x=6.0, y=7.5))
    assert excinfo.value.detail["error_code"] == "MAST_TOO_HIGH"
    # 运动中 set_mast 强制回 0.8 m。
    term.target_lift_height = 0.8
    for _ in range(200):
        engine.step(0.05)
        if term.lift_height <= 0.9:
            break
    standin.goto(GotoRequest(x=6.0, y=7.5))
    engine.step(0.05)
    assert engine.terminals["ugv_01"].state.value == "MOVING"
    resp = standin.set_mast(MastRequest(height_m=2.2))
    assert resp["forced_to_safe"] is True
    assert resp["target_height_m"] == 0.8


def test_gimbal_normalize_and_clamp():
    engine = _engine()
    standin = NavisStandin(engine)
    resp = standin.set_gimbal(GimbalRequest(yaw_deg=200.0, pitch_deg=100.0))
    assert resp["target_yaw_deg"] == -160.0  # 最短角归一化
    assert resp["target_pitch_deg"] == 60.0  # 钳制到上限
    with pytest.raises(Exception):
        MastRequest(height_m=3.0)  # pydantic 校验：杆 0.8–2.5 m


def test_estop_blocks_goto_until_cleared():
    engine = _engine()
    standin = NavisStandin(engine)
    standin.estop(EstopRequest(active=True))
    assert standin.interlocks()["goto_allowed"] is False
    with pytest.raises(Exception) as excinfo:
        standin.goto(GotoRequest(x=6.0, y=7.5))
    assert excinfo.value.detail["error_code"] == "ESTOP_ACTIVE"
    standin.estop(EstopRequest(active=False))
    assert standin.interlocks()["goto_allowed"] is True
    assert standin.goto(GotoRequest(x=6.0, y=7.5))["accepted"] is True


def test_battery_fields_and_interlocks():
    engine = _engine()
    standin = NavisStandin(engine)
    batt = standin.battery()
    for field in ("soc_pct", "voltage_v", "current_a", "charging", "charge_state",
                  "battery_profile", "sim_time_s", "wall_time_s"):
        assert field in batt, f"battery 缺少 {field}"
    assert batt["battery_profile"] == "demo"
    inter = standin.interlocks()
    assert inter["mast_moving_lock"] is False
    assert inter["goto_allowed"] is True
    scene = standin.scene()
    assert scene["scene_id"] == "corridor_lab"
    assert len(scene["sha256"]) == 64


def test_test_battery_hook_sets_soc():
    """回归：/test/battery 曾因 TestBatteryRequest 类头丢失（字段被误并
    进 TerminalRequest），FastAPI 把 req 当 query 参数报 422，
    回充演示注入失败。必须走真实 HTTP 才测得出（直接调 handler 时
    注解是字符串，不触发解析）。"""
    import json as _json
    import threading as _threading
    import urllib.request as _urlopen_mod
    import uvicorn

    engine = _engine()
    port = _free_port()
    stop = _threading.Event()

    async def _run():
        server = uvicorn.Server(uvicorn.Config(
            create_navis_app(engine), host="127.0.0.1", port=port, log_level="critical"))
        task = asyncio.create_task(server.serve())
        while not stop.is_set():
            await asyncio.sleep(0.05)
        server.should_exit = True
        await task

    thread = _threading.Thread(target=lambda: asyncio.run(_run()), daemon=True)
    thread.start()
    try:
        base = f"http://127.0.0.1:{port}/urlApi"
        for _ in range(50):
            try:
                with _urlopen_mod.urlopen(f"{base}/health", timeout=1) as resp:
                    if resp.status == 200:
                        break
            except Exception:
                time.sleep(0.1)
        payload = _json.dumps({"terminal_id": "ugv_01", "soc_pct": 19.0}).encode()
        req = _urlopen_mod.Request(f"{base}/test/battery", data=payload, method="POST",
                                   headers={"Content-Type": "application/json"})
        with _urlopen_mod.urlopen(req, timeout=5) as resp:
            assert resp.status == 200
            out = _json.loads(resp.read().decode())
        assert out["soc_pct"] == 19.0
        with _urlopen_mod.urlopen(f"{base}/battery?terminal_id=ugv_01", timeout=5) as resp:
            batt = _json.loads(resp.read().decode())
        assert batt["soc_pct"] == 19.0
    finally:
        stop.set()
        thread.join(timeout=5)


def test_dialect_load_and_unknown_key_errors():
    dialect = load_dialect()
    assert dialect["transport"]["http_prefix"] == "/urlApi"
    assert dialect["units"]["angle"] == "deg"
    with pytest.raises(DialectError):
        map_pose({"x": 1.0, "y": 2.0, "yaw": 0.0, "theta": 0.0}, dialect)
    # 完整 10 字段映射通过。
    raw = {"x": 1.0, "y": 2.0, "yaw": 90.0, "floor_idx": 0, "linear_vel": 0.0,
           "angular_vel": 0.0, "covariance_trace": 0.0004, "localization_status": "OK",
           "timestamp_mono_ms": 1, "timestamp_utc_ms": 2}
    assert map_pose(raw, dialect)["yaw"] == 90.0


def _free_port() -> int:
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def test_live_http_and_ws_odom_50hz():
    """真实端口：HTTP :8880 + WS :9090/odom 50 Hz 推流。"""
    import uvicorn
    import websockets

    engine = SimulationEngine()
    http_port, ws_port = _free_port(), _free_port()
    stop = threading.Event()

    async def _run():
        http_server = uvicorn.Server(uvicorn.Config(
            create_navis_app(engine), host="127.0.0.1", port=http_port, log_level="critical"))
        ws_server = uvicorn.Server(uvicorn.Config(
            create_navis_ws_app(engine), host="127.0.0.1", port=ws_port, log_level="critical"))

        async def _sim():
            while not stop.is_set():
                engine.step(0.05)
                await asyncio.sleep(0.05)

        tasks = [asyncio.create_task(_sim()),
                 asyncio.create_task(http_server.serve()),
                 asyncio.create_task(ws_server.serve())]
        while not stop.is_set():
            await asyncio.sleep(0.05)
        for task in tasks:
            task.cancel()

    thread = threading.Thread(target=lambda: asyncio.run(_run()), daemon=True)
    thread.start()
    try:
        deadline = time.time() + 10
        health = None
        while time.time() < deadline:
            try:
                with urllib.request.urlopen(
                        f"http://127.0.0.1:{http_port}/urlApi/health", timeout=1) as resp:
                    health = json.loads(resp.read())
                break
            except Exception:
                time.sleep(0.2)
        assert health and health["status"] == "ok"

        async def _ws_check():
            async with websockets.connect(f"ws://127.0.0.1:{ws_port}/odom") as ws:
                frames = []
                t0 = time.monotonic()
                for _ in range(5):
                    frames.append(json.loads(await asyncio.wait_for(ws.recv(), timeout=5)))
                dt = time.monotonic() - t0
                return frames, dt

        frames, dt = asyncio.run(_ws_check())
        assert len(frames) == 5
        for frame in frames:
            assert "timestamp_mono_ms" in frame and "covariance_trace" in frame
        # 5 帧 50 Hz 约 80 ms 间隔总量（允许调度抖动，上限放宽到 1 s）。
        assert dt < 1.0
    finally:
        stop.set()
        thread.join(timeout=10)


def test_error_injection_off_by_default_and_telemetry_reports_it():
    """阶段 2：注入默认关闭（位姿原样），开关状态进遥测 extra。"""
    standin = NavisStandin(_engine())
    assert standin.get_error_injection()["enabled"] is False
    pose = standin.pose()
    assert pose["covariance_trace"] == 0.0004
    snap = standin.telemetry()
    assert snap["error_injection"]["enabled"] is False
    assert snap["terminals"]["ugv_01"]["extra"]["error_injection"]["profile"] == "off"


def test_error_injection_low_changes_pose_and_can_switch_off():
    """阶段 2：开 low 档后上报位姿带噪声/协方差联动/时钟偏移；关回 off 恢复原样。"""
    from backend.adapter.navis_standin import ErrorInjectionRequest

    standin = NavisStandin(_engine())
    standin.set_error_injection(ErrorInjectionRequest(enabled=True, profile="low", seed=42))
    status = standin.get_error_injection()
    assert status["enabled"] is True and status["profile"] == "low"
    assert status["clock_offset_ms"] == 20.0
    traces = [standin.pose()["covariance_trace"] for _ in range(50)]
    assert all(t >= 0.0004 for t in traces)
    assert sum(traces) / len(traces) > 0.0004  # 协方差联动：注入抬高 trace
    standin.set_error_injection(ErrorInjectionRequest(enabled=False, profile="off"))
    assert standin.pose()["covariance_trace"] == 0.0004


def test_error_injection_unknown_profile_rejected():
    from fastapi import HTTPException

    from backend.adapter.navis_standin import ErrorInjectionRequest

    standin = NavisStandin(_engine())
    try:
        standin.set_error_injection(ErrorInjectionRequest(enabled=True, profile="extreme"))
    except HTTPException as exc:
        assert exc.status_code == 400
        return
    raise AssertionError("未知档位应 400")
