from __future__ import annotations

import asyncio
import json
import logging
import os
import sqlite3
import time
from contextlib import asynccontextmanager, suppress
from pathlib import Path
from typing import Any, Dict, Literal, Optional

from fastapi import FastAPI, HTTPException, Query, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse, StreamingResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel

from backend.adapter.platform_adapter import PlatformAdapter, StandardPlatformAdapter
from backend.adapter.platform_v2_mqtt import PlatformV2MqttBridge
from backend.engine.survey import SurveyRequest, predict
from backend.engine.antenna_alignment import PAIR_IDS
from backend.engine.auto_mast import AutoMastBusy
from dataclasses import asdict as _dataclass_asdict

from backend.engine.dual_collect import CollectRequest, preset_points
from backend.engine.experiments import (BuildRequest, ExperimentRequest,
                                        build_experiment, list_experiments)
from backend.engine.link_params import backend_parameter_snapshot, backend_parameter_status
from backend.engine.pathfinder import TerrainUnreachableError
from backend.engine.simulator import CollectionBusy, DuplicateTask, SimulationEngine
from backend.run_history import RunHistory
from backend.lab_api import lab_router
from backend.experiment_runs import experiment_runs_router
from backend.models import (
    AlignmentModeRequest,
    GimbalControlRequest,
    LocLossFaultRequest,
    LowBatteryFaultRequest,
    ObstacleFaultRequest,
    SpeedRequest,
    TaskState,
    TerminalType,
)

engine = SimulationEngine()
adapter: PlatformAdapter = StandardPlatformAdapter()
platform_v2_bridge = PlatformV2MqttBridge(engine)
ws_clients: dict[WebSocket, asyncio.Queue] = {}
log = logging.getLogger(__name__)

FRONTEND_DIST = Path(os.getenv("VTS_FRONTEND_DIST") or Path(__file__).resolve().parent.parent / "frontend" / "dist")


def broadcast_telemetry(payload):
    for queue in ws_clients.values():
        if queue.full():
            queue.get_nowait()
        queue.put_nowait(payload)


async def send_telemetry(ws, queue, timeout=0.5):
    try:
        while True:
            message = await queue.get()
            send = asyncio.create_task(ws.send_json(message))
            try:
                done, _ = await asyncio.wait((send,), timeout=timeout)
                if not done:
                    raise asyncio.TimeoutError
                send.result()
            finally:
                if not send.done():
                    send.cancel()
                    await asyncio.gather(send, return_exceptions=True)
    except Exception:
        ws_clients.pop(ws, None)
        with suppress(Exception):
            await asyncio.wait_for(ws.close(code=1013), timeout)


def _build_telemetry_payload(events: list[Dict[str, Any]], server_mono_ms: float) -> Dict[str, Any]:
    with engine.lock:
        formatted_terminals = {
            tid: adapter.format_telemetry(term.to_telemetry())
            for tid, term in engine.terminals.items()
        }
        return {
            "type": "telemetry",
            "scene_id": engine.current_scene.scene_id,
            "speed_multiplier": engine.speed_multiplier,
            "sim_time_s": round(engine.sim_time_s, 2),
            "wall_time_s": round(engine.wall_time_s, 2),
            "battery_profile": engine.battery_profile,
            "timestamp_ms": int(time.time() * 1000),
            "server_mono_ms": round(server_mono_ms, 1),
            "obstacles": [o.model_dump() for o in engine.dynamic_obstacles],
            "terminals": formatted_terminals,
            "coop_state": adapter.format_coop_state(engine.coordinator.state),
            "alignment_mode": engine.alignment_mode,
            "pair_alignment": engine.pair_alignment,
            "link_state": engine.link_display_snapshot(),
            "collection": engine.collection.snapshot() if engine.collection else None,
            "dual_align_demo": engine.dual_align_demo.snapshot() if engine.dual_align_demo else None,
            "link_compare": engine.link_compare.snapshot() if engine.link_compare else None,
            "experiment": engine.experiment.snapshot() if getattr(engine, "experiment", None) else None,
            "auto_mast": engine.auto_mast.snapshot(),
            "link_params_status": backend_parameter_status(
                _dataclass_asdict(engine.auto_mast.config)),
            "events": events,
        }


async def _simulation_loop() -> None:
    tick_interval = 0.05  # 20 Hz synchronized simulation & telemetry tick
    loop = asyncio.get_running_loop()
    next_tick = loop.time()
    last_tick = next_tick - tick_interval

    while True:
        now = loop.time()
        step_dt = min(0.12, max(0.005, now - last_tick))
        last_tick = now
        try:
            engine.step(step_dt)
        except sqlite3.Error as exc:
            log.exception("仿真存储写入失败")
            engine.fail_collection_storage(exc)
        try:
            platform_v2_bridge.tick()
        except sqlite3.Error:
            log.exception("上位任务存储写入失败")

        new_events = [adapter.format_event(e) for e in engine.drain_pending_events()]
        if ws_clients:
            payload = _build_telemetry_payload(new_events, now * 1000.0)
            broadcast_telemetry(payload)

        next_tick = max(next_tick + tick_interval, now + 0.005)
        await asyncio.sleep(max(0.0, next_tick - loop.time()))


@asynccontextmanager
async def lifespan(app: FastAPI):
    run_db = Path(os.environ.get("VTS_RUN_DB", str(FRONTEND_DIST.parents[1] / "runtime" / "vts-runs.sqlite3")))
    run_db.parent.mkdir(parents=True, exist_ok=True)
    engine.experiment_dir = run_db.parent / "experiments"
    history = engine.history = RunHistory(
        run_db,
        parameter_snapshot_provider=lambda: backend_parameter_snapshot(
            _dataclass_asdict(engine.auto_mast.config)))
    task = None
    try:
        platform_v2_bridge.start()
        task = app.state.simulation_task = asyncio.create_task(_simulation_loop())
        yield
    finally:
        try:
            if task:
                task.cancel()
                with suppress(asyncio.CancelledError):
                    await task
        finally:
            try:
                platform_v2_bridge.stop()
            finally:
                try:
                    engine.cancel_collection(internal=True)
                    engine.cancel_dual_align_demo(internal=True)
                finally:
                    try:
                        history.close()
                    finally:
                        engine.history = None


app = FastAPI(title="Virtual Terminal Simulation System (V1)", version="1.0.0", lifespan=lifespan)

app.include_router(lab_router(engine))
experiment_router = experiment_runs_router(engine)
app.include_router(experiment_router)
app.include_router(experiment_router, prefix="/api/v1", include_in_schema=False)

app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)


@app.get("/api/v1/health")
def health() -> Dict[str, Any]:
    task = getattr(app.state, "simulation_task", None)
    alive = task is not None and not task.done()
    return {"status": "ok" if alive else "degraded", "scene_id": engine.current_scene.scene_id,
            "simulation_loop_alive": alive}


@app.get("/api/v1/platform-v2/status")
def platform_v2_status() -> Dict[str, Any]:
    return platform_v2_bridge.get_status_summary()


@app.post("/api/v1/scenes/{scene_id}/survey")
def survey(scene_id: str, req: SurveyRequest):
    with engine.lock:
        try:
            return predict(engine, scene_id, req)
        except ValueError as exc:
            raise HTTPException(status_code=422, detail=str(exc)) from exc


@app.get("/api/v1/scenes")
def list_scenes() -> Dict[str, Any]:
    return {
        "current_scene_id": engine.current_scene.scene_id,
        "scenes": engine.scenes.list_summaries(),
    }


@app.get("/api/v1/scenes/{scene_id}")
def get_scene(scene_id: str) -> Dict[str, Any]:
    try:
        return engine.scenes.get(scene_id).raw
    except KeyError as exc:
        raise HTTPException(status_code=404, detail=str(exc))


@app.get("/api/v1/state")
def get_state() -> Dict[str, Any]:
    snap = engine.get_snapshot()
    snap["scene"] = engine.current_scene.raw
    snap["recent_events"] = [adapter.format_event(e) for e in list(engine.events)[-100:]]
    return snap


@app.post("/api/v1/terminals/{terminal_id}/tasks")
def dispatch_task(terminal_id: str, payload: Dict[str, Any]) -> Dict[str, Any]:
    try:
        req = adapter.parse_task_request(terminal_id, payload)
        return engine.assign_task(terminal_id, req)
    except DuplicateTask as exc:
        raise HTTPException(409, detail=str(exc))
    except TerrainUnreachableError as exc:
        raise HTTPException(
            status_code=422,
            detail={"code": exc.code, "message": str(exc), "terrain": exc.terrain},
        )
    except KeyError as exc:
        raise HTTPException(status_code=404, detail={"code": "NOT_FOUND", "message": str(exc)})
    except ValueError as exc:
        raise HTTPException(status_code=400, detail={"code": "INVALID_TASK", "message": str(exc)})


@app.post("/api/v1/terminals/{terminal_id}/command")
def send_command(terminal_id: str, payload: Dict[str, Any]) -> Dict[str, Any]:
    try:
        req = adapter.parse_command_request(terminal_id, payload)
        return engine.execute_command(terminal_id, req)
    except TerrainUnreachableError as exc:
        raise HTTPException(
            status_code=422,
            detail={"code": exc.code, "message": str(exc), "terrain": exc.terrain},
        )
    except KeyError as exc:
        raise HTTPException(status_code=404, detail={"code": "NOT_FOUND", "message": str(exc)})
    except ValueError as exc:
        raise HTTPException(status_code=400, detail={"code": "INVALID_COMMAND", "message": str(exc)})


@app.post("/api/v1/terminals/{terminal_id}/gimbal")
def control_gimbal(terminal_id: str, req: GimbalControlRequest) -> Dict[str, Any]:
    with engine.lock:
        try:
            engine.require_collection_free(terminal_id)
            term = engine.get_terminal(terminal_id)
            if engine.auto_mast.mode != "off" and terminal_id in PAIR_IDS:
                raise HTTPException(status_code=409, detail={"code": "AUTO_MAST_ACTIVE",
                                                               "message": "通信感知自动升杆模式开启中，请先切回冻结脚本模式再手动操作云台/升降杆"})
            if (engine.alignment_mode == "ugv_pair_auto" and terminal_id in PAIR_IDS
                    and (req.demo_scan or req.yaw is not None or req.pitch is not None or req.lift_height is None)):
                raise HTTPException(status_code=409, detail={"code": "AUTO_ALIGNMENT_ACTIVE",
                                                           "message": "请先关闭双车天线对齐，再手动操作云台"})
            if req.lift_height is not None:
                if term.terminal_type != TerminalType.UGV or term.state != TaskState.IDLE or term.task_id is not None:
                    raise ValueError("仅待命的无人车可手动调节升降杆")
                term.target_lift_height = req.lift_height
                engine.emit_event("API_IN", "LIFT_MANUAL_SET", terminal_id,
                                  f"手动设定 {terminal_id} 升降杆目标 {req.lift_height:.2f} m",
                                  {"lift_height": req.lift_height})
            if req.demo_scan:
                term.start_gimbal_demo_scan()
                engine.emit_event(
                    "API_IN",
                    "GIMBAL_DEMO_SCAN",
                    terminal_id,
                    f"触发 {terminal_id} 云台自检",
                    req.model_dump(exclude_none=True),
                )
            elif req.lift_height is None or req.yaw is not None or req.pitch is not None:
                term.set_gimbal_target(
                    yaw=req.yaw,
                    pitch=req.pitch,
                    align_target_id=req.align_target_id or "MANUAL",
                )
                engine.emit_event(
                    "API_IN",
                    "GIMBAL_MANUAL_SET",
                    terminal_id,
                    f"手动设定 {terminal_id} 云台目标 (Yaw={term.target_gimbal_yaw:.0f}°, Pitch={term.target_gimbal_pitch:.0f}°)",
                    req.model_dump(exclude_none=True),
                )
            return {
                "ok": True,
                "terminal_id": terminal_id,
                "target_yaw": term.target_gimbal_yaw,
                "target_pitch": term.target_gimbal_pitch,
                "align_state": term.align_state,
            }
        except KeyError as exc:
            raise HTTPException(status_code=404, detail={"code": "NOT_FOUND", "message": str(exc)})
        except ValueError as exc:
            raise HTTPException(status_code=400, detail={"code": "INVALID_ACTUATOR_COMMAND", "message": str(exc)})


@app.post("/api/v1/sim/alignment")
async def set_alignment(req: AlignmentModeRequest) -> Dict[str, Any]:
    try:
        engine.set_alignment_mode(req.alignment_mode)
    except ValueError as exc:
        raise HTTPException(status_code=409, detail={"code": "COOP_ACTIVE", "message": str(exc)})
    return {"alignment_mode": engine.alignment_mode, "pair_alignment": engine.pair_alignment,
            "link_state": engine.link_display_snapshot()}


class DualAlignDemoRequest(BaseModel):
    scene_id: str


class CancelDualAlignDemoRequest(BaseModel):
    demo_id: str


@app.post("/api/v1/demo/dual-align")
def start_dual_align_demo(req: DualAlignDemoRequest):
    try:
        return engine.start_dual_align_demo(req.scene_id)
    except CollectionBusy as exc:
        raise HTTPException(409, detail=str(exc)) from exc
    except TerrainUnreachableError as exc:
        raise HTTPException(422, detail=str(exc)) from exc
    except sqlite3.Error as exc:
        log.exception("无法建立动态对准演示记录")
        raise HTTPException(503, detail="运行记录暂不可写，演示未启动") from exc


@app.post("/api/v1/demo/dual-align/cancel")
def cancel_dual_align_demo(req: CancelDualAlignDemoRequest):
    try:
        return engine.cancel_dual_align_demo(req.demo_id)
    except CollectionBusy as exc:
        raise HTTPException(409, detail=str(exc))


@app.post("/api/v1/link-compare")
def start_link_compare():
    """链路对比演示：同一对点位，杆高 0.8 m vs 2.2 m 各跑一次定点采集。"""
    try:
        return engine.start_link_compare()
    except CollectionBusy as exc:
        raise HTTPException(409, detail=str(exc))
    except sqlite3.Error as exc:
        log.exception("无法建立链路对比演示记录")
        raise HTTPException(503, detail="运行记录暂不可写，对比演示未启动") from exc


@app.post("/api/v1/link-compare/cancel")
def cancel_link_compare():
    try:
        return engine.cancel_link_compare()
    except CollectionBusy as exc:
        raise HTTPException(409, detail=str(exc)) from exc


class AutoMastModeRequest(BaseModel):
    mode: str
    config: Optional[Dict[str, float]] = None


@app.post("/api/v1/auto-mast/mode")
def set_auto_mast_mode(req: AutoMastModeRequest):
    """通信感知自动升杆模式：off（冻结脚本，默认）| monitor（仅监测）| auto（自动恢复）。

    可选 config 覆盖演示质量门限等参数，校验 trigger < recovery <= target，
    非法返回 400；与链路对比/采集/协同占用冲突返回 409。
    """
    try:
        return engine.set_auto_mast_mode(req.mode, req.config)
    except (AutoMastBusy, CollectionBusy) as exc:
        raise HTTPException(409, detail=str(exc))
    except ValueError as exc:
        raise HTTPException(400, detail=str(exc))


@app.get("/api/v1/link-heatmap")
def link_heatmap(step_m: float = Query(1.0, ge=0.5, le=2.0),
                 mast_m: float = Query(2.2, ge=0.8, le=2.5)):
    """覆盖热力图网格（第 5 步）：后端逐格算 SNR，前端只着色。

    假设自适应端位于格点、杆高 mast_m、双端云台理想对准；附统一
    仿真时间。演示质量门限为相对门限；100 Mbps 仅模型封顶。
    """
    try:
        return engine.link_heatmap(step_m=step_m, mast_m=mast_m)
    except ValueError as exc:
        raise HTTPException(400, detail=str(exc))


@app.post("/api/v1/experiments/build")
def build_experiment_config(req: BuildRequest):
    """四类模板配置生成（几何在后端，前端只传数值/策略）。"""
    try:
        return build_experiment(req).model_dump()
    except ValueError as exc:
        raise HTTPException(422, detail=str(exc))


@app.post("/api/v1/experiments")
def start_experiment(req: ExperimentRequest):
    try:
        return engine.start_experiment(req)
    except CollectionBusy as exc:
        raise HTTPException(409, detail=str(exc))
    except (TerrainUnreachableError, ValueError) as exc:
        raise HTTPException(422, detail=str(exc))


@app.get("/api/v1/experiments")
def get_experiments():
    return {"items": list_experiments(engine),
            "current": engine.experiment.snapshot()
            if getattr(engine, "experiment", None) else None}


@app.post("/api/v1/experiments/{experiment_id}/resume")
def resume_experiment(experiment_id: str):
    try:
        return engine.resume_experiment(experiment_id)
    except CollectionBusy as exc:
        raise HTTPException(409, detail=str(exc))
    except ValueError as exc:
        raise HTTPException(422, detail=str(exc))


@app.post("/api/v1/experiments/cancel")
def cancel_experiment():
    try:
        return engine.cancel_experiment()
    except CollectionBusy as exc:
        raise HTTPException(409, detail=str(exc))


@app.get("/api/v1/experiments/{experiment_id}/export")
def export_experiment(experiment_id: str, format: Literal["json", "csv"] = "json"):
    exp = getattr(engine, "experiment", None)
    if exp is None or exp.experiment_id != experiment_id:
        # 历史实验：从落盘 checkpoint 重建只读摘要导出（不启动运行）。
        from backend.engine.experiments import ExperimentRun, experiment_root
        try:
            exp = ExperimentRun.load_for_resume(engine, experiment_root(engine),
                                                experiment_id)
        except ValueError as exc:
            raise HTTPException(404, detail=str(exc))
        exp.phase = "COMPLETED" if len(exp.results) == len(exp.request.conditions) else "INTERRUPTED"
    headers = {"Content-Disposition":
               f'attachment; filename="experiment-{experiment_id}.{format}"'}
    if format == "csv":
        return StreamingResponse(iter([exp.export_csv()]), media_type="text/csv",
                                 headers=headers)
    return StreamingResponse(
        iter([json.dumps(exp.export_json(), ensure_ascii=False)]),
        media_type="application/json", headers=headers)


@app.get("/api/v1/collection/preset")
def get_collection_preset():
    with engine.lock:
        return {"points": [p.model_dump() for p in preset_points(engine.current_scene)]}


@app.post("/api/v1/collection")
def start_collection(req: CollectRequest):
    try:
        return engine.start_collection(req)
    except CollectionBusy as exc:
        raise HTTPException(409, detail=str(exc))
    except sqlite3.Error as exc:
        log.exception("无法建立采集记录")
        raise HTTPException(503, detail="运行记录暂不可写，采集未启动") from exc
    except (TerrainUnreachableError, ValueError) as exc:
        raise HTTPException(422, detail=str(exc))


class CancelCollectionRequest(BaseModel):
    run_id: str


@app.post("/api/v1/collection/cancel")
def cancel_collection(req: CancelCollectionRequest):
    try:
        return engine.cancel_collection(req.run_id)
    except CollectionBusy as exc:
        raise HTTPException(409, detail=str(exc))


@app.get("/api/v1/runs")
def list_runs(source: Literal["usrp_infra", "vts_web"] | None = None, task_type: str | None = None,
              scene: str | None = None, status: str | None = None,
              limit: int = Query(50, ge=1, le=100), offset: int = Query(0, ge=0)):
    return engine.history.list(dict(source=source, task_type=task_type, scene=scene, status=status), limit, offset)


@app.get("/api/v1/runs/{run_id}")
def run_detail(run_id: str):
    data = engine.history.detail(run_id)
    if data is None:
        raise HTTPException(404, detail="运行记录不存在")
    return data


@app.get("/api/v1/runs/{run_id}/replay")
def run_replay(run_id: str):
    """第 7 步历史回放数据（只读）：按 run ID 返回帧+决策事件。

    不发控制命令、不改变实时仿真；缺帧/缺仿真时间的旧记录在
    missing 中明示，available=False 时前端只提示不伪造轨迹。
    """
    data = engine.history.replay(run_id)
    if data is None:
        raise HTTPException(404, detail="运行记录不存在")
    return data


@app.get("/api/v1/runs/{run_id}/export")
def export_run(run_id: str, format: Literal["json", "csv"] = "json"):
    history = engine.history
    data, cutoff = history.export_snapshot(run_id)
    if data is None:
        raise HTTPException(404, detail="运行记录不存在")
    headers = {"Content-Disposition": f'attachment; filename="{data["run_id"]}.{format}"'}
    media_type = "text/csv" if format == "csv" else "application/json"
    return StreamingResponse(history.export_chunks(data, cutoff, format), media_type=media_type, headers=headers)


@app.post("/api/v1/coop/tasks")
def dispatch_coop_task(payload: Dict[str, Any]) -> Dict[str, Any]:
    try:
        req = adapter.parse_coop_task_request(payload)
        return engine.assign_coop_task(req)
    except TerrainUnreachableError as exc:
        raise HTTPException(
            status_code=422,
            detail={"code": exc.code, "message": str(exc), "terrain": exc.terrain},
        )
    except ValueError as exc:
        raise HTTPException(status_code=400, detail={"code": "INVALID_COOP_TASK", "message": str(exc)})


@app.post("/api/v1/coop/command")
def send_coop_command(payload: Dict[str, Any]) -> Dict[str, Any]:
    try:
        req = adapter.parse_coop_command_request(payload)
        return engine.execute_coop_command(req)
    except ValueError as exc:
        raise HTTPException(status_code=400, detail={"code": "INVALID_COOP_COMMAND", "message": str(exc)})


@app.post("/api/v1/sim/speed")
def set_speed(req: SpeedRequest) -> Dict[str, Any]:
    val = engine.set_speed(req.speed_multiplier)
    return {"speed_multiplier": val}


class BatteryProfileRequest(BaseModel):
    battery_profile: str


@app.post("/api/v1/sim/battery-profile")
def set_battery_profile(req: BatteryProfileRequest) -> Dict[str, Any]:
    """切换电量档位（demo|realistic），soc 保持不变，两档都保留（方案 §2.4）。"""
    try:
        val = engine.set_battery_profile(req.battery_profile)
    except ValueError as exc:
        raise HTTPException(status_code=400, detail=str(exc))
    return {"battery_profile": val}


@app.post("/api/v1/sim/reset")
def reset_sim() -> Dict[str, Any]:
    return engine.reset_all()


@app.post("/api/v1/sim/faults/obstacle")
def fault_obstacle(req: ObstacleFaultRequest) -> Dict[str, Any]:
    return engine.inject_obstacle(req)


@app.post("/api/v1/sim/faults/low-battery")
def fault_low_battery(req: LowBatteryFaultRequest) -> Dict[str, Any]:
    try:
        return engine.inject_low_battery(req.terminal_id, req.battery_pct)
    except KeyError as exc:
        raise HTTPException(status_code=404, detail=str(exc))


@app.post("/api/v1/sim/faults/loc-loss")
def fault_loc_loss(req: LocLossFaultRequest) -> Dict[str, Any]:
    try:
        return engine.inject_loc_loss(req.terminal_id, req.message)
    except KeyError as exc:
        raise HTTPException(status_code=404, detail=str(exc))


@app.websocket("/ws/telemetry")
async def ws_telemetry(ws: WebSocket) -> None:
    await ws.accept()
    queue = ws_clients[ws] = asyncio.Queue(maxsize=1)
    sender = asyncio.create_task(send_telemetry(ws, queue))
    async def receive():
        with suppress(WebSocketDisconnect):
            while True:
                await ws.receive_text()

    receiver = asyncio.create_task(receive())
    try:
        # Send immediate initial snapshot
        loop = asyncio.get_running_loop()
        with engine.lock:
            initial_events = [adapter.format_event(e) for e in list(engine.events)[-80:]]
        queue.put_nowait(_build_telemetry_payload(initial_events, loop.time() * 1000.0))
        await asyncio.wait((sender, receiver), return_when=asyncio.FIRST_COMPLETED)
    finally:
        ws_clients.pop(ws, None)
        sender.cancel()
        receiver.cancel()
        await asyncio.gather(sender, receiver, return_exceptions=True)


if FRONTEND_DIST.exists():
    assets_dir = FRONTEND_DIST / "assets"
    if assets_dir.exists():
        app.mount("/assets", StaticFiles(directory=assets_dir), name="assets")

    @app.get("/")
    def serve_index():
        return FileResponse(FRONTEND_DIST / "index.html")
