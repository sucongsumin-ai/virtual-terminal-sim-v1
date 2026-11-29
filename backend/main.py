from __future__ import annotations

import asyncio
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Any, Dict, Set

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles

from backend.adapter.platform_adapter import PlatformAdapter, StandardPlatformAdapter
from backend.adapter.platform_v2_mqtt import PlatformV2MqttBridge
from backend.engine.pathfinder import TerrainUnreachableError
from backend.engine.simulator import SimulationEngine
from backend.models import (
    LocLossFaultRequest,
    LowBatteryFaultRequest,
    ObstacleFaultRequest,
    SpeedRequest,
)

engine = SimulationEngine()
adapter: PlatformAdapter = StandardPlatformAdapter()
platform_v2_bridge = PlatformV2MqttBridge(engine)
ws_clients: Set[WebSocket] = set()

FRONTEND_DIST = Path(__file__).resolve().parent.parent / "frontend" / "dist"


async def _simulation_loop() -> None:
    tick_dt = 0.05  # 20 Hz simulation tick
    broadcast_interval = 1.0 / 15.0  # 15 Hz telemetry push
    loop = asyncio.get_running_loop()
    next_tick = next_broadcast = loop.time()

    while True:
        now = loop.time()
        if now >= next_tick:
            engine.step(tick_dt)
            platform_v2_bridge.tick()
            next_tick = max(next_tick + tick_dt, now + 0.005)

        if now >= next_broadcast:
            next_broadcast = max(next_broadcast + broadcast_interval, now + 0.005)
            new_events = [adapter.format_event(e) for e in engine.drain_pending_events()]
            if ws_clients:
                snapshot = engine.get_snapshot()
                # Format each terminal telemetry via PlatformAdapter
                formatted_terminals = {
                    tid: adapter.format_telemetry(term.to_telemetry())
                    for tid, term in engine.terminals.items()
                }
                payload = {
                    "type": "telemetry",
                    "scene_id": snapshot["scene_id"],
                    "speed_multiplier": snapshot["speed_multiplier"],
                    "timestamp_ms": snapshot["timestamp_ms"],
                    "obstacles": snapshot["obstacles"],
                    "terminals": formatted_terminals,
                    "coop_state": adapter.format_coop_state(engine.coordinator.state),
                    "events": new_events,
                }
                dead: Set[WebSocket] = set()
                for ws in list(ws_clients):
                    try:
                        await ws.send_json(payload)
                    except Exception:
                        dead.add(ws)
                ws_clients.difference_update(dead)

        await asyncio.sleep(max(0, min(next_tick, next_broadcast) - loop.time()))


@asynccontextmanager
async def lifespan(app: FastAPI):
    platform_v2_bridge.start()
    task = asyncio.create_task(_simulation_loop())
    try:
        yield
    finally:
        task.cancel()
        try:
            await task
        except asyncio.CancelledError:
            pass
        platform_v2_bridge.stop()


app = FastAPI(title="Virtual Terminal Simulation System (V1)", version="1.0.0", lifespan=lifespan)

app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)


@app.get("/api/v1/health")
def health() -> Dict[str, Any]:
    return {"status": "ok", "scene_id": engine.current_scene.scene_id}


@app.get("/api/v1/platform-v2/status")
def platform_v2_status() -> Dict[str, Any]:
    return platform_v2_bridge.handler.get_status_summary()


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
    ws_clients.add(ws)
    try:
        # Send immediate initial snapshot
        snap = engine.get_snapshot()
        await ws.send_json(
            {
                "type": "telemetry",
                "scene_id": snap["scene_id"],
                "speed_multiplier": snap["speed_multiplier"],
                "timestamp_ms": snap["timestamp_ms"],
                "obstacles": snap["obstacles"],
                "terminals": {
                    tid: adapter.format_telemetry(term.to_telemetry())
                    for tid, term in engine.terminals.items()
                },
                "coop_state": adapter.format_coop_state(engine.coordinator.state),
                "events": [adapter.format_event(e) for e in list(engine.events)[-80:]],
            }
        )
        while True:
            # Keep connection alive; ignore client ping text
            await ws.receive_text()
    except WebSocketDisconnect:
        pass
    finally:
        ws_clients.discard(ws)


if FRONTEND_DIST.exists():
    assets_dir = FRONTEND_DIST / "assets"
    if assets_dir.exists():
        app.mount("/assets", StaticFiles(directory=assets_dir), name="assets")

    @app.get("/")
    def serve_index():
        return FileResponse(FRONTEND_DIST / "index.html")
