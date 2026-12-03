import asyncio
import csv
import io
import json
import os
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from backend.adapter.platform_v2_mqtt import PlatformV2Config, PlatformV2MultiNodeHandler
from backend import main
from backend.engine.dual_collect import CollectRequest
from backend.engine.simulator import SimulationEngine
from backend.models import CommandRequest, CommandType, CoopTaskRequest, CoopType, TaskRequest, TaskType, WaypointInput
from backend.run_history import RunHistory, samples_csv
from fastapi import HTTPException


def finish(engine):
    for _ in range(800):
        engine.step(0.05)
        if not engine.collection.active:
            break
    assert engine.collection.phase == "COMPLETED", engine.collection.snapshot()


def check_presets():
    engine = SimulationEngine()
    engine.history = RunHistory(":memory:")
    try:
        for scene in engine.scenes.list_summaries():
            for mode in ("stationary", "mobile"):
                engine.switch_scene(scene["scene_id"])
                run = engine.start_collection(CollectRequest(scene_id=scene["scene_id"], mode=mode))
                finish(engine)
                detail = engine.history.detail(run["run_id"], include_samples=True)
                samples = detail["samples"]
                phases = [event["status"] for event in detail["events"]]
                assert detail["status"] == "COMPLETED" and detail["summary"]["sample_count"] == len(samples)
                assert {"PLANNING", "MOVING", "ALIGNING", "COLLECTING", "NEXT_POINT", "COMPLETED"} <= set(phases)
                if mode == "stationary":
                    assert len(samples) == 30 and all(sample["is_aligned"] for sample in samples)
                else:
                    assert any(sample["ugv_02"]["speed_mps"] > 0 for sample in samples)
                assert all(sample["los_status"] in ("LoS", "NLoS") for sample in samples)
    finally:
        engine.history.close()


def check_conflict_and_restart(db_path):
    engine = SimulationEngine()
    engine.history = RunHistory(db_path)
    engine.switch_scene("corridor_lab")
    sent = []
    handler = PlatformV2MultiNodeHandler(engine, PlatformV2Config(enabled=True), lambda _, payload: sent.append(payload))
    handler.on_connected(now_mono=10)

    def dispatch(task_id, now):
        topic = "platform/v2/nodes/ugv-01/command"
        fields = dict(version=2, node_id="ugv-01", task_id=task_id, lease_token="lease-" + task_id)
        handler.handle_incoming(topic, dict(**fields, kind="command", action="execute", device_id="ugv_01",
                                            operation="navigation.goto",
                                            parameters={"x": 7, "y": 7.5, "yaw": 0, "frame": "map"}), now_mono=now)
        nonce = next(p["nonce"] for p in reversed(sent) if p["kind"] == "authorization_request")
        handler.handle_incoming(topic, dict(**fields, kind="authorization_reply", nonce=nonce,
                                            allowed=True, remaining_s=25), now_mono=now + 0.1)

    collection = engine.start_collection(CollectRequest(scene_id="corridor_lab", mode="mobile", points=[
        {"ugv_01": {"x": 4.5, "y": 7.5}, "ugv_02": {"x": 7.5, "y": 7.5}},
        {"ugv_02": {"x": 9.5, "y": 7.5}},
    ], heights={"ugv_01": 1.25}))
    dispatch("busy", 11)
    result = next(p for p in sent if p["kind"] == "result" and p["task_id"] == "busy")
    assert result["state"] == "FAILED" and result["stopped"] and "节点忙" in result["error"]
    assert engine.collection.active
    finish(engine)
    dispatch("allowed", 20)
    for tick in range(200):
        engine.step(0.05)
        handler.tick(now_mono=20.2 + tick * 0.05, now_utc=1000 + tick * 0.05)
        if any(p["kind"] == "result" and p["task_id"] == "allowed" for p in sent):
            break
    assert any(p["kind"] == "result" and p["task_id"] == "allowed" and p["state"] == "COMPLETED" for p in sent)
    engine.assign_task("dog_01", TaskRequest(task_type=TaskType.TERRAIN_REACH,
                                            waypoints=[WaypointInput(point_id="LOCAL", x=5, y=5.2)]))
    for _ in range(100):
        engine.step(0.05)
    coop = engine.assign_coop_task(CoopTaskRequest(
        coop_type=CoopType.ESCORT_TRACK,
        waypoints=[WaypointInput(point_id="COOP", x=8, y=5.2)],
    ))
    for _ in range(250):
        engine.step(0.05)
        if not engine.coordinator.state.active:
            break
    interrupted = engine.history.start("vts_web", "dual_ugv_collect", "corridor_lab", ["ugv_01", "ugv_02"], status="COLLECTING")
    sample = engine.history.detail(collection["run_id"], include_samples=True)["samples"][0]
    engine.history.sample(interrupted, sample)
    engine.history.close()
    reopened = RunHistory(db_path)
    try:
        assert reopened.list({"source": "usrp_infra", "status": "COMPLETED"})["items"][0]["external_task_id"] == "allowed"
        assert reopened.list({"task_type": "TERRAIN_REACH", "status": "COMPLETED"})["total"] == 1
        coop_records = reopened.list({"task_type": "ESCORT_TRACK", "status": "COMPLETED"})["items"]
        assert coop_records and set(coop_records[0]["nodes"]) == {"ugv_01", "dog_01"}
        detail = reopened.detail(collection["run_id"], include_samples=True)
        assert detail["status"] == "COMPLETED" and detail["samples"]
        csv_rows = list(csv.DictReader(io.StringIO(samples_csv(detail["samples"]))))
        assert len(csv_rows) == detail["sample_count"]
        assert {"ugv_01_roll", "ugv_02_yaw", "ugv_02_gimbal_pitch", "ugv_01_angle_error_deg",
                "los_status", "distance_3d_m", "is_aligned"} <= set(csv_rows[0])
        assert reopened.detail(interrupted)["status"] == "FAILED"
        assert reopened.detail(interrupted)["sample_count"] == 1
    finally:
        reopened.close()


def new_engine(path=":memory:"):
    engine = SimulationEngine()
    engine.switch_scene("corridor_lab")
    engine.history = RunHistory(path)
    return engine


def start_default(engine, **options):
    return engine.start_collection(CollectRequest(scene_id=engine.current_scene.scene_id, **options))


async def check_storage_failure():
    engine = new_engine()
    sent = []
    bridge = PlatformV2MultiNodeHandler(engine, PlatformV2Config(enabled=True), lambda _, p: sent.append(p))
    bridge.on_connected()
    run = start_default(engine, mode="mobile")
    # Reject only samples at SQLite itself. Terminal transitions remain writable.
    engine.history.db.executescript("""
        CREATE TEMP TRIGGER reject_samples BEFORE INSERT ON samples
        BEGIN SELECT RAISE(ABORT, 'sample disk failure'); END;
    """)
    engine.set_speed(5)
    queue = asyncio.Queue(maxsize=1)
    client = object()
    main.ws_clients[client] = queue
    with patch.object(main, "engine", engine), patch.object(main, "platform_v2_bridge", bridge):
        task = asyncio.create_task(main._simulation_loop())
        try:
            with patch.object(main.app.state, "simulation_task", task, create=True):
                for _ in range(50):
                    if engine.collection.phase == "FAILED":
                        break
                    await asyncio.sleep(0.05)
                assert not task.done() and main.health()["simulation_loop_alive"]
                detail = engine.history.detail(run["run_id"])
                assert detail["status"] == "FAILED" and "sample disk failure" in detail["events"][-1]["message"]
                assert all(engine.terminals[tid].speed_mps == 0 for tid in ("ugv_01", "ugv_02"))
                count = sum(p["kind"] == "measurement" for p in sent)
                await asyncio.sleep(1.1)
                assert queue.get_nowait()["collection"]["phase"] == "FAILED"
                assert sum(p["kind"] == "measurement" for p in sent) > count
        finally:
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)
            main.ws_clients.pop(client, None)
            engine.history.close()


def check_external_interruptions():
    actions = [
        lambda engine: engine.switch_scene("campus_mixed"),
        lambda engine: engine.reset_all(),
        lambda engine: engine.execute_command("ugv_01", CommandRequest(command=CommandType.CANCEL)),
    ]
    for index, interrupt in enumerate(actions + actions[:1]):
        engine = new_engine()
        try:
            sent = []
            handler = PlatformV2MultiNodeHandler(engine, PlatformV2Config(enabled=True), lambda _, p: sent.append(p))
            handler.on_connected(10)
            topic = "platform/v2/nodes/ugv-01/command"
            fields = dict(version=2, node_id="ugv-01", task_id="interrupted", lease_token="lease")
            handler.handle_incoming(topic, dict(**fields, kind="command", action="execute", device_id="ugv_01",
                operation="navigation.goto", parameters=dict(x=12, y=7.5, yaw=0, frame="map")), 11)
            nonce = next(p["nonce"] for p in sent if p["kind"] == "authorization_request")
            handler.handle_incoming(topic, dict(**fields, kind="authorization_reply", nonce=nonce,
                                               allowed=True, remaining_s=25), 11.1)
            assert engine.terminals["ugv_01"].task_id == "interrupted"
            engine.step(0.05)
            disconnected = index == len(actions)
            if disconnected:
                handler.on_disconnected()
            interrupt(engine)
            handler.tick(now_mono=11.2, now_utc=1000)
            assert engine.history.list({"source": "usrp_infra"})["items"][0]["status"] == "CANCELLED"
            if disconnected:
                assert not any(p["kind"] == "result" for p in sent)
                handler.on_connected(11.3)
                handler.tick(now_mono=13.4, now_utc=1002)
            result = next(p for p in sent if p["kind"] == "result")
            assert result["state"] == "CANCELLED" and result["stopped"] and result["error"]
            assert "ugv_01" not in engine.external_terms
        finally:
            engine.history.close()


async def check_shutdown_cleanup(path):
    engine = SimulationEngine()

    class Bridge:
        def start(self):
            pass

        def stop(self):
            raise RuntimeError("injected MQTT stop failure")

    with patch.dict(os.environ, {"VTS_RUN_DB": str(path)}), patch.object(main, "engine", engine), \
            patch.object(main, "platform_v2_bridge", Bridge()):
        try:
            async with main.lifespan(main.app):
                assert main.health()["simulation_loop_alive"]
                run = start_default(engine)["run_id"]
        except RuntimeError as exc:
            assert str(exc) == "injected MQTT stop failure"
        else:
            raise AssertionError("预期 MQTT 关闭异常")
    assert engine.history is None and not main.health()["simulation_loop_alive"]
    reopened = RunHistory(path)
    try:
        assert reopened.detail(run)["status"] == "CANCELLED"
    finally:
        reopened.close()


def check_database_owner(path):
    engine = new_engine(path)
    try:
        run = start_default(engine)
        try:
            RunHistory(path)
        except RuntimeError as exc:
            assert "已有实例" in str(exc)
        else:
            raise AssertionError("取得了第二个数据库所有权")
        assert engine.history.detail(run["run_id"])["status"] == "MOVING"
        engine.cancel_collection(run["run_id"])
        try:
            engine.history.sample(run["run_id"], {})
        except ValueError:
            pass
        else:
            raise AssertionError("终态运行仍接收样本")
    finally:
        engine.history.close()
    reopened = RunHistory(path)
    try:
        assert reopened.detail(run["run_id"])["status"] == "CANCELLED"
    finally:
        reopened.close()


def check_export_isolated(path):
    engine = new_engine(path)
    try:
        run = start_default(engine)["run_id"]
        finish(engine)
        sample = engine.history.detail(run, include_samples=True)["samples"][0]
        active = engine.history.start("vts_web", "dual_ugv_collect", "corridor_lab", ["ugv_01", "ugv_02"])
        for _ in range(6):
            for _ in range(100):
                engine.history.sample(active, sample)
            engine.history.pending.join()
        with ThreadPoolExecutor(max_workers=1) as reader:
            with engine.history.lock:
                data, cutoff = reader.submit(engine.history.export_snapshot, active).result(timeout=0.8)
                chunks = reader.submit(lambda: list(engine.history.export_chunks(data, cutoff, "json"))).result(timeout=0.8)
        assert len(chunks) == 5 and len(json.loads("".join(chunks))["samples"]) == 600
        engine.history.sample(active, sample)
        engine.history.transition(active, "COMPLETED")
        assert engine.history.detail(active)["sample_count"] == 601
        frozen_csv = "".join(engine.history.export_chunks(data, cutoff, "csv"))
        assert len(list(csv.DictReader(io.StringIO(frozen_csv)))) == 600
    finally:
        engine.history.close()


async def check_slow_websocket():
    class Socket:
        def __init__(self, slow):
            self.slow, self.closed, self.frames = slow, False, []
        async def send_json(self, frame):
            if self.slow:
                await asyncio.sleep(10)
            self.frames.append(frame)
        async def close(self, code):
            self.closed = code == 1013
    slow, fast = Socket(True), Socket(False)
    main.ws_clients.update({socket: asyncio.Queue(maxsize=1) for socket in (slow, fast)})
    senders = [asyncio.create_task(main.send_telemetry(socket, main.ws_clients[socket], timeout=0.05))
               for socket in (slow, fast)]
    try:
        for index in range(10):
            main.broadcast_telemetry(index)
            await asyncio.sleep(0.01)
        done, _ = await asyncio.wait((senders[0],), timeout=1)
        assert senders[0] in done
        assert slow.closed and slow not in main.ws_clients
        assert len(fast.frames) >= 5 and fast.frames[-1] == 9
    finally:
        for task in senders:
            task.cancel()
        await asyncio.gather(*senders, return_exceptions=True)
        main.ws_clients.clear()


def check_lowering():
    engine = new_engine()
    try:
        start_default(engine, heights={"ugv_01": 1.6, "ugv_02": 1.6})
        lowering = moved = False
        for _ in range(650):
            engine.step(0.05)
            lowering |= engine.collection.phase == "LOWERING"
            for tid in ("ugv_01", "ugv_02"):
                term = engine.terminals[tid]
                if term.speed_mps > 0:
                    assert term.lift_height <= 0.9
                    moved |= engine.collection.index == 1
        assert lowering and moved and engine.collection.phase == "COMPLETED"
    finally:
        engine.history.close()


def expect_conflict(action):
    try:
        action()
    except HTTPException as exc:
        assert exc.status_code == 409
    else:
        raise AssertionError("预期 HTTP 409")


def check_stale_commands():
    engine = new_engine()
    try:
        with patch.object(main, "engine", engine):
            expect_conflict(lambda: main.start_collection(CollectRequest(scene_id="campus_mixed")))
            first = start_default(engine)
            main.cancel_collection(main.CancelCollectionRequest(run_id=first["run_id"]))
            second = start_default(engine)
            expect_conflict(lambda: main.cancel_collection(main.CancelCollectionRequest(run_id=first["run_id"])))
            assert engine.collection.run_id == second["run_id"] and engine.collection.active
    finally:
        engine.history.close()


def check_duplicate_task():
    engine = new_engine()
    try:
        request = dict(task_id="duplicate", task_type="WAYPOINT_DWELL",
                       waypoints=[dict(point_id="dest", x=8, y=7.5)])
        with patch.object(main, "engine", engine):
            main.dispatch_task("ugv_01", request)
            expect_conflict(lambda: main.dispatch_task("ugv_01", request))
        for _ in range(200):
            engine.step(0.05)
        runs = engine.history.list({})["items"]
        assert len(runs) == 1 and runs[0]["status"] == "COMPLETED"
    finally:
        engine.history.close()


if __name__ == "__main__":
    check_presets()
    with TemporaryDirectory() as directory:
        check_conflict_and_restart(Path(directory) / "runs.sqlite3")
        check_database_owner(Path(directory) / "owner.sqlite3")
        check_export_isolated(Path(directory) / "export.sqlite3")
        asyncio.run(check_shutdown_cleanup(Path(directory) / "shutdown.sqlite3"))
    asyncio.run(check_storage_failure())
    check_external_interruptions()
    asyncio.run(check_slow_websocket())
    check_lowering()
    check_stale_commands()
    check_duplicate_task()
    print("PASS: both modes in all scenes, conflict, local and external history, restart, CSV")
    print("PASS: audit regressions P0-1 to P0-3 and P1-1 to P1-5")
