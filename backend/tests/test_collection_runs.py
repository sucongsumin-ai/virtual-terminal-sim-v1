import asyncio
import csv
import io
import json
import os
import sys
from concurrent.futures import ThreadPoolExecutor
from math import hypot, remainder
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from backend.adapter.platform_v2_mqtt import PlatformV2Config, PlatformV2MultiNodeHandler
from backend import main
from backend.engine.dual_collect import CollectRequest
from backend.engine.simulator import SimulationEngine
from backend.models import CommandRequest, CommandType, CoopTaskRequest, CoopType, TaskRequest, TaskState, TaskType, WaypointInput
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
                assert f"采样 {len(samples)} 条" in detail["summary"]["message"]
                assert "视距占比" in detail["summary"]["message"] and "平均对齐误差" in detail["summary"]["message"]
                assert {"PLANNING", "MOVING", "ALIGNING", "COLLECTING", "NEXT_POINT", "COMPLETED"} <= set(phases)
                if mode == "stationary":
                    assert len(samples) == 30 and all(sample["is_aligned"] for sample in samples)
                else:
                    assert any(sample["ugv_02"]["speed_mps"] > 0 for sample in samples)
                assert all(sample["los_status"] in ("LoS", "NLoS") for sample in samples)
        engine.switch_scene("corridor_lab")
        point = {"x": 14.0, "y": 7.5}
        run = engine.start_collection(CollectRequest(scene_id="corridor_lab",
                                     points=[{"ugv_01": point, "ugv_02": point}]))
        finish(engine)
        samples = engine.history.detail(run["run_id"], include_samples=True)["samples"]
        assert samples and all(sample["distance_3d_m"] >= 1.10 for sample in samples)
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
        {"ugv_01": {"x": 4.5, "y": 7.5}, "ugv_02": {"x": 5.35, "y": 9.85}},
        {"ugv_02": {"x": 7.35, "y": 9.85}},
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
                                            waypoints=[WaypointInput(point_id="LOCAL", x=5, y=6.65)]))
    for _ in range(100):
        engine.step(0.05)
    coop = engine.assign_coop_task(CoopTaskRequest(
        coop_type=CoopType.ESCORT_TRACK,
        waypoints=[WaypointInput(point_id="COOP", x=8, y=6.65)],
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


def test_websocket_send_failure_during_cancellation():
    async def scenario():
        from starlette.websockets import WebSocketDisconnect

        reports = []
        loop = asyncio.get_running_loop()
        loop.set_exception_handler(lambda _, context: reports.append(context))
        queue = asyncio.Queue()
        queue.put_nowait({})

        class Socket:
            async def send_json(self, frame):
                # The receiver can cancel the sender as this send fails.
                sender.cancel()
                raise WebSocketDisconnect(code=1006)

        sender = asyncio.create_task(main.send_telemetry(Socket(), queue))
        await asyncio.gather(sender, return_exceptions=True)
        await asyncio.sleep(0)
        assert not reports

    asyncio.run(scenario())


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


def check_local_navigation_summary():
    engine = new_engine()
    try:
        task_id = "0123456789abcdef0123456789abcdef"
        engine.assign_task("ugv_01", TaskRequest(
            task_id=task_id, task_type=TaskType.WAYPOINT_DWELL,
            waypoints=[WaypointInput(point_id="P02", x=14, y=6.65, dwell_sec=3)],
        ))
        term = engine.terminals["ugv_01"]
        for _ in range(500):
            engine.step(0.05)
            if term.task_id is None:
                break
        row = engine.history.list({"source": "vts_web", "status": "COMPLETED"})["items"][0]
        detail = engine.history.detail(row["run_id"])
        summary = row["summary"]
        message = summary["message"]
        assert summary["dwell_s"] == 3.0 and summary["duration_s"] > 3.0
        assert summary["distance_m"] >= 9.5 and summary["final_pose"]["x"] == 14
        assert message.startswith("到达 P02 (14.0, 6.7) · 驻留 3.0s")
        assert f"电量 {term.battery_pct:.0f}%" in message and f"耗时 {summary['duration_s']:.1f}s" in message
        assert detail["events"][-1]["message"] == message
        assert all(task_id not in event["message"] and "WAYPOINT_DWELL" not in event["message"]
                   for event in detail["events"])
    finally:
        engine.history.close()


def check_dual_align_demo_routes():
    engine = new_engine()
    try:
        for scene in engine.scenes.list_summaries():
            engine.reset_all()
            engine.switch_scene(scene["scene_id"])
            a, b, dog = engine.terminals.values()
            base_start = (b.pose.x, b.pose.y, b.pose.z)
            started = engine.start_dual_align_demo(scene["scene_id"])
            assert started["phase"] == "DEPLOYING" and engine.alignment_mode == "ugv_pair_auto"
            demo = engine.dual_align_demo
            assert 2 <= len(demo.waypoints) <= 3
            headings, pitches, phases, visibility = [], [], set(), set()
            for _ in range(600):
                engine.step(0.05)
                phases.add(demo.phase)
                pair = engine.pair_alignment
                visibility.add(pair["los_status"])
                assert hypot(a.pose.x - b.pose.x, a.pose.y - b.pose.y) >= 1.10
                assert all(hypot(term.pose.x - dog.pose.x, term.pose.y - dog.pose.y) >= 1.20 for term in (a, b))
                assert (b.pose.x, b.pose.y, b.pose.z) == base_start and b.speed_mps == 0
                if a.speed_mps > 0:
                    assert abs(a.lift_height - 0.85) < 0.01 and a.lift_height <= 0.9
                    assert abs(b.lift_height - 1.8) < 0.01
                    headings.append(b.gimbal_yaw)
                    pitches.append(b.gimbal_pitch)
                if not demo.active:
                    break
            assert demo.phase == "COMPLETED" and 15 <= demo.elapsed <= 25, demo.snapshot()
            assert {"DEPLOYING", "MOVING", "HOLDING", "COMPLETED"} <= phases
            assert demo.locked_for >= 2 and pair["is_aligned"] and pair["los_status"] == "LoS"
            assert max(abs(remainder(heading - headings[0], 360)) for heading in headings) >= 90
            assert max(pitches) - min(pitches) >= 5
            if scene["scene_id"] == "stairwell_2f":
                assert visibility == {"LoS", "NLoS"}
            assert a.state == b.state == TaskState.IDLE and engine.alignment_mode == "ugv_pair_auto"
            assert engine.history.detail(started["demo_id"])["status"] == "COMPLETED"
    finally:
        engine.history.close()


def check_dual_align_demo_conflicts_and_cancel():
    from backend import main

    engine = new_engine()
    scene_id = engine.current_scene.scene_id
    req = main.DualAlignDemoRequest(scene_id=scene_id)

    def assert_http_conflict(action, reason):
        try:
            action()
        except main.HTTPException as exc:
            assert exc.status_code == 409 and reason in exc.detail
        else:
            raise AssertionError("Expected HTTP 409")

    try:
        with patch.object(main, "engine", engine):
            collection = engine.start_collection(CollectRequest(scene_id=scene_id))
            assert_http_conflict(lambda: main.start_dual_align_demo(req), "双车数据采集")
            assert engine.collection.run_id == collection["run_id"] and engine.collection.active
            engine.cancel_collection(collection["run_id"])

            sent = []
            handler = PlatformV2MultiNodeHandler(engine, PlatformV2Config(enabled=True),
                                                 lambda _, payload: sent.append(payload))
            handler.on_connected(10)

            def grant_navigation(task_id):
                topic = "platform/v2/nodes/ugv-02/command"
                fields = dict(version=2, node_id="ugv-02", task_id=task_id, lease_token="lease")
                handler.handle_incoming(topic, dict(**fields, kind="command", action="execute", device_id="ugv_02",
                    operation="navigation.goto", parameters=dict(x=15, y=7.5, yaw=0, frame="map")), 11)
                nonce = next(msg["nonce"] for msg in sent if msg["kind"] == "authorization_request"
                             and msg["task_id"] == task_id)
                handler.handle_incoming(topic, dict(**fields, kind="authorization_reply", nonce=nonce,
                                                   allowed=True, remaining_s=25), 11.1)
                return topic, fields

            topic, fields = grant_navigation("before-demo")
            base = engine.terminals["ugv_02"]
            assert base.task_id == "before-demo"
            assert_http_conflict(lambda: main.start_dual_align_demo(req), "上位平台导航")
            assert base.task_id == "before-demo" and base.state == TaskState.MOVING
            handler.handle_incoming(topic, dict(**fields, kind="command", action="cancel"), 11.2)

            start = main.start_dual_align_demo(req)
            assert_http_conflict(lambda: main.start_dual_align_demo(req), "动态对准演示")
            assert_http_conflict(lambda: main.start_collection(CollectRequest(scene_id=scene_id)), "动态对准演示")
            grant_navigation("during-demo")
            busy = next(msg for msg in sent if msg["kind"] == "result" and msg["task_id"] == "during-demo")
            assert busy["state"] == "FAILED" and "动态对准演示" in busy["error"]
            assert engine.dual_align_demo.active and base.task_id is None

            for _ in range(140):
                engine.step(0.05)
            lead = engine.terminals["ugv_01"]
            # 杆速 0.2 m/s 时部署高杆 0.8→1.8 m 需 5 s，7 s 才够进 MOVING。
            assert lead.speed_mps > 0 and engine.dual_align_demo.phase == "MOVING"
            assert_http_conflict(lambda: main.cancel_dual_align_demo(main.CancelDualAlignDemoRequest(
                demo_id="stale")), "已结束或已切换")
            ended = main.cancel_dual_align_demo(main.CancelDualAlignDemoRequest(demo_id=start["demo_id"]))
            assert ended["phase"] == "CANCELLED" and engine.alignment_mode == "off"
            assert lead.state == TaskState.IDLE and lead.speed_mps == 0 and lead.task_id is None
            assert engine.history.detail(start["demo_id"])["status"] == "CANCELLED"

            engine.switch_scene("stairwell_2f")
            engine.start_dual_align_demo("stairwell_2f")
            for _ in range(80):
                engine.step(0.05)
            engine.switch_scene("hybrid_building")
            assert engine.get_snapshot()["dual_align_demo"]["phase"] == "CANCELLED"
            assert engine.alignment_mode == "off" and all(t.speed_mps == 0 for t in engine.terminals.values())
    finally:
        engine.history.close()


def check_link_compare():
    """链路对比演示（第二阶段 P2-2）：同一对点位，低杆 NLoS → 高杆 LoS。"""
    from backend.engine.link_compare import HIGH_MAST_M, LOW_MAST_M
    engine = SimulationEngine()
    engine.history = RunHistory(":memory:")
    try:
        engine.switch_scene("corridor_lab")
        snap = engine.start_link_compare()
        assert snap["phase"] in ("PREPARING", "LOW_RUN"), snap
        for _ in range(4000):
            engine.step(0.05)
            if engine.link_compare.phase == "DONE":
                break
        compare = engine.link_compare
        assert compare.phase == "DONE", compare.snapshot()
        summary = compare.summary
        low, high, delta = summary["low"], summary["high"], summary["delta"]
        # 低杆全程 NLoS、高杆全程 LoS；两次各 25 个样本（5 s × 5 Hz）。
        assert low["los_ratio"] == 0.0, low
        assert high["los_ratio"] == 1.0, high
        assert low["sample_count"] == 25 and high["sample_count"] == 25, (low, high)
        assert low["avg_blocked_walls"] == 1.0, low
        assert high["avg_blocked_walls"] == 0.0, high
        # Δ路损 ≈ -15 dB、ΔSNR ≈ +15 dB（±1 dB，含距离 / 对准微差）。
        assert abs(delta["path_loss_db"] + 15.0) <= 1.0, delta
        assert abs(delta["snr_db"] - 15.0) <= 1.0, delta
        # Δ速率 = 0 是预期：两次都撞 100 Mbps 封顶，不是失败。
        assert delta["rate_mbps"] == 0.0, delta
        assert low["avg_rate_mbps"] == high["avg_rate_mbps"] == 100.0, (low, high)
        # 两次 run 除杆高外点位、阈值、场景完全相同；汇总含平均路损 / SNR / 穿墙数。
        for run in (low, high):
            detail = engine.history.detail(run["run_id"])
            assert detail["status"] == "COMPLETED"
            assert "平均穿墙数" in detail["summary"]["message"]
            assert "平均路损" in detail["summary"]["message"]
            assert "平均 SNR" in detail["summary"]["message"]
            data, cutoff = engine.history.export_snapshot(run["run_id"])
            csv_text = "".join(engine.history.export_chunks(data, cutoff, "csv"))
            lines = csv_text.strip().splitlines()
            assert "blocked_walls" in lines[0], lines[0]
            assert len(lines) == 26, len(lines)  # 表头 + 25 条样本
        assert summary["low"]["mast_m"] == LOW_MAST_M and summary["high"]["mast_m"] == HIGH_MAST_M
        # 演示结束要自清：本次投放的临时箱已清除，重复演示不会残留障碍物。
        from backend.engine.link_compare import PRESET_OBSTACLE
        assert not any(
            abs(o.x - PRESET_OBSTACLE["x"]) < 0.01 and abs(o.y - PRESET_OBSTACLE["y"]) < 0.01
            for o in engine.dynamic_obstacles
        ), engine.dynamic_obstacles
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
    check_local_navigation_summary()
    check_dual_align_demo_routes()
    check_dual_align_demo_conflicts_and_cancel()
    print("PASS: dual alignment demo in all scenes, HTTP conflicts, cancellation and scene switch")
    check_link_compare()
    print("PASS: link compare demo (0.8 m NLoS vs 2.2 m LoS, delta path loss / SNR ~15 dB, delta rate 0 expected)")
    check_duplicate_task()
    print("PASS: both modes in all scenes, conflict, local and external history, restart, CSV")
    print("PASS: audit regressions P0-1 to P0-3 and P1-1 to P1-5")
