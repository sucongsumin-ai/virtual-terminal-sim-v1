from __future__ import annotations

import json
import sys
from math import hypot
from pathlib import Path
from typing import Any, Dict, List, Tuple

import jsonschema

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from backend.adapter.platform_v2_mqtt import (
    PlatformV2Config,
    PlatformV2MultiNodeHandler,
    PlatformV2ProtocolHandler,
    canonical_json_bytes,
    compute_result_id,
)
from backend.engine.simulator import SimulationEngine
from backend.engine.terminal import VirtualTerminal
from backend.models import CommandRequest, TaskState, TerminalType

CONTRACTS_DIR = ROOT.parent / "platform-v2-api" / "contracts"
SCHEMA = json.loads((CONTRACTS_DIR / "endpoint-v2.schema.json").read_text(encoding="utf-8"))
EXAMPLES = json.loads((CONTRACTS_DIR / "endpoint-v2.examples.json").read_text(encoding="utf-8"))
VALIDATOR = jsonschema.Draft202012Validator(SCHEMA)


def assert_schema_valid(payload: Dict[str, Any]) -> None:
    VALIDATOR.validate(payload)


def test_official_ack_sha256_vectors() -> None:
    checked = 0
    for idx, entry in enumerate(EXAMPLES):
        if entry["payload"].get("kind") == "result":
            res_payload = entry["payload"]
            if "canonical_payload" in entry:
                assert canonical_json_bytes(res_payload).decode("utf-8") == entry["canonical_payload"]
            next_ack = EXAMPLES[idx + 1]["payload"]
            assert next_ack["kind"] == "ack"
            assert compute_result_id(res_payload) == next_ack["result_id"]
            checked += 1
    assert checked == 2


def test_register_heartbeat_measurement_schema() -> None:
    engine = SimulationEngine()
    sent: List[Tuple[str, Dict[str, Any]]] = []
    cfg = PlatformV2Config(enabled=True)
    handler = PlatformV2MultiNodeHandler(engine, cfg, lambda t, p: sent.append((t, p)))

    handler.on_connected(now_mono=10.0)
    handler.tick(now_mono=11.5, now_utc=1795745000.0)

    registers = [p for _, p in sent if p["kind"] == "register"]
    assert {r["node_id"] for r in registers} == {"ugv-01", "ugv-02", "dog-01"}
    assert len({r["boot_id"] for r in registers}) == 3
    for reg in registers:
        assert len(reg["devices"]) == 1
        assert reg["devices"][0]["device_id"] == reg["node_id"].replace("-", "_")

    ugv_metrics = {p["metric"] for _, p in sent if p["kind"] == "measurement" and p["node_id"] == "ugv-01"}
    dog_metrics = {p["metric"] for _, p in sent if p["kind"] == "measurement" and p["node_id"] == "dog-01"}
    assert {"battery_pct", "pose_x", "pose_y", "lift_height", "gimbal_yaw", "gimbal_pitch", "align_state_code"} <= ugv_metrics
    assert {p["metric"] for _, p in sent if p["kind"] == "measurement" and p["node_id"] == "ugv-02"} == ugv_metrics
    assert {"battery_pct", "pose_x", "pose_y", "floor_idx"} <= dog_metrics

    for topic, payload in sent:
        node_id = payload["node_id"]
        assert topic.startswith(f"platform/v2/nodes/{node_id}/")
        assert_schema_valid(payload)

    summary = handler.get_status_summary()
    assert summary["connected"] is True
    assert set(summary["devices"]) == {"ugv_01", "ugv_02", "dog_01"}
    assert len(summary["nodes"]) == 3

    sent.clear()
    handler.tick(now_mono=12.0, now_utc=1795745000.5)
    assert not any(p["kind"] == "measurement" for _, p in sent)
    handler.tick(now_mono=12.5, now_utc=1795745001.0)
    assert {p["node_id"] for _, p in sent if p["kind"] == "measurement"} == {"ugv-01", "ugv-02", "dog-01"}

    # Dynamic terminal addition auto-registers without hardcoding
    engine.terminals["ugv_03"] = VirtualTerminal("ugv_03", TerminalType.UGV, engine.emit_event)
    sent.clear()
    handler.tick(now_mono=12.6, now_utc=1795745001.0)
    assert any(p["kind"] == "register" and p["node_id"] == "ugv-03" for _, p in sent)


def test_navigation_goto_full_lifecycle_and_ack_retry() -> None:
    engine = SimulationEngine()
    engine.switch_scene("corridor_lab")
    engine.set_speed(5.0)
    engine.terminals["dog_01"].pose.x, engine.terminals["dog_01"].pose.y = 14.0, 6.65
    sent: List[Tuple[str, Dict[str, Any]]] = []
    cfg = PlatformV2Config(enabled=True)
    handler = PlatformV2MultiNodeHandler(engine, cfg, lambda t, p: sent.append((t, p)))
    handler.on_connected(now_mono=100.0)

    cmd_topic = "platform/v2/nodes/ugv-01/command"
    exec_cmd = {
        "version": 2,
        "kind": "command",
        "node_id": "ugv-01",
        "task_id": "nav-0123456789abcdef0123456789abcdef",
        "device_id": "ugv_01",
        "lease_token": "lease-001",
        "operation": "navigation.goto",
        "parameters": {"x": 14.0, "y": 6.65, "yaw": 0.0, "frame": "map"},
        "action": "execute",
    }
    assert_schema_valid(exec_cmd)
    handler.handle_incoming(cmd_topic, exec_cmd, now_mono=100.5)

    auth_reqs = [p for _, p in sent if p["kind"] == "authorization_request" and p["node_id"] == "ugv-01"]
    assert len(auth_reqs) == 1
    assert_schema_valid(auth_reqs[0])

    auth_reply = {
        "version": 2,
        "kind": "authorization_reply",
        "node_id": "ugv-01",
        "task_id": "nav-0123456789abcdef0123456789abcdef",
        "lease_token": "lease-001",
        "nonce": auth_reqs[0]["nonce"],
        "allowed": True,
        "remaining_s": 30.0,
    }
    assert_schema_valid(auth_reply)
    handler.handle_incoming(cmd_topic, auth_reply, now_mono=100.7)

    statuses = [p for _, p in sent if p["kind"] == "status" and p["node_id"] == "ugv-01"]
    assert len(statuses) == 1 and statuses[0]["state"] == "RUNNING"
    assert_schema_valid(statuses[0])

    t_mono = 100.8
    for _ in range(300):
        engine.step(0.05)
        t_mono += 0.05
        handler.tick(now_mono=t_mono, now_utc=1795745100.0 + t_mono)
        if any(p["kind"] == "result" for _, p in sent):
            break

    results = [p for _, p in sent if p["kind"] == "result"]
    assert len(results) == 1
    res = results[0]
    assert_schema_valid(res)
    assert res["node_id"] == "ugv-01"
    assert res["task_id"] == exec_cmd["task_id"] and res["state"] == "COMPLETED"
    ugv = engine.terminals["ugv_01"]
    assert 1.20 <= hypot(ugv.pose.x - 14.0, ugv.pose.y - 6.65) <= 1.35 + 1e-6
    assert res["stopped"] is True
    assert res["error"] is None
    assert "static_config" in res["metadata"]
    meta = res["metadata"]
    summary = meta["transport"]
    assert summary.startswith(f"到达 P02 ({ugv.pose.x:.1f}, {ugv.pose.y:.1f})")
    assert f"耗时 {t_mono - 100.7:.1f}s" in summary
    assert f"电量 {ugv.battery_pct:.0f}%" in summary and f"杆高 {ugv.lift_height:.2f}m" in summary
    assert meta["distance_m"] >= hypot(ugv.pose.x - 4.5, ugv.pose.y - 7.5) - 0.001
    assert f"行驶 {meta['distance_m']:.1f}m" in summary and "驻留" not in summary
    assert exec_cmd["task_id"] not in summary and "WAYPOINT_DWELL" not in summary

    handler.tick(now_mono=t_mono + 2.5, now_utc=1795745200.0)
    assert len([p for _, p in sent if p["kind"] == "result"]) == 2

    ack_msg = {
        "version": 2,
        "kind": "ack",
        "node_id": "ugv-01",
        "task_id": "nav-0123456789abcdef0123456789abcdef",
        "lease_token": "lease-001",
        "result_id": compute_result_id(res),
    }
    assert_schema_valid(ack_msg)
    handler.handle_incoming(cmd_topic, ack_msg, now_mono=t_mono + 2.6)
    handler.tick(now_mono=t_mono + 6.0, now_utc=1795745210.0)
    assert len([p for _, p in sent if p["kind"] == "result"]) == 2

    handler.handle_incoming(cmd_topic, exec_cmd, now_mono=t_mono + 6.5)
    assert engine.terminals["ugv_01"].state == TaskState.IDLE
    assert len([p for _, p in sent if p["kind"] == "result"]) == 3


def test_concurrent_multi_node_and_cancel_isolation() -> None:
    engine = SimulationEngine()
    engine.switch_scene("corridor_lab")
    engine.set_speed(5.0)
    sent: List[Tuple[str, Dict[str, Any]]] = []
    cfg = PlatformV2Config(enabled=True)
    handler = PlatformV2MultiNodeHandler(engine, cfg, lambda t, p: sent.append((t, p)))
    handler.on_connected(now_mono=10.0)

    for node_id, device_id, task_id, lease, x, y in [
        ("ugv-01", "ugv_01", "concurrent-ugv", "lease-u1", 15.0, 6.65),
        ("ugv-02", "ugv_02", "concurrent-ugv-02", "lease-u2", 12.0, 7.5),
        ("dog-01", "dog_01", "concurrent-dog", "lease-d1", 12.0, 6.65),
    ]:
        cmd_topic = f"platform/v2/nodes/{node_id}/command"
        handler.handle_incoming(
            cmd_topic,
            {
                "version": 2,
                "kind": "command",
                "node_id": node_id,
                "task_id": task_id,
                "device_id": device_id,
                "lease_token": lease,
                "operation": "navigation.goto",
                "parameters": {"x": x, "y": y, "yaw": 0.0, "frame": "map"},
                "action": "execute",
            },
            now_mono=10.2,
        )
        nonce = [p for _, p in sent if p["kind"] == "authorization_request" and p["task_id"] == task_id][0]["nonce"]
        handler.handle_incoming(
            cmd_topic,
            {
                "version": 2,
                "kind": "authorization_reply",
                "node_id": node_id,
                "task_id": task_id,
                "lease_token": lease,
                "nonce": nonce,
                "allowed": True,
                "remaining_s": 30.0,
            },
            now_mono=10.3,
        )

    assert engine.terminals["ugv_01"].task_id == "concurrent-ugv"
    assert engine.terminals["ugv_02"].task_id == "concurrent-ugv-02"
    assert engine.terminals["dog_01"].task_id == "concurrent-dog"

    # Cancel only ugv-01 while dog-01 runs to completion
    handler.handle_incoming(
        "platform/v2/nodes/ugv-01/command",
        {
            "version": 2,
            "kind": "command",
            "node_id": "ugv-01",
            "task_id": "concurrent-ugv",
            "device_id": "ugv_01",
            "lease_token": "lease-u1",
            "operation": "navigation.goto",
            "parameters": {"x": 15.0, "y": 6.65, "yaw": 0.0, "frame": "map"},
            "action": "cancel",
        },
        now_mono=10.5,
    )
    t_mono = 10.6
    for _ in range(300):
        engine.step(0.05)
        t_mono += 0.05
        handler.tick(now_mono=t_mono, now_utc=1795745300.0 + t_mono)
        if {"concurrent-dog", "concurrent-ugv-02"} <= {p["task_id"] for _, p in sent if p["kind"] == "result"}:
            break

    ugv_res = [p for _, p in sent if p["kind"] == "result" and p["task_id"] == "concurrent-ugv"]
    dog_res = [p for _, p in sent if p["kind"] == "result" and p["task_id"] == "concurrent-dog"]
    ugv_02_res = next(p for _, p in sent if p["kind"] == "result" and p["task_id"] == "concurrent-ugv-02")
    assert len(ugv_res) >= 1 and ugv_res[0]["state"] == "CANCELLED" and ugv_res[0]["node_id"] == "ugv-01"
    assert dog_res and all(p["state"] == "COMPLETED" and p["node_id"] == "dog-01" for p in dog_res)
    assert ugv_02_res["state"] == "COMPLETED" and ugv_02_res["node_id"] == "ugv-02"
    assert_schema_valid(ugv_02_res)
    assert_schema_valid(ugv_res[0])
    assert_schema_valid(dog_res[0])


def test_unreachable_cancel_and_expired_auth_semantics() -> None:
    engine = SimulationEngine()
    engine.switch_scene("corridor_lab")
    sent: List[Tuple[str, Dict[str, Any]]] = []
    cfg = PlatformV2Config(enabled=True)
    handler = PlatformV2MultiNodeHandler(engine, cfg, lambda t, p: sent.append((t, p)))
    handler.on_connected(now_mono=10.0)

    dog_topic = "platform/v2/nodes/dog-01/command"
    cancel_first = {
        "version": 2,
        "kind": "command",
        "node_id": "dog-01",
        "task_id": "pre-cancelled-01",
        "device_id": "dog_01",
        "lease_token": "lease-c1",
        "operation": "navigation.goto",
        "parameters": {"x": 20.0, "y": 6.65, "yaw": 0.0, "frame": "map"},
        "action": "cancel",
    }
    handler.handle_incoming(dog_topic, cancel_first, now_mono=11.0)
    handler.handle_incoming(dog_topic, {**cancel_first, "action": "execute"}, now_mono=11.2)
    res_c1 = [p for _, p in sent if p["kind"] == "result" and p["task_id"] == "pre-cancelled-01"]
    assert len(res_c1) == 1 and res_c1[0]["state"] == "CANCELLED" and res_c1[0]["stopped"] is True
    assert_schema_valid(res_c1[0])
    assert engine.terminals["dog_01"].state == TaskState.IDLE

    exec_exp = {
        "version": 2,
        "kind": "command",
        "node_id": "dog-01",
        "task_id": "expired-auth-01",
        "device_id": "dog_01",
        "lease_token": "lease-e1",
        "operation": "navigation.goto",
        "parameters": {"x": 20.0, "y": 6.65, "yaw": 0.0, "frame": "map"},
        "action": "execute",
    }
    handler.handle_incoming(dog_topic, exec_exp, now_mono=20.0)
    nonce = [p for _, p in sent if p["kind"] == "authorization_request" and p["task_id"] == "expired-auth-01"][0]["nonce"]
    handler.handle_incoming(
        dog_topic,
        {
            "version": 2,
            "kind": "authorization_reply",
            "node_id": "dog-01",
            "task_id": "expired-auth-01",
            "lease_token": "lease-e1",
            "nonce": nonce,
            "allowed": True,
            "remaining_s": 1.0,
        },
        now_mono=22.0,
    )
    assert engine.terminals["dog_01"].state == TaskState.IDLE

    ugv_topic = "platform/v2/nodes/ugv-01/command"
    exec_narrow = {
        "version": 2,
        "kind": "command",
        "node_id": "ugv-01",
        "task_id": "ugv-narrow-01",
        "device_id": "ugv_01",
        "lease_token": "lease-n1",
        "operation": "navigation.goto",
        "parameters": {"x": 21.0, "y": 12.6, "yaw": 0.0, "frame": "map"},
        "action": "execute",
    }
    handler.handle_incoming(ugv_topic, exec_narrow, now_mono=30.0)
    nonce2 = [p for _, p in sent if p["kind"] == "authorization_request" and p["task_id"] == "ugv-narrow-01"][0]["nonce"]
    handler.handle_incoming(
        ugv_topic,
        {
            "version": 2,
            "kind": "authorization_reply",
            "node_id": "ugv-01",
            "task_id": "ugv-narrow-01",
            "lease_token": "lease-n1",
            "nonce": nonce2,
            "allowed": True,
            "remaining_s": 20.0,
        },
        now_mono=30.1,
    )
    res_n1 = [p for _, p in sent if p["kind"] == "result" and p["task_id"] == "ugv-narrow-01"]
    assert len(res_n1) == 1 and res_n1[0]["state"] == "FAILED" and res_n1[0]["stopped"] is True
    assert_schema_valid(res_n1[0])


def test_interrupted_navigation_summaries() -> None:
    task_id = "nav-fafafafafafafafafafafafafafafafa"
    for action, state, reason in (
        ("upper", "CANCELLED", "上位取消"),
        ("local", "CANCELLED", "本地取消"),
        ("scene", "CANCELLED", "场景切换"),
        ("fault", "FAILED", "定位丢失"),
        ("timeout", "FAILED", "导航执行超时"),
    ):
        engine = SimulationEngine()
        sent = []
        handler = PlatformV2MultiNodeHandler(engine, PlatformV2Config(enabled=True), lambda _, msg: sent.append(msg))
        handler.on_connected(now_mono=0.0)
        topic = "platform/v2/nodes/ugv-01/command"
        fields = dict(version=2, node_id="ugv-01", task_id=task_id, lease_token="lease")
        command = dict(**fields, kind="command", action="execute", device_id="ugv_01",
                       operation="navigation.goto", parameters=dict(x=14.0, y=6.65, yaw=0.0, frame="map"))
        handler.handle_incoming(topic, command, now_mono=1.0)
        nonce = next(msg["nonce"] for msg in sent if msg["kind"] == "authorization_request")
        handler.handle_incoming(topic, dict(**fields, kind="authorization_reply", nonce=nonce,
                                           allowed=True, remaining_s=5), now_mono=1.2)
        engine.step(0.75)
        term = engine.terminals["ugv_01"]
        position = term.pose.x, term.pose.y
        battery = term.battery_pct
        now = 3.5
        if action == "upper":
            handler.handle_incoming(topic, {**command, "action": "cancel"}, now_mono=now)
        elif action == "local":
            engine.execute_command("ugv_01", CommandRequest(command="CANCEL"))
        elif action == "scene":
            engine.switch_scene("campus_mixed")
        elif action == "fault":
            engine.inject_loc_loss("ugv_01", f"定位丢失 {task_id} (WAYPOINT_DWELL)")
        else:
            now = 6.0
        handler.tick(now_mono=now, now_utc=1000.0)
        result = next(msg for msg in sent if msg["kind"] == "result")
        assert_schema_valid(result)
        assert result["task_id"] == task_id and result["state"] == state
        summary = result["error"]
        meta = result["metadata"]
        assert summary == meta["transport"] and reason in summary
        assert task_id not in summary and "WAYPOINT_DWELL" not in summary
        assert f"耗时 {now - 1.2:.1f}s" in summary
        assert f"当前位置 ({position[0]:.1f}, {position[1]:.1f})" in summary
        assert f"电量 {battery:.0f}%" in summary
        assert (meta["final_pose"]["x"], meta["final_pose"]["y"]) == tuple(round(x, 3) for x in position)
        assert meta["battery_pct"] == round(battery, 1)


if __name__ == "__main__":
    tests = [
        test_official_ack_sha256_vectors,
        test_register_heartbeat_measurement_schema,
        test_navigation_goto_full_lifecycle_and_ack_retry,
        test_concurrent_multi_node_and_cancel_isolation,
        test_unreachable_cancel_and_expired_auth_semantics,
        test_interrupted_navigation_summaries,
    ]
    for fn in tests:
        fn()
        print(f"[PASS] {fn.__name__}")
    print(f"All {len(tests)} platform/v2 contract tests passed.")
