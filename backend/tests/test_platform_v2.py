from __future__ import annotations

import json
import sys
from pathlib import Path
from typing import Any, Dict, List, Tuple

import jsonschema

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from backend.adapter.platform_v2_mqtt import (
    PlatformV2Config,
    PlatformV2ProtocolHandler,
    canonical_json_bytes,
    compute_result_id,
)
from backend.engine.simulator import SimulationEngine
from backend.models import TaskState

CONTRACTS_DIR = ROOT.parent / "platform-v2-api" / "contracts"
SCHEMA = json.loads((CONTRACTS_DIR / "endpoint-v2.schema.json").read_text(encoding="utf-8"))
EXAMPLES = json.loads((CONTRACTS_DIR / "endpoint-v2.examples.json").read_text(encoding="utf-8"))
VALIDATOR = jsonschema.Draft202012Validator(SCHEMA)


def assert_schema_valid(payload: Dict[str, Any]) -> None:
    VALIDATOR.validate(payload)


def test_official_ack_sha256_vectors() -> None:
    # Verify both official result->ack vectors in endpoint-v2.examples.json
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
    cfg = PlatformV2Config(enabled=True, node_id="virtual-robot-node-01")
    handler = PlatformV2ProtocolHandler(engine, cfg, lambda t, p: sent.append((t, p)), boot_id="boot-test-01")

    handler.on_connected(now_mono=10.0)
    handler.tick(now_mono=11.5, now_utc=1795745000.0)

    kinds = [p["kind"] for _, p in sent]
    assert "register" in kinds
    assert "heartbeat" in kinds
    assert "measurement" in kinds
    for topic, payload in sent:
        assert topic.startswith("platform/v2/nodes/virtual-robot-node-01/")
        assert_schema_valid(payload)


def test_navigation_goto_full_lifecycle_and_ack_retry() -> None:
    engine = SimulationEngine()
    engine.switch_scene("corridor_lab")
    engine.set_speed(5.0)
    sent: List[Tuple[str, Dict[str, Any]]] = []
    cfg = PlatformV2Config(enabled=True, node_id="virtual-robot-node-01")
    handler = PlatformV2ProtocolHandler(engine, cfg, lambda t, p: sent.append((t, p)), boot_id="boot-test-02")
    handler.on_connected(now_mono=100.0)

    cmd_topic = handler.topic("command")
    exec_cmd = {
        "version": 2,
        "kind": "command",
        "node_id": cfg.node_id,
        "task_id": "nav-ugv-01",
        "device_id": "ugv-01",
        "lease_token": "lease-001",
        "operation": "navigation.goto",
        "parameters": {"x": 14.0, "y": 5.2, "yaw": 0.0, "frame": "map"},
        "action": "execute",
    }
    assert_schema_valid(exec_cmd)
    handler.handle_incoming(cmd_topic, exec_cmd, now_mono=100.5)

    auth_reqs = [p for _, p in sent if p["kind"] == "authorization_request"]
    assert len(auth_reqs) == 1
    assert_schema_valid(auth_reqs[0])

    # Platform grants execution authorization
    auth_reply = {
        "version": 2,
        "kind": "authorization_reply",
        "node_id": cfg.node_id,
        "task_id": "nav-ugv-01",
        "lease_token": "lease-001",
        "nonce": auth_reqs[0]["nonce"],
        "allowed": True,
        "remaining_s": 30.0,
    }
    assert_schema_valid(auth_reply)
    handler.handle_incoming(cmd_topic, auth_reply, now_mono=100.7)

    statuses = [p for _, p in sent if p["kind"] == "status"]
    assert len(statuses) == 1 and statuses[0]["state"] == "RUNNING"
    assert_schema_valid(statuses[0])

    # Run simulation until ugv_01 arrives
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
    assert res["state"] == "COMPLETED"
    assert res["stopped"] is True
    assert res["error"] is None

    # Retransmit before ACK
    handler.tick(now_mono=t_mono + 2.5, now_utc=1795745200.0)
    results_after_retry = [p for _, p in sent if p["kind"] == "result"]
    assert len(results_after_retry) == 2

    # Send matching ACK -> retransmission stops
    ack_msg = {
        "version": 2,
        "kind": "ack",
        "node_id": cfg.node_id,
        "task_id": "nav-ugv-01",
        "lease_token": "lease-001",
        "result_id": compute_result_id(res),
    }
    assert_schema_valid(ack_msg)
    handler.handle_incoming(cmd_topic, ack_msg, now_mono=t_mono + 2.6)
    handler.tick(now_mono=t_mono + 6.0, now_utc=1795745210.0)
    assert len([p for _, p in sent if p["kind"] == "result"]) == 2

    # Duplicate execute should resend result without re-running robot
    handler.handle_incoming(cmd_topic, exec_cmd, now_mono=t_mono + 6.5)
    assert engine.terminals["ugv_01"].state == TaskState.IDLE
    assert len([p for _, p in sent if p["kind"] == "result"]) == 3


def test_unreachable_cancel_and_expired_auth_semantics() -> None:
    engine = SimulationEngine()
    engine.switch_scene("corridor_lab")
    sent: List[Tuple[str, Dict[str, Any]]] = []
    cfg = PlatformV2Config(enabled=True, node_id="virtual-robot-node-01")
    handler = PlatformV2ProtocolHandler(engine, cfg, lambda t, p: sent.append((t, p)), boot_id="boot-test-03")
    handler.on_connected(now_mono=10.0)
    cmd_topic = handler.topic("command")

    # 1. Cancel arrives BEFORE execute -> must never start, returns CANCELLED
    cancel_first = {
        "version": 2,
        "kind": "command",
        "node_id": cfg.node_id,
        "task_id": "pre-cancelled-01",
        "device_id": "dog-01",
        "lease_token": "lease-c1",
        "operation": "navigation.goto",
        "parameters": {"x": 20.0, "y": 5.2, "yaw": 0.0, "frame": "map"},
        "action": "cancel",
    }
    handler.handle_incoming(cmd_topic, cancel_first, now_mono=11.0)
    exec_after_cancel = {**cancel_first, "action": "execute"}
    handler.handle_incoming(cmd_topic, exec_after_cancel, now_mono=11.2)
    res_c1 = [p for _, p in sent if p["kind"] == "result" and p["task_id"] == "pre-cancelled-01"]
    assert len(res_c1) == 1 and res_c1[0]["state"] == "CANCELLED" and res_c1[0]["stopped"] is True
    assert_schema_valid(res_c1[0])
    assert engine.terminals["dog_01"].state == TaskState.IDLE

    # 2. Expired authorization (remaining_s elapsed before reply) -> must not start
    exec_exp = {
        "version": 2,
        "kind": "command",
        "node_id": cfg.node_id,
        "task_id": "expired-auth-01",
        "device_id": "dog-01",
        "lease_token": "lease-e1",
        "operation": "navigation.goto",
        "parameters": {"x": 20.0, "y": 5.2, "yaw": 0.0, "frame": "map"},
        "action": "execute",
    }
    handler.handle_incoming(cmd_topic, exec_exp, now_mono=20.0)
    nonce = [p for _, p in sent if p["kind"] == "authorization_request" and p["task_id"] == "expired-auth-01"][0]["nonce"]
    handler.handle_incoming(
        cmd_topic,
        {
            "version": 2,
            "kind": "authorization_reply",
            "node_id": cfg.node_id,
            "task_id": "expired-auth-01",
            "lease_token": "lease-e1",
            "nonce": nonce,
            "allowed": True,
            "remaining_s": 1.0,
        },
        now_mono=22.0,  # > 20.0 + 1.0 -> expired
    )
    assert engine.terminals["dog_01"].state == TaskState.IDLE

    # 3. UGV unreachable terrain (NARROW_PASS) -> FAILED with stopped=True
    exec_narrow = {
        "version": 2,
        "kind": "command",
        "node_id": cfg.node_id,
        "task_id": "ugv-narrow-01",
        "device_id": "ugv-01",
        "lease_token": "lease-n1",
        "operation": "navigation.goto",
        "parameters": {"x": 21.0, "y": 12.6, "yaw": 0.0, "frame": "map"},
        "action": "execute",
    }
    handler.handle_incoming(cmd_topic, exec_narrow, now_mono=30.0)
    nonce2 = [p for _, p in sent if p["kind"] == "authorization_request" and p["task_id"] == "ugv-narrow-01"][0]["nonce"]
    handler.handle_incoming(
        cmd_topic,
        {
            "version": 2,
            "kind": "authorization_reply",
            "node_id": cfg.node_id,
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


if __name__ == "__main__":
    tests = [
        test_official_ack_sha256_vectors,
        test_register_heartbeat_measurement_schema,
        test_navigation_goto_full_lifecycle_and_ack_retry,
        test_unreachable_cancel_and_expired_auth_semantics,
    ]
    for fn in tests:
        fn()
        print(f"[PASS] {fn.__name__}")
    print(f"All {len(tests)} platform/v2 contract tests passed.")
