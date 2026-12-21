"""采集程序 collector/ 单元测试（阶段 1）。

覆盖：Dialect 加载与未知键报错、Payload 限位与最短角、OdomBuffer
SETTLE 判定、MockRadioDriver 占位打标、RunWriter 三层落盘与检查点、
契约 v1.0-draft schema 校验。状态机全链路用验收运行覆盖（见实施总结）。
"""

from __future__ import annotations

import asyncio
import gzip
import json
import math
import sys
import time
from pathlib import Path
from unittest.mock import Mock

import pytest

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from collector.battery_model import estimate_points
from collector.dialect import DialectError, load_dialect, map_pose
from collector.odom_buffer import OdomBuffer
from collector.payload_client import (
    PayloadClient, create_payload_client, normalize_angle, shortest_angle_delta,
)
from collector.radio_driver import MockRadioDriver, UhdRadioDriver, create_radio_driver
from collector.writer import RunWriter
from collector.state_machine import MeasurementStateMachine


def test_dialect_two_copies_identical():
    a = (ROOT / "collector" / "config" / "navis_dialect.yaml").read_text(encoding="utf-8")
    b = (ROOT / "backend" / "adapter" / "navis_dialect.yaml").read_text(encoding="utf-8")
    assert a == b
    dialect = load_dialect()
    assert dialect["transport"]["http_prefix"] == "/urlApi"
    assert dialect["units"] == {"angle": "deg", "length": "m", "speed": "m/s", "time": "s"}


def test_dialect_unknown_key_errors():
    dialect = load_dialect()
    with pytest.raises(DialectError):
        map_pose({"x": 1.0, "theta": 0.0}, dialect)


def test_payload_limits_validated_client_side():
    client = PayloadClient("http://127.0.0.1:9")  # 不发请求，只测校验
    with pytest.raises(ValueError):
        client.set_mast(0.5)
    with pytest.raises(ValueError):
        client.set_mast(2.6)
    with pytest.raises(ValueError):
        client.set_gimbal(0.0, 61.0)
    with pytest.raises(ValueError):
        client.set_gimbal(0.0, -36.0)
    assert normalize_angle(200.0) == -160.0
    assert normalize_angle(-190.0) == 170.0
    assert shortest_angle_delta(170.0, -170.0) == 20.0
    assert shortest_angle_delta(-170.0, 170.0) == -20.0


def _pose(mono_ms, x=10.0, y=7.5, yaw=90.0, v=0.0, w=0.0, cov=0.0004, status="OK"):
    return {"terminal_id": "ugv_01", "x": x, "y": y, "yaw": yaw, "floor_idx": 0,
            "linear_vel": v, "angular_vel": w, "covariance_trace": cov,
            "localization_status": status,
            "timestamp_mono_ms": mono_ms, "timestamp_utc_ms": mono_ms + 1000000}


def test_odom_settle_pass_and_fail():
    buf = OdomBuffer("ws://127.0.0.1:9", maxlen=5000)
    t0 = 1_000_000
    for i in range(60):  # 50 Hz × 1.2 s，静止
        buf.push(_pose(t0 + i * 20))
    ok, _ = buf.check_settle(window_s=1.0)
    assert ok is True
    # 漂移：x 每帧 2 mm，1.0 s 窗口内位移约 9.8 cm → 不通过。
    buf2 = OdomBuffer("ws://127.0.0.1:9", maxlen=5000)
    for i in range(60):
        buf2.push(_pose(t0 + i * 20, x=10.0 + 0.002 * i))
    ok, reason = buf2.check_settle(window_s=1.0)
    assert ok is False
    assert "位移" in reason
    # 漂移判定与窗口均值。
    assert buf2.max_drift_m(t0) == pytest.approx(0.118, abs=1e-9)
    mean = buf2.window_mean_pose(t0)
    assert mean is not None and mean["samples"] == 60


def test_odom_settle_goto_fence_rejects_stale_idle():
    """goto 围栏回归：发令前的旧 IDLE/静止帧不得让 SETTLE 通过。
    复现 2026-12-10 ALIGN_TIMEOUT：上一测点静止帧使 NAVIGATE 0 秒
    “到达”、SETTLE 首查即过，ALIGN 时车还在开被强制降杆。"""
    buf = OdomBuffer("ws://127.0.0.1:9", maxlen=5000)
    t0 = 1_000_000
    for i in range(60):  # 上一测点静止 1.2 s（旧帧）
        buf.push(_pose(t0 + i * 20))
    fence = t0 + 59 * 20  # goto 发令前最后一帧
    # 无围栏：旧帧窗口静止 → 通过（旧行为，即 bug）。
    ok, _ = buf.check_settle(window_s=1.0)
    assert ok is True
    # 有围栏：围栏后尚无帧 → 样本不足，不通过。
    ok, reason = buf.check_settle(window_s=1.0, since_mono_ms=fence)
    assert ok is False
    assert "样本不足" in reason
    # 围栏后只到了 3 帧运动帧（v=1.5）→ 仍不通过。
    for i in range(3):
        buf.push(_pose(fence + (i + 1) * 20, v=1.5, cov=0.0012))
    ok, _ = buf.check_settle(window_s=1.0, since_mono_ms=fence)
    assert ok is False
    # 围栏后补齐 60 帧静止 → 通过。
    for i in range(60):
        buf.push(_pose(fence + 80 + i * 20))
    ok, _ = buf.check_settle(window_s=1.0, since_mono_ms=fence)
    assert ok is True


def test_odom_drain_new_survives_wrap():
    buf = OdomBuffer("ws://127.0.0.1:9", maxlen=10)
    for i in range(25):
        buf.push(_pose(1_000_000 + i * 20))
    rows = buf.drain_new()
    assert len(rows) == 10  # 只剩环形缓冲内的 10 帧
    assert buf.drain_new() == []


def test_mock_radio_marks_synthetic():
    radio = MockRadioDriver()
    radio.open({"freq_hz": 5800000000, "sample_rate_hz": 20000000})
    radio.start_capture("P001")
    cap = radio.stop_capture()
    assert cap["meta"]["annotations"][0]["synthetic"] is True
    assert cap["meta"]["annotations"][0]["source"] == "simulated_link_model"
    assert len(cap["data"]) == 1024 * 4
    link = radio.snapshot_link(
        pose_a={"x": 10.0, "y": 7.5}, mast_a_m=2.2,
        gimbal_a={"yaw_deg": 180.0, "pitch_deg": 0.0},
        pose_b={"x": 5.35, "y": 9.85}, mast_b_m=2.2)
    assert link["synthetic"] is True
    assert link["source"] == "simulated_link_model"
    assert link["distance_3d_m"] == pytest.approx(math.hypot(4.65, 2.35), abs=0.01)
    assert 0 < link["snr_db"] < 200
    assert link["alignment_b_source"] == "assumed_aligned"


def test_mock_radio_world_yaw_reciprocal_and_wrap():
    def sample(heading_a, yaw_a, heading_b, yaw_b):
        return MockRadioDriver().snapshot_link(
            pose_a={"x": 0, "y": 0, "yaw": heading_a}, mast_a_m=2.2,
            pose_b={"x": 10, "y": 0, "yaw": heading_b}, mast_b_m=2.2,
            gimbal_a={"yaw_deg": yaw_a}, gimbal_b={"yaw_deg": yaw_b})

    aligned = sample(0, 0, 180, 0)
    assert aligned["angle_error_a_deg"] == aligned["angle_error_b_deg"] == 0
    assert aligned["alignment_b_source"] == "peer_telemetry"
    assert aligned == sample(90, -90, 90, 90) == sample(-90, 90, 0, -180)
    wrapped = sample(179, 180, -179, 0)
    assert wrapped["angle_error_a_deg"] == -1
    assert wrapped["angle_error_b_deg"] == 1
    wrong = sample(90, -90, 0, 0)
    assert abs(wrong["angle_error_b_deg"]) == 180
    assert wrong["snr_db"] < aligned["snr_db"]


@pytest.mark.parametrize("incomplete", [False, True])
def test_dual_capture_reads_peer_each_sample(incomplete):
    point = {"x": 0, "y": 0, "yaw_deg": 90}
    buf = OdomBuffer("ws://127.0.0.1:9")
    buf.push(_pose(1000, x=0, y=0))
    a = {"lift_height_m": 1.2, "gimbal_yaw_deg": -90, "gimbal_pitch_deg": 0}
    b = {"lift_height_m": 1.2, "gimbal_yaw_deg": 90, "gimbal_pitch_deg": 0}
    payload, peer, chassis_b = Mock(), Mock(), Mock()
    payload.get_payload_status.return_value = a
    chassis_b.get_pose.return_value = {"x": 10, "y": 0, "yaw": 90}
    peer.get_payload_status.side_effect = [b, dict(b, gimbal_yaw_deg=None if incomplete else -90)]
    sm = MeasurementStateMachine(
        chassis=None, payload=payload, peer_payload=peer, peer_chassis=chassis_b,
        radio=MockRadioDriver(), odom=buf, writer=None,
        config={"acquisition": {"dwell_s": 0.002, "sample_hz": 1000}},
        task={"points": [point], "operation": "measurement.dual_align_collect"})
    result = asyncio.run(sm._phase_capture(point, "P001"))
    assert peer.get_payload_status.call_count == 2
    if incomplete:
        assert result == "DEGRADED"
    else:
        first, second = result[0]
        assert first["distance_3d_m"] == 10
        assert first["alignment_b_source"] == "peer_telemetry"
        assert first["angle_error_a_deg"] == first["angle_error_b_deg"] == 0
        assert abs(second["angle_error_b_deg"]) == 180
        assert second["snr_db"] < first["snr_db"]


def test_writer_three_layers_and_checkpoint(tmp_path):
    manifest = {"run_id": "RUN_TEST", "task_id": "T1", "scene_id": "corridor_lab",
                "mode": "stationary", "source": "collector", "points_total": 2,
                "rf": {}, "battery": {}, "error_injection": {"enabled": False},
                "clock_source": "internal", "clock_locked": False}
    writer = RunWriter(tmp_path, "RUN_TEST", manifest, gzip_odom=True)
    assert (tmp_path / "RUN_TEST" / "run_manifest.json").exists()
    writer.append_measurement({"point_id": "P001", "qc_flag": "OK"})
    writer.fsync_measurements()
    assert writer.measurement_count() == 1
    for i in range(300):
        writer.append_odom(_pose(1_000_000 + i * 20), clock_offset_ms=1000000)
    writer.write_sigmf("P001", 0, {"global": {}}, b"\x00\x00" * 8)
    writer.write_checkpoint({"run_id": "RUN_TEST", "task_id": "T1",
                             "next_point_index": 1, "completed_point_ids": ["P001"],
                             "skipped_point_ids": [], "battery_soc_pct": 88.0,
                             "checkpoint_mono_ms": 123})
    assert writer.load_checkpoint()["next_point_index"] == 1
    assert writer.finalize_odom() == "odom_50hz.csv.gz"
    assert (tmp_path / "RUN_TEST" / "odom_50hz.csv.gz").exists()
    assert not (tmp_path / "RUN_TEST" / "odom_50hz.csv").exists()  # 不与原 CSV 同时保留
    with gzip.open(tmp_path / "RUN_TEST" / "odom_50hz.csv.gz", "rt", encoding="utf-8") as fh:
        header = fh.readline().strip()
        assert header.startswith("timestamp_mono_ms,timestamp_utc_ms,clock_offset_ms,")
        rows = fh.readlines()
    assert len(rows) == 300


def test_contract_schema_validates_scenario():
    import jsonschema
    import yaml

    contract = json.loads(
        (ROOT / "collector" / "contract" / "platform_v2_measurement_v1.0-draft.json")
        .read_text(encoding="utf-8"))
    schema = contract["parameters_schema"]
    assert set(contract["operations"]) == {
        "measurement.multi_point_collect", "measurement.dual_align_collect"}
    task = yaml.safe_load(
        (ROOT / "collector" / "scenarios" / "corridor_12pts_charge_demo.yaml")
        .read_text(encoding="utf-8"))
    params = {k: task[k] for k in ("scene_id", "mode", "points", "rf",
                                   "acquisition", "loop", "charge")}
    jsonschema.Draft202012Validator(schema).validate(params)


def test_estimate_points_fast_forward():
    est250 = estimate_points(250)
    est500 = estimate_points(500)
    assert est250["feasible"] and est500["feasible"]
    assert est250["charge_budget_20_to_90_min"] == [73.0, 78.0]


def test_manifest_records_error_injection_from_standin():
    """阶段 2：run_manifest.json 的 error_injection 以替身实测为准。"""
    from collector.main import build_manifest

    task = {"task_id": "T1", "scene_id": "corridor_lab", "mode": "stationary",
            "operation": "measurement.multi_point_collect",
            "points": [{"point_id": "P001", "x": 10.0, "y": 7.5}],
            "rf": {}, "charge": {}}
    manifest = build_manifest(run_id="RUN_X", task=task, config={"battery": {}},
                              scene={"scene_id": "corridor_lab", "sha256": "abc"},
                              resume_from=None,
                              error_injection={"enabled": True, "profile": "low",
                                               "seed": 20261210, "clock_offset_ms": 20.0})
    assert manifest["error_injection"]["enabled"] is True
    assert manifest["error_injection"]["profile"] == "low"
    assert manifest["error_injection"]["clock_offset_ms"] == 20.0
    manifest_off = build_manifest(run_id="RUN_Y", task=task, config={"battery": {}},
                                  scene={"scene_id": "corridor_lab", "sha256": "abc"},
                                  resume_from=None, error_injection=None)
    assert manifest_off["error_injection"] == {"enabled": False, "profile": "off"}


def test_dual_collect_phase_map_covers_all_legacy_phases():
    """阶段 2（模块 4）：DualCollect 两套阶段名并存，映射表覆盖全部旧阶段。"""
    from backend.engine.dual_collect import COLLECTOR_PHASE_MAP

    assert COLLECTOR_PHASE_MAP["MOVING"] == "NAVIGATE"
    assert COLLECTOR_PHASE_MAP["ALIGNING"] == "SETTLE+ALIGN"
    assert COLLECTOR_PHASE_MAP["COLLECTING"] == "CAPTURE"
    assert COLLECTOR_PHASE_MAP["NEXT_POINT"] == "VERIFY"
    assert COLLECTOR_PHASE_MAP["COMPLETED"] == "COMPLETED"
    assert COLLECTOR_PHASE_MAP["FAILED"] == "ABORTED"
    assert set(COLLECTOR_PHASE_MAP) >= {
        "PLANNING", "LOWERING", "MOVING", "ALIGNING", "COLLECTING",
        "NEXT_POINT", "COMPLETED", "CANCELLED", "FAILED"}


# -- 阶段 3：驱动切换占位（配置切换 + 未接通拒绝启动，不静默回落替身）--

def test_stage3_radio_factory_selects_by_name():
    assert isinstance(create_radio_driver("mock"), MockRadioDriver)
    assert isinstance(create_radio_driver("uhd"), UhdRadioDriver)
    with pytest.raises(ValueError):
        create_radio_driver("no_such_driver")


def test_stage3_uhd_driver_refuses_open_without_real_device():
    radio = create_radio_driver("uhd")
    with pytest.raises(NotImplementedError, match="UhdRadioDriver 未接通"):
        radio.open({"freq_hz": 5800000000})


def test_stage3_payload_factory_selects_by_name():
    client = create_payload_client("navis_http", http_base="http://127.0.0.1:9")
    assert isinstance(client, PayloadClient)
    with pytest.raises(ValueError):
        create_payload_client("no_such_driver", http_base="http://127.0.0.1:9")


def test_stage3_serial_payload_driver_refuses_without_device():
    # 未配串口：明确报“未配置”，拒绝启动。
    with pytest.raises(ValueError, match="未配置 payload.serial_port"):
        create_payload_client("serial", http_base="http://127.0.0.1:9")
    # 已配串口但占位未实现：明确报“占位未实现”，仍拒绝启动，不回落替身。
    with pytest.raises(RuntimeError, match="占位未实现"):
        create_payload_client("serial", http_base="http://127.0.0.1:9",
                              serial_port="/dev/ttyUSB0")


def test_stage3_network_payload_driver_refuses_without_device():
    with pytest.raises(ValueError, match="未配置 payload.network_host"):
        create_payload_client("network", http_base="http://127.0.0.1:9")
    with pytest.raises(RuntimeError, match="占位未实现"):
        create_payload_client("network", http_base="http://127.0.0.1:9",
                              network_host="192.168.1.10", network_port=5000)


def test_stage3_manifest_records_drivers():
    from collector.main import build_manifest
    task = {"task_id": "T1", "scene_id": "corridor_lab", "points": [{"point_id": "P001"}],
            "rf": {"freq_hz": 5800000000}}
    manifest = build_manifest(run_id="RUN_S3", task=task,
                              config={"battery": {}, "rf": {"driver": "mock"},
                                      "payload": {"driver": "navis_http"}},
                              scene={"scene_id": "corridor_lab", "sha256": None},
                              resume_from=None)
    assert manifest["drivers"] == {"radio": "mock", "payload": "navis_http",
                                   "chassis": "navis_http"}


# -- 2026-12-11 冻结：SETTLE 分层判定 / CAPTURE 分级（方案 §3.2）--

def _layered_rows(t0=1_000_000, n=60, dx=0.0, dy=0.0, yaw=90.0, v=0.0,
                  w=0.0, cov=0.0004, status="OK", alt=0.0):
    """n 帧 50 Hz 窗口：alt>0 时 x 在 ±alt 间交替（RMS_2D=alt，均值=目标），
    否则全体平移 (dx, dy)（均值漂移 = hypot(dx, dy)，RMS_2D=0）。"""
    rows = []
    for i in range(n):
        off = alt if i % 2 == 0 else -alt
        rows.append(_pose(t0 + i * 20, x=10.0 + dx + off, y=7.5 + dy,
                          yaw=yaw, v=v, w=w, cov=cov, status=status))
    return rows


def test_settle_layered_thresholds_by_profile():
    from collector.state_machine import SETTLE_THRESHOLDS, _check_settle_window

    target = (10.0, 7.5, 90.0)
    # RMS 2.1 cm：off 档（2.0 cm）不通过，low 档（2.5 cm）通过。
    rows = _layered_rows(alt=0.021)
    ok, reason = _check_settle_window(rows, window_s=1.0,
                                      thresholds=SETTLE_THRESHOLDS["off"], target=target)
    assert ok is False and "快层 RMS" in reason
    ok, _ = _check_settle_window(rows, window_s=1.0,
                                 thresholds=SETTLE_THRESHOLDS["low"], target=target)
    assert ok is True
    # RMS 3.0 cm：low 档不通过，medium 档（4.0 cm）通过。
    rows = _layered_rows(alt=0.030)
    ok, _ = _check_settle_window(rows, window_s=1.0,
                                 thresholds=SETTLE_THRESHOLDS["low"], target=target)
    assert ok is False
    ok, _ = _check_settle_window(rows, window_s=1.0,
                                 thresholds=SETTLE_THRESHOLDS["medium"], target=target)
    assert ok is True
    # RMS 5.0 cm：全档不通过。
    rows = _layered_rows(alt=0.050)
    for profile in ("off", "low", "medium", "high"):
        ok, _ = _check_settle_window(rows, window_s=1.0,
                                     thresholds=SETTLE_THRESHOLDS[profile], target=target)
        assert ok is False


def test_settle_layered_slow_layer_drift_trace_vel():
    from collector.state_machine import SETTLE_THRESHOLDS, _check_settle_window

    target = (10.0, 7.5, 90.0)
    # 均值漂移 6 cm（RMS 为 0）：2026-12-11 组合整改后慢层门限 10 cm，通过。
    rows = _layered_rows(dx=0.06)
    ok, _ = _check_settle_window(rows, window_s=1.0,
                                 thresholds=SETTLE_THRESHOLDS["medium"], target=target)
    assert ok is True
    # 均值漂移 11 cm（RMS 为 0）：全档不通过。
    rows = _layered_rows(dx=0.11)
    ok, reason = _check_settle_window(rows, window_s=1.0,
                                      thresholds=SETTLE_THRESHOLDS["medium"], target=target)
    assert ok is False and "慢层均值漂移" in reason
    # 均值 trace 0.02：low 档（0.010）不通过，medium 档（0.025）通过。
    rows = _layered_rows(cov=0.02)
    ok, reason = _check_settle_window(rows, window_s=1.0,
                                      thresholds=SETTLE_THRESHOLDS["low"], target=target)
    assert ok is False and "协方差" in reason
    ok, _ = _check_settle_window(rows, window_s=1.0,
                                 thresholds=SETTLE_THRESHOLDS["medium"], target=target)
    assert ok is True
    # 均值 trace 0.03：medium 档也不通过。
    rows = _layered_rows(cov=0.03)
    ok, _ = _check_settle_window(rows, window_s=1.0,
                                 thresholds=SETTLE_THRESHOLDS["medium"], target=target)
    assert ok is False
    # 均值线速度 6 mm/s：不通过。
    rows = _layered_rows(v=0.006)
    ok, reason = _check_settle_window(rows, window_s=1.0,
                                      thresholds=SETTLE_THRESHOLDS["off"], target=target)
    assert ok is False and "线速度" in reason


def test_settle_layered_min_frames_and_yaw_std():
    from collector.state_machine import SETTLE_THRESHOLDS, _check_settle_window

    target = (10.0, 7.5, 90.0)
    # 仅 10 帧：样本不足（冻结要求 ≥20 帧）。
    rows = _layered_rows(n=10)
    ok, reason = _check_settle_window(rows, window_s=1.0,
                                      thresholds=SETTLE_THRESHOLDS["off"], target=target)
    assert ok is False and "样本不足" in reason
    # 航向在 90±2° 间交替（标准差 2.0° > 1.5°）：快层不通过。
    rows = [_pose(1_000_000 + i * 20, yaw=92.0 if i % 2 == 0 else 88.0)
            for i in range(60)]
    ok, reason = _check_settle_window(rows, window_s=1.0,
                                      thresholds=SETTLE_THRESHOLDS["off"], target=target)
    assert ok is False and "航向标准差" in reason


def test_settle_profile_resolution():
    from collector.state_machine import MeasurementStateMachine

    def _sm(config):
        sm = MeasurementStateMachine.__new__(MeasurementStateMachine)
        sm.config = config
        return sm

    assert _sm({"error_injection": {"enabled": True, "profile": "low"}})._settle_profile() == "low"
    assert _sm({"error_injection": {"enabled": True, "profile": "high"}})._settle_profile() == "high"
    # 未启用注入按 off 行（与 run_manifest 的 profile=off 同值）。
    assert _sm({"error_injection": {"enabled": False, "profile": "low"}})._settle_profile() == "off"
    assert _sm({})._settle_profile() == "off"
    assert _sm({"error_injection": {"enabled": True, "profile": "extreme"}})._settle_profile() == "off"


def test_capture_grading_ok_degraded_aborted():
    from collector.state_machine import _grade_capture

    target = (10.0, 7.5, 90.0)
    # RMS 1.0 cm → OK；2.0 cm → DEGRADED（仍计完成）；4.0 cm → ABORTED/DRIFT。
    assert _grade_capture(_layered_rows(alt=0.010), target)[0] == "OK"
    assert _grade_capture(_layered_rows(alt=0.020), target)[0] == "DEGRADED"
    flag, reason, rms = _grade_capture(_layered_rows(alt=0.040), target)
    assert (flag, reason) == ("ABORTED", "DRIFT") and rms == pytest.approx(0.04)
    # 均值漂移 6 cm → 不再 ABORTED（2026-12-11 CAPTURE 整改：漂移门限 5 cm → 10 cm，与 SETTLE 对齐）；
    # 均值漂移 11 cm → ABORTED/DRIFT；窗内一帧 LOST → ABORTED/LOC_LOST；
    # 均值线速度 6 mm/s → ABORTED/OVERSPEED。
    assert _grade_capture(_layered_rows(dx=0.06), target)[0] in ("OK", "DEGRADED")
    assert _grade_capture(_layered_rows(dx=0.11), target)[:2] == ("ABORTED", "DRIFT")
    rows = _layered_rows()
    rows[10] = _pose(1_000_000 + 10 * 20, status="LOST")
    assert _grade_capture(rows, target)[:2] == ("ABORTED", "LOC_LOST")
    assert _grade_capture(_layered_rows(v=0.006), target)[:2] == ("ABORTED", "OVERSPEED")
    # 空窗口 → ABORTED/DRIFT（无 odom 覆盖，无法验证稳定）。
    assert _grade_capture([], target)[:2] == ("ABORTED", "DRIFT")


# -- 2026-12-12 首单：采集追溯 + 断点续跑单一真相 --

def test_traceability_manifest_fields():
    from collector.main import build_manifest
    task = {"task_id": "T1", "scene_id": "corridor_lab",
            "points": [{"point_id": "P001", "x": 10.0, "y": 7.5, "yaw_deg": 90.0,
                        "mast_height_m": 2.2},
                       {"x": 12.0, "y": 7.5}],
            "rf": {}, "charge": {}}
    m = build_manifest(run_id="RUN_T", task=task, config={"battery": {}},
                       scene={"scene_id": "corridor_lab", "sha256": "abc"},
                       resume_from=None)
    assert m["planned_points"][0] == {"index": 0, "point_id": "P001", "x": 10.0,
                                      "y": 7.5, "yaw_deg": 90.0, "mast_height_m": 2.2}
    assert m["planned_points"][1]["point_id"] == "P002"
    code = m["traceability"]["code"]
    assert code["commit"] != "unknown" and isinstance(code["dirty"], bool)
    lc = m["traceability"]["link_config"]
    assert len(lc["sha256"]) == 64 and lc["params"]["rate_cap_mbps"] == 100
    assert "_note" not in lc["params"]
    assert m["traceability"]["truth_source"] == "measurements.jsonl"


def test_writer_idempotent_final_and_torn_tail(tmp_path):
    manifest = {"run_id": "RUN_T2", "task_id": "T1"}
    w = RunWriter(tmp_path, "RUN_T2", manifest)
    rec = {"point_id": "P001", "attempt": 0, "qc_flag": "DEGRADED",
           "synthetic": True, "source": "simulated_link_model"}
    assert w.append_measurement(rec) is True
    assert w.append_measurement(rec) is False  # 同点最终记录不重复
    assert w.measurement_count() == 1
    # 模拟强杀撕裂尾行：新 writer 打开时截断半行，已有最终结局仍在。
    with (tmp_path / "RUN_T2" / "measurements.jsonl").open("a") as fh:
        fh.write('{"point_id": "P002", "qc_fl')
    w2 = RunWriter(tmp_path, "RUN_T2", manifest)
    assert w2.append_measurement(rec) is False
    assert w2.append_measurement({"point_id": "P002", "attempt": 0,
                                  "qc_flag": "OK", "synthetic": True}) is True
    lines = (tmp_path / "RUN_T2" / "measurements.jsonl").read_text().splitlines()
    assert len(lines) == 2 and all(json.loads(x) for x in lines)


def test_reconstruct_resume_degraded_skip_old_format(tmp_path):
    """确定性覆盖：旧格式记录（无顶层 synthetic、checkpoint 无降级列表）
    也能重建已完成/降级/跳过；checkpoint 与日志不一致时以日志为准。"""
    from collector.traceability import reconstruct_resume
    run = tmp_path / "RUN_OLD"
    run.mkdir()
    recs = [
        {"point_id": "P001", "attempt": 0, "qc_flag": "OK"},
        {"point_id": "P002", "attempt": 1, "qc_flag": "DEGRADED"},
        {"point_id": "P003", "attempt": 2, "qc_flag": "SKIP",
         "skip_reason": "SETTLE_TIMEOUT"},
        {"point_id": "P002", "attempt": 2, "qc_flag": "OK"},  # 重复最终记录
    ]
    (run / "measurements.jsonl").write_text(
        "\n".join(json.dumps(r) for r in recs) + "\n")
    # 旧 checkpoint：无 degraded_point_ids，且 next 指针与日志不一致。
    (run / "checkpoint.json").write_text(json.dumps({
        "run_id": "RUN_OLD", "next_point_index": 1,
        "completed_point_ids": ["P001"], "skipped_point_ids": []}))
    st = reconstruct_resume(run, ["P001", "P002", "P003", "P004"])
    assert st["completed_point_ids"] == ["P001", "P002"]
    assert st["degraded_point_ids"] == ["P002"]
    assert st["skipped_point_ids"] == ["P003"]
    assert st["skip_reasons"] == {"P003": "SETTLE_TIMEOUT"}
    assert st["next_point_index"] == 3
    assert st["final_outcomes"]["P002"] == "DEGRADED"  # 首条最终记录为准


def test_writer_preserves_manifest_traceability_on_resume(tmp_path):
    m1 = {"run_id": "RUN_T3", "task_id": "T1",
          "traceability": {"code": {"commit": "abc123"}},
          "planned_points": [{"point_id": "P001"}],
          "created_at_utc": "2026-12-12T00:00:00.000Z"}
    RunWriter(tmp_path, "RUN_T3", m1)
    m2 = dict(m1, traceability={"code": {"commit": "different"}},
              created_at_utc="2026-12-12T01:00:00.000Z")
    w = RunWriter(tmp_path, "RUN_T3", m2)
    assert w.manifest["traceability"]["code"]["commit"] == "abc123"
    assert w.manifest["created_at_utc"] == "2026-12-12T00:00:00.000Z"


# -- 2026-12-12 下一单：断点续跑全程统计（events.jsonl）--

def test_statistics_events_dedup_replay_and_hand_calc(tmp_path):
    """中断前/后各有重试与不同停稳样本；重放同事件不重计；
    全程 P95 按既有定义对合并样本一次计算（手算对照）。"""
    manifest = {"run_id": "RUN_STATS", "task_id": "T1"}
    w = RunWriter(tmp_path, "RUN_STATS", manifest)
    # 中断前一段：1 笔重试、停稳样本 1.0 / 2.0 墙钟秒。
    r1 = w.append_event({"event_type": "retry", "point_id": "P001",
                         "attempt": 0, "reason": "DRIFT", "will_retry": True,
                         "counts_toward": "retries_total"})
    w.append_event({"event_type": "settle_sample", "point_id": "P001",
                    "attempt": 1, "outcome": "passed",
                    "duration_wall_s": 1.0, "duration_unit": "wall_second"})
    w.append_event({"event_type": "settle_sample", "point_id": "P002",
                    "attempt": 0, "outcome": "passed",
                    "duration_wall_s": 2.0, "duration_unit": "wall_second"})
    # 模拟进程中断后恢复：新 writer 载入已有事件，序号续增。
    w2 = RunWriter(tmp_path, "RUN_STATS", manifest)
    assert w2.statistics_summary()["retries_total"] == 1
    assert w2.statistics_summary()["settle_sample_count"] == 2
    # 中断后一段：再 1 笔重试、停稳样本 4.0 / 8.0。
    w2.append_event({"event_type": "retry", "point_id": "P003",
                     "attempt": 0, "reason": "SETTLE_TIMEOUT",
                     "will_retry": True, "counts_toward": "retries_total"})
    w2.append_event({"event_type": "settle_sample", "point_id": "P003",
                     "attempt": 1, "outcome": "passed",
                     "duration_wall_s": 4.0, "duration_unit": "wall_second"})
    w2.append_event({"event_type": "settle_sample", "point_id": "P004",
                     "attempt": 0, "outcome": "passed",
                     "duration_wall_s": 8.0, "duration_unit": "wall_second"})
    # 同事件重放（同 event_id 原样再 append）不重计、不重复落盘。
    assert w2.append_event(dict(r1)) is None
    # 再次恢复（重复恢复）统计不变。
    w3 = RunWriter(tmp_path, "RUN_STATS", manifest)
    stats = w3.statistics_summary()
    # 手算：重试 2 笔；样本 [1,2,4,8] 升序，ceil(0.95*4)-1=3 → 8.0。
    assert stats["retries_total"] == 2
    assert stats["settle_sample_count"] == 4
    assert stats["settle_times_wall_s"] == [1.0, 2.0, 4.0, 8.0]
    assert stats["settle_p95_s"] == 8.0
    assert stats["settle_p95_unit"] == "wall_second"
    assert stats["statistics_complete"] is True
    # 事件标识稳定且唯一（含 3 次 session_started）。
    ids = [e["event_id"] for e in w3.events]
    assert len(ids) == len(set(ids))


def test_statistics_legacy_run_marked_incomplete(tmp_path):
    """旧 run 无事件日志：标统计不完整、保留可用部分，不补猜；
    标记随会话事件持久化，后续恢复仍不误报完整。"""
    from collector.traceability import reconstruct_resume
    run = tmp_path / "RUN_LEGACY"
    run.mkdir()
    (run / "measurements.jsonl").write_text(json.dumps(
        {"point_id": "P001", "attempt": 1, "qc_flag": "OK"}) + "\n")
    (run / "run_manifest.json").write_text(json.dumps(
        {"run_id": "RUN_LEGACY", "task_id": "T1"}))
    st = reconstruct_resume(run, ["P001", "P002"])
    assert st["statistics"]["statistics_complete"] is False
    assert "legacy_run_without_event_log" in \
        st["statistics"]["statistics_incomplete_reasons"]
    assert st["statistics"]["retries_total"] == 0  # 可用部分，不补猜
    # 以新代码恢复旧 run 后再恢复一次：不完整标记不丢失。
    manifest = {"run_id": "RUN_LEGACY", "task_id": "T1"}
    w = RunWriter(tmp_path, "RUN_LEGACY", manifest)
    assert w.statistics_summary()["statistics_complete"] is False
    w.append_event({"event_type": "retry", "point_id": "P002", "attempt": 0,
                    "reason": "DRIFT", "will_retry": True,
                    "counts_toward": "retries_total"})
    w2 = RunWriter(tmp_path, "RUN_LEGACY", manifest)
    stats = w2.statistics_summary()
    assert stats["retries_total"] == 1  # 续跑段可用部分保留
    assert stats["statistics_complete"] is False
    assert "legacy_run_without_event_log" in \
        stats["statistics_incomplete_reasons"]


def test_statistics_torn_tail_and_seq_gap_incomplete(tmp_path):
    """撕裂尾行截断并标不完整；seq 缺口标不完整，已确认部分保留。"""
    from collector.traceability import summarize_statistics
    manifest = {"run_id": "RUN_TORN", "task_id": "T1"}
    w = RunWriter(tmp_path, "RUN_TORN", manifest)
    w.append_event({"event_type": "retry", "point_id": "P001", "attempt": 0,
                    "reason": "DRIFT", "will_retry": True,
                    "counts_toward": "retries_total"})
    with (tmp_path / "RUN_TORN" / "events.jsonl").open("a") as fh:
        fh.write('{"event_type": "retry", "point_id": "P002", "attem')
    w2 = RunWriter(tmp_path, "RUN_TORN", manifest)
    stats = w2.statistics_summary()
    assert stats["retries_total"] == 1
    assert stats["statistics_complete"] is False
    assert "event_log_torn_tail_truncated" in \
        stats["statistics_incomplete_reasons"]
    # seq 缺口（断档）：纯函数口径同样标不完整。
    gap = summarize_statistics([
        {"event_id": "R:evt-000000", "seq": 0,
         "event_type": "session_started"},
        {"event_id": "R:evt-000002", "seq": 2, "event_type": "retry",
         "point_id": "P001", "attempt": 0}])
    assert gap["retries_total"] == 1
    assert gap["statistics_complete"] is False
    assert "event_seq_gap" in gap["statistics_incomplete_reasons"]


def test_reopen_preserves_complete_json_without_newline(tmp_path):
    writer = RunWriter(tmp_path, "R", {})
    writer.append_measurement({"point_id": "P1", "qc_flag": "OK"})
    for path in (writer.events_path, writer.measurements_path):
        path.write_bytes(path.read_bytes().rstrip(b"\r\n"))
    resumed = RunWriter(tmp_path, "R", {})
    assert resumed.append_measurement({"point_id": "P2", "qc_flag": "OK"})
    for path in (resumed.events_path, resumed.measurements_path):
        assert len([json.loads(row) for row in path.read_bytes().splitlines()]) == 2
    assert [evt["seq"] for evt in resumed.events] == [0, 1]


def test_reopen_never_discards_interrupted_log_with_valid_suffix(tmp_path):
    import pytest
    for corrupted, torn in [("events.jsonl", "measurements.jsonl"),
                            ("measurements.jsonl", "events.jsonl")]:
        run = tmp_path / corrupted
        run.mkdir()
        (run / corrupted).write_bytes(b'{}\n{"torn":\n{"after":1}\n')
        (run / torn).write_bytes(b'{}\n{"tail":')
        before = {p.name: p.read_bytes() for p in run.iterdir()}
        with pytest.raises(ValueError, match=corrupted):
            RunWriter(tmp_path, corrupted, {})
        assert {p.name: p.read_bytes() for p in run.iterdir()} == before
