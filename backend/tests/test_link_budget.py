"""第 8 步：参数注册表 / 链路预算分解 / 快照 / 漂移 / 导出兼容测试。

口径：link_config.json 唯一生效源，注册表只登记元数据；旧字段不变；
冻结三数 76.46/56.29/71.29 dB；56.29 为中且触发演示质量门限恢复，
不表示真实中断；100 Mbps 仅模型封顶。
"""
from __future__ import annotations

import csv
import io
import json
import sqlite3
import sys
from dataclasses import asdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from backend.engine.auto_mast import AutoMastConfig
from backend.engine.link_model import compute_link, load_link_config
from backend.engine.link_params import (backend_parameter_snapshot,
                                        build_parameter_snapshot,
                                        detect_parameter_drift,
                                        load_registry,
                                        read_collector_rf_defaults)
from backend.run_history import RunHistory, samples_csv

FROZEN = [(2.46, "LoS", 0, 76.46, "优"), (4.46, "NLoS", 1, 56.29, "中"),
          (4.46, "LoS", 0, 71.29, "优")]


def test_registry_covers_all_params_metadata_only():
    cfg = load_link_config()
    registry = load_registry()
    entries = registry["parameters"]
    by_key = {e["key"]: e for e in entries}
    config_keys = {k for k in cfg if not k.startswith("_")}
    assert len(config_keys) == 17
    assert config_keys <= set(by_key), config_keys - set(by_key)
    for entry in entries:
        assert entry["unit"] and entry["name_zh"] and entry["scope"]
        assert entry["source_category"] in registry["source_categories"]
        assert entry["verification_status"] in registry["verification_statuses"]
        assert entry["default_description"] and entry["effective_source"]
        # 注册表只管理元数据，不复制生效数值（防双份维护漂移）。
        assert "value" not in entry and "default_value" not in entry
    categories = {e["category"] for e in entries}
    assert {"link_model", "display_grade", "code_constant",
            "collector_metadata", "auto_recovery_policy"} <= categories
    # 现状除公式常数外全标模型假设·未核实。
    for entry in entries:
        if entry["key"] in ("fspl_constant_32_44", "thermal_noise_density_dbm_hz"):
            assert entry["source_category"] == "厂家资料/对照值"
        else:
            assert entry["source_category"] == "模型假设", entry
            assert entry["verification_status"] == "未核实", entry
    # 三类分离：采集 rf 与自动恢复不驱动链路模型。
    assert all(not e["drives_link_model"] for e in entries
               if e["category"] in ("collector_metadata", "auto_recovery_policy"))
    assert "采集射频发射增益" in by_key["rf.tx_gain_db"]["name_zh"]
    assert "发射天线增益" in by_key["tx_gain_dbi"]["name_zh"]
    # 快照合并后的数值与唯一生效源逐项一致（默认值一致性由此保证）。
    snap = backend_parameter_snapshot(asdict(AutoMastConfig()))
    for key in config_keys:
        assert snap["parameters"][key]["value"] == cfg[key]
        assert snap["parameters"][key]["source_label"] == "模型假设·未核实"


def test_frozen_three_budget_decomposition():
    outs = []
    for distance, los, walls, snr, grade in FROZEN:
        out = compute_link(distance, 0.0, 0.0, los, wall_count=walls)
        assert out["snr_db"] == snr and out["link_grade"] == grade, out
        assert out["rate_mbps"] == 100 and out["rate_capped"] is True
        assert out["noise_dbm"] == -95.99
        outs.append(out)
    assert [o["path_loss_fs_db"] for o in outs] == [55.53, 60.7, 60.7]
    assert [o["nlos_loss_db"] for o in outs] == [0.0, 15, 0.0]
    assert [o["rx_power_dbm"] for o in outs] == [-19.53, -39.7, -24.7]
    assert [round(o["theoretical_capacity_mbps"], 1) for o in outs] == [508.0, 374.0, 473.7]
    assert outs[1]["link_margin_grade_db"] == -3.71  # 中，低于优下限
    assert round(outs[2]["snr_db"] - outs[1]["snr_db"], 2) == 15.00


def test_budget_closure_identity_multiwall_and_misalign():
    cases = [(10.0, 0.0, 0.0, "LoS", 0), (10.0, 10.0, 5.0, "NLoS", 1),
             (30.0, 10.0, 10.0, "NLoS", 2), (30.0, 0.0, 0.0, "NLoS", 3),
             (30.0, 30.0, 30.0, "NLoS", 4), (4.46, 0.0, 0.0, "NLoS", 1)]
    for distance, a, b, los, walls in cases:
        out = compute_link(distance, a, b, los, wall_count=walls)
        total = (out["path_loss_fs_db"] + out["align_loss_a_db"]
                 + out["align_loss_b_db"] + out["nlos_loss_db"])
        assert abs(total - out["path_loss_db"]) <= 0.02, out
        assert abs(out["align_loss_a_db"] + out["align_loss_b_db"]
                   - out["align_loss_total_db"]) <= 0.02, out
        # Pr = Pt+Gt+Gr-PL，SNR = Pr-N（舍入容差内闭合）
        assert abs(out["tx_power_dbm"] + out["tx_gain_dbi"] + out["rx_gain_dbi"]
                   - out["path_loss_db"] - out["rx_power_dbm"]) <= 0.02, out
        assert abs(out["rx_power_dbm"] - out["noise_dbm"] - out["snr_db"]) <= 0.02, out
    # 多重遮挡：1/2/3/4 堵 = 15/23/30/30
    nlos = [compute_link(30.0, 0.0, 0.0, "NLoS", wall_count=w)["nlos_loss_db"]
            for w in (1, 2, 3, 4)]
    assert nlos == [15, 23, 30, 30], nlos


def test_gain_not_double_counted():
    cfg = dict(load_link_config())
    base = compute_link(10.0, 0.0, 0.0, "LoS", cfg)
    tx_up = compute_link(10.0, 0.0, 0.0, "LoS", {**cfg, "tx_gain_dbi": cfg["tx_gain_dbi"] + 3})
    rx_up = compute_link(10.0, 0.0, 0.0, "LoS", {**cfg, "rx_gain_dbi": cfg["rx_gain_dbi"] + 3})
    assert round(tx_up["snr_db"] - base["snr_db"], 2) == 3.0
    assert round(rx_up["snr_db"] - base["snr_db"], 2) == 3.0
    assert tx_up["rx_gain_dbi"] == base["rx_gain_dbi"]
    assert rx_up["tx_gain_dbi"] == base["tx_gain_dbi"]


def test_rate_cap_and_grade_boundaries():
    capped = compute_link(4.46, 0.0, 0.0, "NLoS", wall_count=1)
    assert capped["rate_capped"] is True and capped["rate_cap_mbps"] == 100
    uncapped = compute_link(60.0, 30.0, 30.0, "NLoS", wall_count=4)
    assert uncapped["rate_capped"] is False
    assert uncapped["rate_mbps"] == uncapped["theoretical_capacity_mbps"] < 100
    at_60 = compute_link(16.3628, 0.0, 0.0, "LoS")
    at_40 = compute_link(29.0976, 0.0, 0.0, "NLoS", wall_count=1)
    assert (at_60["snr_db"], at_60["link_grade"], at_60["link_margin_grade_db"]) == (60.0, "优", 0.0)
    assert (at_40["snr_db"], at_40["link_grade"]) == (40.0, "中")
    # 等级与自动恢复门限分离：56.29 中、低于触发门限 60、目标裕量 -13.71
    auto = AutoMastConfig()
    assert (auto.target_snr_db, auto.trigger_snr_db, auto.recovery_snr_db) == (70.0, 60.0, 65.0)
    assert (auto.trigger_hold_s, auto.recovery_hold_s) == (1.0, 1.0)
    assert capped["snr_db"] < auto.trigger_snr_db
    assert round(capped["snr_db"] - auto.target_snr_db, 2) == -13.71


def test_parameter_drift_detection():
    cfg = {k: v for k, v in load_link_config().items() if not k.startswith("_")}
    rf = read_collector_rf_defaults()
    assert rf["freq_hz"] == 5800000000 and rf["tx_gain_db"] == 20
    drift = detect_parameter_drift(cfg, rf, asdict(AutoMastConfig()))
    codes = {(d["code"], d["key"], d["severity"]) for d in drift}
    assert ("same_name_gain_disambiguation", "rf.tx_gain_db", "warning") in codes
    assert ("same_name_gain_disambiguation", "rf.rx_gain_db", "info") in codes
    # 频率/带宽漂移、别名不一致、未登记键均标记
    bad_rf = {**rf, "freq_hz": 2400000000, "bandwidth_hz": 10000000, "mystery": 1}
    bad_cfg = {**cfg, "nlos_extra_loss_db": 99, "unknown_param": 1}
    drift2 = detect_parameter_drift(bad_cfg, bad_rf, {"unknown_auto": 1})
    codes2 = {d["code"] for d in drift2}
    assert {"collector_rf_value_drift", "alias_value_mismatch",
            "unregistered_link_param", "unregistered_collector_rf",
            "unregistered_auto_mast_param"} <= codes2


def test_snapshot_stale_and_manifest_unified():
    cfg = load_link_config()
    stale = build_parameter_snapshot(config=cfg, config_sha256="loaded",
                                     file_sha256="new-file", loaded_sha256="loaded",
                                     collector_rf=read_collector_rf_defaults(),
                                     auto_mast_config=asdict(AutoMastConfig()))
    assert stale["params_stale"] is True and stale["params_stale_known"] is True
    assert stale["sha256"] == "loaded" and stale["params"]["rate_cap_mbps"] == 100
    unknown = build_parameter_snapshot(config=cfg, config_sha256="file",
                                       file_sha256="file", loaded_sha256=None)
    assert unknown["params_stale"] is None and unknown["params_stale_known"] is False
    # manifest 与后端快照同 schema（旧字段兼容 + 来源/核实状态）
    from collector.main import build_manifest
    manifest = build_manifest(
        run_id="RUN_T8", task={"task_id": "T8", "scene_id": "corridor_lab",
                               "points": [], "rf": read_collector_rf_defaults(),
                               "charge": {}},
        config={"battery": {}}, scene={"scene_id": "corridor_lab", "sha256": "x"},
        resume_from=None)
    lc = manifest["traceability"]["link_config"]
    for key in ("path", "sha256", "params", "registry_sha256", "parameters",
                "collector_rf", "auto_recovery", "parameter_drift", "params_stale"):
        assert key in lc, key
    assert lc["parameters"]["frequency_ghz"]["source_label"] == "模型假设·未核实"
    assert lc["collector_rf"]["parameters"]["rf.tx_gain_db"]["drives_link_model"] is False


def _sample(**extra):
    base = {"timestamp": "2026-12-12T00:00:00Z", "elapsed_sim_s": 1.0,
            "point_index": 1, "distance_3d_m": 4.46, "is_aligned": True,
            "los_status": "NLoS", "blocked_walls": 1, "path_loss_db": 75.7,
            "snr_db": 56.29, "rate_mbps": 100, "shannon_uncapped_mbps": 374.01,
            "angle_error_deg": {"ugv_01": 0.0, "ugv_02": 0.0}}
    for tid in ("ugv_01", "ugv_02"):
        base[tid] = {"pose": {axis: 0.0 for axis in
                              ("x", "y", "z", "roll", "pitch", "yaw")},
                     "lift_height": 0.8, "gimbal_yaw": 0.0,
                     "gimbal_pitch": 0.0, "speed_mps": 0.0}
    base.update(extra)
    return base


def test_export_csv_append_only_and_history_compat(tmp_path=None):
    budget = compute_link(4.46, 0.0, 0.0, "NLoS", wall_count=1)
    new_sample = _sample(**{k: budget[k] for k in (
        "path_loss_fs_db", "align_loss_a_db", "align_loss_b_db",
        "align_loss_total_db", "nlos_loss_db", "tx_power_dbm", "tx_gain_dbi",
        "rx_gain_dbi", "rx_power_dbm", "noise_dbm",
        "theoretical_capacity_mbps", "rate_cap_mbps", "rate_capped",
        "link_grade", "grade_snr_good_db", "grade_snr_fair_db",
        "link_margin_grade_db", "parameter_source_label")})
    rows = list(csv.DictReader(io.StringIO(samples_csv([_sample(), new_sample]))))
    header = list(rows[0].keys())
    # 旧列在前且顺序不变，新分解列追加在全部旧列之后
    assert header[:11] == ["timestamp", "elapsed_sim_s", "point_index",
                           "distance_3d_m", "is_aligned", "los_status",
                           "blocked_walls", "path_loss_db", "snr_db",
                           "rate_mbps", "shannon_uncapped_mbps"]
    assert header[-18:] == ["path_loss_fs_db", "align_loss_a_db", "align_loss_b_db",
                            "align_loss_total_db", "nlos_loss_db", "tx_power_dbm",
                            "tx_gain_dbi", "rx_gain_dbi", "rx_power_dbm", "noise_dbm",
                            "theoretical_capacity_mbps", "rate_cap_mbps", "rate_capped",
                            "link_grade", "grade_snr_good_db", "grade_snr_fair_db",
                            "link_margin_grade_db", "parameter_source_label"]
    assert rows[0]["path_loss_fs_db"] == ""  # 旧样本兼容：分解列为空
    assert rows[1]["nlos_loss_db"] == "15" and rows[1]["rate_capped"] == "True"
    assert rows[1]["snr_db"] == "56.29" and rows[1]["link_grade"] == "中"

    # run 历史：新 run 带统一快照；旧库（无快照列）迁移后旧记录可读为 None
    history = RunHistory(":memory:")
    try:
        run_id = history.start("vts_web", "dual_ugv_collect", "corridor_lab",
                               ["ugv_01", "ugv_02"])
        detail = history.detail(run_id)
        snap = detail["parameter_snapshot"]
        assert snap["params"]["rate_cap_mbps"] == 100
        assert snap["parameters"]["tx_gain_dbi"]["source_label"] == "模型假设·未核实"
        assert snap["params_stale"] is False and len(snap["registry_sha256"]) == 64
        assert "parameter_snapshot" not in history.list({})["items"][0]
    finally:
        history.close()
    if tmp_path is not None:
        db_path = Path(tmp_path) / "old.sqlite3"
        conn = sqlite3.connect(db_path)
        conn.executescript("""
            CREATE TABLE runs (run_id TEXT PRIMARY KEY, source TEXT NOT NULL,
              external_task_id TEXT, task_type TEXT NOT NULL, scene TEXT NOT NULL,
              nodes TEXT NOT NULL, status TEXT NOT NULL, started_at TEXT NOT NULL,
              ended_at TEXT, summary TEXT NOT NULL DEFAULT '{}');
            INSERT INTO runs VALUES ('old1','vts_web',NULL,'dual_ugv_collect',
              'corridor_lab','["ugv_01"]','COMPLETED','2026-12-11T00:00:00Z',
              '2026-12-11T00:01:00Z','{}');
        """)
        conn.commit(); conn.close()
        reopened = RunHistory(db_path)
        try:
            old = reopened.detail("old1")
            assert old["parameter_snapshot"] is None and old["status"] == "COMPLETED"
        finally:
            reopened.close()


if __name__ == "__main__":
    import tempfile
    tests = [test_registry_covers_all_params_metadata_only,
             test_frozen_three_budget_decomposition,
             test_budget_closure_identity_multiwall_and_misalign,
             test_gain_not_double_counted,
             test_rate_cap_and_grade_boundaries,
             test_parameter_drift_detection,
             test_snapshot_stale_and_manifest_unified]
    for fn in tests:
        fn()
        print(f"[PASS] {fn.__name__}")
    with tempfile.TemporaryDirectory() as tmp:
        test_export_csv_append_only_and_history_compat(Path(tmp))
    print("[PASS] test_export_csv_append_only_and_history_compat")
    print("All 8 link budget test cases passed.")
