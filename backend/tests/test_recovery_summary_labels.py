"""恢复结果卡文案口径回归：第 5 步选点误标修正。

原地升杆保留「同位置升杆前后」；选点移动恢复标「触发→选点复测」
+实际移动距离+复测杆高，改善含选点移动；无解明确未移动/保持停车。
数值取 episode 实际运行值（用例用非常规数证明未写死 7.58 m 等）。
前端纯函数经 node 直接导入断言；无 node 环境跳过（前端构建本身需 node）。
"""
from __future__ import annotations

import json
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
MODULE = ROOT / "frontend/src/components/recoverySummary.js"

CASES = {
    "raise": {
        "outcome": "recovered_after_raise", "mast_raise_count": 1,
        "mast_before_m": 0.8, "mast_after_m": 2.2,
        "position_selection": None,
    },
    "position": {
        "outcome": "recovered_after_position_selection",
        "mast_raise_count": 1, "mast_before_m": 0.8, "mast_after_m": 1.35,
        "position_selection": {
            "status": "recovered", "actual_move_distance_m": 3.21,
            "retest_snr_db": 66.6, "retest_mast_m": 1.35,
            "move_started_sim_time_s": 40.0,
        },
    },
    "no_solution": {
        "outcome": "failed_hold", "mast_raise_count": 1,
        "mast_before_m": 0.8, "mast_after_m": 2.2,
        "failure_reason": "选点无可达恢复点",
        "position_selection": {
            "status": "no_solution", "selected": None,
            "actual_move_distance_m": None, "move_started_sim_time_s": None,
        },
    },
    "moved_failed": {
        "outcome": "failed_hold", "mast_raise_count": 1,
        "mast_before_m": 0.8, "mast_after_m": 2.2,
        "position_selection": {
            "status": "failed", "actual_move_distance_m": 4.56,
            "retest_snr_db": 60.1, "retest_mast_m": 2.2,
            "move_started_sim_time_s": 40.0,
        },
    },
    "without_raise": {
        "outcome": "recovered_without_raise", "mast_raise_count": 0,
        "mast_before_m": 0.8, "mast_after_m": 0.8,
        "position_selection": None,
    },
}


def labels_by_case():
    node = shutil.which("node")
    if not node:
        pytest.skip("无 node，跳过前端纯函数文案断言")
    script = (
        f"import {{ recoverySummaryLabels }} from {json.dumps(MODULE.as_uri())};"
        f"const cases = {json.dumps(CASES)};"
        "const out = {};"
        "for (const [k, ep] of Object.entries(cases)) "
        "out[k] = recoverySummaryLabels(ep);"
        "console.log(JSON.stringify(out));"
    )
    proc = subprocess.run([node, "--input-type=module", "-e", script],
                          capture_output=True, text=True, timeout=30)
    assert proc.returncode == 0, proc.stderr
    return json.loads(proc.stdout)


def test_raise_keeps_same_position_label():
    lab = labels_by_case()["raise"]
    assert lab["kind"] == "raise_recovered"
    assert lab["snrLabel"] == "同位置升杆前后 SNR"
    assert "停车同位置升杆前后" in lab["note"]
    assert "选点" not in lab["note"]


def test_position_recovery_labels_move_not_raise():
    lab = labels_by_case()["position"]
    assert lab["kind"] == "position_recovered"
    assert lab["snrLabel"] == "触发→选点复测 SNR"
    assert "同位置升杆前后" not in lab["snrLabel"]
    assert "含选点移动" in lab["improvementLabel"]
    # 距离/杆高读实际运行值，非写死归档数。
    assert "实际移动 3.21 m" in lab["note"]
    assert "复测杆高 1.35 m" in lab["note"]
    assert "非同位置升杆" in lab["note"]
    assert "续行后当前实时 SNR" in lab["note"]


def test_no_solution_never_claims_moved():
    lab = labels_by_case()["no_solution"]
    assert lab["kind"] == "no_solution"
    assert "未移动" in lab["title"] or "保持停车" in lab["title"]
    assert "未移动" in lab["snrLabel"]
    assert "实际移动" not in lab["note"]
    assert "未移动、保持停车" in lab["note"]


def test_moved_but_failed_and_without_raise():
    labs = labels_by_case()
    moved = labs["moved_failed"]
    assert moved["kind"] == "position_moved_failed"
    assert "同位置升杆前后" not in moved["snrLabel"]
    assert "4.56 m" in moved["note"] and "保持停车" in moved["note"]
    plain = labs["without_raise"]
    assert plain["kind"] == "recheck_recovered"
    assert "未升杆" in plain["snrLabel"]
    assert "同位置升杆前后" not in plain["snrLabel"]
