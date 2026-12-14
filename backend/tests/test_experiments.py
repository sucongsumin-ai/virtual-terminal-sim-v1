"""第 3 步自动实验模板：四类构建、逐条件复用采集、续跑去重、导出。"""

import json

import pytest

from backend.engine.experiments import (BuildRequest, ExperimentRequest,
                                        build_experiment)
from backend.engine.simulator import SimulationEngine
from backend.run_history import RunHistory


def make_engine(tmp_path, scene):
    engine = SimulationEngine()
    engine.history = RunHistory(tmp_path / "runs.sqlite3")
    engine.experiment_dir = tmp_path / "experiments"
    engine.switch_scene(scene)
    return engine


def drive(engine, max_steps=30000):
    for _ in range(max_steps):
        engine.step(0.05)
        if not engine.experiment.active:
            break
    return engine.experiment


def test_build_four_templates_unique_conditions():
    for template in ("distance", "height", "occlusion", "mobile"):
        req = build_experiment(BuildRequest(template=template))
        ids = [c.condition_id for c in req.conditions]
        assert len(ids) == len(set(ids)) >= 2
    mobile = build_experiment(BuildRequest(template="mobile"))
    assert [c.strategy for c in mobile.conditions] == ["monitor_only", "auto_mast"]
    with pytest.raises(Exception):
        ExperimentRequest(template="height", scene_id="occlusion_compare",
                          conditions=[mobile.conditions[0], mobile.conditions[0]])


def test_height_experiment_runs_and_exports(tmp_path):
    engine = make_engine(tmp_path, "occlusion_compare")
    req = build_experiment(BuildRequest(template="height", values=[0.8, 2.2],
                                        dwell_s=1.0))
    engine.start_experiment(req)
    exp = drive(engine)
    assert exp.phase == "COMPLETED"
    rows = exp.summary()["conditions"]
    assert [r["status"] for r in rows] == ["COMPLETED", "COMPLETED"]
    assert abs(rows[0]["avg_snr_db"] - 56.29) < 0.05
    assert abs(rows[1]["avg_snr_db"] - 70.94) < 0.05
    assert rows[0]["los_ratio"] == 0.0 and rows[1]["los_ratio"] == 1.0
    csv_text = exp.export_csv()
    assert "mast-0p8m" in csv_text and "avg_snr_db" in csv_text.splitlines()[0]
    data = exp.export_json()
    assert all(len(r["samples"]) == r["sample_count"] == 5
               for r in data["conditions"])
    # 落盘真相：config / checkpoint / events 齐全
    assert (exp.dir / "config.json").exists()
    ckpt = json.loads((exp.dir / "checkpoint.json").read_text())
    assert ckpt["completed_condition_ids"] == ["mast-0p8m", "mast-2p2m"]
    assert all(r["parameter_snapshot"] for r in ckpt["results"].values())
    events = [json.loads(line) for line in
              (exp.dir / "events.jsonl").read_text().splitlines()]
    assert [e["event"] for e in events].count("condition_completed") == 2


def test_resume_skips_completed_and_reruns_interrupted(tmp_path):
    engine = make_engine(tmp_path, "occlusion_compare")
    req = build_experiment(BuildRequest(template="height",
                                        values=[0.8, 1.6, 2.2], dwell_s=1.0))
    engine.start_experiment(req)
    exp_id = engine.experiment.experiment_id
    # 跑到第 1 条件完成、第 2 条件进行中后模拟进程被 kill：
    # 不做任何收尾，直接用新引擎 + 同一落盘目录续跑。
    for _ in range(20000):
        engine.step(0.05)
        if len(engine.experiment.results) == 1 and engine.collection \
                and engine.collection.active:
            break
    assert len(engine.experiment.results) == 1
    first_run = engine.experiment.results["mast-0p8m"]["run_id"]
    interrupted_run = engine.collection.run_id
    engine.history.close()

    engine2 = SimulationEngine()
    engine2.history = RunHistory(tmp_path / "runs.sqlite3")
    engine2.experiment_dir = tmp_path / "experiments"
    engine2.switch_scene("occlusion_compare")
    snap = engine2.resume_experiment(exp_id)
    assert snap["resumed"] is True and snap["completed"] == 1
    exp = drive(engine2)
    assert exp.phase == "COMPLETED"
    rows = exp.summary()["conditions"]
    assert len(rows) == 3
    assert rows[0]["run_id"] == first_run  # 已完成不重跑
    assert rows[1]["run_id"] != interrupted_run  # 中断条件新 run
    # RunHistory 重开时把未完成 run 标 FAILED（后端重启中断），不冒充完成
    assert engine2.history.detail(interrupted_run)["status"] == "FAILED"
    # 每条件唯一最终结果、统计不重计：样本数各 5、completed 事件各 1
    assert all(r["sample_count"] == 5 for r in rows)
    events = [json.loads(line) for line in
              (exp.dir / "events.jsonl").read_text().splitlines()]
    completed = [e["condition_id"] for e in events
                 if e["event"] == "condition_completed"]
    assert sorted(completed) == ["mast-0p8m", "mast-1p6m", "mast-2p2m"]
    assert exp.resume_audit["consistent"] is True


def test_mobile_strategy_compare(tmp_path):
    engine = make_engine(tmp_path, "occlusion_compare")
    req = build_experiment(BuildRequest(template="mobile", dwell_s=1.0))
    engine.start_experiment(req)
    exp = drive(engine)
    assert exp.phase == "COMPLETED"
    compare = exp.summary()["strategy_compare"]
    monitor, auto = compare["monitor_only"], compare["auto_mast"]
    assert monitor["sample_count"] > 20 and auto["sample_count"] > 20
    assert monitor["low_quality_s"] > 0
    assert auto["stopped_s"] > 0 and monitor["stopped_s"] == 0
    assert compare["extra_task_time_s"] > 0
    assert compare["shadow_bins_mean_delta_db"] > 3  # 阴影段同位置改善（含边缘 bin 稀释）


def test_get_export_readonly_live_and_historical(tmp_path, monkeypatch):
    from backend import main
    from fastapi.testclient import TestClient

    engine = make_engine(tmp_path, "occlusion_compare")
    monkeypatch.setattr(main, "engine", engine)
    req = build_experiment(BuildRequest(template="height", values=[0.8], dwell_s=1.0))
    engine.start_experiment(req)
    exp = drive(engine)
    client = TestClient(main.app)  # 不执行真实启动流程，使用临时库。
    url = f"/api/v1/experiments/{exp.experiment_id}/export"
    try:
        before = json.dumps(exp.summary(), sort_keys=True)
        data = client.get(url).json()
        assert data["conditions"][0]["parameter_snapshot"]["sha256"]
        assert data["conditions"][0]["samples"]
        assert json.dumps(exp.summary(), sort_keys=True) == before
        engine.experiment = None
        captured = {p: p.read_bytes() for p in exp.dir.iterdir() if p.is_file()}
        assert client.get(url).json() == data
        assert client.get(url + "?format=csv").status_code == 200
        assert {p: p.read_bytes() for p in exp.dir.iterdir() if p.is_file()} == captured
    finally:
        client.close()
        engine.history.close()
