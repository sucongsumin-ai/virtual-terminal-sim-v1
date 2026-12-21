"""第 7 步历史回放与批量实验验收测试。

回放：高墙选点全过程帧/决策事件按仿真时间同步、与原日志一致；
旧记录缺数据明示不伪造。批量：四模板真实跑、强制中断续跑无重漏、
失败隔离、同配置同种子两次独立运行逐样本对比。
口径：仅虚拟终端；100 Mbps 仅模型封顶；门限为演示质量门限。
"""

import json
import sqlite3

from backend.batch_experiments import (BatchInterrupted, BatchRunner,
                                       compare_batches, default_config)
from backend.engine.simulator import SimulationEngine
from backend.models import TaskRequest, TaskType, WaypointInput
from backend.run_history import RunHistory

DT = 0.05


def test_high_wall_replay_matches_original_log(tmp_path):
    engine = SimulationEngine()
    engine.history = RunHistory(tmp_path / "runs.sqlite3")
    engine.switch_scene("high_wall_partition")
    engine.terminals["ugv_01"].pose.x, engine.terminals["ugv_01"].pose.y = 7.5, 8.5
    engine.terminals["ugv_02"].pose.x, engine.terminals["ugv_02"].pose.y = 19.5, 8.5
    engine.set_auto_mast_mode("auto")
    for _ in range(int(12 / DT)):
        engine.step(DT)
        metrics = engine.auto_mast.snapshot()["metrics"]
        if metrics and metrics["align_ok"]:
            break
    engine.assign_task("ugv_01", TaskRequest(
        task_type=TaskType.WAYPOINT_DWELL,
        waypoints=[WaypointInput(point_id="W1", x=27.0, y=14.0)]))
    run_id = list(engine.local_runs.values())[0]
    for _ in range(int(180 / DT)):
        engine.step(DT)
        ep = engine.auto_mast.snapshot()["latest_episode"]
        if ep and ep["outcome"] == "recovered_after_position_selection":
            break
    ep = engine.auto_mast.snapshot()["latest_episode"]
    assert ep["outcome"] == "recovered_after_position_selection", ep
    # 继续跑到原任务完成，run 关闭后回放仍完整。
    for _ in range(int(180 / DT)):
        engine.step(DT)
        if not engine.local_runs:
            break
    replay = engine.history.replay(run_id)
    assert replay["available"] and replay["coverage"] == "frames"
    assert replay["readonly"] is True and replay["missing"] == []
    times = [f["sim_time_s"] for f in replay["frames"]]
    assert times == sorted(times) and len(times) > 100
    # 决策事件与原日志（引擎事件流）类型序列一致、仿真时间单调。
    # 原日志中 run 时间窗内的决策事件（模式切换等 run 前事件不入回放）。
    original = [e.event_type for e in engine.events
                if e.event_type in SimulationEngine.DECISION_EVENT_TYPES
                and e.sim_time_s >= replay["sim_start_s"]]
    replayed = [e["event_type"] for e in replay["decision_events"]]
    assert replayed == original, (replayed, original)
    for kind in ("AUTO_MAST_TRIGGERED", "AUTO_MAST_POSITION_SELECTED",
                 "AUTO_MAST_POSITION_MOVING", "AUTO_MAST_POSITION_RECOVERED"):
        assert kind in replayed
    ev_times = [e["sim_time_s"] for e in replay["decision_events"]]
    assert ev_times == sorted(ev_times)
    # 选点事件时刻的帧：车位/杆高/SNR/LoS 与 episode 记录对得上。
    selected = next(e for e in replay["decision_events"]
                    if e["event_type"] == "AUTO_MAST_POSITION_SELECTED")
    frame = min(replay["frames"],
                key=lambda f: abs(f["sim_time_s"] - selected["sim_time_s"]))
    assert abs(frame["sim_time_s"] - selected["sim_time_s"]) <= 0.25
    assert frame["terminals"]["ugv_01"]["lift_height"] >= 2.0  # 升杆无效后选点
    assert frame["link"]["los_status"] == "NLoS"  # 高墙仍遮挡
    assert frame["link"]["snr_db"] < 65.0
    # 恢复后帧：LoS 且 SNR 高于触发前（与 episode 复测同量级）。
    recovered = next(e for e in replay["decision_events"]
                     if e["event_type"] == "AUTO_MAST_POSITION_RECOVERED")
    frame2 = min(replay["frames"],
                 key=lambda f: abs(f["sim_time_s"] - recovered["sim_time_s"]))
    assert frame2["link"]["snr_db"] > 60.0
    sel = ep["position_selection"]["selected"]
    pose = frame2["terminals"]["ugv_01"]["pose"]
    assert abs(pose["x"] - sel["x"]) < 2.0 and abs(pose["y"] - sel["y"]) < 2.0
    engine.history.close()


def test_old_record_missing_data_not_fabricated(tmp_path):
    # 旧库 schema（无 replay_frames、无事件仿真时间列、无参数快照列）。
    db = tmp_path / "legacy.sqlite3"
    conn = sqlite3.connect(db)
    conn.executescript("""
        CREATE TABLE runs (run_id TEXT PRIMARY KEY, source TEXT NOT NULL,
            external_task_id TEXT, task_type TEXT NOT NULL, scene TEXT NOT NULL,
            nodes TEXT NOT NULL, status TEXT NOT NULL, started_at TEXT NOT NULL,
            ended_at TEXT, summary TEXT NOT NULL DEFAULT '{}');
        CREATE TABLE events (id INTEGER PRIMARY KEY, run_id TEXT NOT NULL,
            timestamp TEXT NOT NULL, status TEXT NOT NULL, message TEXT NOT NULL);
        CREATE TABLE samples (id INTEGER PRIMARY KEY, run_id TEXT NOT NULL,
            payload TEXT NOT NULL);
        INSERT INTO runs VALUES ('legacy-empty','vts_web',NULL,'WAYPOINT_DWELL',
            'corridor_lab','["ugv_01"]','COMPLETED','2026-01-01T00:00:00+00:00',
            '2026-01-01T00:01:00+00:00','{}');
        INSERT INTO events(run_id,timestamp,status,message)
            VALUES ('legacy-empty','2026-01-01T00:00:00+00:00','RUNNING','旧事件');
        INSERT INTO runs VALUES ('legacy-samples','vts_web',NULL,'dual_ugv_collect',
            'corridor_lab','["ugv_01","ugv_02"]','COMPLETED',
            '2026-01-01T00:00:00+00:00','2026-01-01T00:01:00+00:00','{}');
    """)
    sample = {"timestamp": "2026-01-01T00:00:10+00:00", "elapsed_sim_s": 5.0,
              "snr_db": 56.29, "los_status": "NLoS", "blocked_walls": 1,
              "path_loss_db": 75.7, "rate_mbps": 100, "link_grade": "中",
              "distance_3d_m": 4.46, "is_aligned": True,
              "ugv_01": {"pose": {"x": 20.5, "y": 8.9, "z": 0, "roll": 0,
                                  "pitch": 0, "yaw": 0},
                         "lift_height": 0.8, "gimbal_yaw": 0,
                         "gimbal_pitch": 0, "speed_mps": 0},
              "ugv_02": {"pose": {"x": 25.0, "y": 8.9, "z": 0, "roll": 0,
                                  "pitch": 0, "yaw": 180},
                         "lift_height": 0.8, "gimbal_yaw": 0,
                         "gimbal_pitch": 0, "speed_mps": 0}}
    conn.execute("INSERT INTO samples(run_id,payload) VALUES (?,?)",
                 ("legacy-samples", json.dumps(sample)))
    conn.commit()
    conn.close()
    history = RunHistory(db)  # 迁移补列/表，旧记录不伪造
    empty = history.replay("legacy-empty")
    assert empty["available"] is False and empty["coverage"] == "none"
    assert any("无法回放" in m for m in empty["missing"])
    assert any("无仿真时间" in m for m in empty["missing"])
    degraded = history.replay("legacy-samples")
    assert degraded["available"] and degraded["coverage"] == "samples_only"
    assert degraded["frames"][0]["link"]["snr_db"] == 56.29
    assert any("仅能回放采集采样段" in m for m in degraded["missing"])
    assert history.replay("no-such-run") is None
    history.close()


def test_batch_four_templates(tmp_path):
    config = {"seed": 42, "jobs": [
        {"template": "distance", "values": [5, 10], "dwell_s": 0.5},
        {"template": "height", "values": [0.8, 2.2], "dwell_s": 0.5},
        {"template": "occlusion", "values": [0.8, 2.2], "dwell_s": 0.5},
        {"template": "mobile", "dwell_s": 0.5},
    ]}
    summary = BatchRunner(tmp_path / "batch", config).run()
    assert [j["status"] for j in summary["jobs"]] == ["COMPLETED"] * 4
    assert summary["counts"]["failed"] == 0
    assert summary["counts"]["conditions"] == 2 + 2 + 7 + 2
    for row in summary["conditions"]:
        assert row["seed"] == 42 and row["code_version"]
        assert row["scene_id"] and row["run_id"] and row["experiment_id"]
        assert row["status"] == "COMPLETED" and row["sample_count"] > 0
    assert (tmp_path / "batch" / "batch_summary.csv").exists()
    height = [r for r in summary["conditions"] if r["template"] == "height"]
    assert abs(height[0]["avg_snr_db"] - 56.29) < 0.05


def test_batch_interrupt_resume_no_dup_no_loss(tmp_path):
    workdir = tmp_path / "batch"
    config = default_config(["height"], seed=7, dwell_s=0.5)
    runner = BatchRunner(workdir, config)
    try:
        runner.run(interrupt_after_sim_s=8.0)  # 条件进行中强制中断
        raise AssertionError("应抛出 BatchInterrupted")
    except BatchInterrupted:
        pass
    assert not (workdir / "batch_summary.json").exists()
    summary = BatchRunner(workdir).run()  # 续跑
    assert summary["jobs"][0]["status"] == "COMPLETED"
    ids = [r["condition_id"] for r in summary["conditions"]]
    assert sorted(ids) == ["mast-0p8m", "mast-1p2m", "mast-1p6m",
                           "mast-2p2m", "mast-2p5m"]
    assert len(ids) == len(set(ids))  # 无重
    assert all(r["status"] == "COMPLETED" for r in summary["conditions"])
    # 中断条件的旧 run 已关闭为 FAILED，不冒充完成、不重计样本。
    history = RunHistory(workdir / "vts-runs.sqlite3")
    runs = history.list({}, limit=100)["items"]
    assert any(r["status"] == "FAILED" for r in runs)
    final_ids = {r["run_id"] for r in summary["conditions"]}
    assert all(r["run_id"] in final_ids for r in runs
               if r["status"] == "COMPLETED")
    history.close()


def test_batch_failure_isolation(tmp_path):
    config = {"seed": 3, "jobs": [
        {"template": "height", "scene_id": "occlusion_compare", "conditions": [
            {"condition_id": "bad-point", "label": "场景外点位",
             "points": [{"ugv_01": {"x": 999, "y": 999},
                         "ugv_02": {"x": 21.5, "y": 4.0}}],
             "dwell_s": 0.5},
            {"condition_id": "good-point", "label": "正常点位",
             "points": [{"ugv_01": {"x": 17.0, "y": 4.0},
                         "ugv_02": {"x": 21.5, "y": 4.0}}],
             "dwell_s": 0.5},
        ]},
        {"template": "height", "values": [0.8], "dwell_s": 0.5},
    ]}
    summary = BatchRunner(tmp_path / "batch", config).run()
    rows = {r["condition_id"]: r for r in summary["conditions"]}
    assert rows["bad-point"]["status"] == "FAILED"
    assert rows["bad-point"]["error"]  # 失败原因逐项记录
    assert rows["good-point"]["status"] == "COMPLETED"  # 同 job 后续继续
    assert rows["mast-0p8m"]["status"] == "COMPLETED"  # 下一 job 不受影响
    assert summary["counts"] == {"jobs": 2, "conditions": 3,
                                  "completed": 2, "failed": 1}


def test_same_seed_twice_compare(tmp_path):
    config = {"seed": 42, "jobs": [
        {"template": "height", "values": [0.8, 2.2], "dwell_s": 0.5},
        {"template": "mobile", "dwell_s": 0.5},
    ]}
    BatchRunner(tmp_path / "a", config).run()
    BatchRunner(tmp_path / "b", json.loads(json.dumps(config))).run()
    result = compare_batches(tmp_path / "a", tmp_path / "b")
    assert result["config_equal"] and result["seed_a"] == result["seed_b"] == 42
    assert result["max_trajectory_pose_err_m"] == 0.0
    assert result["max_trajectory_snr_err_db"] == 0.0
    for entry in result["conditions"]:
        assert entry["status_a"] == entry["status_b"] == "COMPLETED"
        assert entry["samples_a"] == entry["samples_b"] > 0
        assert entry["decision_event_types_equal"] is True
        assert all(v == 0 for v in entry["metric_deltas"].values()
                   if v is not None)
    assert result["exclusions"]  # 排除项明列


def test_replay_shows_recorded_version_not_current(tmp_path, monkeypatch):
    # run 创建时落盘记录版本；之后代码版本变化，回放仍显示记录版本，
    # 当前版本单独标注区分，不得顶替。
    import backend.run_history as run_history_module
    monkeypatch.setattr(run_history_module, "code_version",
                        lambda: "recorded-abc")
    history = RunHistory(tmp_path / "runs.sqlite3")
    run_id = history.start("vts_web", "WAYPOINT_DWELL", "corridor_lab",
                           ["ugv_01"])
    history.record_frame(run_id, 1.0, {"sim_time_s": 1.0, "terminals": {},
                                       "link": None, "auto_mast": None})
    history.transition(run_id, "COMPLETED", "完成")
    monkeypatch.setattr(run_history_module, "code_version",
                        lambda: "current-xyz")
    replay = history.replay(run_id)
    assert replay["recorded_code_version"] == "recorded-abc"
    assert replay["code_version"] == "recorded-abc"
    assert replay["current_code_version"] == "current-xyz"
    assert not any("记录版本未知" in m for m in replay["missing"])
    assert history.detail(run_id)["recorded_code_version"] == "recorded-abc"
    item = history.list({})["items"][0]
    assert item["recorded_code_version"] == "recorded-abc"
    history.close()


def test_old_record_version_unknown_not_substituted(tmp_path, monkeypatch):
    # 旧库无 code_version 列：迁移补列后旧记录版本为未知，
    # 回放明示未知，不以当前版本顶替。
    import backend.run_history as run_history_module
    db = tmp_path / "legacy.sqlite3"
    conn = sqlite3.connect(db)
    conn.executescript("""
        CREATE TABLE runs (run_id TEXT PRIMARY KEY, source TEXT NOT NULL,
            external_task_id TEXT, task_type TEXT NOT NULL, scene TEXT NOT NULL,
            nodes TEXT NOT NULL, status TEXT NOT NULL, started_at TEXT NOT NULL,
            ended_at TEXT, summary TEXT NOT NULL DEFAULT '{}');
        CREATE TABLE events (id INTEGER PRIMARY KEY, run_id TEXT NOT NULL,
            timestamp TEXT NOT NULL, status TEXT NOT NULL, message TEXT NOT NULL);
        CREATE TABLE samples (id INTEGER PRIMARY KEY, run_id TEXT NOT NULL,
            payload TEXT NOT NULL);
        INSERT INTO runs VALUES ('legacy-run','vts_web',NULL,'WAYPOINT_DWELL',
            'corridor_lab','["ugv_01"]','COMPLETED','2026-01-01T00:00:00+00:00',
            '2026-01-01T00:01:00+00:00','{}');
    """)
    conn.commit()
    conn.close()
    monkeypatch.setattr(run_history_module, "code_version",
                        lambda: "current-xyz")
    history = RunHistory(db)
    replay = history.replay("legacy-run")
    assert replay["recorded_code_version"] is None
    assert replay["code_version"] is None
    assert replay["current_code_version"] == "current-xyz"
    assert any("记录版本未知（旧记录）" in m for m in replay["missing"])
    assert history.detail("legacy-run")["recorded_code_version"] is None
    history.close()


def test_compare_preserves_sources_and_rejects_missing_samples(tmp_path):
    from backend.batch_experiments import main
    from contextlib import closing
    cfg = {"seed": 42, "jobs": [{"template": "height", "values": [0.8],
                                "dwell_s": .5}] * 2}
    a, b = tmp_path / "a", tmp_path / "b"
    BatchRunner(a, cfg).run()
    summary = BatchRunner(b, cfg).run()
    db_file = a / "vts-runs.sqlite3"
    with closing(sqlite3.connect(db_file)) as db:
        db.execute("UPDATE runs SET status='RUNNING',ended_at=NULL WHERE run_id="
                   "(SELECT run_id FROM runs LIMIT 1)")
        db.commit()
    before = db_file.read_bytes()
    assert main(["--compare", str(a), str(b)]) == 0
    report = json.loads((b / "compare.json").read_text())
    assert len(report["conditions"]) == 2
    assert not report["comparable"] and report["max_trajectory_snr_err_db"] is None
    assert db_file.read_bytes() == before
    with closing(sqlite3.connect(b / "vts-runs.sqlite3")) as db:
        db.execute("DELETE FROM samples WHERE run_id=?", (summary["conditions"][0]["run_id"],))
        db.commit()
    assert compare_batches(b, b)["max_trajectory_pose_err_m"] is None
    # 不得在缺库目录创建新库。
    (b / "vts-runs.sqlite3").rename(b / "original.sqlite3")
    assert not compare_batches(b, b)["comparable"]
    assert not (b / "vts-runs.sqlite3").exists()
