"""通信感知选点验收（VTS 第 5 步）。

覆盖：高墙升杆无效→选点→移动→复测恢复→续行原任务闭环；改参考端
位置/改遮挡后选中点随之变化（证明算法实时计算、未硬编码点位）；
无可达恢复点保持停车报告；人工取消优先（选点展示期/移动期）；
开关关闭时验证失败直接 FAILED_HOLD（第 2 步语义）；候选排除
（墙内/参考端重叠）；热力图网格与 pair_metrics 同点复算一致。

门限为演示质量门限（相对门限），不是真实中断门限；100 Mbps 仅模型封顶。
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from backend.engine.antenna_alignment import pair_metrics, pair_targets
from backend.engine.link_model import link_metrics_for_pair
from backend.engine.position_selection import evaluate_candidates
from backend.engine.simulator import SimulationEngine
from backend.models import (
    CommandRequest,
    CommandType,
    ObstacleFaultRequest,
    TaskRequest,
    TaskState,
    TaskType,
    WaypointInput,
)

DT = 0.05


def run(engine, seconds):
    for _ in range(int(round(seconds / DT))):
        engine.step(DT)


def run_until(engine, predicate, max_s=120.0, on_step=None):
    for _ in range(int(max_s / DT)):
        if predicate(engine):
            return True
        engine.step(DT)
        if on_step:
            on_step(engine)
    return predicate(engine)


def make_engine(scene_id, u1, u2, mode="auto", config=None, obstacle=None):
    engine = SimulationEngine()
    engine.switch_scene(scene_id)
    engine.terminals["ugv_01"].pose.x, engine.terminals["ugv_01"].pose.y = u1
    engine.terminals["ugv_02"].pose.x, engine.terminals["ugv_02"].pose.y = u2
    if obstacle:
        x, y, w, h = obstacle
        engine.inject_obstacle(ObstacleFaultRequest(action="add", x=x, y=y, w=w, h=h))
    engine.set_auto_mast_mode(mode, config)
    aligned = run_until(
        engine,
        lambda e: bool(e.auto_mast.snapshot()["metrics"])
        and e.auto_mast.snapshot()["metrics"]["align_ok"],
        max_s=12.0)
    assert aligned, engine.auto_mast.snapshot()
    return engine


def assign(engine, waypoints):
    return engine.assign_task("ugv_01", TaskRequest(
        task_type=TaskType.WAYPOINT_DWELL,
        waypoints=[WaypointInput(point_id=f"W{i+1}", x=x, y=y)
                   for i, (x, y) in enumerate(waypoints)]))


def latest(engine):
    return engine.auto_mast.snapshot()["latest_episode"]


def high_wall_engine(config=None, u2=(19.5, 8.5), obstacle=None):
    return make_engine("high_wall_partition", (7.5, 8.5), u2,
                       config=config, obstacle=obstacle)


def test_high_wall_closed_loop():
    """高墙：触发停车升杆 2.2 m 仍穿 4.5 m 高墙 → 选点移动复测恢复续行。"""
    engine = high_wall_engine()
    # 原任务驶向东区北端（经门洞）；恢复后应继续并完成，不重复航点。
    assign(engine, [(27.0, 14.0)])
    phases = []

    def track(e):
        if not phases or phases[-1] != e.auto_mast.phase:
            phases.append(e.auto_mast.phase)

    recovered = run_until(
        engine,
        lambda e: latest(e) is not None
        and latest(e)["outcome"] == "recovered_after_position_selection",
        max_s=120.0, on_step=track)
    ep = latest(engine)
    assert recovered, ep
    for phase in ("RAISING", "VERIFYING", "POSITION_SELECTION",
                  "LOWERING_FOR_MOVE", "MOVING_TO_CANDIDATE",
                  "POSITION_VERIFYING"):
        assert phase in phases, phases
    ps = ep["position_selection"]
    assert ps["verify_failed_snr_db"] <= 65.0, ps
    sel = ps["selected"]
    assert sel["predicted_snr_high_db"] > 65.5, sel
    assert sel["los_status"] == "LoS" and sel["blocked_walls"] == 0, sel
    assert 0.5 <= sel["path_length_m"] <= 15.0, sel
    assert ps["actual_move_distance_m"] > 1.0, ps
    assert ps["retest_snr_db"] > 65.0, ps
    assert ps["top_candidates"] and ps["top_candidates"][0]["rank"] == 1, ps
    assert ps["counts"]["grid_cells"] > 500, ps
    # 选中点与第 6 步已知候选 (14.5,15.0) 同区域（门洞附近）或更优：
    # 预测 SNR 不低于已知点低杆 66.04 dB 的同等有效水平附近。
    assert sel["predicted_snr_low_db"] >= 65.5, sel
    term = engine.terminals["ugv_01"]
    assert term.current_wp_idx == 0, "选点移动不得消费原航点"
    done = run_until(engine, lambda e: e.terminals["ugv_01"].task_id is None,
                     max_s=120.0)
    assert done, engine.terminals["ugv_01"].state
    assert math.hypot(term.pose.x - 27.0, term.pose.y - 14.0) < 1.0
    print(f"[高墙闭环] 验证失败 SNR {ps['verify_failed_snr_db']} → 选点 "
          f"({sel['x']},{sel['y']}) 预测 {sel['predicted_snr_high_db']} dB "
          f"路径 {sel['path_length_m']} m 实际移动 {ps['actual_move_distance_m']} m "
          f"复测 {ps['retest_snr_db']} dB（杆高 {ps['retest_mast_m']} m）续行完成")


def test_selection_not_hardcoded_reference_moved():
    """改参考端位置：选中点随之改变（非写死 (14.5,15.0)）。"""
    results = {}
    for label, u2 in (("east_mid", (19.5, 8.5)), ("east_south", (19.5, 3.0))):
        engine = high_wall_engine(u2=u2)
        assign(engine, [(27.0, 14.0)])
        ok = run_until(
            engine,
            lambda e: latest(e) is not None
            and latest(e).get("position_selection")
            and latest(e)["position_selection"]["selected"],
            max_s=60.0)
        assert ok, latest(engine)
        results[label] = latest(engine)["position_selection"]["selected"]
    a, b = results["east_mid"], results["east_south"]
    assert (a["x"], a["y"]) != (b["x"], b["y"]), results
    assert math.hypot(a["x"] - b["x"], a["y"] - b["y"]) > 1.0, results
    print(f"[非写死·改参考端] (19.5,8.5)→选 ({a['x']},{a['y']})；"
          f"(19.5,3.0)→选 ({b['x']},{b['y']})")


def test_selection_reacts_to_obstacle_change():
    """改遮挡：在门洞通视走廊投放临时障碍，候选评估随之变化。"""
    base = high_wall_engine()
    assign(base, [(27.0, 14.0)])
    assert run_until(base, lambda e: latest(e) is not None
                     and latest(e).get("position_selection"), max_s=60.0)
    base_ps = latest(base)["position_selection"]

    blocked = high_wall_engine(obstacle=(15.0, 14.0, 2.0, 2.0))
    assign(blocked, [(27.0, 14.0)])
    assert run_until(blocked, lambda e: latest(e) is not None
                     and latest(e).get("position_selection"), max_s=60.0)
    blocked_ps = latest(blocked)["position_selection"]
    # 障碍改变了评估计数或选中点（至少一项不同），证明实时计算。
    assert (blocked_ps["counts"] != base_ps["counts"]
            or blocked_ps["selected"] != base_ps["selected"]), (
        base_ps["counts"], blocked_ps["counts"])
    print(f"[非写死·改遮挡] 基线选中 {base_ps['selected']}；"
          f"投障后选中 {blocked_ps['selected']}，计数 "
          f"{base_ps['counts']} → {blocked_ps['counts']}")


def test_no_solution_warehouse_holds_position():
    """无解：仓库多遮挡南北对测，15 m 内无可达恢复点，保持停车报告。"""
    engine = make_engine("warehouse_racks", (8.0, 3.6), (28.0, 16.6))
    assign(engine, [(12.0, 3.6)])
    failed = run_until(engine, lambda e: e.auto_mast.phase == "FAILED_HOLD",
                       max_s=120.0)
    ep, term = latest(engine), engine.terminals["ugv_01"]
    assert failed, ep
    ps = ep["position_selection"]
    assert ps["status"] == "no_solution" and ps["selected"] is None, ps
    assert "无可达恢复点" in ep["failure_reason"], ep
    assert term.state == TaskState.PAUSED and term.speed_mps == 0.0
    stop = ep["stop_position"]
    assert math.hypot(term.pose.x - stop["x"], term.pose.y - stop["y"]) < 0.05, (
        "无解不得乱动")
    run(engine, 3.0)
    assert engine.auto_mast.phase == "FAILED_HOLD"
    assert math.hypot(term.pose.x - stop["x"], term.pose.y - stop["y"]) < 0.05
    print(f"[无解·仓库] 评估 {ps['counts']}，保持停车于 "
          f"({term.pose.x:.2f},{term.pose.y:.2f}) 报告失败")


def test_no_solution_travel_bound():
    """无解（界限）：移动上限过小同样正确退出不乱动。"""
    engine = high_wall_engine(config={"candidate_max_travel_m": 2.0})
    assign(engine, [(27.0, 14.0)])
    failed = run_until(engine, lambda e: e.auto_mast.phase == "FAILED_HOLD",
                       max_s=60.0)
    ep, term = latest(engine), engine.terminals["ugv_01"]
    assert failed and ep["position_selection"]["status"] == "no_solution", ep
    stop = ep["stop_position"]
    assert math.hypot(term.pose.x - stop["x"], term.pose.y - stop["y"]) < 0.05
    print("[无解·界限] max_travel=2 m 无候选，保持停车")


def test_disabled_switch_keeps_step2_semantics():
    """开关关闭：升杆验证失败直接 FAILED_HOLD（第 2 步语义不变）。"""
    engine = high_wall_engine(config={"position_selection_enabled": 0.0})
    assign(engine, [(27.0, 14.0)])
    failed = run_until(engine, lambda e: e.auto_mast.phase == "FAILED_HOLD",
                       max_s=60.0)
    ep = latest(engine)
    assert failed and ep["position_selection"] is None, ep
    assert ep["snr_after_db"] <= 65.0
    print(f"[开关关闭] 验证失败 SNR {ep['snr_after_db']} dB 直接 FAILED_HOLD")


def test_manual_cancel_during_selection_and_moving():
    """人工取消优先：选点展示期与移动期取消均立即退出、不自动继续。"""
    for target_phase in ("POSITION_SELECTION", "MOVING_TO_CANDIDATE"):
        engine = high_wall_engine()
        assign(engine, [(27.0, 14.0)])
        assert run_until(engine,
                         lambda e: e.auto_mast.phase == target_phase,
                         max_s=90.0), engine.auto_mast.phase
        engine.execute_command("ugv_01",
                               CommandRequest(command=CommandType.CANCEL))
        ep, term = latest(engine), engine.terminals["ugv_01"]
        assert engine.auto_mast.phase == "MONITORING", engine.auto_mast.phase
        assert ep["status"] == "manual_override", ep
        assert ep["position_selection"]["status"] == "manual_override", ep
        assert term.state == TaskState.IDLE and term.task_id is None
        pos = (term.pose.x, term.pose.y)
        run(engine, 3.0)
        assert math.hypot(term.pose.x - pos[0], term.pose.y - pos[1]) < 0.05
        print(f"[人工取消·{target_phase}] 控制器退出，车辆停稳不自动继续")


def test_manual_pause_during_moving_replans_to_waypoint():
    """移动期人工暂停：保持暂停，路径重规划回原航点，恢复后驶向原航点。"""
    engine = high_wall_engine()
    assign(engine, [(27.0, 14.0)])
    assert run_until(engine,
                     lambda e: e.auto_mast.phase == "MOVING_TO_CANDIDATE",
                     max_s=90.0)
    run(engine, 1.0)
    engine.execute_command("ugv_01", CommandRequest(command=CommandType.PAUSE))
    term = engine.terminals["ugv_01"]
    assert term.state == TaskState.PAUSED
    assert engine.auto_mast.phase == "MONITORING"
    assert term.path and math.hypot(term.path[-1][0] - 27.0,
                                    term.path[-1][1] - 14.0) < 0.6, term.path
    print(f"[人工暂停·移动期] 保持暂停于 ({term.pose.x:.2f},{term.pose.y:.2f})，"
          f"路径已重规划回原航点")


def test_candidate_exclusions():
    """候选排除：墙内格、参考端重叠格不入选；评分表字段完整。"""
    engine = SimulationEngine()
    engine.switch_scene("high_wall_partition")
    a, b = engine.terminals["ugv_01"], engine.terminals["ugv_02"]
    a.pose.x, a.pose.y = 7.5, 8.5
    b.pose.x, b.pose.y = 19.5, 8.5
    peers = [(b.pose.x, b.pose.y, 0, 1.15),
             (engine.terminals["dog_01"].pose.x,
              engine.terminals["dog_01"].pose.y, 0, 1.25)]
    result = evaluate_candidates(
        engine.current_scene, engine.dynamic_obstacles, a, b, peers,
        recovery_snr_db=65.0, target_mast_m=2.2, grid_step_m=0.5,
        max_travel_m=15.0, snr_margin_db=0.5,
        return_goal=(27.0, 14.0, 0))
    assert result["selected"] is not None, result["counts"]
    for cand in result["top_candidates"]:
        # 不在高墙足迹内（x 16–16.5, y 1–12），不与参考端重叠。
        assert not (16.0 <= cand["x"] <= 16.5 and 1.0 <= cand["y"] <= 12.0), cand
        assert math.hypot(cand["x"] - 19.5, cand["y"] - 8.5) >= 1.15, cand
        for key in ("predicted_snr_high_db", "predicted_snr_low_db",
                    "path_length_m", "return_length_m", "score", "rank"):
            assert key in cand, cand
    print(f"[候选排除] Top{len(result['top_candidates'])} 均避开墙体与参考端，"
          f"选中 {result['selected']['x']},{result['selected']['y']}")


def test_heatmap_grid_consistent_with_pair_metrics():
    """热力图：后端网格 SNR 与 pair_metrics 同点复算一致，附仿真时间。"""
    engine = SimulationEngine()
    engine.switch_scene("high_wall_partition")
    engine.terminals["ugv_02"].pose.x, engine.terminals["ugv_02"].pose.y = 19.5, 8.5
    run(engine, 1.0)
    heat = engine.link_heatmap(step_m=1.0, mast_m=2.2)
    assert heat["scene_id"] == "high_wall_partition"
    assert heat["sim_time_s"] == round(engine.sim_time_s, 2)
    assert heat["cells"] and all(
        {"x", "y", "snr_db", "los_status", "blocked_walls", "walkable"}
        <= set(c) for c in heat["cells"])
    # 取门洞附近一格同点复算（假设姿态、理想对准，与后端同口径）。
    cell = min(heat["cells"],
               key=lambda c: math.hypot(c["x"] - 14.5, c["y"] - 15.0))
    a, b = engine.terminals["ugv_01"], engine.terminals["ugv_02"]
    a.pose.x, a.pose.y = cell["x"], cell["y"]
    a.lift_height = 2.2
    for tid, (yaw, pitch) in pair_targets([a, b]).items():
        engine.terminals[tid].gimbal_yaw = yaw
        engine.terminals[tid].gimbal_pitch = pitch
    metrics = pair_metrics([a, b], engine.current_scene,
                           engine.dynamic_obstacles)
    metrics.update(link_metrics_for_pair(metrics))
    assert abs(metrics["snr_db"] - cell["snr_db"]) <= 0.01, (cell, metrics)
    assert metrics["los_status"] == cell["los_status"]
    # 墙内格不可通行。
    heat_fine = engine.link_heatmap(step_m=0.5, mast_m=2.2)
    wall_cells = [c for c in heat_fine["cells"]
                  if 16.0 < c["x"] < 16.5 and 1.0 <= c["y"] <= 12.0]
    assert wall_cells and all(not c["walkable"] for c in wall_cells)
    print(f"[热力图] {len(heat['cells'])} 格，门洞格 ({cell['x']},{cell['y']}) "
          f"SNR {cell['snr_db']} dB 与复算一致，墙内格不可通行")


def _arrive_for_verification():
    engine = high_wall_engine()
    assign(engine, [(27.0, 14.0)])
    assert run_until(engine, lambda e: e.auto_mast.phase == "POSITION_VERIFYING")
    return engine, engine.terminals["ugv_01"]


def test_verify_manual_intervention_not_false_arrival():
    for action in ("off", "pause", "resume"):
        engine, term = _arrive_for_verification()
        task_id = term.task_id
        if action == "off":
            engine.set_auto_mast_mode("off")
        elif action == "pause":
            engine.execute_command("ugv_01", CommandRequest(command=CommandType.PAUSE))
        engine.execute_command("ugv_01", CommandRequest(command=CommandType.RESUME))
        engine.step(DT)
        assert term.task_id == task_id and term.current_wp_idx == 0
        assert term.path and math.dist(term.path[-1][:2], (27, 14)) < .6
        assert run_until(engine, lambda e: term.task_id is None)
        assert math.dist((term.pose.x, term.pose.y), (27, 14)) < 1


def test_manual_resume_blocked_replan_does_not_consume_waypoint(monkeypatch):
    from backend.engine.pathfinder import TerrainUnreachableError
    engine, term = _arrive_for_verification()

    def blocked(*args):
        raise TerrainUnreachableError("blocked")

    monkeypatch.setattr(term, "parking_path", blocked)
    engine.execute_command("ugv_01", CommandRequest(command=CommandType.RESUME))
    engine.step(DT)
    assert term.state == TaskState.ERROR and term.current_wp_idx == 0


def test_high_mast_retest_uses_fresh_window():
    engine, term = _arrive_for_verification()
    ctrl = engine.auto_mast
    low = {"align_ok": True, "snr_db": 45.0}
    high = {"align_ok": True, "snr_db": 70.0}
    ctrl._in_position_verifying(ctrl.config.verify_timeout_s, low)
    assert term.target_lift_height == ctrl.config.target_mast_m
    ctrl._in_position_verifying(7, high)  # 升杆中提前达到门限不算成功
    assert ctrl.phase == "POSITION_VERIFYING"
    term.lift_height = term.target_lift_height
    ctrl._in_position_verifying(DT, low)
    assert ctrl.phase == "POSITION_VERIFYING"
    ctrl._in_position_verifying(ctrl.config.recovery_hold_s, high)
    assert latest(engine)["outcome"] == "recovered_after_position_selection"


def test_obstacle_added_before_detour_departure():
    engine = high_wall_engine()
    assign(engine, [(27.0, 14.0)])
    assert run_until(engine, lambda e: e.auto_mast.phase == "POSITION_SELECTION")
    selected = latest(engine)["position_selection"]["selected"]
    term = engine.terminals["ugv_01"]
    stop = term.pose.x, term.pose.y
    engine.inject_obstacle(ObstacleFaultRequest(action="add", x=selected["x"],
                                               y=selected["y"], w=1, h=1))
    assert run_until(engine, lambda e: e.auto_mast.phase == "FAILED_HOLD", max_s=25)
    assert term.state == TaskState.PAUSED and (term.pose.x, term.pose.y) == stop


def test_detour_excludes_dwell_and_return():
    for state in (TaskState.DWELLING, TaskState.RETURNING):
        engine = high_wall_engine()
        assign(engine, [(27.0, 14.0)])
        assert run_until(engine, lambda e: e.auto_mast.phase == "VERIFYING")
        term = engine.terminals["ugv_01"]
        term._paused_from_state = state
        assert run_until(engine, lambda e: e.auto_mast.phase == "FAILED_HOLD", max_s=10)
        assert term.state == TaskState.PAUSED and not term._detour_active
        assert latest(engine)["position_selection"] is None
