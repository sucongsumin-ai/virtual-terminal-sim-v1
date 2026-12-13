"""通信感知自主升杆恢复闭环验收（VTS 第 2 步）。

覆盖：变遮挡位置 / 变出现时机 / 变车辆速度（证明决策由实时 SNR 驱动，
不依赖固定点位/时间/障碍物 ID）、开阔无动作、短时跌落不触发、仅监测、
恢复失败保持停车、人工取消/暂停优先、冻结走廊回归 76.46/56.29/71.29 dB，
以及无任务仅记录、停稳复测不升杆、升杆超时重试一次、原因解释、互斥与 API。

门限为演示质量门限（相对质量门限），不是真实中断门限；100 Mbps 仅模型封顶。
"""
from __future__ import annotations

import sys
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from backend.engine.antenna_alignment import pair_metrics, pair_targets
from backend.engine.auto_mast import AutoMastBusy
from backend.engine.link_model import link_metrics_for_pair
from backend.engine.simulator import CollectionBusy, SimulationEngine
from backend.models import (
    CommandRequest,
    CommandType,
    CoopTaskRequest,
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


def run_until(engine, predicate, max_s=45.0, on_step=None):
    steps = int(max_s / DT)
    for _ in range(steps):
        if predicate(engine):
            return True
        engine.step(DT)
        if on_step:
            on_step(engine)
    return predicate(engine)


def make_engine(u1, u2, obstacle=None, mode="auto", config=None):
    """corridor_lab 放置双车（ugv_01 自适应 / ugv_02 固定参考），开模式并等云台对准。"""
    engine = SimulationEngine()
    engine.switch_scene("corridor_lab")
    first, second = engine.terminals["ugv_01"], engine.terminals["ugv_02"]
    first.pose.x, first.pose.y = u1
    second.pose.x, second.pose.y = u2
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


def assign(engine, waypoints, task_id=None):
    return engine.assign_task("ugv_01", TaskRequest(
        task_id=task_id, task_type=TaskType.WAYPOINT_DWELL,
        waypoints=[WaypointInput(point_id=f"W{i+1}", x=x, y=y)
                   for i, (x, y) in enumerate(waypoints)]))


def latest(engine):
    return engine.auto_mast.snapshot()["latest_episode"]


# 变遮挡位置场景：临时箱在 (20, 7.0)，不是冻结坐标 (22.25, 8.55)。
SCENARIO_A = dict(u1=(15.0, 7.5), u2=(24.5, 7.5), obstacle=(20.0, 7.0, 1.2, 1.6),
                  waypoints=[(17.5, 7.5), (21.0, 8.6)])


def run_scenario_a(speed_scale=1.0, mode="auto", config=None):
    engine = make_engine(SCENARIO_A["u1"], SCENARIO_A["u2"], SCENARIO_A["obstacle"],
                         mode=mode, config=config)
    engine.terminals["ugv_01"].speed_scale = speed_scale
    assign(engine, SCENARIO_A["waypoints"])
    phases, wp_history, states = [], [], []

    def track(e):
        phase = e.auto_mast.phase
        if not phases or phases[-1] != phase:
            phases.append(phase)
        wp_history.append(e.terminals["ugv_01"].current_wp_idx)
        states.append(e.terminals["ugv_01"].state)

    recovered = run_until(
        engine,
        lambda e: latest(e) is not None and latest(e)["outcome"] == "recovered_after_raise",
        max_s=45.0, on_step=track)
    return engine, recovered, phases, wp_history, states


def test_default_off_unchanged_and_config_validation():
    engine = SimulationEngine()
    engine.switch_scene("corridor_lab")
    snap = engine.get_snapshot()["auto_mast"]
    assert snap["mode"] == "off" and snap["phase"] == "OFF"
    assert snap["config"]["trigger_snr_db"] == 60.0
    assert snap["config"]["recovery_snr_db"] == 65.0
    assert snap["config"]["target_snr_db"] == 70.0
    assert "演示质量门限" in snap["threshold_label"]
    # 默认关闭：不驱动云台、不更新 pair_alignment、行为与改动前一致。
    run(engine, 2.0)
    assert engine.terminals["ugv_02"].gimbal_yaw == 0.0
    assert engine.pair_alignment is None
    # 默认高杆移动仍被强制降杆停车（豁免标志默认 False）。
    assign(engine, [(10.0, 7.5)])
    term = engine.terminals["ugv_01"]
    term.lift_height = term.target_lift_height = 2.2
    assert term.allow_high_mast_travel is False
    engine.step(DT)
    assert term.target_lift_height == 0.8 and term.speed_mps == 0.0
    # 配置校验：门限关系 / 未知项 / 杆高范围。
    for bad in ({"trigger_snr_db": 65.0}, {"recovery_snr_db": 75.0},
                {"unknown_key": 1.0}, {"target_mast_m": 3.0},
                {"monitor_period_s": 0.0}):
        try:
            engine.set_auto_mast_mode("auto", bad)
            raise AssertionError(f"非法配置应被拒绝：{bad}")
        except ValueError:
            pass
    assert engine.auto_mast.mode == "off"
    print("[default] off 模式默认关闭、门限 60/65/70、非法配置全拒绝")


def test_frozen_corridor_regression_h():
    """h) 冻结回归：76.46 / 56.29 / 71.29 dB，优/中/优（容差 0.01）。"""
    engine = SimulationEngine()
    engine.switch_scene("corridor_lab")
    first, second = engine.terminals["ugv_01"], engine.terminals["ugv_02"]

    def aligned_metrics():
        targets = pair_targets([first, second])
        for tid, (yaw, pitch) in targets.items():
            engine.terminals[tid].gimbal_yaw = yaw
            engine.terminals[tid].gimbal_pitch = pitch
        metrics = pair_metrics([first, second], engine.current_scene, engine.dynamic_obstacles)
        metrics.update(link_metrics_for_pair(metrics))
        return metrics

    # 开阔 LoS（初始点位对准，步进对准与干净复现口径一致）
    engine.set_alignment_mode("ugv_pair_auto")
    run(engine, 3.0)
    open_los = dict(engine.pair_alignment)
    engine.set_alignment_mode("off")
    assert abs(open_los["snr_db"] - 76.46) <= 0.01, open_los
    assert open_los["link_grade"] == "优" and open_los["blocked_walls"] == 0
    # 冻结点位 + 冻结临时箱：双端低杆 NLoS / 双端高杆 LoS（link_compare 原样）
    engine.inject_obstacle(ObstacleFaultRequest(action="add"))
    first.pose.x, first.pose.y = 20.5, 8.9
    second.pose.x, second.pose.y = 25.0, 8.9
    results = {}
    for lift in (0.8, 2.2):
        first.lift_height = first.target_lift_height = lift
        second.lift_height = second.target_lift_height = lift
        results[lift] = aligned_metrics()
    assert abs(results[0.8]["snr_db"] - 56.29) <= 0.01, results[0.8]
    assert results[0.8]["link_grade"] == "中" and results[0.8]["los_status"] == "NLoS"
    assert abs(results[2.2]["snr_db"] - 71.29) <= 0.01, results[2.2]
    assert results[2.2]["link_grade"] == "优" and results[2.2]["los_status"] == "LoS"
    assert results[0.8]["rate_mbps"] == results[2.2]["rate_mbps"] == 100  # 仅模型封顶
    print(f"[h 冻结回归] 开阔 {open_los['snr_db']} 优 / 低杆 {results[0.8]['snr_db']} 中 / "
          f"高杆 {results[2.2]['snr_db']} 优")


def test_changed_obstacle_position_a():
    """a) 变遮挡位置：非冻结坐标临时箱，移动中触发→停车→升杆→恢复→高杆续行。"""
    engine, recovered, phases, wp_history, _ = run_scenario_a()
    term = engine.terminals["ugv_01"]
    ep = latest(engine)
    assert recovered, (phases, ep)
    for expected in ("DEGRADED_CONFIRMING", "STOPPING", "RECHECK", "RAISING", "VERIFYING"):
        assert expected in phases, phases
    assert ep["cause_code"] == "obstruction" and "遮挡" in ep["cause"]
    assert ep["snr_before_db"] < 60.0 and ep["snr_after_db"] > 65.0
    assert ep["improvement_db"] > 5.0
    assert ep["mast_raise_count"] == 1
    assert ep["trigger_sim_time_s"] < ep["recovered_sim_time_s"]
    assert ep["stop_position"] is not None and ep["stop_position"]["x"] < 20.0
    assert "演示质量门限" in ep["threshold_label"]
    # 保持高杆自动继续原任务：豁免置位、杆高 2.2、参考端不动、航点不回退。
    assert term.allow_high_mast_travel is True
    assert term.lift_height >= 2.19 and term.target_lift_height == 2.2
    assert engine.terminals["ugv_02"].lift_height == 0.8
    assert wp_history == sorted(wp_history), "current_wp_idx 不得回退"
    moved = run_until(engine, lambda e: e.terminals["ugv_01"].current_wp_idx >= 1
                      and e.terminals["ugv_01"].speed_mps > 0, max_s=20.0)
    assert moved, (term.state, term.current_wp_idx, term.pose.x)
    assert term.lift_height >= 2.19, "继续任务时保持高杆"
    print(f"[a 变位置] 停车 {ep['stop_position']} SNR {ep['snr_before_db']}→{ep['snr_after_db']} dB "
          f"改善 {ep['improvement_db']} dB 升杆 {ep['mast_raise_count']} 次 阶段 {'→'.join(phases)}")


def test_changed_timing_b():
    """b) 变出现时机：开始无遮挡不触发，中途注入遮挡才触发并恢复。"""
    engine = make_engine((12.0, 7.5), (21.0, 7.5))
    assign(engine, [(14.0, 7.5), (18.5, 8.6)])
    run(engine, 2.0)
    assert engine.auto_mast.episodes == [], "无遮挡时不得触发"
    inject_time = engine.sim_time_s
    engine.inject_obstacle(ObstacleFaultRequest(action="add", x=19.5, y=7.5, w=1.2, h=1.6))
    recovered = run_until(
        engine, lambda e: latest(e) is not None
        and latest(e)["outcome"] == "recovered_after_raise", max_s=45.0)
    ep = latest(engine)
    assert recovered, ep
    assert ep["trigger_sim_time_s"] >= inject_time + 0.9, (inject_time, ep)
    assert ep["mast_raise_count"] == 1 and ep["snr_after_db"] > 65.0
    print(f"[b 变时机] 注入 t={inject_time:.2f}s 触发 t={ep['trigger_sim_time_s']}s "
          f"恢复 t={ep['recovered_sim_time_s']}s SNR {ep['snr_before_db']}→{ep['snr_after_db']} dB")


def test_changed_speed_c():
    """c) 变车辆速度：不同 speed_scale 下都由 SNR 触发，停车位置随速度不同。"""
    results = {}
    for scale in (1.0, 0.4):
        engine, recovered, _, _, _ = run_scenario_a(speed_scale=scale)
        ep = latest(engine)
        assert recovered, (scale, ep)
        results[scale] = ep
    fast_x = results[1.0]["stop_position"]["x"]
    slow_x = results[0.4]["stop_position"]["x"]
    assert fast_x - slow_x > 0.4, results
    print(f"[c 变速度] speed_scale=1.0 停车 x={fast_x} / 0.4 停车 x={slow_x}，"
          f"触发位置随速度变化，不依赖固定点位")


def test_open_los_no_action_d():
    """d) 开阔 LoS 全程无多余动作。"""
    engine = make_engine((15.0, 7.5), (20.0, 7.5))
    states = []
    assign(engine, [(17.0, 7.5), (17.5, 8.8)])
    run_until(engine, lambda e: False, max_s=8.0,
              on_step=lambda e: states.append(e.terminals["ugv_01"].state))
    term = engine.terminals["ugv_01"]
    assert engine.auto_mast.episodes == []
    assert TaskState.PAUSED not in states
    assert term.lift_height == 0.8 and term.target_lift_height == 0.8
    assert term.allow_high_mast_travel is False
    print(f"[d 开阔] 8 s 无 episode、未停车、杆高保持 0.8 m，当前 SNR "
          f"{engine.auto_mast.snapshot()['metrics']['snr_db']} dB")


def test_short_dip_no_trigger_d():
    """d) 短时跌落 <1 s 不触发（持续判定/滞回）。"""
    engine = make_engine((15.0, 7.5), (20.0, 8.9))
    states = []
    assign(engine, [(18.0, 7.5)])
    run(engine, 0.5)
    engine.inject_obstacle(ObstacleFaultRequest(action="add", x=17.5, y=8.2, w=1.2, h=1.2))
    run_until(engine, lambda e: False, max_s=0.5,
              on_step=lambda e: states.append(e.terminals["ugv_01"].state))
    dip_snr = engine.auto_mast.snapshot()["metrics"]["snr_db"]
    engine.inject_obstacle(ObstacleFaultRequest(action="clear"))
    run_until(engine, lambda e: False, max_s=3.0,
              on_step=lambda e: states.append(e.terminals["ugv_01"].state))
    term = engine.terminals["ugv_01"]
    assert dip_snr < 60.0, f"跌落期间 SNR 应低于触发门限，实际 {dip_snr}"
    assert engine.auto_mast.episodes == [], "短时跌落不得触发"
    assert TaskState.PAUSED not in states and term.target_lift_height == 0.8
    print(f"[d 短时跌落] 跌落 SNR {dip_snr} dB 持续 0.5 s 后移除，无 episode、未停车未升杆")


def test_monitor_only_e():
    """e) 仅监测：记录触发但不停车不升杆。"""
    engine = make_engine(SCENARIO_A["u1"], SCENARIO_A["u2"], SCENARIO_A["obstacle"],
                         mode="monitor")
    states = []
    assign(engine, SCENARIO_A["waypoints"])
    run_until(engine, lambda e: False, max_s=6.0,
              on_step=lambda e: states.append(e.terminals["ugv_01"].state))
    term, ep = engine.terminals["ugv_01"], latest(engine)
    assert ep is not None and ep["mode"] == "monitor"
    assert ep["mast_raise_count"] == 0
    assert TaskState.PAUSED not in states, "仅监测不得停车"
    assert term.lift_height == 0.8 and term.target_lift_height == 0.8
    assert term.pose.x > 16.5, "车辆应继续移动"
    print(f"[e 仅监测] episode 已记录（触发 t={ep['trigger_sim_time_s']}s SNR "
          f"{ep['snr_trigger_db']} dB），未停车未升杆，车已行至 x={term.pose.x:.2f}")


def test_recovery_failure_f():
    """f) 恢复失败：3 m 高墙使 2.2 m 仍 ≤65 → FAILED_HOLD 保持停车。"""
    # ugv_02 置于南侧实验室墙后（y=5.55 墙高 3 m），升杆越不过。
    engine = make_engine((15.0, 7.5), (15.0, 3.0))
    assign(engine, [(18.0, 7.5), (20.0, 7.5)])
    failed = run_until(engine, lambda e: e.auto_mast.phase == "FAILED_HOLD", max_s=45.0)
    term, ep = engine.terminals["ugv_01"], latest(engine)
    assert failed, ep
    assert term.state == TaskState.PAUSED and term.speed_mps == 0.0
    assert term.lift_height >= 2.19 and term.allow_high_mast_travel is False
    assert ep["mast_raise_count"] == 1 and ep["status"] == "failed"
    assert ep["snr_after_db"] <= 65.0 and ep["failure_reason"]
    assert "恢复门限" in ep["failure_reason"]
    run(engine, 3.0)
    assert engine.auto_mast.phase == "FAILED_HOLD" and term.state == TaskState.PAUSED
    # 人工取消解除失败保持，控制器不自动 resume。
    engine.execute_command("ugv_01", CommandRequest(command=CommandType.CANCEL))
    assert engine.auto_mast.phase == "MONITORING"
    assert term.state == TaskState.IDLE and term.task_id is None
    print(f"[f 恢复失败] SNR {ep['snr_before_db']}→{ep['snr_after_db']} dB 升杆 "
          f"{ep['mast_raise_count']} 次，FAILED_HOLD 保持停车，原因：{ep['failure_reason']}")


def test_manual_cancel_priority_g():
    """g) 人工取消优先：恢复中取消 → 控制器退出、不自动 resume。"""
    engine = make_engine(SCENARIO_A["u1"], SCENARIO_A["u2"], SCENARIO_A["obstacle"])
    assign(engine, SCENARIO_A["waypoints"])
    assert run_until(engine, lambda e: e.auto_mast.phase == "RAISING", max_s=20.0)
    engine.execute_command("ugv_01", CommandRequest(command=CommandType.CANCEL))
    term, ep = engine.terminals["ugv_01"], latest(engine)
    assert engine.auto_mast.phase == "MONITORING"
    assert ep["status"] == "manual_override"
    assert term.state == TaskState.IDLE and term.task_id is None
    assert term.allow_high_mast_travel is False
    run(engine, 3.0)
    assert term.state == TaskState.IDLE, "取消后不得自动 resume"
    print("[g 人工取消] RAISING 中取消，控制器退出，episode=manual_override，未自动继续")


def test_manual_pause_priority():
    """人工暂停优先：恢复中人工暂停 → 退出且保持暂停，不自动 resume。"""
    engine = make_engine(SCENARIO_A["u1"], SCENARIO_A["u2"], SCENARIO_A["obstacle"])
    assign(engine, SCENARIO_A["waypoints"])
    assert run_until(engine, lambda e: e.auto_mast.phase == "RAISING", max_s=20.0)
    engine.execute_command("ugv_01", CommandRequest(command=CommandType.PAUSE))
    term, ep = engine.terminals["ugv_01"], latest(engine)
    assert engine.auto_mast.phase == "MONITORING"
    assert ep["status"] == "manual_override"
    assert term.state == TaskState.PAUSED
    run(engine, 3.0)
    assert term.state == TaskState.PAUSED, "人工暂停后不得自动 resume"
    print("[人工暂停] RAISING 中人工暂停，控制器退出并保持暂停")


def test_recheck_recovers_without_raise():
    """停稳复测已恢复：不升杆直接继续任务并记 episode。"""
    engine = make_engine(SCENARIO_A["u1"], SCENARIO_A["u2"], SCENARIO_A["obstacle"])
    assign(engine, SCENARIO_A["waypoints"])
    assert run_until(engine, lambda e: e.auto_mast.phase in ("STOPPING", "RECHECK"),
                     max_s=20.0)
    engine.inject_obstacle(ObstacleFaultRequest(action="clear"))
    recovered = run_until(
        engine, lambda e: latest(e) is not None
        and latest(e)["outcome"] == "recovered_without_raise", max_s=20.0)
    term, ep = engine.terminals["ugv_01"], latest(engine)
    assert recovered, ep
    assert ep["mast_raise_count"] == 0 and ep["snr_after_db"] > 65.0
    assert term.state == TaskState.MOVING and term.lift_height == 0.8
    print(f"[复测恢复] 停车后遮挡消失，SNR {ep['snr_before_db']}→{ep['snr_after_db']} dB，"
          f"未升杆继续任务")


def test_idle_recorded_only_then_task_recovers():
    """无任务/IDLE 触发：只记录不升杆；随后下任务仍可走完整闭环。"""
    engine = make_engine(SCENARIO_A["u1"], SCENARIO_A["u2"], SCENARIO_A["obstacle"])
    run(engine, 4.0)
    term = engine.terminals["ugv_01"]
    assert len(engine.auto_mast.episodes) == 1, engine.auto_mast.episodes
    ep = latest(engine)
    assert engine.auto_mast.phase == "TRIGGERED_HOLD"
    assert ep["mast_raise_count"] == 0 and "IDLE" in (ep["note"] or "")
    assert term.lift_height == 0.8 and term.target_lift_height == 0.8
    run(engine, 3.0)
    assert len(engine.auto_mast.episodes) == 1, "IDLE 低 SNR 不得重复刷 episode"
    assign(engine, SCENARIO_A["waypoints"])
    recovered = run_until(
        engine, lambda e: latest(e) is not None
        and latest(e)["outcome"] == "recovered_after_raise", max_s=45.0)
    assert recovered, latest(engine)
    print("[IDLE] 无任务仅记录 1 条 episode 未升杆；下任务后重新评估并升杆恢复")


def test_cause_undetermined_when_los_distance():
    """原因解释：LoS 下距离致 SNR 下降不说遮挡。"""
    engine = make_engine((14.0, 7.5), (28.0, 7.5))
    assign(engine, [(8.0, 7.5)])
    assert run_until(engine, lambda e: len(e.auto_mast.episodes) >= 1, max_s=20.0)
    ep = latest(engine)
    assert ep["los_status_trigger"] == "LoS" and ep["blocked_walls_trigger"] == 0
    assert ep["cause_code"] == "undetermined" and "未判定遮挡" in ep["cause"]
    engine.execute_command("ugv_01", CommandRequest(command=CommandType.CANCEL))
    print(f"[原因解释] LoS 距离致 SNR {ep['snr_trigger_db']} dB，cause={ep['cause']}")


def test_raise_timeout_retry_once():
    """升杆超时未到位允许额外重试一次，之后成功恢复。"""
    engine = make_engine(SCENARIO_A["u1"], SCENARIO_A["u2"], SCENARIO_A["obstacle"],
                         config={"raise_timeout_s": 8.0})
    assign(engine, SCENARIO_A["waypoints"])
    assert run_until(engine, lambda e: e.auto_mast.phase == "RAISING", max_s=20.0)
    term = engine.terminals["ugv_01"]
    # 模拟升杆动作执行失败：反复把目标杆高打回低位直至控制器重试。
    retried = False
    for _ in range(int(20.0 / DT)):
        term.target_lift_height = 0.8
        engine.step(DT)
        if latest(engine)["mast_raise_count"] >= 2:
            retried = True
            break
    assert retried, latest(engine)
    recovered = run_until(
        engine, lambda e: latest(e)["outcome"] == "recovered_after_raise", max_s=30.0)
    ep = latest(engine)
    assert recovered and ep["mast_raise_count"] == 2, ep
    print(f"[升杆重试] 首次升杆被打断超时后重试 1 次（共 {ep['mast_raise_count']} 次）并恢复")


def test_mutual_exclusion_and_reference_fixed():
    engine = make_engine((15.0, 7.5), (20.0, 7.5))
    # 自动模式开启时：冻结对比/协同/参考端新任务被拒绝。
    for action in (
            lambda: engine.start_link_compare(),
            lambda: engine.assign_coop_task(CoopTaskRequest(
                coop_type="RELAY_HANDOFF", waypoints=[])),
            lambda: engine.assign_task("ugv_02", TaskRequest(
                task_type=TaskType.WAYPOINT_DWELL,
                waypoints=[WaypointInput(point_id="X", x=22.0, y=7.5)]))):
        try:
            action()
            raise AssertionError("互斥动作应被拒绝")
        except CollectionBusy:
            pass
    engine.set_auto_mast_mode("off")
    # 对比/采集运行中切自动模式被拒绝。
    engine.link_compare = SimpleNamespace(active=True)
    try:
        engine.set_auto_mast_mode("auto")
        raise AssertionError("link_compare 运行中应拒绝切自动模式")
    except AutoMastBusy:
        pass
    engine.link_compare = None
    engine.collection = SimpleNamespace(active=True)
    try:
        engine.set_auto_mast_mode("monitor")
        raise AssertionError("collection 运行中应拒绝切监测模式")
    except AutoMastBusy:
        pass
    engine.collection = None
    assert engine.auto_mast.mode == "off"
    print("[互斥] 自动模式与链路对比/采集/协同/参考端任务互斥双向拒绝")


def test_scene_switch_resets_controller():
    engine = make_engine(SCENARIO_A["u1"], SCENARIO_A["u2"], SCENARIO_A["obstacle"])
    run(engine, 2.0)
    engine.switch_scene("corridor_lab")
    snap = engine.auto_mast.snapshot()
    assert snap["mode"] == "off" and snap["phase"] == "OFF" and snap["episode_count"] == 0
    assert engine.terminals["ugv_01"].allow_high_mast_travel is False
    print("[场景切换] 控制器复位到冻结脚本模式，episode 清空")


def test_api_mode_endpoint():
    from fastapi import HTTPException

    from backend import main

    try:
        result = main.set_auto_mast_mode(main.AutoMastModeRequest(mode="monitor"))
        assert result["mode"] == "monitor" and "演示质量门限" in result["threshold_label"]
        payload = main._build_telemetry_payload([], 0.0)
        assert payload["auto_mast"]["mode"] == "monitor"
        # 非法门限关系 → 400
        try:
            main.set_auto_mast_mode(main.AutoMastModeRequest(
                mode="auto", config={"trigger_snr_db": 70.0}))
            raise AssertionError("非法门限应返回 400")
        except HTTPException as exc:
            assert exc.status_code == 400, exc
        # 占用冲突 → 409
        main.engine.link_compare = SimpleNamespace(active=True)
        try:
            main.set_auto_mast_mode(main.AutoMastModeRequest(mode="auto"))
            raise AssertionError("占用冲突应返回 409")
        except HTTPException as exc:
            assert exc.status_code == 409, exc
        finally:
            main.engine.link_compare = None
    finally:
        main.engine.set_auto_mast_mode("off")
    print("[API] POST /api/v1/auto-mast/mode 正常/400/409 与 telemetry auto_mast 键均正确")


def test_charge_return_and_external_task_recorded_only():
    """返航充电 / 上位平台任务不接管：仅记录，不停车不升杆。"""
    engine = make_engine(SCENARIO_A["u1"], SCENARIO_A["u2"], SCENARIO_A["obstacle"])
    engine.assign_task("ugv_01", TaskRequest(task_type=TaskType.AUTO_CHARGE, waypoints=[]))
    assert run_until(engine, lambda e: len(e.auto_mast.episodes) >= 1, max_s=20.0)
    ep = latest(engine)
    assert "返航充电" in (ep["note"] or "") and ep["mast_raise_count"] == 0
    assert engine.terminals["ugv_01"].state != TaskState.PAUSED

    engine = make_engine(SCENARIO_A["u1"], SCENARIO_A["u2"], SCENARIO_A["obstacle"])
    assign(engine, SCENARIO_A["waypoints"])
    engine.external_terms["ugv_01"] = "EXT_TASK_1"
    assert run_until(engine, lambda e: len(e.auto_mast.episodes) >= 1, max_s=20.0)
    ep = latest(engine)
    assert "上位平台" in (ep["note"] or "") and ep["mast_raise_count"] == 0
    assert engine.terminals["ugv_01"].state != TaskState.PAUSED
    print("[不接管] 返航充电与上位平台任务触发时仅记录，未停车未升杆")



def _aligned_metrics(engine):
    first, second = engine.terminals["ugv_01"], engine.terminals["ugv_02"]
    for tid, (yaw, pitch) in pair_targets([first, second]).items():
        engine.terminals[tid].gimbal_yaw = yaw
        engine.terminals[tid].gimbal_pitch = pitch
    metrics = pair_metrics([first, second], engine.current_scene, engine.dynamic_obstacles)
    metrics.update(link_metrics_for_pair(metrics))
    return metrics


def test_single_vs_dual_mast_three_group_same_position():
    """1) 低杆/单端高杆/双端高杆同位置对照：实测单端恢复效果，
    不预设单端必须达到冻结双端 71.29 dB 或改善 15 dB。"""
    cases = [
        ("自主停车位", (17.25, 7.75), (24.5, 7.5), (20.0, 7.0, 1.2, 1.6)),
        ("冻结点位", (20.5, 8.9), (25.0, 8.9), None),
    ]
    for label, u1, u2, obstacle in cases:
        engine = SimulationEngine()
        engine.switch_scene("corridor_lab")
        first, second = engine.terminals["ugv_01"], engine.terminals["ugv_02"]
        first.pose.x, first.pose.y = u1
        second.pose.x, second.pose.y = u2
        if obstacle:
            engine.inject_obstacle(ObstacleFaultRequest(
                action="add", x=obstacle[0], y=obstacle[1], w=obstacle[2], h=obstacle[3]))
        else:
            engine.inject_obstacle(ObstacleFaultRequest(action="add"))
        results = {}
        for name, lifts in (("low", (0.8, 0.8)), ("single", (2.2, 0.8)), ("dual", (2.2, 2.2))):
            first.lift_height = first.target_lift_height = lifts[0]
            second.lift_height = second.target_lift_height = lifts[1]
            results[name] = _aligned_metrics(engine)
        low, single, dual = results["low"], results["single"], results["dual"]
        assert single["snr_db"] > low["snr_db"], (label, results)
        assert dual["snr_db"] >= single["snr_db"], (label, results)
        assert single["los_status"] == "LoS" and single["blocked_walls"] == 0
        print(f"[三组对照 {label}] 低杆 {low['snr_db']} dB {low['los_status']} / "
              f"单端高杆 {single['snr_db']} dB（改善 {single['snr_db']-low['snr_db']:.2f} dB）/ "
              f"双端高杆 {dual['snr_db']} dB（单双差 {dual['snr_db']-single['snr_db']:.2f} dB）")


def test_high_mast_permit_lifecycle_and_move_lock():
    """2) 移动锁逐项：停车可升杆、升杆/验证禁移动、恢复后当前任务高杆移动；
    模式切换/任务结束/新任务清除许可。"""
    engine, recovered, _, _, _ = run_scenario_a()
    term = engine.terminals["ugv_01"]
    assert recovered and term.allow_high_mast_travel is True
    # 模式切换清除许可，移动锁随即停车降杆。
    engine.set_auto_mast_mode("monitor")
    assert term.allow_high_mast_travel is False
    run(engine, 0.5)
    assert term.target_lift_height == 0.8, "无许可高杆移动应被移动锁降杆"
    engine.set_auto_mast_mode("off")

    # 任务结束清除许可（不跨任务继承）。
    engine, recovered, _, _, _ = run_scenario_a()
    term = engine.terminals["ugv_01"]
    assert recovered and term.allow_high_mast_travel is True
    done = run_until(engine, lambda e: e.terminals["ugv_01"].task_id is None
                     and e.terminals["ugv_01"].state == TaskState.IDLE, max_s=60.0)
    assert done and term.allow_high_mast_travel is False, (term.state, term.task_id)

    # 新任务清除许可。
    engine, recovered, _, _, _ = run_scenario_a()
    term = engine.terminals["ugv_01"]
    assert recovered and term.allow_high_mast_travel is True
    assign(engine, [(15.0, 7.5)])
    assert term.allow_high_mast_travel is False and term.target_lift_height == 0.8
    print("[移动锁] 恢复后许可置位；模式切换/任务结束/新任务均清除，移动锁降杆生效")


def test_no_move_during_raise_and_verify():
    """2) 升杆及验证期间车辆保持停车、位置不变；人工恢复也不能带高杆移动。"""
    engine = make_engine(SCENARIO_A["u1"], SCENARIO_A["u2"], SCENARIO_A["obstacle"])
    assign(engine, SCENARIO_A["waypoints"])
    positions = []
    recovered = run_until(
        engine, lambda e: latest(e) is not None
        and latest(e)["outcome"] == "recovered_after_raise", max_s=45.0,
        on_step=lambda e: positions.append(
            (e.auto_mast.phase, round(e.terminals["ugv_01"].pose.x, 3),
             round(e.terminals["ugv_01"].pose.y, 3),
             e.terminals["ugv_01"].state, e.terminals["ugv_01"].speed_mps))
        if e.auto_mast.phase in ("RAISING", "VERIFYING") else None)
    assert recovered
    assert positions, "应记录到升杆/验证阶段"
    assert len({(x, y) for _, x, y, _, _ in positions}) == 1, positions[:3]
    assert all(state == TaskState.PAUSED and speed == 0.0
               for _, _, _, state, speed in positions)
    # 人工在升杆中恢复：控制器退出且无许可，移动锁阻止高杆行驶。
    engine = make_engine(SCENARIO_A["u1"], SCENARIO_A["u2"], SCENARIO_A["obstacle"])
    assign(engine, SCENARIO_A["waypoints"])
    assert run_until(engine, lambda e: e.auto_mast.phase == "RAISING", max_s=20.0)
    engine.execute_command("ugv_01", CommandRequest(command=CommandType.RESUME))
    term = engine.terminals["ugv_01"]
    assert engine.auto_mast.phase == "MONITORING"
    assert term.allow_high_mast_travel is False
    run(engine, 1.0)
    assert term.target_lift_height == 0.8 or term.lift_height <= 0.9
    print("[移动锁] 升杆/验证全程 PAUSED 位置不变；人工恢复后无许可、移动锁生效")


def test_verify_hysteresis_timeout_and_hold_timeout():
    """3) 滞回区间长期未恢复：验证超时失败停车；仅记录超时退出并重新评估。

    第 5 步语义变化：验证失败默认先进入通信感知选点。本例关闭选点
    开关验证第 2 步原 FAILED_HOLD 语义；开启时选点恢复的对照见
    test_position_selection.py 与本例末尾。
    """
    # 单端高杆实测 66.98 dB，恢复门限设 68 dB 时落在滞回区间。
    engine, _, _, _, _ = run_scenario_a(
        config={"recovery_snr_db": 68.0, "position_selection_enabled": 0.0})
    failed = run_until(engine, lambda e: e.auto_mast.phase == "FAILED_HOLD", max_s=30.0)
    term, ep = engine.terminals["ugv_01"], latest(engine)
    assert failed, ep
    assert 60.0 < ep["snr_after_db"] <= 68.0, ep
    assert term.state == TaskState.PAUSED and term.allow_high_mast_travel is False
    print(f"[滞回验证超时] SNR {ep['snr_after_db']} dB 滞回区间，验证超时 FAILED_HOLD 停车")

    # IDLE 仅记录长期低质量：超时退出、冷却后重新触发，不无限挂起。
    engine = make_engine(SCENARIO_A["u1"], SCENARIO_A["u2"], SCENARIO_A["obstacle"],
                         config={"triggered_hold_timeout_s": 3.0, "cooldown_s": 1.0})
    timed_out = run_until(
        engine, lambda e: latest(e) is not None
        and latest(e)["outcome"] == "hold_timeout_unrecovered", max_s=20.0)
    assert timed_out, latest(engine)
    retriggered = run_until(engine, lambda e: len(e.auto_mast.episodes) >= 2, max_s=20.0)
    assert retriggered, engine.auto_mast.episodes
    print("[仅记录超时] 长期未恢复超时退出，冷却后重新监测并再次触发")

    # 第 5 步对照：同一滞回场景开启选点（默认），验证失败后选点移动恢复。
    engine, _, _, _, _ = run_scenario_a(config={"recovery_snr_db": 68.0})
    recovered = run_until(
        engine,
        lambda e: latest(e) is not None
        and latest(e)["outcome"] == "recovered_after_position_selection",
        max_s=90.0)
    ep = latest(engine)
    assert recovered, ep
    assert ep["position_selection"]["retest_snr_db"] > 68.0, ep
    print(f"[滞回选点恢复] 选点 {ep['position_selection']['selected']} "
          f"复测 {ep['position_selection']['retest_snr_db']} dB > 68 dB")


def test_stopping_and_raise_second_timeout_and_data_invalid():
    """3) 停稳超时、升杆重试后仍超时、数据失效超时均退出/失败停车。"""
    # 停稳超时：暂停动作失效（模拟），超时判失败并尽力停车。
    engine = make_engine(SCENARIO_A["u1"], SCENARIO_A["u2"], SCENARIO_A["obstacle"],
                         config={"stopping_timeout_s": 1.0})
    term = engine.terminals["ugv_01"]
    original_pause = term.pause
    term.pause = lambda: None
    assign(engine, SCENARIO_A["waypoints"])
    failed = run_until(engine, lambda e: e.auto_mast.phase == "FAILED_HOLD", max_s=20.0)
    ep = latest(engine)
    assert failed and "未停稳" in ep["failure_reason"], ep
    term.pause = original_pause
    assert term.allow_high_mast_travel is False
    print(f"[停稳超时] {ep['failure_reason']}，FAILED_HOLD")

    # 升杆两次超时：重试一次后判失败。
    engine = make_engine(SCENARIO_A["u1"], SCENARIO_A["u2"], SCENARIO_A["obstacle"],
                         config={"raise_timeout_s": 2.0})
    assign(engine, SCENARIO_A["waypoints"])
    assert run_until(engine, lambda e: e.auto_mast.phase == "RAISING", max_s=20.0)
    term = engine.terminals["ugv_01"]
    failed = False
    for _ in range(int(15.0 / DT)):
        term.target_lift_height = 0.8
        engine.step(DT)
        if engine.auto_mast.phase == "FAILED_HOLD":
            failed = True
            break
    ep = latest(engine)
    assert failed and ep["mast_raise_count"] == 2, ep
    assert term.state == TaskState.PAUSED and term.allow_high_mast_travel is False
    print(f"[升杆二次超时] 共 {ep['mast_raise_count']} 次，FAILED_HOLD 停车")

    # 数据失效：升杆中 SNR 变为 NaN，持续超时判失败，不误判恢复。
    engine = make_engine(SCENARIO_A["u1"], SCENARIO_A["u2"], SCENARIO_A["obstacle"],
                         config={"data_timeout_s": 1.0})
    assign(engine, SCENARIO_A["waypoints"])
    assert run_until(engine, lambda e: e.auto_mast.phase == "RAISING", max_s=20.0)
    engine.auto_mast._measure = lambda: {
        "snr_db": float("nan"), "los_status": "NLoS", "blocked_walls": 1,
        "align_ok": True}
    failed = run_until(engine, lambda e: e.auto_mast.phase == "FAILED_HOLD", max_s=10.0)
    ep = latest(engine)
    term = engine.terminals["ugv_01"]
    assert failed and "数据失效" in ep["failure_reason"], ep
    assert engine.auto_mast.snapshot()["data_valid"] is False
    assert term.state == TaskState.PAUSED and term.allow_high_mast_travel is False
    print(f"[数据失效] {ep['failure_reason']}")


def test_highest_mast_redegrade_fails_parked():
    """3) 最高杆再次恶化：已在 2.2 m 仍低于触发门限，验证失败保持停车清许可。"""
    engine = make_engine(SCENARIO_A["u1"], SCENARIO_A["u2"], SCENARIO_A["obstacle"])
    assign(engine, [(17.5, 7.5), (23.0, 8.6)])
    recovered = run_until(
        engine, lambda e: latest(e) is not None
        and latest(e)["outcome"] == "recovered_after_raise", max_s=45.0)
    term = engine.terminals["ugv_01"]
    assert recovered and term.lift_height >= 2.19 and term.allow_high_mast_travel is True
    # 参考端移到 3 m 高墙后模拟再次恶化（几何变化，非固定点位逻辑）。
    ref = engine.terminals["ugv_02"]
    ref.pose.x, ref.pose.y = term.pose.x, 3.0
    failed = run_until(engine, lambda e: e.auto_mast.phase == "FAILED_HOLD", max_s=45.0)
    ep = latest(engine)
    assert failed, ep
    assert ep["mast_before_m"] >= 2.19 and ep["snr_after_db"] <= 65.0, ep
    assert term.state == TaskState.PAUSED and term.speed_mps == 0.0
    assert term.allow_high_mast_travel is False
    print(f"[最高杆再恶化] 杆高 {ep['mast_before_m']} m SNR {ep['snr_after_db']} dB，"
          f"FAILED_HOLD 停车清许可")


def test_cooldown_parallel_moving_no_repeat():
    """4) 恢复后立即续行，冷却与行驶并行，航点进度不重复不回退。"""
    engine = make_engine(SCENARIO_A["u1"], SCENARIO_A["u2"], SCENARIO_A["obstacle"])
    assign(engine, SCENARIO_A["waypoints"])
    track = []

    def on_step(e):
        term = e.terminals["ugv_01"]
        track.append((e.sim_time_s, e.auto_mast.phase, term.state,
                      term.current_wp_idx, term.pose.x, term.pose.y))

    recovered = run_until(
        engine, lambda e: latest(e) is not None
        and latest(e)["outcome"] == "recovered_after_raise",
        max_s=45.0, on_step=on_step)
    assert recovered
    term = engine.terminals["ugv_01"]
    assert engine.auto_mast.phase == "COOLDOWN"
    assert term.state == TaskState.MOVING, "恢复后应立即继续原任务，不等冷却"
    start = (term.pose.x, term.pose.y)
    run_until(engine, lambda e: False, max_s=2.0, on_step=on_step)
    assert engine.auto_mast.phase == "COOLDOWN", "2 s 时仍在 3 s 冷却内"
    moved = abs(term.pose.x - start[0]) + abs(term.pose.y - start[1])
    assert moved > 0.1 and term.lift_height >= 2.19, (start, term.pose.x, term.pose.y)
    wp_seq = [wp for _, _, _, wp, _, _ in track]
    assert wp_seq == sorted(wp_seq), "航点进度不得回退/重复"
    assert len(engine.auto_mast.episodes) == 1
    print(f"[冷却并行] 恢复即 MOVING，冷却中已移动 {moved:.2f} m 保持高杆，航点不回退")


def test_monitor_vs_auto_same_condition_stats():
    """5) 仅监测 vs 自动恢复同条件对照：低质量时长/占比/完成时间/额外停车。"""
    stats = {}
    for mode in ("monitor", "auto"):
        engine = make_engine(SCENARIO_A["u1"], SCENARIO_A["u2"],
                             SCENARIO_A["obstacle"], mode=mode)
        term = engine.terminals["ugv_01"]
        start = engine.sim_time_s
        assign(engine, SCENARIO_A["waypoints"])
        low60 = low65 = paused = total = 0.0
        for _ in range(int(180.0 / DT)):
            engine.step(DT)
            total += DT
            metrics = engine.auto_mast.snapshot()["metrics"]
            if metrics and metrics["align_ok"]:
                if metrics["snr_db"] < 60.0:
                    low60 += DT
                if metrics["snr_db"] <= 65.0:
                    low65 += DT
            if term.state == TaskState.PAUSED:
                paused += DT
            if term.task_id is None and term.state == TaskState.IDLE:
                break
        assert term.task_id is None and term.state == TaskState.IDLE, (mode, term.state)
        stats[mode] = {
            "completion_s": round(engine.sim_time_s - start, 2),
            "low_below_trigger_s": round(low60, 2),
            "low_below_recovery_s": round(low65, 2),
            "low_ratio_pct": round(100.0 * low65 / total, 1) if total else 0.0,
            "extra_stop_s": round(paused, 2),
        }
    assert stats["monitor"]["extra_stop_s"] == 0.0
    assert stats["auto"]["extra_stop_s"] > 0.0
    print(f"[同条件对照] monitor={stats['monitor']} auto={stats['auto']}")

if __name__ == "__main__":
    tests = [value for name, value in sorted(globals().items())
             if name.startswith("test_") and callable(value)]
    for fn in tests:
        fn()
        print(f"[PASS] {fn.__name__}")
    print(f"All {len(tests)} auto-mast test cases passed.")
