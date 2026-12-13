"""VTS 第 4 步实时展示后端验收：事件仿真时间 / 遮挡交点 / link_state 同源。

口径：只增字段与只读快照；冻结参数/场景/自动升杆策略不变；
100 Mbps 仅模型封顶；56.29 dB 为“中”且触发恢复、非真实中断；
pair_alignment 仍只在双车对齐模式下存在（第 2 步口径）。
"""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from backend.engine.antenna_alignment import (
    blockers_detail, count_blockers, pair_targets)
from backend.engine.simulator import SimulationEngine
from backend.models import ObstacleFaultRequest

DT = 0.05


def run(engine, seconds):
    for _ in range(int(round(seconds / DT))):
        engine.step(DT)


def frozen_engine(lift_a=0.8, lift_b=0.8):
    """冻结点位 + 冻结临时箱 + 双端云台对准（与第 2/8 步回归同口径）。"""
    engine = SimulationEngine()
    engine.switch_scene("corridor_lab")
    engine.inject_obstacle(ObstacleFaultRequest(action="add"))
    first, second = engine.terminals["ugv_01"], engine.terminals["ugv_02"]
    first.pose.x, first.pose.y = 20.5, 8.9
    second.pose.x, second.pose.y = 25.0, 8.9
    first.lift_height = first.target_lift_height = lift_a
    second.lift_height = second.target_lift_height = lift_b
    for tid, (yaw, pitch) in pair_targets([first, second]).items():
        engine.terminals[tid].gimbal_yaw = yaw
        engine.terminals[tid].gimbal_pitch = pitch
    return engine


def test_event_sim_time_s():
    engine = SimulationEngine()
    engine.switch_scene("corridor_lab")
    run(engine, 2.0)
    evt = engine.emit_event("STATE_CHANGE", "TEST_TICK", None, "测试事件", {})
    assert abs(evt.sim_time_s - engine.sim_time_s) <= 0.01
    assert evt.sim_time_s >= 2.0
    assert evt.timestamp_ms > 0  # 墙钟保留
    dumped = evt.model_dump()
    assert "sim_time_s" in dumped and "timestamp_ms" in dumped
    print(f"[sim_time] 事件 sim_time_s={evt.sim_time_s} 与引擎时钟一致，墙钟保留")


def test_blockers_detail_frozen_point():
    engine = frozen_engine(0.8, 0.8)
    link = engine.link_display_snapshot()
    assert abs(link["snr_db"] - 56.29) <= 0.01 and link["link_grade"] == "中"
    assert link["los_status"] == "NLoS" and link["blocked_walls"] == 1
    assert len(link["blockers"]) == 1
    b = link["blockers"][0]
    assert b["kind"] == "dynamic_obstacle" and b["blocker_id"]
    assert b["label"] == "走廊南侧临时箱"
    assert abs(b["top_z"] - 1.05) <= 0.001 and b["base_z"] == 0.0
    # 交点落在临时箱入射面上（箱体 x 向 21.65–22.85，射线沿 y=8.9）。
    assert abs(b["x"] - 21.65) <= 0.01 and abs(b["y"] - 8.9) <= 0.01
    assert 0.8 < b["z"] < 1.05  # 交点高度在顶高之下，即被挡住
    # 双端升杆 2.2 m：LoS，交点消失，冻结数 71.29 优。
    engine2 = frozen_engine(2.2, 2.2)
    link2 = engine2.link_display_snapshot()
    assert abs(link2["snr_db"] - 71.29) <= 0.01 and link2["link_grade"] == "优"
    assert link2["los_status"] == "LoS" and link2["blockers"] == []
    # 自主单端升杆（只升 ugv_01）与冻结双端区分：杆高字段不同，数值如实。
    engine3 = frozen_engine(2.2, 0.8)
    link3 = engine3.link_display_snapshot()
    assert link3["ugv_01_mast_m"] == 2.2 and link3["ugv_02_mast_m"] == 0.8
    assert link3["los_status"] == "LoS" and link3["blockers"] == []
    print(f"[blockers] 冻结交点 {b}；升杆后交点消失；单端 SNR {link3['snr_db']}")


def test_blockers_count_consistency_and_stacked_wall():
    engine = SimulationEngine()
    engine.switch_scene("corridor_lab")
    scene = engine.current_scene
    # 射线穿 Lab-101 观测窗叠段墙（同足迹多段）：只计 1 堵；
    # 顶高取同足迹阻挡段并集（墙 0–1.0 + 高窗 1.0–2.4，2.4 以上段 blocks=False）。
    start, end = (11.4, 4.0, 1.5), (11.4, 7.0, 1.5)
    detail = blockers_detail(start, end, scene, [])
    assert count_blockers(start, end, scene, []) == len(detail)
    window = [b for b in detail if b["label"] == "Lab-101 观测窗"]
    assert len(window) == 1, detail
    assert abs(window[0]["top_z"] - 2.4) <= 0.01
    assert abs(window[0]["y"] - 5.55) <= 0.01  # 入射面
    # 多个方向上计数与明细长度恒等。
    for start, end in [((2, 7.5, 0.9), (35, 7.5, 0.9)),
                       ((5, 2, 2.2), (30, 13, 0.9)),
                       ((20.5, 8.9, 0.89), (25.0, 8.9, 0.89))]:
        assert count_blockers(start, end, scene, []) == \
            len(blockers_detail(start, end, scene, []))
    print("[blockers] 叠段墙去重 1 堵、顶高并集；计数与明细恒等")


def test_link_state_off_mode_and_controller_consistency():
    engine = SimulationEngine()
    engine.switch_scene("corridor_lab")
    run(engine, 1.0)
    # 冻结脚本模式：pair_alignment 仍为 None（第 2 步口径），link_state 可展示。
    assert engine.pair_alignment is None
    snap = engine.get_snapshot()
    assert snap["link_state"]["snr_db"] is not None
    assert snap["link_state"]["sim_time_s"] == snap["sim_time_s"]
    # 非对准模式 + 自动升杆 auto：曲线源 link_state 与控制器 metrics 同源一致。
    engine.set_auto_mast_mode("auto")
    run(engine, 3.0)  # 云台对准、控制器采样
    assert engine.alignment_mode == "off" and engine.pair_alignment is None
    ctrl = engine.auto_mast.snapshot()["metrics"]
    link = engine.link_display_snapshot()
    assert ctrl is not None
    for key in ("snr_db", "los_status", "blocked_walls", "link_grade"):
        assert ctrl[key] == link[key], (key, ctrl, link)
    assert ctrl["blockers"] == link["blockers"]
    print(f"[link_state] off 模式可展示；非对准 auto 下与控制器同源 "
          f"SNR {link['snr_db']} {link['los_status']}")


def test_link_flip_event_in_auto_without_alignment():
    """非对准 + 自动升杆开启时，LoS/等级翻转也产生带 sim_time_s 的事件。"""
    engine = frozen_engine(0.8, 0.8)  # NLoS 56.29 中
    engine.set_auto_mast_mode("monitor")
    run(engine, 2.0)
    flips_before = [e for e in engine.events if e.event_type == "LINK_GRADE_CHANGED"]
    # 双端升杆越过临时箱 -> LoS 优，应记一条翻转事件。
    first, second = engine.terminals["ugv_01"], engine.terminals["ugv_02"]
    first.target_lift_height = second.target_lift_height = 2.2
    run(engine, 10.0)
    flips = [e for e in engine.events if e.event_type == "LINK_GRADE_CHANGED"]
    assert len(flips) > len(flips_before), [e.summary for e in flips]
    last = flips[-1]
    assert last.payload["from_los"] == "NLoS" and last.payload["to_los"] == "LoS"
    assert last.sim_time_s > 0
    assert engine.pair_alignment is None  # 仍未写 pair_alignment
    print(f"[flip] 非对准 monitor 下翻转事件 {last.summary} @sim {last.sim_time_s}s")
