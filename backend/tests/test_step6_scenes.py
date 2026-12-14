"""第 6 步场景扩展回归：L 型转角 / 高墙隔断 / 仓库多遮挡 / 长短遮挡对照
（新增 4 套）+ 开阔距离扫描复用 campus_mixed 北主干道。

口径：corridor_lab 冻结不动；链路参数模型假设·未核实；演示质量门限
触发<60 dB 持续1s / 恢复>65 dB 持续1s（相对门限，非真实中断）。
高墙场景：单端 ugv_01 升至 2.2 m 仍穿 4.5 m 高墙、SNR 低于恢复门限，
门洞候选点 (14.5, 15.0) 路径可达且 LoS SNR 高于恢复门限，供第 5 步选点使用。
"""
from __future__ import annotations

import math
import sys
from itertools import combinations
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from backend.engine.antenna_alignment import pair_metrics, pair_targets
from backend.engine.link_model import link_metrics_for_pair
from backend.engine.pathfinder import find_path
from backend.engine.simulator import SimulationEngine
from backend.models import TaskState, TerminalType, TerrainType

NEW_SCENES = ("l_corridor", "high_wall_partition", "warehouse_racks",
              "occlusion_compare")
ALL_SCENES = {"corridor_lab", "stairwell_2f", "campus_mixed",
              "hybrid_building", *NEW_SCENES, "open_range", "fluid_lab"}


def _place(engine, tid, x, y, lift=0.8):
    term = engine.terminals[tid]
    term.pose.x, term.pose.y, term.pose.z = x, y, 0.0
    term.pose.yaw = term.pose.pitch = term.pose.roll = 0.0
    term.floor_idx = 0
    term.lift_height = term.target_lift_height = lift
    return term


def _measure(engine, p1, lift1, p2, lift2=0.8):
    a = _place(engine, "ugv_01", *p1, lift1)
    b = _place(engine, "ugv_02", *p2, lift2)
    for term, (gy, gp) in zip((a, b), pair_targets((a, b)).values()):
        term.gimbal_yaw = term.target_gimbal_yaw = gy
        term.gimbal_pitch = term.target_gimbal_pitch = gp
    pm = pair_metrics((a, b), engine.current_scene, [])
    return pm, link_metrics_for_pair(pm)


def _assert_path_clear(engine, start, goal):
    """A* 路径存在且 0.1 m 采样不落入阻挡结构足迹（无穿模）。"""
    scene = engine.current_scene
    pts = find_path(scene, TerminalType.UGV, (start[0], start[1], 0),
                    (goal[0], goal[1], 0), [])
    assert len(pts) >= 2
    blockers = [s for s in scene.structures if s.get("blocks", True)]
    for a, b in zip(pts, pts[1:]):
        seg = math.hypot(b[0] - a[0], b[1] - a[1])
        for i in range(max(1, int(seg / 0.1)) + 1):
            n = max(1, int(seg / 0.1))
            x = a[0] + (b[0] - a[0]) * i / n
            y = a[1] + (b[1] - a[1]) * i / n
            for s in blockers:
                assert not (s["x"] < x < s["x"] + s["w"]
                            and s["y"] < y < s["y"] + s["h"]), (x, y, s)


def test_all_scenes_load_switch_reset_and_spawns():
    engine = SimulationEngine()
    ids = [s["scene_id"] for s in engine.scenes.list_summaries()]
    assert set(ids) == ALL_SCENES
    assert ids[0] == "corridor_lab"  # 冻结走廊仍为默认场景
    for sid in NEW_SCENES:
        assert engine.switch_scene(sid)["scene_id"] == sid
        scene = engine.current_scene
        for tid, term in engine.terminals.items():
            spawn = scene.spawns[tid]
            assert (term.pose.x, term.pose.y) == (spawn["x"], spawn["y"])
            assert term.state == TaskState.IDLE
            assert scene.get_terrain(term.floor_idx, term.pose.x,
                                     term.pose.y) == TerrainType.FLAT_ROAD
        for a, b in combinations(engine.terminals.values(), 2):
            assert math.hypot(a.pose.x - b.pose.x, a.pose.y - b.pose.y) >= 2
        assert engine.reset_all()["scene_id"] == sid
        assert all(t.state == TaskState.IDLE for t in engine.terminals.values())


def test_l_corridor_blind_corner_and_corner_point():
    engine = SimulationEngine()
    engine.switch_scene("l_corridor")
    pm, lm = _measure(engine, (24.75, 11.0), 0.8, (16.0, 4.75))
    assert pm["los_status"] == "NLoS" and pm["blocked_walls"] == 1
    assert abs(lm["snr_db"] - 48.68) <= 0.05
    pm, lm = _measure(engine, (24.75, 11.0), 2.2, (16.0, 4.75))
    assert pm["los_status"] == "NLoS"  # 3.0 m 内侧建筑体，升杆仍穿墙
    for p2 in ((24.75, 11.0), (16.0, 4.75)):
        pm, lm = _measure(engine, (24.75, 4.75), 0.8, p2)
        assert pm["los_status"] == "LoS" and lm["snr_db"] > 65
    _assert_path_clear(engine, (5.0, 4.75), (24.75, 18.0))
    _assert_path_clear(engine, (8.5, 4.75), (24.75, 4.75))


def test_high_wall_raise_insufficient_and_candidate():
    engine = SimulationEngine()
    engine.switch_scene("high_wall_partition")
    pm, lm = _measure(engine, (7.5, 8.5), 0.8, (19.5, 8.5))
    assert pm["blocked_walls"] == 1 and pm["blockers"][0]["top_z"] == 4.5
    assert lm["snr_db"] < 60  # 触发演示质量门限
    pm, lm = _measure(engine, (7.5, 8.5), 2.2, (19.5, 8.5))
    assert pm["los_status"] == "NLoS" and pm["blocked_walls"] == 1
    assert abs(lm["snr_db"] - 47.67) <= 0.05
    assert lm["snr_db"] < 65  # 单端升至 2.2 m 仍未达恢复门限
    # 门洞候选点：路径可达 + LoS + SNR 高于恢复门限（供第 5 步）
    _assert_path_clear(engine, (7.5, 8.5), (14.5, 15.0))
    _assert_path_clear(engine, (8.5, 8.5), (19.5, 8.5))
    pm, lm = _measure(engine, (14.5, 15.0), 0.8, (19.5, 8.5))
    assert pm["los_status"] == "LoS" and pm["blocked_walls"] == 0
    assert abs(lm["snr_db"] - 66.04) <= 0.05 and lm["snr_db"] > 65


def test_warehouse_three_racks_and_same_aisle():
    engine = SimulationEngine()
    engine.switch_scene("warehouse_racks")
    pm, lm = _measure(engine, (8.0, 3.6), 0.8, (28.0, 16.6))
    assert pm["blocked_walls"] == 3 and lm["nlos_loss_db"] == 30  # 附加封顶
    assert abs(lm["snr_db"] - 26.74) <= 0.05 and lm["link_grade"] == "差"
    pm, lm = _measure(engine, (8.0, 3.6), 2.2, (28.0, 16.6))
    assert pm["blocked_walls"] == 3  # 2.4 m 货架，单端升杆仍穿 3 排
    pm, lm = _measure(engine, (8.0, 8.6), 0.8, (18.0, 8.6))
    assert pm["los_status"] == "LoS" and lm["snr_db"] > 60
    _assert_path_clear(engine, (5.0, 3.6), (28.0, 16.6))
    _assert_path_clear(engine, (8.5, 3.6), (32.5, 11.0))


def test_occlusion_compare_short_vs_long():
    engine = SimulationEngine()
    engine.switch_scene("occlusion_compare")
    pm, lm = _measure(engine, (17.0, 4.0), 0.8, (21.5, 4.0))
    assert pm["blocked_walls"] == 1 and abs(lm["snr_db"] - 56.29) <= 0.05
    pm, lm = _measure(engine, (17.0, 4.0), 2.2, (21.5, 4.0))
    assert pm["los_status"] == "LoS" and lm["snr_db"] > 65  # 短箱升杆可越
    pm, lm = _measure(engine, (20.0, 12.5), 2.2, (20.0, 7.5))
    assert pm["los_status"] == "NLoS" and lm["snr_db"] < 60  # 长墙升杆仍遮挡
    for x in (14.0, 17.0, 20.0, 23.0, 26.0):  # 沿长墙持续遮挡
        pm, lm = _measure(engine, (x, 12.5), 0.8, (20.0, 7.5))
        assert pm["los_status"] == "NLoS" and lm["snr_db"] < 60
    _assert_path_clear(engine, (5.0, 4.0), (34.0, 8.0))
    _assert_path_clear(engine, (8.5, 4.0), (20.0, 12.5))


def test_open_distance_scan_reuses_campus_north_road():
    engine = SimulationEngine()
    engine.switch_scene("campus_mixed")
    snrs = []
    for d in (5, 10, 15, 20, 30, 40, 45):
        pm, lm = _measure(engine, (52.0 - d, 5.75), 0.8, (52.0, 5.75))
        assert pm["los_status"] == "LoS" and pm["blocked_walls"] == 0
        snrs.append(lm["snr_db"])
    assert snrs == sorted(snrs, reverse=True)  # 距离越大 SNR 单调下降
    assert snrs[2] > 60 > snrs[3]  # 15 m 仍优、20 m 跌破触发门限（纯距离效应）
    _assert_path_clear(engine, (6.0, 6.0), (54.0, 6.0))
