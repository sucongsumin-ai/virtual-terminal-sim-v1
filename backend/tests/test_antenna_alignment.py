"""数墙测试（第二阶段 P2-1）：count_blockers 按足迹去重，blocked() 留作兼容壳。"""
from __future__ import annotations

import sys
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from backend.engine.antenna_alignment import blocked, count_blockers, pair_metrics
from backend.engine.simulator import SimulationEngine
from backend.models import DynamicObstacle, ObstacleFaultRequest


def _fake_scene(structures):
    return SimpleNamespace(scene_id="corridor_lab", structures=structures)


def test_observation_window_counts_one() -> None:
    """Lab-101 观测窗：墙（0–1.0 m）+ 高窗（1.0–2.4 m）同一足迹，只计 1 堵。"""
    scene = _fake_scene([
        {"type": "wall", "floor_idx": 0, "x": 10, "y": 5.55, "w": 2.8, "h": 0.2,
         "z": 0, "height_z": 1, "blocks": True},
        {"type": "high_window", "floor_idx": 0, "x": 10, "y": 5.55, "w": 2.8, "h": 0.2,
         "z": 1, "height_z": 1.4, "blocks": True},
    ])
    # 低杆射线（板面中心 0.89 m）穿墙段；高杆射线（2.2 m）穿高窗段；都是同一面墙。
    assert count_blockers((11, 4, 0.89), (11, 7, 0.89), scene, []) == 1
    assert count_blockers((11, 4, 2.2), (11, 7, 2.2), scene, []) == 1
    assert blocked((11, 4, 0.89), (11, 7, 0.89), scene, [])


def test_two_independent_walls_count_two() -> None:
    """两堵独立墙（不同足迹）计 2 堵。"""
    scene = _fake_scene([
        {"type": "wall", "floor_idx": 0, "x": 10, "y": 5.55, "w": 2.8, "h": 0.2,
         "z": 0, "height_z": 3, "blocks": True},
        {"type": "wall", "floor_idx": 0, "x": 10, "y": 6.5, "w": 2.8, "h": 0.2,
         "z": 0, "height_z": 3, "blocks": True},
    ])
    assert count_blockers((11, 4, 1.5), (11, 8, 1.5), scene, []) == 2
    assert blocked((11, 4, 1.5), (11, 8, 1.5), scene, [])


def test_glass_partition_and_base_wall_count_one() -> None:
    """玻璃隔断 + 其 0.05 m 底墙同一足迹，只计 1 堵。"""
    scene = _fake_scene([
        {"type": "wall", "floor_idx": 0, "x": 10.2, "y": 9.25, "w": 2.7, "h": 0.2,
         "z": 0, "height_z": 0.05, "blocks": True},
        {"type": "glass_partition", "floor_idx": 0, "x": 10.2, "y": 9.25, "w": 2.7, "h": 0.2,
         "z": 0.05, "height_z": 2.4, "blocks": True},
    ])
    assert count_blockers((11, 8, 1.0), (11, 10, 1.0), scene, []) == 1


def test_dynamic_obstacle_counts_one_each() -> None:
    """动态障碍物每个计 1 堵；不在射线上的不计。"""
    scene = _fake_scene([])
    one = DynamicObstacle(id="OBS_A", x=11, y=6, z=0, w=1.2, h=0.8)
    other = DynamicObstacle(id="OBS_B", x=20, y=6, z=0, w=1.2, h=0.8)
    assert count_blockers((11, 4, 0.89), (11, 8, 0.89), scene, [one]) == 1
    assert count_blockers((11, 4, 0.89), (11, 8, 0.89), scene, [one, other]) == 1
    assert count_blockers((11, 4, 2.2), (11, 8, 2.2), scene, [one]) == 0


def test_blocked_is_count_greater_than_zero() -> None:
    """blocked() 是 count_blockers() > 0 的兼容壳，二者永不同。"""
    scene = _fake_scene([
        {"type": "wall", "floor_idx": 0, "x": 10, "y": 5.55, "w": 2.8, "h": 0.2,
         "z": 0, "height_z": 3, "blocks": True},
    ])
    for start, end in (((11, 4, 1.5), (11, 8, 1.5)), ((0, 0, 1.5), (1, 1, 1.5)),
                       ((11, 4, 3.5), (11, 8, 3.5))):
        assert blocked(start, end, scene, []) == (count_blockers(start, end, scene, []) > 0)


def test_frozen_compare_points_wall_count() -> None:
    """对比演示冻结点位（真实场景）：低杆穿 1 堵（NLoS），高杆 0 堵（LoS）。"""
    engine = SimulationEngine()
    engine.switch_scene("corridor_lab")
    engine.inject_obstacle(ObstacleFaultRequest(action="add"))
    first, second = engine.terminals["ugv_01"], engine.terminals["ugv_02"]
    first.pose.x, first.pose.y = 20.5, 8.9
    second.pose.x, second.pose.y = 25.0, 8.9
    for lift, expected_walls, expected_los in ((0.8, 1, "NLoS"), (2.2, 0, "LoS")):
        first.lift_height = second.lift_height = lift
        first.target_lift_height = second.target_lift_height = lift
        metrics = pair_metrics([first, second], engine.current_scene, engine.dynamic_obstacles)
        assert metrics["blocked_walls"] == expected_walls, metrics
        assert metrics["los_status"] == expected_los, metrics


def test_stairwell_regression() -> None:
    """stairwell_2f 回归：穿墙计数与 blocked() 一致，高空射线 0 堵。"""
    engine = SimulationEngine()
    for scene_id in ("corridor_lab", "stairwell_2f"):
        engine.switch_scene(scene_id)
        scene = engine.current_scene
        wall = next(s for s in scene.structures if s["type"] == "wall" and s.get("blocks", True))
        cx, cy = wall["x"] + wall["w"] / 2, wall["y"] + wall["h"] / 2
        mid_z = wall.get("z", 0) + wall.get("height_z", 3.0) / 2
        count = count_blockers((cx - 5, cy, mid_z), (cx + 5, cy, mid_z), scene, [])
        assert count >= 1
        assert blocked((cx - 5, cy, mid_z), (cx + 5, cy, mid_z), scene, [])
        assert count_blockers((cx - 5, cy, 12.0), (cx + 5, cy, 12.0), scene, []) == 0
        assert not blocked((cx - 5, cy, 12.0), (cx + 5, cy, 12.0), scene, [])


if __name__ == "__main__":
    tests = [
        test_observation_window_counts_one,
        test_two_independent_walls_count_two,
        test_glass_partition_and_base_wall_count_one,
        test_dynamic_obstacle_counts_one_each,
        test_blocked_is_count_greater_than_zero,
        test_frozen_compare_points_wall_count,
        test_stairwell_regression,
    ]
    for fn in tests:
        fn()
        print(f"[PASS] {fn.__name__}")
    print(f"All {len(tests)} wall-count test cases passed.")
