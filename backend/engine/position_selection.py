"""通信感知选点（VTS 第 5 步）：升杆无效后在附近候选位置中选较优位置。

规则策略，不做复杂联合优化/强化学习。候选由算法实时计算：停车点附近
规则网格 → 地形/足迹/终端间距排除 → 复用既有 pair_metrics +
link_metrics_for_pair 预测 SNR（不新增链路公式、不改冻结参数/模型）
→ Dijkstra 距离场筛选可达 → 评分排序 → 既有 A* find_path 验证
停车点→候选 与 候选→原航点 两段可达且路径采样无碰撞。

评分：score = min(预测高杆SNR, 恢复门限+2 dB) − 0.35×移动路径长
− 0.15×候选→原航点路径长。SNR 超过恢复门限+2 后饱和计分，够用
即可，不为多几 dB 多跑远路。门限为演示质量门限（相对门限，非真实
中断）；100 Mbps 仅模型封顶，选点看 SNR 不看速率。
"""
from __future__ import annotations

import copy
import heapq
import math
from typing import Any, Dict, List, Optional, Tuple

from backend.engine.antenna_alignment import pair_metrics, pair_targets
from backend.engine.link_model import link_metrics_for_pair
from backend.engine.pathfinder import TerrainUnreachableError, find_path
from backend.engine.scene_loader import ALLOWED_TERRAINS, TERRAIN_COST
from backend.models import TerminalType

# 评分权重（规则策略参数，单位 dB/m；见模块说明）。
SNR_CAP_MARGIN_DB = 2.0
LAMBDA_TRAVEL_DB_PER_M = 0.35
LAMBDA_RETURN_DB_PER_M = 0.15
FOOTPRINT_RADIUS_M = 0.5
MIN_TRAVEL_M = 0.5
MAX_ASTAR_ATTEMPTS = 60
TOP_CANDIDATES_KEPT = 8


def _hypothetical_pair(scene, obstacles, adaptive, reference, x, y, mast_m):
    """假设自适应端位于 (x, y)、杆高 mast_m、双端云台理想对准时的链路指标。

    只复制终端对象做几何计算，不修改真实终端状态。预测与实测同源
    （pair_metrics + link_metrics_for_pair），复测可直接对照。
    """
    a = copy.copy(adaptive)
    a.pose = copy.copy(adaptive.pose)
    a.pose.x, a.pose.y = x, y
    a.pose.z = scene.get_elevation(a.floor_idx, x, y)
    a.lift_height = mast_m
    b = copy.copy(reference)
    b.pose = copy.copy(reference.pose)
    targets = pair_targets([a, b])
    for term in (a, b):
        term.gimbal_yaw, term.gimbal_pitch = targets[term.terminal_id]
    metrics = pair_metrics([a, b], scene, obstacles)
    metrics.update(link_metrics_for_pair(metrics))
    return metrics


def _walkable(scene, obstacles, floor_idx, x, y) -> bool:
    return (0 <= x < scene.width and 0 <= y < scene.height
            and scene.get_terrain(floor_idx, x, y, obstacles)
            in ALLOWED_TERRAINS[TerminalType.UGV])


def _footprint_clear(scene, obstacles, floor_idx, x, y) -> bool:
    """候选中心 + 0.5 m 足迹半径 8 方向采样均可通行（防车身贴墙/穿模）。"""
    if not _walkable(scene, obstacles, floor_idx, x, y):
        return False
    for angle in range(0, 360, 45):
        ox = FOOTPRINT_RADIUS_M * math.cos(math.radians(angle))
        oy = FOOTPRINT_RADIUS_M * math.sin(math.radians(angle))
        if not _walkable(scene, obstacles, floor_idx, x + ox, y + oy):
            return False
    return True


def _distance_field(scene, obstacles, floor_idx, start_x, start_y):
    """与 A* 相同地形网格的 Dijkstra 距离场（8 邻域、防切角、动态障碍）。

    一次算出停车点到全场各格的路径长，用于候选可达筛选，避免逐候选
    跑 A*；最终选中路径仍由既有 find_path（A*）验证生成。
    """
    res = scene.resolution
    cols, rows = scene.cols, scene.rows
    allowed = ALLOWED_TERRAINS[TerminalType.UGV]
    costs = TERRAIN_COST[TerminalType.UGV]

    def passable(col, row):
        if not (0 <= col < cols and 0 <= row < rows):
            return None
        terrain = scene.base_terrain[floor_idx][row][col]
        if terrain not in allowed:
            return None
        if obstacles:
            wx, wy = scene.grid_to_world(col, row)
            if scene.is_blocked_by_dynamic(floor_idx, wx, wy, obstacles):
                return None
        return terrain

    sc, sr = scene.world_to_grid(start_x, start_y)
    start = None
    for radius in range(4):
        for c in range(sc - radius, sc + radius + 1):
            for r in range(sr - radius, sr + radius + 1):
                if passable(c, r) is not None:
                    start = (c, r)
                    break
            if start:
                break
        if start:
            break
    dist: Dict[Tuple[int, int], float] = {}
    if start is None:
        return dist
    dist[start] = 0.0
    heap = [(0.0, start)]
    neighbors = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
                 (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142),
                 (-1, -1, 1.4142)]
    while heap:
        cur_d, (cc, cr) = heapq.heappop(heap)
        if cur_d > dist.get((cc, cr), 1e18) + 1e-9:
            continue
        for dc, dr, step in neighbors:
            nc, nr = cc + dc, cr + dr
            terrain = passable(nc, nr)
            if terrain is None:
                continue
            if dc and dr and (passable(cc + dc, cr) is None
                              or passable(cc, cr + dr) is None):
                continue
            nd = cur_d + step * res * costs.get(terrain, 1.0)
            if nd < dist.get((nc, nr), 1e18):
                dist[(nc, nr)] = nd
                heapq.heappush(heap, (nd, (nc, nr)))
    return dist


def _path_length(path) -> float:
    return sum(math.hypot(path[i + 1][0] - path[i][0],
                          path[i + 1][1] - path[i][1])
               for i in range(len(path) - 1))


def _path_clear(scene, obstacles, floor_idx, path) -> bool:
    """A* 路径 0.1 m 采样：地形可通行且不穿动态障碍（碰撞/穿模排除）。"""
    for i in range(len(path) - 1):
        ax, ay = path[i][0], path[i][1]
        bx, by = path[i + 1][0], path[i + 1][1]
        steps = max(1, math.ceil(math.hypot(bx - ax, by - ay) / 0.1))
        for s in range(steps + 1):
            x = ax + (bx - ax) * s / steps
            y = ay + (by - ay) * s / steps
            if not _walkable(scene, obstacles, floor_idx, x, y):
                return False
    return True


def score_candidate(predicted_snr_high_db, travel_m, return_m, recovery_snr_db):
    return (min(predicted_snr_high_db, recovery_snr_db + SNR_CAP_MARGIN_DB)
            - LAMBDA_TRAVEL_DB_PER_M * travel_m
            - LAMBDA_RETURN_DB_PER_M * return_m)


def evaluate_candidates(scene, obstacles, adaptive, reference, peers, *,
                        recovery_snr_db, target_mast_m, grid_step_m,
                        max_travel_m, snr_margin_db, return_goal):
    """实时计算候选并选出最优可达点。peers=[(x,y,floor_idx,min_gap_m)]。

    return_goal=(x,y,floor_idx) 原任务当前航点（可为 None）；候选须能
    从候选点 A* 返回该航点，保证恢复后可续行原任务。返回 dict 含
    selected（含内部 _path，调用方剥离后入 episode）、top_candidates
    评分表与各阶段计数（无解原因可复核）。
    """
    floor_idx = adaptive.floor_idx
    start_x, start_y = adaptive.pose.x, adaptive.pose.y
    counts = {"grid_cells": 0, "walkable_cells": 0,
              "predicted_feasible": 0, "reachable_screened": 0,
              "astar_attempts": 0, "astar_verified": 0}
    field = _distance_field(scene, obstacles, floor_idx, start_x, start_y)
    prelim = []
    step = float(grid_step_m)
    # 网格与场景分辨率格中心对齐（0.5 m 时为 .25/.75…），只评估
    # 停车点 max_travel 半径圆盘内（路径长必 ≥ 直线距，圆盘外必超界）。
    gx = step / 2.0
    while gx < scene.width:
        gy = step / 2.0
        while gy < scene.height:
            if math.hypot(gx - start_x, gy - start_y) <= max_travel_m:
                counts["grid_cells"] += 1
                if _footprint_clear(scene, obstacles, floor_idx, gx, gy) and all(
                        floor_idx != pf or math.hypot(gx - px, gy - py) >= gap
                        for px, py, pf, gap in peers):
                    counts["walkable_cells"] += 1
                    metrics = _hypothetical_pair(
                        scene, obstacles, adaptive, reference, gx, gy,
                        target_mast_m)
                    if metrics["snr_db"] > recovery_snr_db + snr_margin_db:
                        counts["predicted_feasible"] += 1
                        col, row = scene.world_to_grid(gx, gy)
                        cell_dist = field.get((col, row))
                        if cell_dist is not None:
                            cell_x, cell_y = scene.grid_to_world(col, row)
                            travel = cell_dist + math.hypot(gx - cell_x,
                                                            gy - cell_y)
                            if MIN_TRAVEL_M <= travel <= max_travel_m:
                                counts["reachable_screened"] += 1
                                prelim.append({
                                    "x": round(gx, 3), "y": round(gy, 3),
                                    "predicted_snr_high_db": metrics["snr_db"],
                                    "los_status": metrics["los_status"],
                                    "blocked_walls": metrics["blocked_walls"],
                                    "_travel_screen_m": travel,
                                })
            gy += step
        gx += step

    # 预评分（返回距离暂以直线距近似）排序后逐个 A* 精确验证。
    def prelim_score(cand):
        ret = (math.hypot(cand["x"] - return_goal[0],
                          cand["y"] - return_goal[1])
               if return_goal else 0.0)
        return score_candidate(cand["predicted_snr_high_db"],
                               cand["_travel_screen_m"], ret, recovery_snr_db)

    prelim.sort(key=prelim_score, reverse=True)
    verified = []
    for cand in prelim:
        if counts["astar_attempts"] >= MAX_ASTAR_ATTEMPTS:
            break
        counts["astar_attempts"] += 1
        try:
            path = find_path(scene, TerminalType.UGV,
                             (start_x, start_y, floor_idx),
                             (cand["x"], cand["y"], floor_idx), obstacles)
            travel = _path_length(path)
            if not (MIN_TRAVEL_M <= travel <= max_travel_m):
                continue
            if not _path_clear(scene, obstacles, floor_idx, path):
                continue
            return_m = 0.0
            if return_goal is not None:
                back = find_path(scene, TerminalType.UGV,
                                 (cand["x"], cand["y"], floor_idx),
                                 return_goal, obstacles)
                return_m = _path_length(back)
                if not _path_clear(scene, obstacles, floor_idx, back):
                    continue
        except TerrainUnreachableError:
            continue
        low = _hypothetical_pair(scene, obstacles, adaptive, reference,
                                 cand["x"], cand["y"], 0.8)
        entry = {
            "x": cand["x"], "y": cand["y"],
            "predicted_snr_high_db": cand["predicted_snr_high_db"],
            "predicted_snr_low_db": low["snr_db"],
            "los_status": cand["los_status"],
            "blocked_walls": cand["blocked_walls"],
            "path_length_m": round(travel, 2),
            "return_length_m": round(return_m, 2),
            "score": round(score_candidate(
                cand["predicted_snr_high_db"], travel, return_m,
                recovery_snr_db), 2),
            "_path": path,
        }
        verified.append(entry)
        counts["astar_verified"] += 1
        # 已验证数足够且预评分上限不可能超过当前最优精确分时可提前停：
        # 预评分用直线返回距（≤实际返回长）且筛选移动距近似，故只作
        # 保守上限需加余量；为确定性与评分表完整，固定验证至上限或
        # 候选耗尽中较小者，但至少验证满 Top 榜单长度。
        if len(verified) >= TOP_CANDIDATES_KEPT and \
                counts["astar_attempts"] >= 24:
            break

    verified.sort(key=lambda c: c["score"], reverse=True)
    for rank, entry in enumerate(verified, 1):
        entry["rank"] = rank
    selected = verified[0] if verified else None
    top = [{k: v for k, v in entry.items() if not k.startswith("_")}
           for entry in verified[:TOP_CANDIDATES_KEPT]]
    return {
        "selected": selected,
        "top_candidates": top,
        "counts": counts,
        "grid_step_m": step,
        "max_travel_m": max_travel_m,
        "snr_margin_db": snr_margin_db,
        "score_formula": (
            f"score=min(预测高杆SNR, 恢复门限+{SNR_CAP_MARGIN_DB:.0f}dB)"
            f"−{LAMBDA_TRAVEL_DB_PER_M}×移动路径长"
            f"−{LAMBDA_RETURN_DB_PER_M}×返回原航点长"),
    }


def compute_heatmap(scene, obstacles, adaptive, reference, *, step_m,
                    mast_m, sim_time_s, trigger_snr_db, recovery_snr_db):
    """覆盖热力图网格（后端计算，前端只着色）。

    契约（第 4 步预留）：规则网格 [{x,y,snr_db,los_status,
    blocked_walls,walkable}]，坐标系与场景 JSON 一致 (x,y,z-up)；
    假设自适应端位于格点、杆高 mast_m、双端云台理想对准，参考端
    为当前位置。附 sim_time_s（统一仿真时间）防与实时 SNR 混淆。
    """
    floor_idx = adaptive.floor_idx
    cells: List[Dict[str, Any]] = []
    step = max(float(step_m), 4.0 if scene.scene_id == 'open_range' else 0.0)
    gx = step / 2.0
    while gx < scene.width:
        gy = step / 2.0
        while gy < scene.height:
            metrics = _hypothetical_pair(scene, obstacles, adaptive,
                                         reference, gx, gy, mast_m)
            cells.append({
                "x": round(gx, 3), "y": round(gy, 3),
                "snr_db": metrics["snr_db"],
                "los_status": metrics["los_status"],
                "blocked_walls": metrics["blocked_walls"],
                "walkable": _walkable(scene, obstacles, floor_idx, gx, gy),
            })
            gy += step
        gx += step
    return {
        "scene_id": scene.scene_id,
        "sim_time_s": round(sim_time_s, 2),
        "step_m": step,
        "mast_m": mast_m,
        "floor_idx": floor_idx,
        "adaptive_terminal_id": adaptive.terminal_id,
        "reference_terminal_id": reference.terminal_id,
        "reference_position": {"x": round(reference.pose.x, 3),
                               "y": round(reference.pose.y, 3)},
        "trigger_snr_db": trigger_snr_db,
        "recovery_snr_db": recovery_snr_db,
        "threshold_label": "演示质量门限（相对质量门限，非真实中断门限）",
        "note": "后端网格预测（假设杆高与双端理想对准），前端只着色；"
                "100 Mbps 仅模型封顶，参数模型假设·未核实。",
        "cells": cells,
    }
