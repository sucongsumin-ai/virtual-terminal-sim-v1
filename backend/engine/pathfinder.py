from __future__ import annotations

import heapq
import math
from typing import Callable, Dict, List, Optional, Tuple

from backend.engine.scene_loader import ALLOWED_TERRAINS, TERRAIN_COST, SceneData
from backend.models import DynamicObstacle, TerrainType, TerminalType

# Path point format: (x, y, z, floor_idx)
PathPoint = Tuple[float, float, float, int]
GridNode = Tuple[int, int, int]  # (floor_idx, col, row)

NEIGHBORS_8 = [
    (1, 0, 1.0),
    (-1, 0, 1.0),
    (0, 1, 1.0),
    (0, -1, 1.0),
    (1, 1, 1.4142),
    (1, -1, 1.4142),
    (-1, 1, 1.4142),
    (-1, -1, 1.4142),
]


class TerrainUnreachableError(Exception):
    def __init__(self, message: str, terrain: Optional[str] = None) -> None:
        super().__init__(message)
        self.code = "UNREACHABLE_TERRAIN"
        self.terrain = terrain


def _cell_passable(
    scene: SceneData,
    terminal_type: TerminalType,
    floor_idx: int,
    col: int,
    row: int,
    dynamic_obstacles: List[DynamicObstacle],
) -> Optional[TerrainType]:
    if floor_idx < 0 or floor_idx >= scene.num_floors:
        return None
    if col < 0 or col >= scene.cols or row < 0 or row >= scene.rows:
        return None
    terrain = scene.base_terrain[floor_idx][row][col]
    if terrain not in ALLOWED_TERRAINS[terminal_type]:
        return None
    if dynamic_obstacles:
        wx, wy = scene.grid_to_world(col, row)
        if scene.is_blocked_by_dynamic(floor_idx, wx, wy, dynamic_obstacles):
            return None
    return terrain


def find_path(
    scene: SceneData,
    terminal_type: TerminalType,
    start: Tuple[float, float, int],
    goal: Tuple[float, float, int],
    dynamic_obstacles: Optional[List[DynamicObstacle]] = None,
    *,
    occupied: Optional[Callable[[int, float, float], bool]] = None,
) -> List[PathPoint]:
    """Terrain-aware multi-floor A* pathfinder."""
    obs = dynamic_obstacles or []
    sx, sy, sf = start
    gx, gy, gf = goal
    if not (0 <= gx < scene.width and 0 <= gy < scene.height and 0 <= gf < scene.num_floors):
        raise TerrainUnreachableError("导航目标超出场景范围")

    # Check goal terrain explicitly first for clear UNREACHABLE_TERRAIN diagnostics
    goal_terrain = scene.get_terrain(gf, gx, gy, obs)
    if goal_terrain not in ALLOWED_TERRAINS[terminal_type]:
        raise TerrainUnreachableError(
            f"目标点位于不可通行区域 ({goal_terrain.value})，{terminal_type.value} 无法到达",
            terrain=goal_terrain.value,
        )

    sc, sr = scene.world_to_grid(sx, sy)
    gc, gr = scene.world_to_grid(gx, gy)

    goal_node = (gf, gc, gr)

    def position(node):
        return (gx, gy) if node == goal_node else scene.grid_to_world(node[1], node[2])

    def passable(f, c, r):
        terrain = _cell_passable(scene, terminal_type, f, c, r, obs)
        if terrain is not None and occupied and occupied(f, *position((f, c, r))):
            return None
        return terrain

    def clear_segment(f, a, b):
        steps = max(1, math.ceil(math.dist(a, b) / (scene.resolution / 4)))
        dx, dy = b[0] - a[0], b[1] - a[1]
        for i in range(1, steps + 1):
            t = i / steps
            x, y = a[0] + dx * t, a[1] + dy * t
            if occupied(f, x, y) or scene.get_terrain(f, x, y, obs) not in ALLOWED_TERRAINS[terminal_type]:
                return False
        return True

    def usable_start(c, r):
        return passable(sf, c, r) is not None and (
            not occupied or clear_segment(sf, (sx, sy), position((sf, c, r))))

    start_node = next(((sf, c, r) for radius in range(4)
                       for c in range(sc - radius, sc + radius + 1)
                       for r in range(sr - radius, sr + radius + 1)
                       if usable_start(c, r)), None)
    if start_node is None:
        raise TerrainUnreachableError("当前起点被障碍物完全包围，无法规划路径")

    if passable(gf, gc, gr) is None:
        raise TerrainUnreachableError(
            f"目标点 ({gx:.1f}, {gy:.1f}) 不可通行 ({goal_terrain.value})",
            terrain=goal_terrain.value,
        )

    if start_node == goal_node:
        gz = scene.get_elevation(gf, gx, gy)
        return [(gx, gy, gz, gf)]

    costs_table = TERRAIN_COST[terminal_type]
    open_heap: List[Tuple[float, float, GridNode]] = []
    heapq.heappush(open_heap, (0.0, 0.0, start_node))
    came_from: Dict[GridNode, GridNode] = {}
    g_score: Dict[GridNode, float] = {start_node: 0.0}

    def heuristic(n: GridNode) -> float:
        nf, nc, nr = n
        return math.hypot(nc - gc, nr - gr) + abs(nf - gf) * 8.0

    found = False
    while open_heap:
        _, cur_g, current = heapq.heappop(open_heap)
        if current == goal_node:
            found = True
            break
        if cur_g > g_score.get(current, 1e18) + 1e-6:
            continue

        cf, cc, cr = current
        # 8-connected neighbors on same floor
        for dc, dr, step_dist in NEIGHBORS_8:
            nc, nr = cc + dc, cr + dr
            nt = passable(cf, nc, nr)
            if nt is None:
                continue
            # Prevent diagonal corner cutting through obstacles
            if dc != 0 and dr != 0:
                if (
                    passable(cf, cc + dc, cr) is None
                    or passable(cf, cc, cr + dr) is None
                ):
                    continue
            nxt: GridNode = (cf, nc, nr)
            step_cost = step_dist * costs_table.get(nt, 1.0)
            tentative = cur_g + step_cost
            if tentative < g_score.get(nxt, 1e18):
                came_from[nxt] = current
                g_score[nxt] = tentative
                heapq.heappush(open_heap, (tentative + heuristic(nxt), tentative, nxt))

        # Cross-floor portals
        if current in scene.portal_edges:
            for pf, pc, pr, p_cost in scene.portal_edges[current]:
                nt = passable(pf, pc, pr)
                if nt is None:
                    continue
                nxt = (pf, pc, pr)
                tentative = cur_g + p_cost
                if tentative < g_score.get(nxt, 1e18):
                    came_from[nxt] = current
                    g_score[nxt] = tentative
                    heapq.heappush(open_heap, (tentative + heuristic(nxt), tentative, nxt))

    if not found:
        reason = "跨楼层/楼梯路径受限" if sf != gf else "目标区域被不可通行地形或障碍物隔断"
        raise TerrainUnreachableError(
            f"{terminal_type.value} 无法到达目标点 ({gx:.1f}, {gy:.1f}, F{gf + 1})：{reason}",
            terrain=goal_terrain.value,
        )

    # Reconstruct node path
    nodes: List[GridNode] = []
    cur = goal_node
    while cur in came_from:
        nodes.append(cur)
        cur = came_from[cur]
    nodes.append(start_node)
    nodes.reverse()

    # Convert to world points and simplify collinear points on flat segments
    raw_points: List[PathPoint] = []
    for nf, nc, nr in nodes:
        wx, wy = position((nf, nc, nr))
        wz = scene.get_elevation(nf, wx, wy)
        raw_points.append((wx, wy, wz, nf))

    return _simplify_path(raw_points)


def _simplify_path(points: List[PathPoint]) -> List[PathPoint]:
    if len(points) <= 2:
        return points
    out: List[PathPoint] = [points[0]]
    for i in range(1, len(points) - 1):
        prev_p = out[-1]
        cur_p = points[i]
        next_p = points[i + 1]
        # Keep floor transitions and elevation changes
        if (
            prev_p[3] != cur_p[3]
            or cur_p[3] != next_p[3]
            or abs(cur_p[2] - prev_p[2]) > 0.05
            or abs(next_p[2] - cur_p[2]) > 0.05
        ):
            out.append(cur_p)
            continue
        dx1, dy1 = cur_p[0] - prev_p[0], cur_p[1] - prev_p[1]
        dx2, dy2 = next_p[0] - cur_p[0], next_p[1] - cur_p[1]
        cross = abs(dx1 * dy2 - dy1 * dx2)
        if cross > 1e-4:
            out.append(cur_p)
    out.append(points[-1])
    return out


def path_intersects_obstacles(
    scene: SceneData,
    path: List[PathPoint],
    dynamic_obstacles: List[DynamicObstacle],
) -> bool:
    """Check if any remaining path segment is blocked by dynamic obstacles."""
    if not dynamic_obstacles or not path:
        return False
    for i in range(len(path)):
        px, py, _, pf = path[i]
        if scene.is_blocked_by_dynamic(pf, px, py, dynamic_obstacles, margin=0.25):
            return True
        if i + 1 < len(path):
            nx, ny, _, nf = path[i + 1]
            if pf == nf:
                dist = math.hypot(nx - px, ny - py)
                steps = max(1, int(dist / 0.35))
                for s in range(1, steps):
                    t = s / steps
                    mx = px + (nx - px) * t
                    my = py + (ny - py) * t
                    if scene.is_blocked_by_dynamic(pf, mx, my, dynamic_obstacles, margin=0.25):
                        return True
    return False
