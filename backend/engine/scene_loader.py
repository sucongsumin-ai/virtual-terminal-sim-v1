from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any, Dict, List, Optional, Set, Tuple

from backend.models import DynamicObstacle, TerrainType, TerminalType

SCENES_DIR = Path(__file__).resolve().parent.parent / "scenes"

ALLOWED_TERRAINS: Dict[TerminalType, Set[TerrainType]] = {
    TerminalType.UGV: {
        TerrainType.FLAT_ROAD,
        TerrainType.RAMP,
        TerrainType.CHARGING_ZONE,
    },
    TerminalType.QUADRUPED: {
        TerrainType.FLAT_ROAD,
        TerrainType.RAMP,
        TerrainType.STAIRS,
        TerrainType.GRASS_GRAVEL,
        TerrainType.NARROW_PASS,
        TerrainType.CHARGING_ZONE,
    },
}

TERRAIN_COST: Dict[TerminalType, Dict[TerrainType, float]] = {
    TerminalType.UGV: {
        TerrainType.FLAT_ROAD: 1.0,
        TerrainType.CHARGING_ZONE: 1.0,
        TerrainType.RAMP: 1.25,
    },
    TerminalType.QUADRUPED: {
        TerrainType.FLAT_ROAD: 1.0,
        TerrainType.CHARGING_ZONE: 1.0,
        TerrainType.RAMP: 1.15,
        TerrainType.GRASS_GRAVEL: 1.05,
        TerrainType.NARROW_PASS: 1.1,
        TerrainType.STAIRS: 1.45,
    },
}


class SceneData:
    """Loaded scene with multi-floor semantic grid and elevation queries."""

    def __init__(self, raw: Dict[str, Any]) -> None:
        self.raw = raw
        self.scene_id: str = raw["scene_id"]
        self.name: str = raw["name"]
        self.description: str = raw.get("description", "")
        self.width: float = float(raw["width"])
        self.height: float = float(raw["height"])
        self.resolution: float = float(raw.get("grid_resolution", 0.5))
        self.cols: int = int(math.ceil(self.width / self.resolution))
        self.rows: int = int(math.ceil(self.height / self.resolution))
        self.floors: List[Dict[str, Any]] = raw.get("floors", [{"floor_id": "1F", "floor_idx": 0, "elevation_z": 0.0}])
        self.num_floors: int = len(self.floors)
        self.zones: List[Dict[str, Any]] = raw.get("zones", [])
        self.structures: List[Dict[str, Any]] = raw.get("structures", [])
        self.portals: List[Dict[str, Any]] = raw.get("portals", [])
        self.spawns: Dict[str, Dict[str, Any]] = raw.get("spawns", {})
        self.charging_points: List[Dict[str, Any]] = raw.get("charging_points", [])
        self.waypoints: List[Dict[str, Any]] = raw.get("waypoints", [])
        self.templates: List[Dict[str, Any]] = raw.get("templates", [])
        self.preset_obstacle: Optional[Dict[str, Any]] = raw.get("preset_obstacle")

        # Multi-floor static grids: [floor_idx][row][col]
        self.base_terrain: List[List[List[TerrainType]]] = []
        self.base_z: List[List[List[float]]] = []
        self.portal_edges: Dict[Tuple[int, int, int], List[Tuple[int, int, int, float]]] = {}
        self._build_static_grid()

    def _build_static_grid(self) -> None:
        self.base_terrain = [
            [[TerrainType.OBSTACLE for _ in range(self.cols)] for _ in range(self.rows)]
            for _ in range(self.num_floors)
        ]
        self.base_z = [
            [[float(self.floors[f].get("elevation_z", 0.0)) for _ in range(self.cols)] for _ in range(self.rows)]
            for f in range(self.num_floors)
        ]

        # Priority order so ramps/stairs/charging zones are not accidentally overwritten by flat slabs
        priority = {
            TerrainType.GRASS_GRAVEL: 1,
            TerrainType.FLAT_ROAD: 2,
            TerrainType.NARROW_PASS: 3,
            TerrainType.RAMP: 4,
            TerrainType.STAIRS: 5,
            TerrainType.CHARGING_ZONE: 6,
            TerrainType.OBSTACLE: 10,
        }
        cell_prio = [
            [[0 for _ in range(self.cols)] for _ in range(self.rows)]
            for _ in range(self.num_floors)
        ]

        for zone in self.zones:
            f = int(zone.get("floor_idx", 0))
            if f < 0 or f >= self.num_floors:
                continue
            terrain = TerrainType(zone["terrain"])
            p = priority.get(terrain, 2)
            x0, y0 = float(zone["x"]), float(zone["y"])
            x1, y1 = x0 + float(zone["w"]), y0 + float(zone["h"])
            c0, r0 = self.world_to_grid(x0, y0)
            c1, r1 = self.world_to_grid(x1, y1)
            for r in range(max(0, r0), min(self.rows, r1 + 1)):
                wy = (r + 0.5) * self.resolution
                if wy < y0 or wy > y1:
                    continue
                for c in range(max(0, c0), min(self.cols, c1 + 1)):
                    wx = (c + 0.5) * self.resolution
                    if wx < x0 or wx > x1:
                        continue
                    if p >= cell_prio[f][r][c]:
                        self.base_terrain[f][r][c] = terrain
                        self.base_z[f][r][c] = self._zone_elevation(zone, wx, wy)
                        cell_prio[f][r][c] = p

        # Apply static blocking structures
        for st in self.structures:
            if not st.get("blocks", True):
                continue
            f = int(st.get("floor_idx", 0))
            if f < 0 or f >= self.num_floors:
                continue
            x0, y0 = float(st["x"]), float(st["y"])
            x1, y1 = x0 + float(st["w"]), y0 + float(st["h"])
            c0, r0 = self.world_to_grid(x0, y0)
            c1, r1 = self.world_to_grid(x1, y1)
            for r in range(max(0, r0), min(self.rows, r1 + 1)):
                wy = (r + 0.5) * self.resolution
                if wy < y0 or wy > y1:
                    continue
                for c in range(max(0, c0), min(self.cols, c1 + 1)):
                    wx = (c + 0.5) * self.resolution
                    if wx < x0 or wx > x1:
                        continue
                    self.base_terrain[f][r][c] = TerrainType.OBSTACLE

        # Build portal edges (bidirectional)
        self.portal_edges = {}
        for portal in self.portals:
            f_from = int(portal["from_floor"])
            f_to = int(portal["to_floor"])
            col, row = self.world_to_grid(float(portal["x"]), float(portal["y"]))
            for dc in (-1, 0, 1):
                for dr in (-1, 0, 1):
                    nc, nr = col + dc, row + dr
                    if 0 <= nc < self.cols and 0 <= nr < self.rows:
                        if (
                            self.base_terrain[f_from][nr][nc] != TerrainType.OBSTACLE
                            and self.base_terrain[f_to][nr][nc] != TerrainType.OBSTACLE
                        ):
                            a = (f_from, nc, nr)
                            b = (f_to, nc, nr)
                            self.portal_edges.setdefault(a, []).append((f_to, nc, nr, 0.25))
                            self.portal_edges.setdefault(b, []).append((f_from, nc, nr, 0.25))

    @staticmethod
    def _zone_elevation(zone: Dict[str, Any], wx: float, wy: float) -> float:
        z_start = float(zone.get("z_start", 0.0))
        z_end = float(zone.get("z_end", z_start))
        axis = zone.get("slope_axis")
        if not axis or abs(z_end - z_start) < 1e-6:
            return z_start
        x0, w = float(zone["x"]), max(float(zone["w"]), 1e-6)
        y0, h = float(zone["y"]), max(float(zone["h"]), 1e-6)
        if axis == "x":
            t = (wx - x0) / w
        elif axis == "-x":
            t = 1.0 - (wx - x0) / w
        elif axis == "y":
            t = (wy - y0) / h
        elif axis == "-y":
            t = 1.0 - (wy - y0) / h
        else:
            t = 0.0
        t = max(0.0, min(1.0, t))
        return z_start + (z_end - z_start) * t

    def world_to_grid(self, x: float, y: float) -> Tuple[int, int]:
        c = int(math.floor(x / self.resolution))
        r = int(math.floor(y / self.resolution))
        c = max(0, min(self.cols - 1, c))
        r = max(0, min(self.rows - 1, r))
        return c, r

    def grid_to_world(self, col: int, row: int) -> Tuple[float, float]:
        return (col + 0.5) * self.resolution, (row + 0.5) * self.resolution

    def infer_floor_idx(self, z: float, explicit_floor: Optional[int] = None) -> int:
        if explicit_floor is not None and 0 <= explicit_floor < self.num_floors:
            return explicit_floor
        best_idx = 0
        best_diff = 1e9
        for f in self.floors:
            diff = abs(float(f.get("elevation_z", 0.0)) - z)
            if diff < best_diff:
                best_diff = diff
                best_idx = int(f["floor_idx"])
        return best_idx

    def is_blocked_by_dynamic(
        self,
        floor_idx: int,
        wx: float,
        wy: float,
        dynamic_obstacles: List[DynamicObstacle],
        margin: float = 0.2,
    ) -> bool:
        for obs in dynamic_obstacles:
            if obs.floor_idx != floor_idx:
                continue
            half_w = obs.w * 0.5 + margin
            half_h = obs.h * 0.5 + margin
            if abs(wx - obs.x) <= half_w and abs(wy - obs.y) <= half_h:
                return True
        return False

    def get_terrain(
        self,
        floor_idx: int,
        x: float,
        y: float,
        dynamic_obstacles: Optional[List[DynamicObstacle]] = None,
    ) -> TerrainType:
        if floor_idx < 0 or floor_idx >= self.num_floors:
            return TerrainType.OBSTACLE
        if dynamic_obstacles and self.is_blocked_by_dynamic(floor_idx, x, y, dynamic_obstacles):
            return TerrainType.OBSTACLE
        c, r = self.world_to_grid(x, y)
        return self.base_terrain[floor_idx][r][c]

    def get_elevation(self, floor_idx: int, x: float, y: float) -> float:
        if floor_idx < 0 or floor_idx >= self.num_floors:
            return 0.0
        # Exact continuous interpolation when inside a sloped zone
        best_z: Optional[float] = None
        for zone in self.zones:
            if int(zone.get("floor_idx", 0)) != floor_idx:
                continue
            x0, y0 = float(zone["x"]), float(zone["y"])
            if x0 <= x <= x0 + float(zone["w"]) and y0 <= y <= y0 + float(zone["h"]):
                if zone.get("slope_axis"):
                    return self._zone_elevation(zone, x, y)
                best_z = float(zone.get("z_start", 0.0))
        if best_z is not None:
            return best_z
        c, r = self.world_to_grid(x, y)
        return self.base_z[floor_idx][r][c]

    def get_floor_label(self, floor_idx: int, z: float) -> str:
        if self.scene_id == "stairwell_2f":
            if 0.3 < z < 1.6:
                return "STAIRS_LOWER"
            if 1.6 <= z <= 2.0:
                return "1.5F_LANDING"
            if 2.0 < z < 3.3:
                return "STAIRS_UPPER"
        for f in self.floors:
            if int(f["floor_idx"]) == floor_idx:
                return str(f["floor_id"])
        return "1F"


class SceneLibrary:
    """Loads all Scene JSON files from backend/scenes/."""

    def __init__(self, scenes_dir: Path = SCENES_DIR) -> None:
        self.scenes_dir = scenes_dir
        self._scenes: Dict[str, SceneData] = {}
        self.reload()

    def reload(self) -> None:
        self._scenes.clear()
        order = ["corridor_lab", "stairwell_2f", "campus_mixed", "hybrid_building",
                 "l_corridor", "high_wall_partition", "warehouse_racks",
                 "occlusion_compare", "open_range", "fluid_lab"]
        files = sorted(self.scenes_dir.glob("*.json"))
        loaded: Dict[str, SceneData] = {}
        for fp in files:
            data = json.loads(fp.read_text(encoding="utf-8"))
            scene = SceneData(data)
            loaded[scene.scene_id] = scene
        for sid in order:
            if sid in loaded:
                self._scenes[sid] = loaded.pop(sid)
        for sid, scene in loaded.items():
            self._scenes[sid] = scene

    def list_summaries(self) -> List[Dict[str, Any]]:
        return [
            {
                "scene_id": s.scene_id,
                "name": s.name,
                "description": s.description,
                "width": s.width,
                "height": s.height,
                "floors": s.floors,
            }
            for s in self._scenes.values()
        ]

    def get(self, scene_id: str) -> SceneData:
        if scene_id not in self._scenes:
            raise KeyError(f"Unknown scene_id: {scene_id}")
        return self._scenes[scene_id]

    def default_scene_id(self) -> str:
        return next(iter(self._scenes.keys()))
