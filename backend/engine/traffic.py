"""Parking reservations and right-of-way for simulated terminals."""

import math
from itertools import combinations

from backend.engine.antenna_alignment import segment_hits_box

from backend.engine.pathfinder import TerrainUnreachableError, find_path
from backend.engine.scene_loader import ALLOWED_TERRAINS
from backend.models import TaskState, TerminalType

MOVING = (TaskState.MOVING, TaskState.RETURNING)
PARKING_LIMIT_M = 1.80
PARKING_RINGS_M = (0.15, 0.30, 0.45, 0.60, 0.75, 0.90, 1.00, 1.12, 1.25, 1.35, 1.50, 1.65, PARKING_LIMIT_M)
CLEARANCE_PAD_M = 0.035
CROSS_FLOOR_CLEARANCE_M = 0.85
# Include the dog model's head and the UGV deck at arbitrary yaw.
UGV_GAP_M = 1.10
MIXED_GAP_M = 1.20


class ParkingUnavailable(TerrainUnreachableError):
    """A valid navigation target has no reachable free parking spot."""


def safety_gap(a, b):
    return UGV_GAP_M if a.terminal_type == b.terminal_type == TerminalType.UGV else MIXED_GAP_M


def pose_point(term):
    return term.pose.x, term.pose.y, term.pose.z, term.floor_idx


def same_level(a, b):
    return a[3] == b[3] or abs(a[2] - b[2]) < CROSS_FLOOR_CLEARANCE_M


def segment_distance(ax, ay, bx, by):
    """Closest distance from the origin to a swept relative position."""
    dx, dy = bx - ax, by - ay
    length_sq = dx * dx + dy * dy
    t = max(0.0, min(1.0, -(ax * dx + ay * dy) / length_sq)) if length_sq else 0.0
    return math.hypot(ax + t * dx, ay + t * dy)


def _walkable(scene, term, floor, x, y, obstacles):
    return (0 <= x < scene.width and 0 <= y < scene.height
            and scene.get_terrain(floor, x, y, obstacles) in ALLOWED_TERRAINS[term.terminal_type])


def _clear_link(scene, term, start, end, floor, obstacles):
    """Require a direct walkable segment in the same local parking area."""
    sx, sy = start
    ex, ey = end
    a, b = (sx, sy, 0), (ex, ey, 0)
    for item in scene.structures:
        if item.get("floor_idx", 0) == floor and item.get("blocks", True):
            x, y = item["x"], item["y"]
            if segment_hits_box(a, b, (x, y, -1), (x + item["w"], y + item["h"], 1)):
                return False
    step_count = max(1, math.ceil(math.dist(start, end) / min(0.10, scene.resolution / 4)))
    return all(_walkable(scene, term, floor, sx + (ex - sx) * i / step_count,
                         sy + (ey - sy) * i / step_count, obstacles)
               for i in range(1, step_count + 1))


def _open_position(point, occupied):
    return all(not same_level(point, other)
               or math.dist(point[:2], other[:2]) >= gap + CLEARANCE_PAD_M
               for other, gap in occupied)


def _avoid_positions(scene, positions):
    def occupied(floor, x, y):
        return any(math.hypot(x - px, y - py) < gap + 0.01
                   and (floor == pf or abs(scene.get_elevation(floor, x, y) - pz) < CROSS_FLOOR_CLEARANCE_M)
                   for (px, py, pz, pf), gap in positions)
    return occupied


class TerminalTraffic:
    def __init__(self, terminals, emit_event):
        self.terminals = terminals
        self.emit_event = emit_event
        self.unresolved_pairs = {}
        self.previous = {}
        self.order = 0

    def begin_step(self):
        self.previous = {tid: pose_point(term) for tid, term in self.terminals.items()}

    def depart(self, term):
        self.order += 1
        term.traffic_order = self.order
        self.clear_wait(term)

    @staticmethod
    def clear_wait(term):
        term.traffic_wait = term.traffic_retry = term.traffic_clear_distance = 0.0

    def peers(self, term):
        return (other for other in self.terminals.values() if other is not term)

    def occupied_positions(self, term, *, reservations=True):
        occupied = []
        for peer in self.peers(term):
            gap = safety_gap(term, peer)
            occupied.append((pose_point(peer), gap))
            if reservations and peer.parking_goal is not None:
                occupied.append((peer.parking_goal, gap))
        return occupied

    def _nearby_parking(self, term, scene, origin, obstacles, occupied, *, repair=False, heading=0.0):
        gx, gy, _, floor = origin
        footprint = 0.50 if term.terminal_type == TerminalType.UGV else 0.57
        edge_checks = [(footprint * math.cos(math.radians(angle)), footprint * math.sin(math.radians(angle)))
                       for angle in range(0, 360, 45)]
        radii = (*PARKING_RINGS_M, 2.1, 2.4, 2.7) if repair else PARKING_RINGS_M
        for radius in radii:
            # Fill the gaps between the original 15-degree bearings on outer rings.
            offsets = range(48 if radius >= 1.5 else 24)
            angle_step = 7.5 if radius >= 1.5 else 15
            for offset in offsets:
                angle = heading + math.radians(angle_step * offset)
                x, y = gx + radius * math.cos(angle), gy + radius * math.sin(angle)
                if not _walkable(scene, term, floor, x, y, obstacles):
                    continue
                point = x, y, scene.get_elevation(floor, x, y), floor
                if not _open_position(point, occupied):
                    continue
                if not all(_walkable(scene, term, floor, x + ox, y + oy, obstacles) for ox, oy in edge_checks):
                    continue
                # An obstacle may cover the requested centre. In that case use
                # static geometry for the radial check and A* for the approach.
                if not _clear_link(scene, term, (gx, gy), (x, y), floor, obstacles if repair else ()):
                    continue
                yield point

    def park(self, term, scene, start, goal, obstacles):
        """Plan to a free endpoint. Only the resolved endpoint will be reserved."""
        gx, gy, floor = goal
        occupied = self.occupied_positions(term)
        if not _walkable(scene, term, floor, gx, gy, ()):
            return find_path(scene, term.terminal_type, start, goal, obstacles)
        origin = gx, gy, scene.get_elevation(floor, gx, gy), floor
        if _open_position(origin, occupied):
            return find_path(scene, term.terminal_type, start, goal, obstacles)
        avoid = _avoid_positions(scene, occupied)
        fallback = None
        for x, y, _, _ in self._nearby_parking(term, scene, origin, obstacles, occupied):
            try:
                return find_path(scene, term.terminal_type, start, (x, y, floor), obstacles, occupied=avoid)
            except TerrainUnreachableError:
                if fallback is None:
                    try:
                        fallback = find_path(scene, term.terminal_type, start, (x, y, floor), obstacles)
                    except TerrainUnreachableError:
                        pass
        if fallback is not None:
            # Current peer positions may briefly block an otherwise valid approach.
            return fallback
        raise ParkingUnavailable("目标点被占用，1.8 m 内没有可达的安全停靠位")

    def separate_overlaps(self, scene, obstacles):
        """Repair invalid poses left by initial state or out-of-band changes."""
        ordered = sorted(self.terminals.values(), key=lambda term: (term.traffic_order, term.terminal_id))
        unresolved = {}
        for keep, move in combinations(ordered, 2):
            a, b = pose_point(keep), pose_point(move)
            if not same_level(a, b) or math.dist(a[:2], b[:2]) >= safety_gap(keep, move) - 1e-8:
                continue
            pair = keep.terminal_id, move.terminal_id
            situation = (scene.scene_id, tuple((pose_point(term), term.parking_goal) for term in ordered),
                         tuple((item.floor_idx, item.x, item.y, item.w, item.h) for item in obstacles))
            if self.unresolved_pairs.get(pair) != situation:
                if self._separate(move, a, scene, obstacles) or self._separate(keep, b, scene, obstacles):
                    continue
            unresolved[pair] = situation
            if pair not in self.unresolved_pairs:
                self.emit_event("ALERT", "TRAFFIC_SEPARATION_BLOCKED", move.terminal_id,
                                "重合位置附近没有可行走的分离空间，车辆保持停车",
                                {"terminals": list(pair)})
            for term in (keep, move):
                if term.state in MOVING:
                    term.trigger_error("TRAFFIC_BLOCKED", "重合位置附近没有安全分离空间")
        self.unresolved_pairs = unresolved

    def _separate(self, term, blocker, scene, obstacles):
        origin = pose_point(term)
        heading = math.atan2(origin[1] - blocker[1], origin[0] - blocker[0])
        physical = self.occupied_positions(term, reservations=False)
        reserved = self.occupied_positions(term)
        for occupied in (reserved, physical) if reserved != physical else (physical,):
            for point in self._nearby_parking(term, scene, origin, obstacles, occupied, repair=True, heading=heading):
                x, y, _, _ = point
                if any(same_level(origin, peer)
                       and segment_distance(origin[0] - peer[0], origin[1] - peer[1], x - peer[0], y - peer[1])
                       < min(math.dist(origin[:2], peer[:2]), gap) - 1e-8
                       for peer, gap in physical):
                    continue
                term.apply_position_correction(scene, obstacles, point)
                return True
        return False

    def limit(self, term, target):
        """Clip a movement step before either the endpoint or its sweep overlaps."""
        start = pose_point(term)
        fraction = 1.0
        blockers = []
        for peer in self.peers(term):
            now = pose_point(peer)
            before = self.previous.get(peer.terminal_id, now)
            if not any(same_level(a, b) for a in (start, target) for b in (before, now)):
                continue
            gap = safety_gap(term, peer)

            def clear(f):
                x = start[0] + f * (target[0] - start[0])
                y = start[1] + f * (target[1] - start[1])
                bx, by = x - now[0], y - now[1]
                return min(segment_distance(start[0] - now[0], start[1] - now[1], bx, by),
                           segment_distance(start[0] - before[0], start[1] - before[1], bx, by)) >= gap - 1e-8

            if clear(fraction):
                continue
            blockers.append(peer)
            low, high = 0.0, fraction
            for _ in range(12):
                mid = (low + high) / 2
                if clear(mid):
                    low = mid
                else:
                    high = mid
            fraction = low
        return fraction, blockers

    def yield_path(self, term, blockers, dt, scene, obstacles):
        term.traffic_clear_distance = 0.0
        term.traffic_wait += dt
        term.traffic_retry -= dt
        if term.traffic_wait >= 15.0:
            term.trigger_error("TRAFFIC_BLOCKED", "通道被其他终端占用，无法安全会车或绕行，已停车")
            return
        if term.traffic_retry > 0 or (
            term.traffic_wait < 1.0 and all(peer.state in MOVING and peer.traffic_order > term.traffic_order
                                            for peer in blockers)
        ):
            return
        term.traffic_retry = 0.65
        occupied = _avoid_positions(scene, self.occupied_positions(term, reservations=False))

        start = term.pose.x, term.pose.y, term.floor_idx
        gx, gy, _, floor = term.path[-1]
        try:
            route = find_path(scene, term.terminal_type, start, (gx, gy, floor), obstacles, occupied=occupied)
        except TerrainUnreachableError:
            return
        term.path, term.path_idx = route, 0
