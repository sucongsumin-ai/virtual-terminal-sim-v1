"""Short scene routes for the live two-antenna tracking demonstration."""

import math
import sqlite3
from uuid import uuid4

from backend.engine.antenna_alignment import blocked
from backend.engine.pathfinder import TerrainUnreachableError
from backend.engine.terminal import MOVING_LIFT_MAX_M
from backend.engine.traffic import pose_point, safety_gap, same_level, segment_distance
from backend.models import TaskRequest, TaskState, TaskType, WaypointInput

DEMO_ROUTES = {
    "stairwell_2f": ((7.5, 11.0), (14.0, 9.5), (17.5, 10.5)),
    "campus_mixed": ((7.5, 8.0), (14.5, 8.0), (18.5, 6.5)),
    "hybrid_building": ((6.5, 17.0), (12.5, 17.0), (14.0, 11.0)),
}
HIGH_MAST_M = 1.8
TRAVEL_MAST_M = 0.85
ACTIVE_PHASES = {"DEPLOYING", "MOVING", "HOLDING"}


def plan_demo_route(engine, lead, base):
    scene, obstacles = engine.current_scene, engine.dynamic_obstacles
    start = pose_point(lead)
    floor = start[3]
    peers = []
    for peer in engine.traffic.peers(lead):
        position = pose_point(peer)
        gap = safety_gap(lead, peer)
        separation = math.dist(start[:2], position[:2])
        if same_level(start, position):
            if separation < gap - 1e-7:
                raise TerrainUnreachableError("车辆间距不足，请先调整车辆位置")
            gap = min(gap + 0.2, separation) - 1e-7
        peers.append((position, gap))
    anchor = (base.pose.x, base.pose.y, base.pose.z + HIGH_MAST_M)

    def evaluate(points):
        if not points:
            return None
        previous = start
        distance = 0.0
        waypoints = []
        for x, y in points:
            if math.hypot(x - previous[0], y - previous[1]) < 1.5:
                return None
            try:
                route = lead.parking_path(scene, (previous[0], previous[1], floor), (x, y, floor), obstacles)
            except TerrainUnreachableError:
                return None
            for a, b in zip([previous, *route], route):
                if any((same_level(a, peer) or same_level(b, peer))
                       and segment_distance(a[0] - peer[0], a[1] - peer[1],
                                            b[0] - peer[0], b[1] - peer[1]) < gap
                       for peer, gap in peers):
                    return None
                distance += math.dist(a[:2], b[:2])
            approach = route[-2] if len(route) > 1 else previous
            previous = route[-1]
            x, y = previous[:2]
            dx, dy = x - approach[0], y - approach[1]
            waypoints.append(WaypointInput(point_id="NAV", x=x, y=y, z=previous[2], floor_idx=floor,
                                           yaw=math.degrees(math.atan2(dy, dx))))
        if not 12.0 <= distance <= 23.0:
            return None
        final = (previous[0], previous[1], previous[2] + 0.89)
        angles = [math.atan2(y - anchor[1], x - anchor[0]) for x, y in (start[:2], *((point.x, point.y) for point in waypoints))]
        sweep = sum(abs(math.remainder(b - a, math.tau)) for a, b in zip(angles, angles[1:]))
        return (not blocked(anchor, final, scene, obstacles), sweep, waypoints)

    preset = evaluate(scene.raw.get("dual_align_route", DEMO_ROUTES.get(scene.scene_id)))
    if preset and preset[0] and preset[1] >= math.radians(70):
        return preset[2]

    # Build an offset route from the current pose if a preset is blocked or
    # the vehicles have moved. Prefer a clear endpoint and a large sweep.
    candidates = [preset] if preset else []
    for angle in range(0, 360, 45):
        yaw = math.radians(angle)
        c, s = math.cos(yaw), math.sin(yaw)
        for sign in (1, -1):
            points = tuple((start[0] + dx * c - sign * dy * s, start[1] + dx * s + sign * dy * c)
                           for dx, dy in ((2.0, 2.4), (8.0, 2.4), (12.0, 0.0)))
            candidate = evaluate(points)
            if candidate:
                candidates.append(candidate)
    if not candidates:
        raise TerrainUnreachableError("附近没有安全的短程演示路线，请先移开障碍或调整车辆位置")
    return max(candidates, key=lambda candidate: candidate[:2])[2]


class DualAlignDemo:
    def __init__(self, engine):
        self.engine = engine
        self.lead = engine.terminals["ugv_01"]
        self.base = engine.terminals["ugv_02"]
        self.scene_id = engine.current_scene.scene_id
        self.waypoints = plan_demo_route(engine, self.lead, self.base)
        self.previous_alignment = engine.alignment_mode
        self.previous_heights = self.lead.target_lift_height, self.base.target_lift_height
        self.history = engine.history
        self.demo_id = (self.history.start("vts_web", "dual_align_demo", self.scene_id, ["ugv_01", "ugv_02"])
                        if self.history else uuid4().hex)
        self.task_id = f"align-{self.demo_id}"
        if self.history:
            self.engine._replay_register(self.demo_id)
        self.phase = "DEPLOYING"
        self.message = ""
        self.elapsed = self.locked_for = 0.0
        self.arrived = False

    @property
    def active(self):
        return self.phase in ACTIVE_PHASES

    def snapshot(self):
        return dict(demo_id=self.demo_id, scene_id=self.scene_id, phase=self.phase,
                    message=self.message, elapsed_s=round(self.elapsed, 2))

    def transition(self, phase, message):
        self.phase, self.message = phase, message
        if self.history:
            status = "RUNNING" if self.active else phase
            metrics = {"duration_s": round(self.elapsed, 2)}
            if phase == "COMPLETED":
                metrics.update(self.engine.pair_alignment)
            try:
                if not self.active:
                    self.engine._replay_unregister(self.demo_id)
                self.history.transition(self.demo_id, status, message, metrics)
            except sqlite3.Error:
                if not self.active:
                    self.history.defer_transition(self.demo_id, status, message, metrics)

    def deploy(self):
        self.engine.set_alignment_mode("ugv_pair_auto", internal=True)
        self.lead.target_lift_height = TRAVEL_MAST_M
        self.base.target_lift_height = HIGH_MAST_M
        self.transition("DEPLOYING", "正在部署高低杆位")

    def finish(self, phase, message):
        if not self.active:
            return
        if self.lead.task_id == self.task_id:
            self.lead.cancel()
        if phase != "COMPLETED":
            for term, previous_height in zip((self.lead, self.base), self.previous_heights):
                if term.state == TaskState.IDLE:
                    term.target_lift_height = previous_height
            self.engine.set_alignment_mode(self.previous_alignment, internal=True)
        self.transition(phase, message)

    def step(self, dt):
        self.elapsed += dt
        if self.elapsed >= 35.0:
            self.finish("FAILED", "演示超时，车辆已停车")
            return
        if self.lead.state == TaskState.ERROR or self.base.state == TaskState.ERROR:
            alert = self.lead.alert if self.lead.state == TaskState.ERROR else self.base.alert
            self.finish("FAILED", alert.message if alert else "车辆出现故障，演示已中止")
            return
        if self.base.state != TaskState.IDLE or self.base.task_id:
            self.finish("FAILED", "高点基站已离开待命状态，演示已中止")
            return
        if self.phase == "DEPLOYING":
            if (abs(self.base.lift_height - HIGH_MAST_M) < 0.01
                    and abs(self.lead.lift_height - TRAVEL_MAST_M) < 0.01
                    and self.lead.lift_height <= MOVING_LIFT_MAX_M
                    and (self.engine.pair_alignment["is_aligned"] or self.elapsed >= 4.5)):
                request = TaskRequest(task_id=self.task_id, task_type=TaskType.ROUTE_PATROL, waypoints=self.waypoints)
                try:
                    self.lead.assign_task(request, self.engine.current_scene, self.engine.dynamic_obstacles)
                except (ValueError, TerrainUnreachableError) as exc:
                    self.finish("FAILED", str(exc))
                    return
                self.lead.target_lift_height = TRAVEL_MAST_M
                self.transition("MOVING", "移动中，双侧天线实时跟踪")
        elif self.phase == "MOVING":
            if self.arrived:
                self.transition("HOLDING", "车辆已到位，保持对准")
            elif self.lead.task_id != self.task_id:
                self.finish("FAILED", "移动任务被中断")
        elif self.phase == "HOLDING":
            self.locked_for = self.locked_for + dt if self.engine.pair_alignment["is_aligned"] else 0.0
            if self.locked_for >= 2.0:
                pair = self.engine.pair_alignment
                self.finish("COMPLETED", f"动态对准演示完成 · 耗时 {self.elapsed:.1f}s · 终点板面间距 {pair['distance_3d_m']:.2f}m")
