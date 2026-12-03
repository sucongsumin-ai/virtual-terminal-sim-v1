from __future__ import annotations

import math
import time
import uuid
from typing import Any, Callable, Dict, List, Optional, Tuple

from backend.engine.pathfinder import PathPoint, TerrainUnreachableError, find_path, path_intersects_obstacles
from backend.engine.scene_loader import SceneData
from backend.models import (
    AlertInfo,
    DynamicObstacle,
    Pose3D,
    TaskRequest,
    TaskState,
    TaskType,
    TerminalTelemetry,
    TerminalType,
    TerrainType,
    WaypointInput,
)

EventCallback = Callable[[str, str, Optional[str], str, Dict[str, Any]], None]
MOVING_LIFT_MAX_M = 0.9


def _normalize_angle(deg: float) -> float:
    while deg > 180.0:
        deg -= 360.0
    while deg < -180.0:
        deg += 360.0
    return deg


def _move_towards(current: float, target: float, max_delta: float) -> float:
    diff = target - current
    if abs(diff) <= max_delta:
        return target
    return current + math.copysign(max_delta, diff)


def _move_angle_towards(current: float, target: float, max_delta: float) -> float:
    diff = _normalize_angle(target - current)
    if abs(diff) <= max_delta:
        return _normalize_angle(target)
    return _normalize_angle(current + math.copysign(max_delta, diff))


class VirtualTerminal:
    """State machine and kinematic, battery, and actuator model for a terminal."""

    def __init__(self, terminal_id: str, terminal_type: TerminalType, emit_event: EventCallback) -> None:
        self.terminal_id = terminal_id
        self.terminal_type = terminal_type
        self._emit = emit_event

        self.scene_id: str = ""
        self.pose = Pose3D(x=0.0, y=0.0, z=0.0, roll=0.0, pitch=0.0, yaw=0.0)
        self.floor_idx: int = 0
        self.speed_mps: float = 0.0
        self.speed_scale: float = 1.0
        self.battery_pct: float = 100.0
        self.low_battery_threshold: float = 20.0

        # State machine
        self.state: TaskState = TaskState.IDLE
        self._paused_from_state: Optional[TaskState] = None
        self.alert: Optional[AlertInfo] = None

        # Active task context
        self.task_id: Optional[str] = None
        self.task_type: Optional[TaskType] = None
        self.waypoints: List[WaypointInput] = []
        self.current_wp_idx: int = 0
        self.total_loops: int = 0
        self.current_loop: int = 0
        self.return_to_base: bool = False
        self._returning_to_charge: bool = False
        self._returning_to_spawn: bool = False

        # Path & motion
        self.path: List[PathPoint] = []
        self.path_idx: int = 0
        self.trail: List[List[float]] = []
        self._trail_accum: float = 0.0

        # Dwell & posture sequence
        self.dwell_remaining_sec: float = 0.0
        self._posture_queue: List[str] = []
        self._posture_hold_sec: float = 2.0
        self._posture_timer: float = 0.0

        # UGV specific actuators (dual-axis gimbal with realistic angular rate limits)
        self.lift_height: float = 0.8
        self.target_lift_height: float = 0.8
        self.gimbal_yaw: float = 0.0
        self.target_gimbal_yaw: float = 0.0
        self.gimbal_pitch: float = 0.0
        self.target_gimbal_pitch: float = 0.0
        self.align_state: str = "IDLE"  # IDLE | ALIGNING | LOCKED
        self.align_target_id: Optional[str] = None
        self._gimbal_demo_queue: List[Tuple[float, float, float]] = []
        self._gimbal_demo_hold: float = 0.0

        # Quadruped specific state
        self.posture: str = "STAND"
        self.gait_phase: float = 0.0
        self.floor_label: str = "1F"

        # Progress tracking
        self._completed_steps: int = 0
        self._total_steps: int = 0

    def reset_for_scene(self, scene: SceneData) -> None:
        self.scene_id = scene.scene_id
        spawn = scene.spawns.get(self.terminal_id, {"x": 3.0, "y": 3.0, "z": 0.0, "yaw": 0.0, "floor_idx": 0})
        self.floor_idx = int(spawn.get("floor_idx", 0))
        z = scene.get_elevation(self.floor_idx, float(spawn["x"]), float(spawn["y"]))
        self.pose = Pose3D(
            x=float(spawn["x"]),
            y=float(spawn["y"]),
            z=z,
            roll=0.0,
            pitch=0.0,
            yaw=float(spawn.get("yaw", 0.0)),
        )
        self.floor_label = scene.get_floor_label(self.floor_idx, z)
        self.speed_mps = 0.0
        self.battery_pct = 96.0 if self.terminal_type == TerminalType.UGV else 92.0
        self.state = TaskState.IDLE
        self._paused_from_state = None
        self.alert = None
        self._clear_task_runtime()
        self.lift_height = 0.8
        self.target_lift_height = 0.8
        self.gimbal_yaw = 0.0
        self.target_gimbal_yaw = 0.0
        self.gimbal_pitch = 0.0
        self.target_gimbal_pitch = 0.0
        self.align_state = "IDLE"
        self.align_target_id = None
        self._gimbal_demo_queue = []
        self._gimbal_demo_hold = 0.0
        self.posture = "STAND"
        self.trail = [[round(self.pose.x, 2), round(self.pose.y, 2), round(self.pose.z, 2)]]

    def _clear_task_runtime(self) -> None:
        self._obstacle_resume_state: Optional[TaskState] = None
        self.task_id = None
        self.task_type = None
        self.waypoints = []
        self.current_wp_idx = 0
        self.total_loops = 0
        self.current_loop = 0
        self.return_to_base = False
        self._returning_to_charge = False
        self._returning_to_spawn = False
        self.path = []
        self.path_idx = 0
        self.dwell_remaining_sec = 0.0
        self._posture_queue = []
        self._posture_timer = 0.0
        self._completed_steps = 0
        self._total_steps = 0

    def _set_state(self, new_state: TaskState, reason: str = "") -> None:
        if self.state == new_state:
            return
        old = self.state
        self.state = new_state
        self._emit(
            "STATE_CHANGE",
            "TERMINAL_STATE_CHANGED",
            self.terminal_id,
            f"{self.terminal_id}: {old.value} → {new_state.value}" + (f" ({reason})" if reason else ""),
            {"from": old.value, "to": new_state.value, "task_id": self.task_id, "reason": reason},
        )

    def assign_task(
        self,
        req: TaskRequest,
        scene: SceneData,
        dynamic_obstacles: List[DynamicObstacle],
    ) -> Dict[str, Any]:
        if self.state == TaskState.ERROR:
            raise ValueError(f"{self.terminal_id} 当前处于 ERROR 状态，请先执行恢复或复位")

        if req.task_type == TaskType.AUTO_CHARGE:
            return self.start_return_charge(scene, dynamic_obstacles, task_id=req.task_id, reason="AUTO_CHARGE 任务")

        if not req.waypoints:
            raise ValueError("任务至少需要 1 个目标航点")

        # Validate reachability for all waypoints sequentially before accepting
        sim_start = (self.pose.x, self.pose.y, self.floor_idx)
        first_path: List[PathPoint] = []
        resolved_wps: List[WaypointInput] = []
        for idx, wp in enumerate(req.waypoints):
            wp_floor = scene.infer_floor_idx(wp.z, wp.floor_idx)
            wp_z = scene.get_elevation(wp_floor, wp.x, wp.y)
            try:
                seg_path = find_path(scene, self.terminal_type, sim_start, (wp.x, wp.y, wp_floor), dynamic_obstacles)
            except TerrainUnreachableError as exc:
                self._emit(
                    "ALERT",
                    "UNREACHABLE_TERRAIN",
                    self.terminal_id,
                    f"{self.terminal_id} 拒单：{exc}",
                    {"code": "UNREACHABLE_TERRAIN", "point_id": wp.point_id, "x": wp.x, "y": wp.y, "floor_idx": wp_floor},
                )
                raise
            if idx == 0:
                first_path = seg_path
            sim_start = (wp.x, wp.y, wp_floor)
            wp_copy = wp.model_copy(update={"z": wp_z, "floor_idx": wp_floor})
            resolved_wps.append(wp_copy)

        self._clear_task_runtime()
        self.alert = None
        self.task_id = req.task_id or f"T_{int(time.time())}_{uuid.uuid4().hex[:4].upper()}"
        self.task_type = req.task_type
        self.waypoints = resolved_wps
        self.total_loops = max(1, req.loop_count)
        self.current_loop = 1
        self.current_wp_idx = 0
        self.return_to_base = req.return_to_base or (req.task_type == TaskType.POSTURE_DEMO)
        self._total_steps = len(resolved_wps) * self.total_loops + (1 if self.return_to_base else 0)
        self._completed_steps = 0

        # Prepare actuators for travel
        self.target_lift_height = 0.8
        self.target_gimbal_yaw = 0.0
        self.path = first_path
        self.path_idx = 0
        self._set_state(TaskState.MOVING, f"开始执行 {req.task_type.value}")
        return {
            "accepted": True,
            "task_id": self.task_id,
            "terminal_id": self.terminal_id,
            "waypoints_count": len(resolved_wps),
        }

    def start_return_charge(
        self,
        scene: SceneData,
        dynamic_obstacles: List[DynamicObstacle],
        task_id: Optional[str] = None,
        reason: str = "返航充电",
    ) -> Dict[str, Any]:
        if not scene.charging_points:
            raise ValueError("当前场景未配置充电桩")
        cp = scene.charging_points[0]
        cp_floor = int(cp.get("floor_idx", 0))
        base_x, base_y = float(cp["x"]), float(cp["y"])
        # Keep the second UMR clear of the original charging bays.
        bay_offsets = (
            [(0.0, 0.75), (0.0, 0.0), (0.9, 0.0)]
            if self.terminal_type == TerminalType.UGV
            else [(0.0, -0.8), (0.9, -0.5), (0.0, 0.0)]
        )
        if self.terminal_id == "ugv_02":
            bay_offsets = [(1.8, 0.75), (2.5, 0.0), (1.8, 0.0)]
        dock_x, dock_y = base_x, base_y
        path = None
        last_err: Optional[Exception] = None
        for ox, oy in bay_offsets:
            cand_x, cand_y = base_x + ox, base_y + oy
            try:
                path = find_path(
                    scene,
                    self.terminal_type,
                    (self.pose.x, self.pose.y, self.floor_idx),
                    (cand_x, cand_y, cp_floor),
                    dynamic_obstacles,
                )
                dock_x, dock_y = cand_x, cand_y
                break
            except TerrainUnreachableError as exc:
                last_err = exc
        if path is None:
            raise last_err or TerrainUnreachableError("无法规划到充电桩的路径")
        self._clear_task_runtime()
        self.alert = None
        self.task_id = task_id or f"CHG_{int(time.time())}"
        self.task_type = TaskType.AUTO_CHARGE
        self._returning_to_charge = True
        self.waypoints = [
            WaypointInput(
                point_id=cp["id"],
                name=cp.get("name", "充电桩"),
                x=dock_x,
                y=dock_y,
                z=float(cp.get("z", 0.0)),
                yaw=float(cp.get("yaw", 0.0)),
                floor_idx=cp_floor,
            )
        ]
        self._total_steps = 1
        self.target_lift_height = 0.8
        self.target_gimbal_yaw = 0.0
        self.path = path
        self.path_idx = 0
        self._set_state(TaskState.RETURNING, reason)
        return {"accepted": True, "task_id": self.task_id, "terminal_id": self.terminal_id}

    def _start_return_spawn(self, scene: SceneData, dynamic_obstacles: List[DynamicObstacle]) -> bool:
        spawn = scene.spawns.get(self.terminal_id)
        if not spawn:
            return False
        sf = int(spawn.get("floor_idx", 0))
        try:
            path = find_path(
                scene,
                self.terminal_type,
                (self.pose.x, self.pose.y, self.floor_idx),
                (float(spawn["x"]), float(spawn["y"]), sf),
                dynamic_obstacles,
            )
        except TerrainUnreachableError:
            return False
        self._returning_to_spawn = True
        self.path = path
        self.path_idx = 0
        self.target_lift_height = 0.8
        self._set_state(TaskState.RETURNING, "任务结束返航待命位")
        return True

    def pause(self) -> None:
        if self.state in (TaskState.MOVING, TaskState.DWELLING, TaskState.RETURNING):
            self._paused_from_state = self.state
            self.speed_mps = 0.0
            self._set_state(TaskState.PAUSED, "收到暂停指令")

    def resume(self) -> None:
        if self.state == TaskState.PAUSED and self._paused_from_state is not None:
            target = self._paused_from_state
            self._paused_from_state = None
            self._set_state(target, "恢复执行")

    def cancel(self) -> None:
        self.speed_mps = 0.0
        self.alert = None
        self.target_lift_height = 0.8
        self.target_gimbal_yaw = 0.0
        self.target_gimbal_pitch = 0.0
        self.align_target_id = None
        self.align_state = "IDLE"
        self._gimbal_demo_queue = []
        self._gimbal_demo_hold = 0.0
        self.posture = "STAND"
        self.pose.pitch = 0.0
        self._clear_task_runtime()
        self._set_state(TaskState.IDLE, "任务已取消")

    def set_gimbal_target(
        self,
        yaw: Optional[float] = None,
        pitch: Optional[float] = None,
        align_target_id: Optional[str] = "MANUAL",
    ) -> None:
        if self.terminal_type != TerminalType.UGV:
            return
        self._gimbal_demo_queue = []
        self._gimbal_demo_hold = 0.0
        if yaw is not None:
            self.target_gimbal_yaw = _normalize_angle(yaw)
        if pitch is not None:
            self.target_gimbal_pitch = max(-35.0, min(60.0, pitch))
        self.align_target_id = align_target_id

    def start_gimbal_demo_scan(self) -> None:
        """Trigger a visible 360-deg horizontal scan + pitch elevation alignment demo."""
        if self.terminal_type != TerminalType.UGV:
            return
        if self.lift_height < 1.35:
            self.target_lift_height = 1.6
        self.align_target_id = "SCAN_DEMO"
        self._gimbal_demo_queue = [
            (120.0, 14.0, 0.5),
            (-120.0, 24.0, 0.5),
            (35.0, 32.0, 1.4),
        ]
        self._gimbal_demo_hold = 0.0
        y0, p0, _ = self._gimbal_demo_queue[0]
        self.target_gimbal_yaw = y0
        self.target_gimbal_pitch = p0

    def trigger_error(self, code: str, message: str) -> None:
        self._obstacle_resume_state = None
        self.speed_mps = 0.0
        self.alert = AlertInfo(code=code, message=message, severity="ERROR")
        self._set_state(TaskState.ERROR, message)
        self._emit(
            "ALERT",
            code,
            self.terminal_id,
            f"{self.terminal_id} 告警 [{code}]: {message}",
            {"code": code, "message": message},
        )

    def recover(self) -> None:
        if self.state == TaskState.ERROR:
            self.alert = None
            self.speed_mps = 0.0
            self.posture = "STAND"
            self._clear_task_runtime()
            self._set_state(TaskState.IDLE, "人工接管恢复待命")

    def set_battery(self, pct: float, scene: SceneData, dynamic_obstacles: List[DynamicObstacle]) -> None:
        self.battery_pct = max(1.0, min(100.0, pct))
        self._emit(
            "ALERT",
            "LOW_BATTERY_INJECTED",
            self.terminal_id,
            f"{self.terminal_id} 电量模拟置为 {self.battery_pct:.1f}%",
            {"battery_pct": self.battery_pct},
        )
        if self.battery_pct < self.low_battery_threshold and self.state not in (
            TaskState.RETURNING,
            TaskState.CHARGING,
            TaskState.ERROR,
        ):
            try:
                self.start_return_charge(scene, dynamic_obstacles, reason="电量低于 20%，自动返航充电")
            except TerrainUnreachableError as exc:
                self.trigger_error("CHARGE_PATH_BLOCKED", f"低电返航路径受阻：{exc}")

    def check_dynamic_obstacles(
        self, scene: SceneData, dynamic_obstacles: List[DynamicObstacle], *, removed: bool = False,
    ) -> None:
        resume_state = self._obstacle_resume_state if removed else None
        if resume_state is None:
            if self.state not in (TaskState.MOVING, TaskState.RETURNING):
                return
            remaining = [(self.pose.x, self.pose.y, self.pose.z, self.floor_idx), *self.path[self.path_idx :]]
            if not path_intersects_obstacles(scene, remaining, dynamic_obstacles):
                return

        # Determine current target goal
        if self._returning_to_charge and self.waypoints:
            wp = self.waypoints[0]
            goal = (wp.x, wp.y, wp.floor_idx or 0)
        elif self._returning_to_charge and scene.charging_points:
            cp = scene.charging_points[0]
            goal = (float(cp["x"]), float(cp["y"]), int(cp.get("floor_idx", 0)))
        elif self._returning_to_spawn:
            sp = scene.spawns[self.terminal_id]
            goal = (float(sp["x"]), float(sp["y"]), int(sp.get("floor_idx", 0)))
        elif self.current_wp_idx < len(self.waypoints):
            wp = self.waypoints[self.current_wp_idx]
            goal = (wp.x, wp.y, wp.floor_idx or 0)
        else:
            return

        if resume_state is None:
            self._emit(
                "ALERT",
                "OBSTACLE_DETECTED",
                self.terminal_id,
                f"{self.terminal_id} 检测到临时障碍物阻塞路径，尝试局部绕行重规划",
                {"x": round(self.pose.x, 2), "y": round(self.pose.y, 2)},
            )
        try:
            new_path = find_path(
                scene,
                self.terminal_type,
                (self.pose.x, self.pose.y, self.floor_idx),
                goal,
                dynamic_obstacles,
            )
            self.path = new_path
            self.path_idx = 0
            if resume_state is not None:
                self._obstacle_resume_state = None
                self.alert = None
                self._set_state(resume_state, "障碍已移除，恢复任务")
                return
            self.alert = AlertInfo(
                code="OBSTACLE_DETECTED",
                message="检测到临时障碍物，已重规划绕行",
                severity="WARNING",
            )
        except TerrainUnreachableError:
            if resume_state is None:
                interrupted_state = self.state
                self.trigger_error("PATH_BLOCKED", "前方临时障碍物完全阻断通道，已安全停障")
                self._obstacle_resume_state = interrupted_state

    def step(self, dt: float, scene: SceneData, dynamic_obstacles: List[DynamicObstacle],
             pair_gimbal_target: Optional[Tuple[float, float]] = None) -> None:
        if dt <= 0:
            return

        # Smoothly actuate UGV lift & dual-axis gimbal with realistic max angular rates
        if self.terminal_type == TerminalType.UGV:
            self.lift_height = _move_towards(self.lift_height, self.target_lift_height, 0.85 * dt)
            yaw, pitch = pair_gimbal_target or (self.target_gimbal_yaw, self.target_gimbal_pitch)
            self.gimbal_yaw = _move_angle_towards(self.gimbal_yaw, yaw, 60.0 * dt)
            self.gimbal_pitch = _move_towards(self.gimbal_pitch, pitch, 45.0 * dt)
            if pair_gimbal_target is None:
                self._step_manual_gimbal(dt)

        # Battery consumption & charging
        self._update_battery(dt, scene, dynamic_obstacles)

        if self.state in (TaskState.IDLE, TaskState.PAUSED, TaskState.ERROR):
            self.speed_mps = 0.0
            if self.state == TaskState.IDLE and self.terminal_type == TerminalType.QUADRUPED:
                self.posture = "STAND"
                self.pose.pitch = _move_towards(self.pose.pitch, 0.0, 45.0 * dt)
            return

        if self.state == TaskState.CHARGING:
            self.speed_mps = 0.0
            if self.battery_pct >= 99.9:
                self.battery_pct = 100.0
                self._clear_task_runtime()
                self._set_state(TaskState.IDLE, "充电完成 (100%)，恢复待命")
            return

        if self.state == TaskState.DWELLING:
            self.speed_mps = 0.0
            self._step_dwelling(dt, scene, dynamic_obstacles)
            return

        if self.state in (TaskState.MOVING, TaskState.RETURNING):
            # Ensure UGV lowers lift before moving
            if self.terminal_type == TerminalType.UGV and self.lift_height > MOVING_LIFT_MAX_M:
                self.target_lift_height = 0.8
                self.speed_mps = 0.0
                return
            self._step_moving(dt, scene, dynamic_obstacles)

    def _step_manual_gimbal(self, dt: float) -> None:
        yaw_err = abs(_normalize_angle(self.target_gimbal_yaw - self.gimbal_yaw))
        pitch_err = abs(self.target_gimbal_pitch - self.gimbal_pitch)
        is_locked = yaw_err < 3.0 and pitch_err < 3.0

        # Advance queued scan-and-lock sequence (for demo scan or WAYPOINT_DWELL sweep)
        if self._gimbal_demo_queue:
            if is_locked:
                self._gimbal_demo_hold += dt
                if self._gimbal_demo_hold >= self._gimbal_demo_queue[0][2]:
                    self._gimbal_demo_queue.pop(0)
                    self._gimbal_demo_hold = 0.0
                    if self._gimbal_demo_queue:
                        ny, np_, _ = self._gimbal_demo_queue[0]
                        self.target_gimbal_yaw = ny
                        self.target_gimbal_pitch = np_
                        yaw_err = abs(_normalize_angle(self.target_gimbal_yaw - self.gimbal_yaw))
                        pitch_err = abs(self.target_gimbal_pitch - self.gimbal_pitch)
                        is_locked = yaw_err < 3.0 and pitch_err < 3.0

        if self.align_target_id is not None or self._gimbal_demo_queue:
            self.align_state = "LOCKED" if (is_locked and not self._gimbal_demo_queue) else (
                "LOCKED" if (is_locked and len(self._gimbal_demo_queue) == 1) else "ALIGNING"
            )
        else:
            self.align_state = "IDLE"

    def _update_battery(self, dt: float, scene: SceneData, dynamic_obstacles: List[DynamicObstacle]) -> None:
        mins = dt / 60.0
        if self.state == TaskState.CHARGING:
            self.battery_pct = min(100.0, self.battery_pct + 3.0 * mins)
            return

        if self.terminal_type == TerminalType.UGV:
            rate = 1.2 if self.state in (TaskState.MOVING, TaskState.RETURNING) else 0.5
        else:
            if self.state in (TaskState.MOVING, TaskState.RETURNING):
                cur_terrain = scene.get_terrain(self.floor_idx, self.pose.x, self.pose.y)
                rate = 2.5 if cur_terrain == TerrainType.STAIRS else 1.8
            else:
                rate = 0.6

        self.battery_pct = max(0.0, self.battery_pct - rate * mins)
        if (
            self.battery_pct < self.low_battery_threshold
            and self.state not in (TaskState.RETURNING, TaskState.CHARGING, TaskState.ERROR)
        ):
            self._emit(
                "ALERT",
                "LOW_BATTERY",
                self.terminal_id,
                f"{self.terminal_id} 电量低于 {self.low_battery_threshold:.0f}%，触发自主返航充电",
                {"battery_pct": round(self.battery_pct, 1)},
            )
            try:
                self.start_return_charge(scene, dynamic_obstacles, reason="低电自动返航")
            except TerrainUnreachableError as exc:
                self.trigger_error("CHARGE_PATH_BLOCKED", f"低电返航失败：{exc}")

    def _step_moving(self, dt: float, scene: SceneData, dynamic_obstacles: List[DynamicObstacle]) -> None:
        if self.path_idx >= len(self.path):
            self._on_segment_arrived(scene, dynamic_obstacles)
            return

        tx, ty, tz, tf = self.path[self.path_idx]
        dx = tx - self.pose.x
        dy = ty - self.pose.y
        horiz_dist = math.hypot(dx, dy)

        cur_terrain = scene.get_terrain(self.floor_idx, self.pose.x, self.pose.y)
        if self.terminal_type == TerminalType.UGV:
            max_speed = 1.5
            if cur_terrain == TerrainType.RAMP:
                max_speed = 1.0
        else:
            max_speed = 0.4 if cur_terrain == TerrainType.STAIRS else 1.0
            if cur_terrain == TerrainType.GRASS_GRAVEL:
                max_speed = 0.85

        # Slow down smoothly when approaching final waypoint
        is_last = self.path_idx == len(self.path) - 1
        if is_last and horiz_dist < 1.2:
            max_speed = max(0.3, max_speed * (horiz_dist / 1.2))

        max_speed *= max(0.0, min(1.0, self.speed_scale))
        if max_speed <= 0.01:
            self.speed_mps = 0.0
            return

        self.speed_mps = max_speed
        step_dist = max_speed * dt

        if horiz_dist > 1e-4:
            target_yaw = math.degrees(math.atan2(dy, dx))
            self.pose.yaw = _move_angle_towards(self.pose.yaw, target_yaw, 240.0 * dt)

        prev_z = self.pose.z
        if horiz_dist <= step_dist + 0.05:
            self.pose.x = tx
            self.pose.y = ty
            self.floor_idx = tf
            self.pose.z = scene.get_elevation(self.floor_idx, self.pose.x, self.pose.y)
            self.path_idx += 1
        else:
            ratio = step_dist / horiz_dist
            self.pose.x += dx * ratio
            self.pose.y += dy * ratio
            self.pose.z = scene.get_elevation(self.floor_idx, self.pose.x, self.pose.y)

        # Compute realistic pitch from elevation slope
        dz = self.pose.z - prev_z
        actual_horiz = max(min(step_dist, horiz_dist), 1e-4)
        if abs(dz) > 1e-4:
            raw_pitch = math.degrees(math.atan2(dz, actual_horiz))
            raw_pitch = max(-28.0, min(28.0, raw_pitch))
            self.pose.pitch = _move_towards(self.pose.pitch, raw_pitch, 120.0 * dt)
        else:
            self.pose.pitch = _move_towards(self.pose.pitch, 0.0, 90.0 * dt)

        self.floor_label = scene.get_floor_label(self.floor_idx, self.pose.z)

        if self.terminal_type == TerminalType.QUADRUPED:
            self.gait_phase = (self.gait_phase + dt * (5.5 if cur_terrain == TerrainType.STAIRS else 7.5)) % (2 * math.pi)
            if cur_terrain == TerrainType.STAIRS or abs(self.pose.pitch) > 5.0:
                self.posture = "CLIMB_STAIRS"
            else:
                self.posture = "WALK"

        # Record trail every 0.35m
        self._trail_accum += min(step_dist, horiz_dist)
        if self._trail_accum >= 0.35:
            self._trail_accum = 0.0
            self.trail.append([round(self.pose.x, 2), round(self.pose.y, 2), round(self.pose.z, 2)])
            if len(self.trail) > 400:
                self.trail = self.trail[-400:]

        if self.path_idx >= len(self.path):
            self._on_segment_arrived(scene, dynamic_obstacles)

    def _on_segment_arrived(self, scene: SceneData, dynamic_obstacles: List[DynamicObstacle]) -> None:
        self.speed_mps = 0.0
        self.path = []
        self.path_idx = 0

        if self._returning_to_charge:
            self._completed_steps = self._total_steps
            self.pose.pitch = 0.0
            self.posture = "STAND"
            self._set_state(TaskState.CHARGING, "已抵达充电桩，开始充电")
            return

        if self._returning_to_spawn:
            self._completed_steps = self._total_steps
            self.pose.pitch = 0.0
            self.posture = "STAND"
            self._finish_task()
            return

        wp = self.waypoints[self.current_wp_idx]
        self.pose.yaw = wp.yaw
        self.pose.pitch = 0.0
        self._completed_steps += 1

        # Determine dwell & waypoint actions
        dwell = wp.dwell_sec
        action = wp.action
        if self.task_type == TaskType.POSTURE_DEMO:
            postures = (action.postures if action and action.postures else ["STAND", "CROUCH", "TILT_15"])
            hold = (action.posture_hold_sec if action and action.posture_hold_sec else 2.0)
            self._posture_queue = list(postures)
            self._posture_hold_sec = hold
            self._posture_timer = hold
            self.posture = self._posture_queue[0]
            self.dwell_remaining_sec = max(dwell, hold * len(postures))
            self._apply_posture_pitch(self.posture)
            self._set_state(TaskState.DWELLING, f"到达 {wp.point_id}，执行姿态演示序列")
            return

        if action:
            if self.terminal_type == TerminalType.UGV:
                if action.lift_height is not None:
                    self.target_lift_height = action.lift_height
                if action.gimbal_yaw is not None:
                    # Execute a visible horizontal sweep before locking onto target gimbal_yaw
                    sweep_yaw = _normalize_angle(action.gimbal_yaw - 65.0)
                    self.align_target_id = wp.point_id
                    self._gimbal_demo_queue = [
                        (sweep_yaw, 10.0, 0.25),
                        (action.gimbal_yaw, 12.0, 1.0),
                    ]
                    self._gimbal_demo_hold = 0.0
                    self.target_gimbal_yaw = sweep_yaw
                    self.target_gimbal_pitch = 10.0
            else:
                if action.posture:
                    self.posture = action.posture
                    self._apply_posture_pitch(self.posture)

        if dwell > 0.0:
            self.dwell_remaining_sec = dwell
            self._set_state(TaskState.DWELLING, f"到达 {wp.point_id}，停泊 {dwell:.0f}s")
        else:
            self._advance_to_next_waypoint(scene, dynamic_obstacles)

    def _apply_posture_pitch(self, posture: str) -> None:
        if posture == "TILT_15":
            self.pose.pitch = -15.0
        else:
            self.pose.pitch = 0.0

    def _step_dwelling(self, dt: float, scene: SceneData, dynamic_obstacles: List[DynamicObstacle]) -> None:
        self.dwell_remaining_sec = max(0.0, self.dwell_remaining_sec - dt)

        if self._posture_queue:
            self._posture_timer -= dt
            if self._posture_timer <= 0.0 and len(self._posture_queue) > 1:
                self._posture_queue.pop(0)
                self.posture = self._posture_queue[0]
                self._apply_posture_pitch(self.posture)
                self._posture_timer = self._posture_hold_sec

        if self.dwell_remaining_sec <= 0.0:
            self._posture_queue = []
            if self.terminal_type == TerminalType.UGV:
                self.target_lift_height = 0.8
                self.target_gimbal_yaw = 0.0
                self.target_gimbal_pitch = 0.0
                self.align_target_id = None
                self.align_state = "IDLE"
                self._gimbal_demo_queue = []
                self._gimbal_demo_hold = 0.0
            else:
                self.posture = "STAND"
                self.pose.pitch = 0.0
            self._advance_to_next_waypoint(scene, dynamic_obstacles)

    def _advance_to_next_waypoint(self, scene: SceneData, dynamic_obstacles: List[DynamicObstacle]) -> None:
        self.current_wp_idx += 1
        if self.current_wp_idx >= len(self.waypoints):
            if self.current_loop < self.total_loops:
                self.current_loop += 1
                self.current_wp_idx = 0
            else:
                if self.return_to_base and not self._returning_to_spawn:
                    if self._start_return_spawn(scene, dynamic_obstacles):
                        return
                self._finish_task()
                return

        wp = self.waypoints[self.current_wp_idx]
        try:
            self.path = find_path(
                scene,
                self.terminal_type,
                (self.pose.x, self.pose.y, self.floor_idx),
                (wp.x, wp.y, wp.floor_idx or 0),
                dynamic_obstacles,
            )
            self.path_idx = 0
            self._set_state(TaskState.MOVING, f"前往航点 {wp.point_id} (第 {self.current_loop}/{self.total_loops} 轮)")
        except TerrainUnreachableError as exc:
            self.trigger_error("PATH_BLOCKED", f"前往 {wp.point_id} 路径受阻：{exc}")

    def _finish_task(self) -> None:
        finished_id = self.task_id
        finished_type = self.task_type.value if self.task_type else ""
        self._set_state(TaskState.COMPLETED, f"任务 {finished_id} 已完成")
        self._emit(
            "STATE_CHANGE",
            "TASK_COMPLETED",
            self.terminal_id,
            f"{self.terminal_id} 完成任务 {finished_id} ({finished_type})",
            {"task_id": finished_id, "task_type": finished_type},
        )
        self._clear_task_runtime()
        self.alert = None
        self._set_state(TaskState.IDLE, "回到待命")

    def compute_progress(self) -> int:
        if self.state == TaskState.IDLE:
            return 0
        if self.state == TaskState.COMPLETED:
            return 100
        if self.state == TaskState.CHARGING:
            return int(round(self.battery_pct))
        if self._total_steps <= 0:
            return 0
        frac = self._completed_steps / self._total_steps
        if self.state in (TaskState.MOVING, TaskState.RETURNING) and self.path:
            seg_frac = self.path_idx / max(1, len(self.path))
            frac = min(0.99, (self._completed_steps + seg_frac * 0.85) / self._total_steps)
        return max(0, min(100, int(round(frac * 100))))

    def to_telemetry(self) -> TerminalTelemetry:
        extra: Dict[str, Any]
        if self.terminal_type == TerminalType.UGV:
            extra = {
                "lift_height": round(self.lift_height, 2),
                "gimbal_yaw": round(self.gimbal_yaw, 1),
                "gimbal_pitch": round(self.gimbal_pitch, 1),
                "align_state": self.align_state,
                "align_target_id": self.align_target_id,
                "floor": self.floor_label,
            }
        else:
            extra = {
                "posture": self.posture,
                "gait_phase": round(self.gait_phase, 2),
                "floor": self.floor_label,
            }

        planned = [[round(p[0], 2), round(p[1], 2), round(p[2], 2)] for p in self.path[self.path_idx :]]
        target_wps = [
            {
                "point_id": wp.point_id,
                "name": wp.name or wp.point_id,
                "x": wp.x,
                "y": wp.y,
                "z": wp.z,
                "floor_idx": wp.floor_idx or 0,
            }
            for wp in self.waypoints
        ]

        return TerminalTelemetry(
            terminal_id=self.terminal_id,
            terminal_type=self.terminal_type,
            scene_id=self.scene_id,
            timestamp_ms=int(time.time() * 1000),
            pose=Pose3D(
                x=round(self.pose.x, 3),
                y=round(self.pose.y, 3),
                z=round(self.pose.z, 3),
                roll=round(self.pose.roll, 1),
                pitch=round(self.pose.pitch, 1),
                yaw=round(self.pose.yaw, 1),
            ),
            floor_idx=self.floor_idx,
            speed_mps=round(self.speed_mps, 2),
            battery_pct=round(self.battery_pct, 1),
            task_id=self.task_id,
            task_type=self.task_type.value if self.task_type else None,
            task_state=self.state,
            progress_pct=self.compute_progress(),
            current_loop=self.current_loop,
            total_loops=self.total_loops,
            dwell_remaining_sec=round(self.dwell_remaining_sec, 1),
            extra=extra,
            alert=self.alert,
            planned_path=planned,
            trail=self.trail,
            target_waypoints=target_wps,
        )
