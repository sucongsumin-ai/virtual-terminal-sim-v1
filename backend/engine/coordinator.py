from __future__ import annotations

import math
import time
import uuid
from typing import Any, Callable, Dict, List, Optional, Tuple

from backend.engine.pathfinder import TerrainUnreachableError
from backend.engine.scene_loader import ALLOWED_TERRAINS, SceneData
from backend.engine.terminal import VirtualTerminal, _normalize_angle
from backend.models import (
    CoopCommandRequest,
    CoopState,
    CoopTaskRequest,
    CoopType,
    DynamicObstacle,
    TaskRequest,
    TaskState,
    TaskType,
    TerminalType,
    WaypointInput,
)

EventCallback = Callable[[str, str, Optional[str], str, Dict[str, Any]], None]


class CoopCoordinator:
    """Decoupled UGV-Quadruped collaboration coordinator.

    Supports:
    1. RELAY_HANDOFF: UGV moves to nearest flat handoff point, lifts mast to 2.2m,
       emits HANDOFF_READY, tracks Dog with gimbal at 20Hz while Dog penetrates
       stairs/rough terrain and returns.
    2. ESCORT_TRACK: Leader (default dog_01) follows route while follower (ugv_01)
       dynamically regulates speed & waypoints to hold target_distance_m and aims
       its gimbal continuously at dog_01.
    """

    def __init__(self, terminals: Dict[str, VirtualTerminal], emit_event: EventCallback) -> None:
        self.terminals = terminals
        self._emit = emit_event
        self.state = CoopState()
        self._paused: bool = False
        self._paused_phase: Optional[str] = None
        self._handoff_wp: Optional[WaypointInput] = None
        self._final_wp: Optional[WaypointInput] = None
        self._dwell_sec: float = 3.0
        self._replan_timer: float = 0.0
        self._leader_history: List[Tuple[float, float, int]] = []
        self._escort_settle_timer: float = 0.0
        self._speed_limit_mps: Optional[float] = None

    def reset(self) -> None:
        self._restore_terminal_defaults()
        self.state = CoopState()
        self._paused = False
        self._paused_phase = None
        self._handoff_wp = None
        self._final_wp = None
        self._replan_timer = 0.0
        self._leader_history.clear()
        self._escort_settle_timer = 0.0
        self._speed_limit_mps = None

    def _restore_terminal_defaults(self) -> None:
        for term in self.terminals.values():
            term.speed_scale = 1.0
        ugv = self.terminals.get("ugv_01")
        if ugv is not None:
            ugv.align_target_id = None
            ugv.target_gimbal_pitch = 0.0
            ugv._gimbal_demo_queue = []

    def _set_phase(self, phase: str, summary: str, payload: Optional[Dict[str, Any]] = None) -> None:
        if self.state.phase == phase:
            return
        old = self.state.phase
        self.state.phase = phase
        self._emit(
            "STATE_CHANGE",
            "COOP_PHASE_CHANGED",
            None,
            summary,
            {"coop_id": self.state.coop_id, "from": old, "to": phase, **(payload or {})},
        )

    def _compute_distance_and_gimbal(self, target_id: str = "dog_01") -> Tuple[float, float, float]:
        ugv = self.terminals["ugv_01"]
        target = self.terminals[target_id]
        dx = target.pose.x - ugv.pose.x
        dy = target.pose.y - ugv.pose.y
        panel_z = ugv.pose.z + ugv.lift_height
        target_z = target.pose.z + 0.52
        dz = target_z - panel_z
        dist = math.sqrt(dx * dx + dy * dy + (target.pose.z - ugv.pose.z) ** 2)
        global_bearing = math.degrees(math.atan2(dy, dx))
        rel_gimbal = _normalize_angle(global_bearing - ugv.pose.yaw)
        horiz = max(0.35, math.hypot(dx, dy))
        pitch_deg = max(-35.0, min(55.0, math.degrees(math.atan2(dz, horiz))))
        return round(dist, 2), round(rel_gimbal, 1), round(pitch_deg, 1)

    def _aim_ugv_gimbal_at_dog(self, target_id: str = "dog_01") -> Tuple[float, float]:
        dist, rel_gimbal, pitch_deg = self._compute_distance_and_gimbal(target_id)
        ugv = self.terminals["ugv_01"]
        ugv.target_gimbal_yaw = rel_gimbal
        ugv.target_gimbal_pitch = pitch_deg
        ugv.align_target_id = target_id
        self.state.distance_m = dist
        self.state.gimbal_target_deg = rel_gimbal
        return dist, rel_gimbal

    def _find_best_handoff_point(
        self,
        scene: SceneData,
        ugv: VirtualTerminal,
        goal: WaypointInput,
        dynamic_obstacles: List[DynamicObstacle],
    ) -> WaypointInput:
        """Select the closest UGV-reachable flat/ramp point to the blind-zone goal."""
        ugv_start = (ugv.pose.x, ugv.pose.y, ugv.floor_idx)
        candidates: List[Tuple[float, WaypointInput]] = []

        # 1. Prefer semantic preset waypoints on UGV-passable terrain
        for wp in scene.waypoints:
            wf = int(wp.get("floor_idx", 0))
            wx, wy = float(wp["x"]), float(wp["y"])
            terrain = scene.get_terrain(wf, wx, wy, dynamic_obstacles)
            if terrain not in ALLOWED_TERRAINS[TerminalType.UGV]:
                continue
            d = math.hypot(wx - goal.x, wy - goal.y) + abs(wf - (goal.floor_idx or 0)) * 2.0
            candidates.append(
                (
                    d,
                    WaypointInput(
                        point_id=wp.get("point_id", "HANDOFF"),
                        name=wp.get("name", "交接点"),
                        x=wx,
                        y=wy,
                        z=scene.get_elevation(wf, wx, wy),
                        yaw=float(wp.get("yaw", 0.0)),
                        floor_idx=wf,
                    ),
                )
            )

        candidates.sort(key=lambda item: item[0])
        for _, cand in candidates:
            try:
                ugv.parking_path(scene, ugv_start, (cand.x, cand.y, cand.floor_idx or 0), dynamic_obstacles)
                return cand
            except TerrainUnreachableError:
                continue

        # 2. Fallback: scan floor 0 grid for nearest UGV-passable cell
        best_pt: Optional[WaypointInput] = None
        best_dist = 1e9
        for r in range(0, scene.rows, 2):
            for c in range(0, scene.cols, 2):
                if scene.base_terrain[0][r][c] not in ALLOWED_TERRAINS[TerminalType.UGV]:
                    continue
                wx, wy = scene.grid_to_world(c, r)
                d = math.hypot(wx - goal.x, wy - goal.y)
                if d < best_dist:
                    try:
                        ugv.parking_path(scene, ugv_start, (wx, wy, 0), dynamic_obstacles)
                        best_dist = d
                        best_pt = WaypointInput(
                            point_id="HANDOFF",
                            name="自动交接点",
                            x=wx,
                            y=wy,
                            z=scene.get_elevation(0, wx, wy),
                            floor_idx=0,
                        )
                    except TerrainUnreachableError:
                        continue
        if best_pt is None:
            raise TerrainUnreachableError("无法为 ugv_01 找到可达的平地交接点")
        return best_pt

    def assign_task(
        self,
        req: CoopTaskRequest,
        scene: SceneData,
        dynamic_obstacles: List[DynamicObstacle],
    ) -> Dict[str, Any]:
        ugv = self.terminals["ugv_01"]
        dog = self.terminals["dog_01"]
        if ugv.state == TaskState.ERROR or dog.state == TaskState.ERROR:
            raise ValueError("存在处于 ERROR 状态的终端，请先恢复或复位后再启动协同任务")
        if not req.waypoints:
            raise ValueError("协同任务至少需要 1 个目标航点")

        # Cancel any prior single/coop tasks cleanly
        self.reset()
        ugv.cancel()
        dog.cancel()

        coop_id = req.coop_id or f"COOP_{int(time.time())}_{uuid.uuid4().hex[:4].upper()}"
        self._dwell_sec = req.dwell_sec
        self._speed_limit_mps = req.speed_limit_mps

        if req.coop_type == CoopType.RELAY_HANDOFF:
            final_raw = req.waypoints[-1]
            final_floor = scene.infer_floor_idx(final_raw.z, final_raw.floor_idx)
            final_wp = final_raw.model_copy(
                update={
                    "floor_idx": final_floor,
                    "z": scene.get_elevation(final_floor, final_raw.x, final_raw.y),
                    "dwell_sec": req.dwell_sec,
                }
            )
            # Validate dog can actually reach final blind-zone target
            dog.parking_path(
                scene,
                (dog.pose.x, dog.pose.y, dog.floor_idx),
                (final_wp.x, final_wp.y, final_floor),
                dynamic_obstacles,
            )
            handoff_wp = req.handoff_waypoint
            if handoff_wp is None:
                handoff_wp = self._find_best_handoff_point(scene, ugv, final_wp, dynamic_obstacles)
            else:
                ugv.parking_path(scene, (ugv.pose.x, ugv.pose.y, ugv.floor_idx),
                                 (handoff_wp.x, handoff_wp.y, handoff_wp.floor_idx or 0), dynamic_obstacles)

            self._handoff_wp = handoff_wp
            self._final_wp = final_wp
            dist, rel_gimbal, _ = self._compute_distance_and_gimbal()
            self.state = CoopState(
                active=True,
                coop_id=coop_id,
                coop_type=CoopType.RELAY_HANDOFF.value,
                phase="UGV_APPROACHING",
                leader_id="ugv_01",
                follower_id="dog_01",
                distance_m=dist,
                target_distance_m=req.target_distance_m,
                gimbal_target_deg=rel_gimbal,
                link_status="OK",
                handoff_point=[handoff_wp.x, handoff_wp.y, handoff_wp.z],
                final_target=[final_wp.x, final_wp.y, final_wp.z],
            )
            ugv.assign_task(
                TaskRequest(
                    task_id=f"{coop_id}_UGV",
                    scene_id=scene.scene_id,
                    task_type=TaskType.WAYPOINT_DWELL,
                    speed_limit_mps=self._speed_limit_mps,
                    waypoints=[handoff_wp.model_copy(update={"dwell_sec": 0.0})],
                ),
                scene,
                dynamic_obstacles,
            )
            self._emit(
                "STATE_CHANGE",
                "COOP_STARTED",
                None,
                f"启动跨地形接力协同 [{coop_id}]：ugv_01 前往交接点 {handoff_wp.point_id}，最终盲区 {final_wp.point_id}",
                self.state.model_dump(),
            )
            return {"accepted": True, "coop_id": coop_id, "coop_type": req.coop_type.value, "handoff": handoff_wp.model_dump()}

        # Mode 2: ESCORT_TRACK
        leader_id = req.leader_id if req.leader_id in self.terminals else "dog_01"
        follower_id = req.follower_id if req.follower_id in self.terminals and req.follower_id != leader_id else (
            "ugv_01" if leader_id == "dog_01" else "dog_01"
        )
        leader = self.terminals[leader_id]
        leader_task_type = TaskType.ROUTE_PATROL if req.loop_count > 1 else TaskType.AVOIDANCE_PATROL
        leader.assign_task(
            TaskRequest(
                task_id=f"{coop_id}_LEAD",
                scene_id=scene.scene_id,
                task_type=leader_task_type,
                speed_limit_mps=self._speed_limit_mps,
                loop_count=req.loop_count,
                waypoints=req.waypoints,
            ),
            scene,
            dynamic_obstacles,
        )

        dist, rel_gimbal, _ = self._compute_distance_and_gimbal()
        self._leader_history = [(leader.pose.x, leader.pose.y, leader.floor_idx)]
        self._replan_timer = 0.0
        self._escort_settle_timer = 0.0
        self.state = CoopState(
            active=True,
            coop_id=coop_id,
            coop_type=CoopType.ESCORT_TRACK.value,
            phase="ESCORTING",
            leader_id=leader_id,
            follower_id=follower_id,
            distance_m=dist,
            target_distance_m=req.target_distance_m,
            gimbal_target_deg=rel_gimbal,
            link_status="OK",
        )
        self._emit(
            "STATE_CHANGE",
            "COOP_STARTED",
            None,
            f"启动定距跟随协同 [{coop_id}]：{leader_id} 领航 / {follower_id} 跟随 (目标间距 {req.target_distance_m:.1f}m)",
            self.state.model_dump(),
        )
        return {"accepted": True, "coop_id": coop_id, "coop_type": req.coop_type.value}

    def execute_command(self, req: CoopCommandRequest) -> Dict[str, Any]:
        if not self.state.active:
            return {"ok": True, "active": False, "command": req.command}

        ugv = self.terminals["ugv_01"]
        dog = self.terminals["dog_01"]
        if req.command == "PAUSE":
            if not self._paused:
                self._paused = True
                self._paused_phase = self.state.phase
                ugv.pause()
                dog.pause()
                self._set_phase("PAUSED", f"协同任务 [{self.state.coop_id}] 已暂停")
        elif req.command == "RESUME":
            if self._paused:
                self._paused = False
                ugv.resume()
                dog.resume()
                self._set_phase(self._paused_phase or "ESCORTING", f"协同任务 [{self.state.coop_id}] 已恢复")
                self._paused_phase = None
        elif req.command == "CANCEL":
            cid = self.state.coop_id
            ugv.cancel()
            dog.cancel()
            self.reset()
            self._emit("STATE_CHANGE", "COOP_CANCELLED", None, f"协同任务 [{cid}] 已取消", {"coop_id": cid})
        return {"ok": True, "command": req.command, "coop_state": self.state.model_dump()}

    def _degrade(self, reason: str) -> None:
        cid = self.state.coop_id
        self._restore_terminal_defaults()
        self.state.active = False
        self.state.phase = "DEGRADED"
        self.state.link_status = "WARN"
        self._emit(
            "ALERT",
            "COOP_DEGRADED",
            None,
            f"协同任务 [{cid}] 安全降级：{reason}",
            {"coop_id": cid, "reason": reason},
        )

    def _complete(self, summary: str) -> None:
        cid = self.state.coop_id
        ugv = self.terminals["ugv_01"]
        ugv.target_lift_height = 0.8
        ugv.target_gimbal_yaw = 0.0
        self._restore_terminal_defaults()
        self.state.active = False
        self.state.phase = "COMPLETED"
        self.state.link_status = "OK"
        self._emit(
            "STATE_CHANGE",
            "COOP_COMPLETED",
            None,
            summary,
            {"coop_id": cid, "coop_type": self.state.coop_type},
        )

    def step(self, dt: float, scene: SceneData, dynamic_obstacles: List[DynamicObstacle]) -> None:
        if not self.state.active or self._paused:
            return

        ugv = self.terminals["ugv_01"]
        dog = self.terminals["dog_01"]

        # Safety degradation if either terminal hits ERROR or low-battery return/charging
        for term in (ugv, dog):
            if term.state == TaskState.ERROR:
                self._degrade(f"{term.terminal_id} 进入 ERROR 状态")
                return
            if term.state in (TaskState.RETURNING, TaskState.CHARGING) and term._returning_to_charge:
                self._degrade(f"{term.terminal_id} 触发低电返航充电")
                return

        if self.state.coop_type == CoopType.RELAY_HANDOFF.value:
            self._step_relay(dt, scene, dynamic_obstacles)
        elif self.state.coop_type == CoopType.ESCORT_TRACK.value:
            self._step_escort(dt, scene, dynamic_obstacles)

    def _step_relay(self, dt: float, scene: SceneData, dynamic_obstacles: List[DynamicObstacle]) -> None:
        ugv = self.terminals["ugv_01"]
        dog = self.terminals["dog_01"]

        if self.state.phase == "UGV_APPROACHING":
            dist, rel_gimbal, _ = self._compute_distance_and_gimbal()
            self.state.distance_m = dist
            self.state.gimbal_target_deg = rel_gimbal
            if ugv.state == TaskState.IDLE:
                ugv.target_lift_height = 2.2
                self._set_phase("UGV_LIFTING", "ugv_01 抵达交接点，正在升杆至 2.2m 建立中继基准")
            return

        if self.state.phase == "UGV_LIFTING":
            ugv.target_lift_height = 2.2
            self._aim_ugv_gimbal_at_dog()
            if ugv.lift_height >= 2.15:
                self._emit(
                    "STATE_CHANGE",
                    "HANDOFF_READY",
                    "ugv_01",
                    f"HANDOFF_READY：ugv_01 升杆 2.2m 就位，派发 dog_01 穿越复杂地形前往 {self._final_wp.point_id}",
                    {"coop_id": self.state.coop_id, "lift_height": round(ugv.lift_height, 2)},
                )
                try:
                    dog.assign_task(
                        TaskRequest(
                            task_id=f"{self.state.coop_id}_DOG_GO",
                            scene_id=scene.scene_id,
                            task_type=TaskType.TERRAIN_REACH,
                            speed_limit_mps=self._speed_limit_mps,
                            waypoints=[self._final_wp],
                        ),
                        scene,
                        dynamic_obstacles,
                    )
                    self._set_phase("DOG_PENETRATING", f"dog_01 出发前往盲区 {self._final_wp.point_id}，ugv_01 云台实时跟踪")
                except TerrainUnreachableError as exc:
                    self._degrade(f"dog_01 前往盲区失败：{exc}")
            return

        if self.state.phase == "DOG_PENETRATING":
            ugv.target_lift_height = 2.2
            dist, _ = self._aim_ugv_gimbal_at_dog()
            self.state.link_status = "WARN" if dist > 26.0 else "OK"
            if dog.state == TaskState.IDLE:
                # Dog finished blind-zone dwell -> return near handoff point
                hx, hy, hf = self._handoff_wp.x, self._handoff_wp.y, self._handoff_wp.floor_idx or 0
                ret_x, ret_y = hx, hy
                for ox, oy in ((-1.2, 0.0), (0.0, -1.2), (0.0, 1.2), (1.2, 0.0), (0.0, 0.0)):
                    tx, ty = hx + ox, hy + oy
                    if scene.get_terrain(hf, tx, ty, dynamic_obstacles) in ALLOWED_TERRAINS[TerminalType.QUADRUPED]:
                        ret_x, ret_y = tx, ty
                        break
                try:
                    dog.assign_task(
                        TaskRequest(
                            task_id=f"{self.state.coop_id}_DOG_RET",
                            scene_id=scene.scene_id,
                            task_type=TaskType.TERRAIN_REACH,
                            speed_limit_mps=self._speed_limit_mps,
                            waypoints=[
                                WaypointInput(
                                    point_id="HANDOFF_RET",
                                    name="交接点返航位",
                                    x=ret_x,
                                    y=ret_y,
                                    z=scene.get_elevation(hf, ret_x, ret_y),
                                    floor_idx=hf,
                                    dwell_sec=0.0,
                                )
                            ],
                        ),
                        scene,
                        dynamic_obstacles,
                    )
                    self._set_phase("DOG_RETURNING", "dog_01 完成盲区打卡，正在返回交接点完成接力")
                except TerrainUnreachableError as exc:
                    self._degrade(f"dog_01 返航交接点失败：{exc}")
            return

        if self.state.phase == "DOG_RETURNING":
            ugv.target_lift_height = 2.2
            dist, _ = self._aim_ugv_gimbal_at_dog()
            self.state.link_status = "WARN" if dist > 26.0 else "OK"
            if dog.state == TaskState.IDLE:
                self._complete(f"跨地形接力协同 [{self.state.coop_id}] 闭环完成，ugv_01 降杆归位")

    def _step_escort(self, dt: float, scene: SceneData, dynamic_obstacles: List[DynamicObstacle]) -> None:
        leader = self.terminals[self.state.leader_id]
        follower = self.terminals[self.state.follower_id]
        target_d = self.state.target_distance_m

        # Always keep UGV gimbal locked onto dog_01 at 20Hz
        dist, _ = self._aim_ugv_gimbal_at_dog()

        # Record leader breadcrumb trail on follower-passable terrain
        lpos = (leader.pose.x, leader.pose.y, leader.floor_idx)
        if scene.get_terrain(leader.floor_idx, leader.pose.x, leader.pose.y, dynamic_obstacles) in ALLOWED_TERRAINS[follower.terminal_type]:
            if not self._leader_history or math.hypot(lpos[0] - self._leader_history[-1][0], lpos[1] - self._leader_history[-1][1]) >= 0.6:
                self._leader_history.append(lpos)
                if len(self._leader_history) > 120:
                    self._leader_history.pop(0)

        # Link status assessment
        if dist < 2.5 or dist > target_d + 4.5:
            self.state.link_status = "WARN"
        else:
            self.state.link_status = "OK"

        # Dynamic speed regulation to hold target_distance_m +/- 0.5m and stop if < 2.5m
        if dist < 2.5:
            follower.speed_scale = 0.0
        elif dist < target_d - 0.35:
            frac = (dist - 2.5) / max(0.4, (target_d - 0.35) - 2.5)
            follower.speed_scale = max(0.0, min(0.45, frac * 0.45))
        elif dist <= target_d + 0.35:
            # Match leader's approximate cruising speed (~0.67 of UGV 1.5 m/s = 1.0 m/s)
            follower.speed_scale = 0.68 if leader.speed_mps > 0.1 else 0.0
        else:
            err = dist - target_d
            follower.speed_scale = min(1.0, 0.72 + err * 0.22)

        # Periodically update follower pursuit waypoint
        self._replan_timer += dt
        need_replan = (self._replan_timer >= 0.75 and dist > target_d - 0.2) or (
            follower.state == TaskState.IDLE and dist > target_d + 0.4
        )
        if need_replan and self._leader_history:
            self._replan_timer = 0.0
            # Choose a breadcrumb behind the leader or leader's latest reachable position
            goal_pt = self._leader_history[-1]
            for pt in reversed(self._leader_history):
                if math.hypot(pt[0] - leader.pose.x, pt[1] - leader.pose.y) >= min(1.2, target_d * 0.25):
                    goal_pt = pt
                    break
            if math.hypot(goal_pt[0] - follower.pose.x, goal_pt[1] - follower.pose.y) > 0.75:
                try:
                    follower.assign_task(
                        TaskRequest(
                            task_id=f"{self.state.coop_id}_FOLLOW",
                            scene_id=scene.scene_id,
                            task_type=TaskType.WAYPOINT_DWELL,
                            speed_limit_mps=self._speed_limit_mps,
                            waypoints=[
                                WaypointInput(
                                    point_id="ESCORT_PT",
                                    name="跟随追踪点",
                                    x=goal_pt[0],
                                    y=goal_pt[1],
                                    z=scene.get_elevation(goal_pt[2], goal_pt[0], goal_pt[1]),
                                    floor_idx=goal_pt[2],
                                    dwell_sec=0.0,
                                )
                            ],
                        ),
                        scene,
                        dynamic_obstacles,
                    )
                except TerrainUnreachableError:
                    pass

        # Finish escort when leader completes its route and follower settles near target_d
        if leader.state == TaskState.IDLE:
            if dist <= target_d + 0.8 or follower.state == TaskState.IDLE:
                self._escort_settle_timer += dt
                if dist <= target_d + 0.5:
                    follower.cancel()
                if self._escort_settle_timer >= 0.4:
                    follower.cancel()
                    self._complete(f"定距跟随协同 [{self.state.coop_id}] 完成（最终间距 {dist:.1f}m）")
            else:
                self._escort_settle_timer = 0.0
