from __future__ import annotations

import math
import logging
import sqlite3
import time
import uuid
from collections import deque
from functools import wraps
from threading import RLock
from typing import Any, Deque, Dict, List, Optional

from backend.engine.antenna_alignment import ALIGN_THRESHOLD_DEG, PAIR_IDS, pair_metrics, pair_targets
from backend.engine.coordinator import CoopCoordinator
from backend.engine.dual_collect import DualCollect
from backend.engine.pathfinder import TerrainUnreachableError
from backend.engine.scene_loader import SceneData, SceneLibrary
from backend.engine.terminal import VirtualTerminal
from backend.models import (
    CommandRequest,
    CommandType,
    CoopCommandRequest,
    CoopTaskRequest,
    DynamicObstacle,
    ObstacleFaultRequest,
    SimEvent,
    TaskRequest,
    TaskState,
    TerminalType,
)

log = logging.getLogger(__name__)

def synchronized(method):
    @wraps(method)
    def locked(self, *args, **kwargs):
        with self.lock:
            return method(self, *args, **kwargs)
    return locked


class CollectionBusy(ValueError):
    pass


class DuplicateTask(ValueError):
    pass


class SimulationEngine:
    """Core multi-terminal simulation engine (20 Hz tick, scene switching, fault injection)."""

    def __init__(self, scene_library: Optional[SceneLibrary] = None) -> None:
        self.lock = RLock()
        self.history = None
        self.collection = None
        self.local_runs = {}
        self.coop_runs = {}
        self.external_terms = {}
        self.external_outcomes = {}
        self.scenes = scene_library or SceneLibrary()
        self.speed_multiplier: float = 1.0
        self.events: Deque[SimEvent] = deque(maxlen=250)
        self._pending_broadcast_events: List[SimEvent] = []
        self.dynamic_obstacles: List[DynamicObstacle] = []

        self.terminals: Dict[str, VirtualTerminal] = {
            "ugv_01": VirtualTerminal("ugv_01", TerminalType.UGV, self.emit_event),
            "ugv_02": VirtualTerminal("ugv_02", TerminalType.UGV, self.emit_event),
            "dog_01": VirtualTerminal("dog_01", TerminalType.QUADRUPED, self.emit_event),
        }
        self.coordinator = CoopCoordinator(self.terminals, self.emit_event)
        self.alignment_mode = "off"
        self.pair_alignment = None

        self.current_scene: SceneData = self.scenes.get(self.scenes.default_scene_id())
        self.switch_scene(self.current_scene.scene_id, initial=True)

    def emit_event(
        self,
        category: str,
        event_type: str,
        terminal_id: Optional[str],
        summary: str,
        payload: Optional[Dict[str, Any]] = None,
    ) -> SimEvent:
        evt = SimEvent(
            event_id=uuid.uuid4().hex[:8],
            timestamp_ms=int(time.time() * 1000),
            category=category,
            event_type=event_type,
            terminal_id=terminal_id,
            summary=summary,
            payload=payload or {},
        )
        self.events.append(evt)
        self._pending_broadcast_events.append(evt)
        if (event_type == "TASK_COMPLETED" and terminal_id in self.external_terms
                and evt.payload.get("task_id") == self.external_terms[terminal_id]):
            self.external_outcomes.setdefault(terminal_id, ("COMPLETED", None))
        if self.history:
            try:
                self.record_event(evt)
            except sqlite3.Error:
                log.exception("无法持久化仿真事件 %s", event_type)
        return evt

    def record_event(self, event):
        kind, payload, tid = event.event_type, event.payload, event.terminal_id
        coop_id = payload.get("coop_id")
        if kind == "COOP_STARTED":
            self.coop_runs[coop_id] = self.history.start(
                "vts_web", payload["coop_type"], self.current_scene.scene_id,
                [payload["leader_id"], payload["follower_id"]], coop_id)
        if coop_id in self.coop_runs:
            state = {"COOP_COMPLETED": "COMPLETED", "COOP_DEGRADED": "FAILED",
                     "COOP_CANCELLED": "CANCELLED"}.get(kind)
            if state:
                self.history.transition(self.coop_runs.pop(coop_id), state, event.summary)
            elif kind == "COOP_PHASE_CHANGED":
                self.history.transition(self.coop_runs[coop_id], "RUNNING", event.summary)
        task_id = payload.get("task_id")
        key = (tid, task_id)
        if kind == "TERMINAL_STATE_CHANGED" and (payload.get("to") == "RETURNING"
                and isinstance(task_id, str) and task_id.startswith("CHG_") and key not in self.local_runs):
            self.local_runs[key] = self.history.start("vts_web", "AUTO_CHARGE", self.current_scene.scene_id, [tid], task_id)
        if key in self.local_runs:
            if kind == "TASK_COMPLETED" or payload.get("to") == "CHARGING":
                self.history.transition(self.local_runs.pop(key), "COMPLETED", event.summary)
            elif kind == "TERMINAL_STATE_CHANGED":
                self.history.transition(self.local_runs[key], "RUNNING", event.summary)

    def drain_pending_events(self) -> List[SimEvent]:
        out = list(self._pending_broadcast_events)
        self._pending_broadcast_events.clear()
        return out

    @synchronized
    def switch_scene(self, scene_id: str, initial: bool = False) -> Dict[str, Any]:
        scene = self.scenes.get(scene_id)
        for tid in self.external_terms:
            self.external_outcomes.setdefault(tid, ("CANCELLED", "场景切换或仿真复位"))
        if self.collection and self.collection.active:
            self.collection.finish("CANCELLED", "场景切换或仿真复位")
        if self.history:
            for run_id in (*self.local_runs.values(), *self.coop_runs.values()):
                self.history.transition(run_id, "CANCELLED", "场景切换或仿真复位")
            self.local_runs.clear()
            self.coop_runs.clear()
        self.current_scene = scene
        self.dynamic_obstacles = []
        self.coordinator.reset()
        for term in self.terminals.values():
            term.reset_for_scene(scene)
        if self.alignment_mode == "ugv_pair_auto":
            self.update_pair_alignment()
        if not initial:
            self.emit_event(
                "SCENE",
                "SCENE_CHANGED",
                None,
                f"场景已切换至 [{scene.scene_id}] {scene.name}，全部终端已复位",
                {"scene_id": scene.scene_id, "name": scene.name},
            )
        return {"scene_id": scene.scene_id, "name": scene.name}

    @synchronized
    def reset_all(self) -> Dict[str, Any]:
        self.speed_multiplier = 1.0
        self.switch_scene(self.current_scene.scene_id, initial=True)
        self.set_alignment_mode("off")
        self.emit_event(
            "SCENE",
            "SIM_RESET",
            None,
            f"仿真已全局复位 ({self.current_scene.scene_id})",
            {"scene_id": self.current_scene.scene_id},
        )
        return {"reset": True, "scene_id": self.current_scene.scene_id}

    def set_speed(self, multiplier: float) -> float:
        allowed = (1.0, 2.0, 5.0)
        if multiplier not in allowed:
            multiplier = min(allowed, key=lambda v: abs(v - multiplier))
        self.speed_multiplier = multiplier
        self.emit_event(
            "SCENE",
            "SPEED_CHANGED",
            None,
            f"仿真倍速调整为 {multiplier:.0f}×",
            {"speed_multiplier": multiplier},
        )
        return self.speed_multiplier

    def get_terminal(self, terminal_id: str) -> VirtualTerminal:
        if terminal_id not in self.terminals:
            raise KeyError(f"Unknown terminal_id: {terminal_id}")
        return self.terminals[terminal_id]

    def require_collection_free(self, terminal_id):
        if terminal_id in PAIR_IDS and self.collection and self.collection.active:
            raise CollectionBusy("节点忙：双车数据采集正在运行")

    @synchronized
    def start_collection(self, request):
        if request.scene_id != self.current_scene.scene_id:
            raise CollectionBusy("场景已切换，请重新选择采集点位")
        if ((self.collection and self.collection.active) or self.coordinator.state.active
                or any(tid in self.external_terms or self.terminals[tid].state != TaskState.IDLE
                       or self.terminals[tid].task_id for tid in PAIR_IDS)):
            raise CollectionBusy("双车采集要求两车待命且没有其他协同任务")
        self.collection = DualCollect(self, request)
        try:
            self.collection.plan()
        except sqlite3.Error as exc:
            self.fail_collection_storage(exc)
        except (TerrainUnreachableError, ValueError) as exc:
            self.collection.finish("FAILED", str(exc))
            raise
        return self.collection.snapshot()

    @synchronized
    def cancel_collection(self, run_id=None, *, internal=False):
        if not internal and (not self.collection or not self.collection.active or self.collection.run_id != run_id):
            raise CollectionBusy("采集任务已结束或已切换，请刷新状态")
        if self.collection and self.collection.active:
            self.collection.finish("CANCELLED", "用户取消采集")
        return self.collection.snapshot() if self.collection else None

    @synchronized
    def fail_collection_storage(self, error):
        if self.collection and self.collection.active:
            self.collection.finish("FAILED", f"采集存储失败：{error}")

    @synchronized
    def assign_task(self, terminal_id: str, req: TaskRequest, *, external=False) -> Dict[str, Any]:
        self.require_collection_free(terminal_id)
        if not external and terminal_id in self.external_terms:
            raise ValueError("节点正在执行上位平台任务")
        term = self.get_terminal(terminal_id)
        if not external and req.task_id and ((terminal_id, req.task_id) in self.local_runs
                                             or term.task_id == req.task_id):
            raise DuplicateTask("同一节点已有相同 task_id 的活动任务")
        if req.scene_id and req.scene_id != self.current_scene.scene_id:
            self.switch_scene(req.scene_id)
        self.emit_event(
            "API_IN",
            "TASK_DISPATCH",
            terminal_id,
            f"下发任务 {req.task_type.value} → {terminal_id} ({len(req.waypoints)} 航点)",
            req.model_dump(exclude_none=True),
        )
        run_id = None
        if self.history and not external:
            req = req.model_copy(update={"task_id": req.task_id or uuid.uuid4().hex})
            run_id = self.history.start("vts_web", req.task_type.value, self.current_scene.scene_id, [terminal_id])
            self.local_runs[(terminal_id, req.task_id)] = run_id
        try:
            return term.assign_task(req, self.current_scene, self.dynamic_obstacles)
        except (TerrainUnreachableError, ValueError) as exc:
            if run_id:
                self.local_runs.pop((terminal_id, req.task_id), None)
                self.history.transition(run_id, "FAILED", str(exc))
            raise

    @synchronized
    def execute_command(self, terminal_id: str, req: CommandRequest) -> Dict[str, Any]:
        if req.command != CommandType.SWITCH_SCENE:
            self.require_collection_free(terminal_id)
        self.emit_event(
            "API_IN",
            f"CMD_{req.command.value}",
            terminal_id,
            f"控制指令 {req.command.value} → {terminal_id}",
            req.model_dump(exclude_none=True),
        )
        if req.command == CommandType.SWITCH_SCENE:
            if not req.scene_id:
                raise ValueError("SWITCH_SCENE 必须提供 scene_id")
            return self.switch_scene(req.scene_id)

        term = self.get_terminal(terminal_id)
        if req.command == CommandType.PAUSE:
            term.pause()
        elif req.command == CommandType.RESUME:
            term.resume()
        elif req.command == CommandType.CANCEL:
            if terminal_id in self.external_terms:
                self.external_outcomes.setdefault(terminal_id, ("CANCELLED", "网页端取消上位导航"))
            run_id = self.local_runs.pop((terminal_id, term.task_id), None)
            if run_id:
                self.history.transition(run_id, "CANCELLED", "用户取消任务")
            term.cancel()
        elif req.command == CommandType.RETURN_CHARGE:
            return term.start_return_charge(self.current_scene, self.dynamic_obstacles, reason="平台强制返航充电")
        elif req.command == CommandType.RECOVER:
            term.recover()
        return {"ok": True, "terminal_id": terminal_id, "command": req.command.value}

    @synchronized
    def inject_obstacle(self, req: ObstacleFaultRequest) -> Dict[str, Any]:
        if req.action == "clear":
            self.dynamic_obstacles.clear()
            self.emit_event("ALERT", "OBSTACLE_CLEARED", None, "已清空全部临时障碍物", {})
            for term in self.terminals.values():
                term.check_dynamic_obstacles(self.current_scene, self.dynamic_obstacles, removed=True)
            return {"obstacles": []}

        if req.action == "remove" or (req.action == "toggle" and len(self.dynamic_obstacles) > 0 and req.x is None):
            removed = self.dynamic_obstacles.pop() if self.dynamic_obstacles else None
            self.emit_event(
                "ALERT",
                "OBSTACLE_REMOVED",
                None,
                f"移除临时障碍物 {removed.name if removed else ''}",
                removed.model_dump() if removed else {},
            )
            if removed:
                for term in self.terminals.values():
                    term.check_dynamic_obstacles(self.current_scene, self.dynamic_obstacles, removed=True)
            return {"obstacles": [o.model_dump() for o in self.dynamic_obstacles]}

        # Determine placement: explicit coords -> ahead of moving terminal -> scene preset
        if req.x is not None and req.y is not None:
            floor_idx = req.floor_idx if req.floor_idx is not None else 0
            ox, oy, ow, oh = req.x, req.y, req.w, req.h
            name = "自定义临时障碍物"
        else:
            placed = False
            ox, oy, ow, oh, floor_idx, name = 0.0, 0.0, req.w, req.h, 0, "临时障碍物"
            # If a target terminal is moving, place obstacle directly ahead on its path for immediate demo
            target_ids = [req.terminal_id] if req.terminal_id else ["dog_01", "ugv_01"]
            for tid in target_ids:
                if tid in self.terminals:
                    t = self.terminals[tid]
                    if t.path and t.path_idx < len(t.path):
                        ax, ay, _, af = t.path[t.path_idx]
                        distance = math.hypot(ax - t.pose.x, ay - t.pose.y)
                        if af == t.floor_idx and distance >= 1.5:
                            fraction = min(3.0, distance / 2) / distance
                            ax = t.pose.x + (ax - t.pose.x) * fraction
                            ay = t.pose.y + (ay - t.pose.y) * fraction
                            ox, oy, floor_idx = ax, ay, af
                            name = f"{tid} 前方临时障碍物"
                            placed = True
                            break
            if not placed and self.current_scene.preset_obstacle:
                p = self.current_scene.preset_obstacle
                ox, oy = float(p["x"]), float(p["y"])
                ow, oh = float(p.get("w", 1.6)), float(p.get("h", 2.2))
                floor_idx = int(p.get("floor_idx", 0))
                name = p.get("name", "临时路障")

        oz = self.current_scene.get_elevation(floor_idx, ox, oy)
        obs = DynamicObstacle(
            id=f"OBS_{uuid.uuid4().hex[:5].upper()}",
            name=name,
            x=round(ox, 2),
            y=round(oy, 2),
            w=ow,
            h=oh,
            z=round(oz, 2),
            floor_idx=floor_idx,
        )
        self.dynamic_obstacles.append(obs)
        self.emit_event(
            "ALERT",
            "OBSTACLE_INJECTED",
            req.terminal_id,
            f"投放临时障碍物 [{obs.name}] @ ({obs.x}, {obs.y}, F{obs.floor_idx + 1})",
            obs.model_dump(),
        )
        # Immediately re-evaluate paths of all moving terminals
        for term in self.terminals.values():
            term.check_dynamic_obstacles(self.current_scene, self.dynamic_obstacles)
        return {"obstacles": [o.model_dump() for o in self.dynamic_obstacles]}

    @synchronized
    def inject_low_battery(self, terminal_id: str, battery_pct: float = 18.0) -> Dict[str, Any]:
        term = self.get_terminal(terminal_id)
        term.set_battery(battery_pct, self.current_scene, self.dynamic_obstacles)
        return {"terminal_id": terminal_id, "battery_pct": term.battery_pct, "task_state": term.state.value}

    @synchronized
    def inject_loc_loss(self, terminal_id: str, message: str = "定位信号丢失（模拟故障）") -> Dict[str, Any]:
        term = self.get_terminal(terminal_id)
        term.trigger_error("LOCALIZATION_LOST", message)
        return {"terminal_id": terminal_id, "task_state": term.state.value}

    @synchronized
    def assign_coop_task(self, req: CoopTaskRequest) -> Dict[str, Any]:
        if self.alignment_mode == "ugv_pair_auto":
            raise ValueError("请先关闭双车天线对齐，再启动原车狗协同任务")
        if self.external_terms:
            raise CollectionBusy("暂不能启动协同任务：节点正在执行上位平台任务")
        if req.scene_id and req.scene_id != self.current_scene.scene_id:
            self.switch_scene(req.scene_id)
        self.emit_event(
            "API_IN",
            "COOP_TASK_DISPATCH",
            None,
            f"下发车狗协同任务 {req.coop_type.value} ({len(req.waypoints)} 航点)",
            req.model_dump(exclude_none=True),
        )
        return self.coordinator.assign_task(req, self.current_scene, self.dynamic_obstacles)

    @synchronized
    def execute_coop_command(self, req: CoopCommandRequest) -> Dict[str, Any]:
        self.emit_event(
            "API_IN",
            f"COOP_CMD_{req.command}",
            None,
            f"车狗协同控制指令 {req.command}",
            req.model_dump(),
        )
        return self.coordinator.execute_command(req)

    @synchronized
    def set_alignment_mode(self, mode: str, *, internal=False) -> None:
        if not internal and self.collection and self.collection.active:
            raise CollectionBusy("采集期间由任务控制双车天线")
        if mode == "ugv_pair_auto" and self.coordinator.state.active:
            raise ValueError("请先结束车狗协同任务，再开启双车天线对齐")
        self.alignment_mode = mode
        if mode == "ugv_pair_auto":
            self.update_pair_alignment()
        else:
            self.pair_alignment = None

    def update_pair_alignment(self) -> None:
        terms = [self.terminals[tid] for tid in PAIR_IDS]
        threshold = (self.collection.request.alignment_threshold_deg
                     if self.collection and self.collection.active else ALIGN_THRESHOLD_DEG)
        self.pair_alignment = pair_metrics(terms, self.current_scene, self.dynamic_obstacles, threshold)
        for term in terms:
            error = self.pair_alignment[f"{term.terminal_id}_angle_error_deg"]
            term.align_state = "LOCKED" if error is not None and error < threshold else "ALIGNING"

    @synchronized
    def step(self, dt_real: float) -> None:
        dt_sim = dt_real * self.speed_multiplier
        # Sub-step when speed multiplier is high to keep collision & waypoint accuracy crisp
        sub_steps = max(1, int(math.ceil(dt_sim / 0.05)))
        sub_dt = dt_sim / sub_steps
        for _ in range(sub_steps):
            self.coordinator.step(sub_dt, self.current_scene, self.dynamic_obstacles)
            auto = self.alignment_mode == "ugv_pair_auto"
            targets = pair_targets([self.terminals[tid] for tid in PAIR_IDS]) if auto else {}
            for term in self.terminals.values():
                term.step(sub_dt, self.current_scene, self.dynamic_obstacles, targets.get(term.terminal_id))
            if auto:
                self.update_pair_alignment()
            if self.collection and self.collection.active:
                try:
                    self.collection.step(sub_dt)
                except sqlite3.Error as exc:
                    self.fail_collection_storage(exc)
        for (tid, task_id), run_id in list(self.local_runs.items()):
            term = self.terminals[tid]
            if term.task_id != task_id:
                self.history.transition(self.local_runs.pop((tid, task_id)), "CANCELLED", "任务已被终止或替换")
            elif term.state == TaskState.ERROR and term.alert and term.alert.code != "PATH_BLOCKED":
                self.history.transition(self.local_runs.pop((tid, task_id)), "FAILED", term.alert.message)

    @synchronized
    def get_snapshot(self) -> Dict[str, Any]:
        return {
            "scene_id": self.current_scene.scene_id,
            "scene_name": self.current_scene.name,
            "speed_multiplier": self.speed_multiplier,
            "timestamp_ms": int(time.time() * 1000),
            "obstacles": [o.model_dump() for o in self.dynamic_obstacles],
            "terminals": {tid: term.to_telemetry().model_dump() for tid, term in self.terminals.items()},
            "coop_state": self.coordinator.state.model_dump(),
            "alignment_mode": self.alignment_mode,
            "pair_alignment": self.pair_alignment,
            "collection": self.collection.snapshot() if self.collection else None,
        }
