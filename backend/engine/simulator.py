from __future__ import annotations

import math
import time
import uuid
from collections import deque
from typing import Any, Deque, Dict, List, Optional

from backend.engine.coordinator import CoopCoordinator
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
    TerminalType,
)


class SimulationEngine:
    """Core multi-terminal simulation engine (20 Hz tick, scene switching, fault injection)."""

    def __init__(self, scene_library: Optional[SceneLibrary] = None) -> None:
        self.scenes = scene_library or SceneLibrary()
        self.speed_multiplier: float = 1.0
        self.events: Deque[SimEvent] = deque(maxlen=250)
        self._pending_broadcast_events: List[SimEvent] = []
        self.dynamic_obstacles: List[DynamicObstacle] = []

        self.terminals: Dict[str, VirtualTerminal] = {
            "ugv_01": VirtualTerminal("ugv_01", TerminalType.UGV, self.emit_event),
            "dog_01": VirtualTerminal("dog_01", TerminalType.QUADRUPED, self.emit_event),
        }
        self.coordinator = CoopCoordinator(self.terminals, self.emit_event)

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
        return evt

    def drain_pending_events(self) -> List[SimEvent]:
        out = list(self._pending_broadcast_events)
        self._pending_broadcast_events.clear()
        return out

    def switch_scene(self, scene_id: str, initial: bool = False) -> Dict[str, Any]:
        scene = self.scenes.get(scene_id)
        self.current_scene = scene
        self.dynamic_obstacles = []
        self.coordinator.reset()
        for term in self.terminals.values():
            term.reset_for_scene(scene)
        if not initial:
            self.emit_event(
                "SCENE",
                "SCENE_CHANGED",
                None,
                f"场景已切换至 [{scene.scene_id}] {scene.name}，双终端已复位",
                {"scene_id": scene.scene_id, "name": scene.name},
            )
        return {"scene_id": scene.scene_id, "name": scene.name}

    def reset_all(self) -> Dict[str, Any]:
        self.speed_multiplier = 1.0
        self.switch_scene(self.current_scene.scene_id, initial=True)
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

    def assign_task(self, terminal_id: str, req: TaskRequest) -> Dict[str, Any]:
        if req.scene_id and req.scene_id != self.current_scene.scene_id:
            self.switch_scene(req.scene_id)
        term = self.get_terminal(terminal_id)
        self.emit_event(
            "API_IN",
            "TASK_DISPATCH",
            terminal_id,
            f"下发任务 {req.task_type.value} → {terminal_id} ({len(req.waypoints)} 航点)",
            req.model_dump(exclude_none=True),
        )
        return term.assign_task(req, self.current_scene, self.dynamic_obstacles)

    def execute_command(self, terminal_id: str, req: CommandRequest) -> Dict[str, Any]:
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
            term.cancel()
        elif req.command == CommandType.RETURN_CHARGE:
            return term.start_return_charge(self.current_scene, self.dynamic_obstacles, reason="平台强制返航充电")
        elif req.command == CommandType.RECOVER:
            term.recover()
        return {"ok": True, "terminal_id": terminal_id, "command": req.command.value}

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

    def inject_low_battery(self, terminal_id: str, battery_pct: float = 18.0) -> Dict[str, Any]:
        term = self.get_terminal(terminal_id)
        term.set_battery(battery_pct, self.current_scene, self.dynamic_obstacles)
        return {"terminal_id": terminal_id, "battery_pct": term.battery_pct, "task_state": term.state.value}

    def inject_loc_loss(self, terminal_id: str, message: str = "定位信号丢失（模拟故障）") -> Dict[str, Any]:
        term = self.get_terminal(terminal_id)
        term.trigger_error("LOCALIZATION_LOST", message)
        return {"terminal_id": terminal_id, "task_state": term.state.value}

    def assign_coop_task(self, req: CoopTaskRequest) -> Dict[str, Any]:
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

    def execute_coop_command(self, req: CoopCommandRequest) -> Dict[str, Any]:
        self.emit_event(
            "API_IN",
            f"COOP_CMD_{req.command}",
            None,
            f"车狗协同控制指令 {req.command}",
            req.model_dump(),
        )
        return self.coordinator.execute_command(req)

    def step(self, dt_real: float) -> None:
        dt_sim = dt_real * self.speed_multiplier
        # Sub-step when speed multiplier is high to keep collision & waypoint accuracy crisp
        sub_steps = max(1, int(math.ceil(dt_sim / 0.05)))
        sub_dt = dt_sim / sub_steps
        for _ in range(sub_steps):
            self.coordinator.step(sub_dt, self.current_scene, self.dynamic_obstacles)
            for term in self.terminals.values():
                term.step(sub_dt, self.current_scene, self.dynamic_obstacles)

    def get_snapshot(self) -> Dict[str, Any]:
        return {
            "scene_id": self.current_scene.scene_id,
            "scene_name": self.current_scene.name,
            "speed_multiplier": self.speed_multiplier,
            "timestamp_ms": int(time.time() * 1000),
            "obstacles": [o.model_dump() for o in self.dynamic_obstacles],
            "terminals": {tid: term.to_telemetry().model_dump() for tid, term in self.terminals.items()},
            "coop_state": self.coordinator.state.model_dump(),
        }
