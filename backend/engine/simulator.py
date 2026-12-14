from __future__ import annotations

import math
import logging
import os
import sqlite3
import time
import uuid
from collections import deque
from functools import wraps
from threading import RLock
from typing import Any, Deque, Dict, List, Optional

from backend.engine.antenna_alignment import ALIGN_THRESHOLD_DEG, PAIR_IDS, pair_metrics, pair_targets
from backend.engine.auto_mast import ADAPTIVE_ID, REFERENCE_ID, AutoMastController
from dataclasses import asdict as _dataclass_asdict

from backend.engine.link_model import link_metrics_for_pair
from backend.engine.link_params import backend_parameter_status
from backend.engine.coordinator import CoopCoordinator
from backend.engine.dual_align_demo import DualAlignDemo
from backend.engine.dual_collect import DualCollect
from backend.engine.pathfinder import TerrainUnreachableError
from backend.engine.scene_loader import SceneData, SceneLibrary
from backend.engine.task_summary import TASK_NAMES, terminal_summary
from backend.engine.traffic import TerminalTraffic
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
        self.dual_align_demo = None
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
        self.traffic = TerminalTraffic(self.terminals, self.emit_event)
        for term in self.terminals.values():
            term.traffic = self.traffic
        self.coordinator = CoopCoordinator(self.terminals, self.emit_event)
        self.alignment_mode = "off"
        self.pair_alignment = None
        # 仿真时钟（秒，20 Hz 步进累计；倍速下仍按仿真秒计，对准耗时用它）。
        self.sim_time_s = 0.0
        # 墙钟（秒，按真实流逝累计，不随倍速缩放；与 sim_time_s 分开记，方案 §2.4）。
        self.wall_time_s = 0.0
        # 电量档位（方案 §2.4）：demo（默认）| realistic；环境变量可预设。
        self.battery_profile = os.environ.get("VTS_BATTERY_PROFILE", "demo")
        if self.battery_profile not in ("demo", "realistic"):
            self.battery_profile = "demo"
        for term in self.terminals.values():
            term.set_battery_profile(self.battery_profile)
        # 链路翻转日志用：只记等级 / LoS 翻转那一刻，不每步记。
        self._last_link_grade = None
        self._last_link_los = None
        self._last_link_rate_mbps = None
        self._last_link_path_loss_db = None
        self._last_link_snr_db = None
        # 本次对准会话（第二阶段 P2-3）：t0 = 进入 ugv_pair_auto 的仿真时刻，
        # t1 = 此后首次“对齐完成”的仿真时刻；含升杆会话里“对齐完成”指云台已对齐
        # 且杆高已到位（杆高与目标差 < 0.01 m），纯转云台会话只看 is_aligned；
        # 耗时 = t1 - t0（仿真秒）。定义经通信专家 2026-12-10 确认，见
        # 《通信第二阶段-验收》第 6 节第 ① 条。
        # 会话关闭后保留上一次数字，不清零；失败 / 中断不写新耗时。
        self._align_session_t0 = None
        self._align_session_mast = False
        self._align_session_recorded = False
        self._align_session_saw_unaligned = False
        self._align_start_lift = {}
        self._align_start_target_lift = {}
        self._last_align_duration_s = None
        self._last_align_includes_mast = None
        # 链路对比演示（第二阶段 P2-2）：两段 DualCollect 定点采集的编排器。
        self.link_compare = None
        # 第 7 步历史回放录制：active run_id -> 上次录帧仿真时间。
        # 只追加写回放帧/决策事件，不改变仿真、模型与策略行为。
        self._replay_runs: Dict[str, float] = {}
        # 第 3 步自动实验模板编排器（逐条件复用 DualCollect）。
        self.experiment = None
        self.experiment_dir = None
        # 通信感知自主升杆恢复闭环（第 2 步）：独立控制器，默认 off（冻结脚本模式），
        # 不改变现有行为；monitor/auto 时每监测周期自己算 SNR 并驱动云台对准。
        self.auto_mast = AutoMastController(self)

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
            sim_time_s=round(getattr(self, "sim_time_s", 0.0), 2),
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
            self.capture_external_outcome(terminal_id, "COMPLETED")
        if (event_type == "TASK_COMPLETED" and terminal_id == "ugv_01"
                and self.dual_align_demo and self.dual_align_demo.active
                and evt.payload.get("task_id") == self.dual_align_demo.task_id):
            self.dual_align_demo.arrived = True
        if self.history:
            try:
                self.record_event(evt)
            except sqlite3.Error:
                log.exception("无法持久化仿真事件 %s", event_type)
            self._replay_decision_event(evt)
        return evt

    # ---------- 第 7 步回放录制 ----------
    REPLAY_FRAME_INTERVAL_S = 0.2  # 5 Hz 帧：车位/杆高/SNR/LoS 同步足够且落盘可控
    DECISION_EVENT_TYPES = frozenset({
        "LINK_GRADE_CHANGED", "AUTO_MAST_TRIGGERED", "AUTO_MAST_STOPPED",
        "AUTO_MAST_RAISING", "AUTO_MAST_RECOVERED", "AUTO_MAST_FAILED",
        "AUTO_MAST_POSITION_SELECTED", "AUTO_MAST_POSITION_MOVING",
        "AUTO_MAST_POSITION_ARRIVED", "AUTO_MAST_POSITION_RAISING",
        "AUTO_MAST_POSITION_RECOVERED", "AUTO_MAST_POSITION_NO_SOLUTION",
        "AUTO_MAST_MANUAL_OVERRIDE", "AUTO_MAST_HOLD_TIMEOUT",
        "AUTO_MAST_MODE_CHANGED",
    })

    def _replay_frame_payload(self):
        link = self.link_display_snapshot()
        return {
            "sim_time_s": round(self.sim_time_s, 3),
            "time_basis": "sim_time_s（仿真绝对时间）",
            "wall_time_s": round(self.wall_time_s, 3),
            "scene": self.current_scene.scene_id,
            "terminals": {
                tid: {
                    "pose": {"x": round(t.pose.x, 3), "y": round(t.pose.y, 3),
                             "z": round(t.pose.z, 3),
                             "roll": round(t.pose.roll, 1),
                             "pitch": round(t.pose.pitch, 1),
                             "yaw": round(t.pose.yaw, 1)},
                    "floor_idx": t.floor_idx,
                    "lift_height": round(t.lift_height, 3),
                    "target_lift_height": round(t.target_lift_height, 3),
                    "gimbal_yaw": round(t.gimbal_yaw, 1),
                    "gimbal_pitch": round(t.gimbal_pitch, 1),
                    "speed_mps": round(t.speed_mps, 3),
                    "task_state": t.state.value, "task_id": t.task_id,
                    "battery_pct": round(t.battery_pct, 1),
                } for tid, t in self.terminals.items()},
            "link": {key: link.get(key) for key in (
                "snr_db", "los_status", "blocked_walls", "path_loss_db",
                "rate_mbps", "shannon_uncapped_mbps", "link_grade",
                "distance_3d_m", "is_aligned", "ugv_01_mast_m",
                "ugv_02_mast_m", "grade_snr_good_db", "grade_snr_fair_db")},
            "auto_mast": {"mode": self.auto_mast.mode,
                          "phase": self.auto_mast.phase,
                          "message": self.auto_mast.message},
            "obstacles": [o.model_dump() for o in self.dynamic_obstacles],
        }

    def _replay_register(self, run_id):
        if not run_id or not self.history or run_id in self._replay_runs:
            return
        self._replay_runs[run_id] = self.sim_time_s
        try:
            self.history.record_frame(run_id, self.sim_time_s,
                                      self._replay_frame_payload())
        except sqlite3.Error:
            log.exception("回放首帧写入失败 run=%s", run_id)

    def _replay_unregister(self, run_id):
        if run_id not in self._replay_runs:
            return
        # 结束帧必须在 run 关闭（ended_at 落盘）之前写，否则被丢弃；
        # 调用方须在 history.transition 之前 unregister。
        try:
            if self.history:
                self.history.record_frame(run_id, self.sim_time_s,
                                          self._replay_frame_payload())
        except sqlite3.Error:
            log.exception("回放结束帧写入失败 run=%s", run_id)
        finally:
            self._replay_runs.pop(run_id, None)

    def _replay_tick(self):
        if not self._replay_runs or not self.history:
            return
        due = [rid for rid, last in self._replay_runs.items()
               if self.sim_time_s - last >= self.REPLAY_FRAME_INTERVAL_S - 1e-9]
        if not due:
            return
        payload = self._replay_frame_payload()
        for run_id in due:
            self._replay_runs[run_id] = self.sim_time_s
            try:
                self.history.record_frame(run_id, self.sim_time_s, payload)
            except sqlite3.Error:
                log.exception("回放帧写入失败 run=%s", run_id)

    def _replay_decision_event(self, event):
        if event.event_type not in self.DECISION_EVENT_TYPES:
            return
        if not self._replay_runs or not self.history:
            return
        for run_id in list(self._replay_runs):
            try:
                self.history.record_decision_event(
                    run_id, event.sim_time_s, event.event_type,
                    event.event_id, event.summary)
            except sqlite3.Error:
                log.exception("回放决策事件写入失败 run=%s", run_id)

    def capture_external_outcome(self, terminal_id, status, reason=None):
        if terminal_id not in self.external_outcomes:
            task_id = self.external_terms[terminal_id]
            metrics = self.terminals[terminal_id].execution_snapshot(task_id)
            self.external_outcomes[terminal_id] = (status, reason, metrics)

    def finish_local_run(self, run_id, term, task_id, status, reason=None, *, never_started=False):
        metrics = term.execution_snapshot(task_id)
        if never_started:
            metrics.update(duration_s=0.0, dwell_s=0.0, distance_m=0.0, point_label=None)
        metrics["message"] = terminal_summary(status, metrics, reason, task_id)
        self._replay_unregister(run_id)
        self.history.transition(run_id, status, metrics["message"], metrics)

    def record_event(self, event):
        kind, payload, tid = event.event_type, event.payload, event.terminal_id
        coop_id = payload.get("coop_id")
        if kind == "COOP_STARTED":
            self.coop_runs[coop_id] = self.history.start(
                "vts_web", payload["coop_type"], self.current_scene.scene_id,
                [payload["leader_id"], payload["follower_id"]], coop_id)
            self._replay_register(self.coop_runs[coop_id])
        if coop_id in self.coop_runs:
            state = {"COOP_COMPLETED": "COMPLETED", "COOP_DEGRADED": "FAILED",
                     "COOP_CANCELLED": "CANCELLED"}.get(kind)
            if state:
                self._replay_unregister(self.coop_runs[coop_id])
                self.history.transition(self.coop_runs.pop(coop_id), state, event.summary,
                                        {"distance_between_m": round(self.coordinator.state.distance_m, 2)}
                                        if state == "COMPLETED" else None, task_id=coop_id)
            elif kind == "COOP_PHASE_CHANGED":
                self.history.transition(self.coop_runs[coop_id], "RUNNING", event.summary, task_id=coop_id)
        task_id = payload.get("task_id")
        key = (tid, task_id)
        if kind == "TERMINAL_STATE_CHANGED" and (payload.get("to") == "RETURNING"
                and isinstance(task_id, str) and task_id.startswith("CHG_") and key not in self.local_runs):
            self.local_runs[key] = self.history.start("vts_web", "AUTO_CHARGE", self.current_scene.scene_id, [tid], task_id)
            self._replay_register(self.local_runs[key])
        if key in self.local_runs:
            if kind == "TASK_COMPLETED" or payload.get("to") == "CHARGING":
                self.finish_local_run(self.local_runs.pop(key), self.terminals[tid], task_id, "COMPLETED")
            elif kind == "TERMINAL_STATE_CHANGED":
                self.history.transition(self.local_runs[key], "RUNNING", event.summary, task_id=task_id)

    def drain_pending_events(self) -> List[SimEvent]:
        out = list(self._pending_broadcast_events)
        self._pending_broadcast_events.clear()
        return out

    @synchronized
    def switch_scene(self, scene_id: str, initial: bool = False, *, reason="场景切换") -> Dict[str, Any]:
        scene = self.scenes.get(scene_id)
        for tid in self.external_terms:
            self.capture_external_outcome(tid, "CANCELLED", reason)
        if self.collection and self.collection.active:
            self.collection.finish("CANCELLED", reason)
        if self.dual_align_demo and self.dual_align_demo.active:
            self.dual_align_demo.finish("CANCELLED", reason)
        if self.link_compare and self.link_compare.active:
            self.link_compare.finish("CANCELLED", reason)
        if getattr(self, "experiment", None) and self.experiment.active:
            self.experiment.cancel()
        if getattr(self, "auto_mast", None) is not None:
            self.auto_mast.reset()
        if self.history:
            for (tid, task_id), run_id in self.local_runs.items():
                self.finish_local_run(run_id, self.terminals[tid], task_id, "CANCELLED", reason)
            for coop_id, run_id in self.coop_runs.items():
                self._replay_unregister(run_id)
                self.history.transition(run_id, "CANCELLED", reason, task_id=coop_id)
            self.local_runs.clear()
            self.coop_runs.clear()
        self.current_scene = scene
        self.dynamic_obstacles = []
        self.coordinator.reset()
        for term in self.terminals.values():
            term.reset_for_scene(scene)
        self.traffic.separate_overlaps(scene, self.dynamic_obstacles)
        if self.alignment_mode == "ugv_pair_auto":
            self.update_pair_alignment()
        elif hasattr(self, "_last_link_grade"):
            # 场景切换后链路翻转跟踪清零，避免跨场景误报质量翻转。
            self._reset_link_flip_tracking()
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
        self.switch_scene(self.current_scene.scene_id, initial=True, reason="仿真复位")
        self.set_alignment_mode("off")
        self.emit_event(
            "SCENE",
            "SIM_RESET",
            None,
            f"仿真已全局复位 ({self.current_scene.scene_id})",
            {"scene_id": self.current_scene.scene_id},
        )
        return {"reset": True, "scene_id": self.current_scene.scene_id}

    def set_battery_profile(self, profile: str) -> str:
        """切换电量档位（demo|realistic），soc 保持不变，两档都保留。"""
        if profile not in ("demo", "realistic"):
            raise ValueError(f"未知 battery_profile: {profile!r}，只允许 demo|realistic")
        self.battery_profile = profile
        for term in self.terminals.values():
            term.set_battery_profile(profile)
        self.emit_event(
            "SCENE", "BATTERY_PROFILE_CHANGED", None,
            f"电量档位切换为 {profile}（demo=演示加速，realistic=真实功率模型）",
            {"battery_profile": profile},
        )
        return self.battery_profile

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

    def require_collection_free(self, terminal_id, *, allow_link_compare=False):
        if terminal_id in PAIR_IDS:
            if self.collection and self.collection.active:
                raise CollectionBusy("节点忙：双车数据采集正在运行")
            if self.dual_align_demo and self.dual_align_demo.active:
                raise CollectionBusy("节点忙：双车动态对准演示正在运行")
            if not allow_link_compare and self.link_compare and self.link_compare.active:
                raise CollectionBusy("节点忙：链路对比演示正在运行")
            if not allow_link_compare and getattr(self, "experiment", None) \
                    and self.experiment.active:
                raise CollectionBusy("节点忙：自动实验正在运行")

    @synchronized
    def start_link_compare(self):
        """启动链路对比演示（第二阶段 P2-2）：同一对点位，杆高 0.8 m 与 2.2 m 各跑一次定点采集。"""
        from backend.engine.link_compare import LinkCompare

        self._require_auto_mast_off("启动链路对比演示")
        if self.current_scene.scene_id != LinkCompare.SCENE_ID:
            raise CollectionBusy(f"链路对比演示只在 {LinkCompare.SCENE_ID} 场景跑，请先切换场景")
        self.require_collection_free("ugv_01")
        if any(tid in self.external_terms for tid in PAIR_IDS):
            raise CollectionBusy("无人车正在执行上位平台导航")
        if self.coordinator.state.active:
            raise CollectionBusy("请先结束车狗协同任务")
        if any(self.terminals[tid].state != TaskState.IDLE or self.terminals[tid].task_id for tid in PAIR_IDS):
            raise CollectionBusy("链路对比演示要求两车待命")
        self.link_compare = LinkCompare(self)
        self.link_compare.start()
        return self.link_compare.snapshot()

    @synchronized
    def cancel_link_compare(self, *, internal=False):
        compare = self.link_compare
        if not internal and (not compare or not compare.active):
            raise CollectionBusy("对比演示已结束或未启动，请刷新状态")
        if compare and compare.active:
            compare.finish("CANCELLED", "用户取消链路对比演示")
        return compare.snapshot() if compare else None

    @synchronized
    def start_experiment(self, request):
        """启动自动实验：逐条件复用 DualCollect，策略为通用配置维度。"""
        from backend.engine.experiments import ExperimentRun, experiment_root
        if self.history is None:
            raise CollectionBusy("运行记录未启用，无法启动实验")
        if getattr(self, "experiment", None) and self.experiment.active:
            raise CollectionBusy("已有自动实验正在运行")
        if request.scene_id != self.current_scene.scene_id:
            raise CollectionBusy(f"实验场景为 {request.scene_id}，请先切换场景")
        self._require_auto_mast_off("启动自动实验")
        self.require_collection_free("ugv_01")
        if any(tid in self.external_terms for tid in PAIR_IDS) or self.coordinator.state.active:
            raise CollectionBusy("双车忙：上位平台导航或协同任务正在运行")
        if any(self.terminals[tid].state != TaskState.IDLE or self.terminals[tid].task_id
               for tid in PAIR_IDS):
            raise CollectionBusy("自动实验要求两车待命")
        self.experiment = ExperimentRun(self, request, experiment_root(self))
        return self.experiment.start()

    @synchronized
    def resume_experiment(self, experiment_id: str):
        """中断续跑：已完成条件跳过，中断条件重跑，每条件唯一最终结果。"""
        from backend.engine.experiments import ExperimentRun, experiment_root
        if self.history is None:
            raise CollectionBusy("运行记录未启用，无法续跑实验")
        if getattr(self, "experiment", None) and self.experiment.active:
            raise CollectionBusy("已有自动实验正在运行")
        run = ExperimentRun.load_checkpoint(self, experiment_root(self), experiment_id)
        if run.phase != "COMPLETED" and run.request.scene_id != self.current_scene.scene_id:
            raise CollectionBusy(f"实验场景为 {run.request.scene_id}，请先切换场景再续跑")
        self._require_auto_mast_off("续跑自动实验")
        self.require_collection_free("ugv_01")
        if any(self.terminals[tid].state != TaskState.IDLE or self.terminals[tid].task_id
               for tid in PAIR_IDS):
            raise CollectionBusy("续跑要求两车待命")
        run.prepare_resume()
        self.experiment = run
        return run.start()

    @synchronized
    def cancel_experiment(self):
        if not getattr(self, "experiment", None) or not self.experiment.active:
            raise CollectionBusy("实验已结束或未启动，请刷新状态")
        return self.experiment.cancel()

    def _require_auto_mast_off(self, what: str):
        if self.auto_mast.mode != "off":
            raise CollectionBusy(f"通信感知自动升杆模式开启中，请先切回冻结脚本模式再{what}")

    @synchronized
    def set_auto_mast_mode(self, mode: str, config=None):
        """切换通信感知自动升杆模式：off（冻结脚本，默认）| monitor（仅监测）| auto（自动恢复）。"""
        result = self.auto_mast.set_mode(mode, config)
        if mode == "off" and self.alignment_mode != "ugv_pair_auto":
            self._reset_link_flip_tracking()
        return result

    @synchronized
    def start_dual_align_demo(self, scene_id):
        self._require_auto_mast_off("启动双车动态对准演示")
        if scene_id != self.current_scene.scene_id:
            raise CollectionBusy("场景已切换，请在当前场景重新启动演示")
        self.require_collection_free("ugv_01")
        if any(tid in self.external_terms for tid in PAIR_IDS):
            raise CollectionBusy("无人车正在执行上位平台导航")
        if self.coordinator.state.active:
            raise CollectionBusy("请先结束车狗协同任务")
        if any(self.terminals[tid].state != TaskState.IDLE or self.terminals[tid].task_id for tid in PAIR_IDS):
            raise CollectionBusy("两台无人车必须待命才能启动演示")
        self.dual_align_demo = DualAlignDemo(self)
        self.dual_align_demo.deploy()
        return self.dual_align_demo.snapshot()

    @synchronized
    def cancel_dual_align_demo(self, demo_id=None, *, internal=False):
        demo = self.dual_align_demo
        if not internal and (not demo or not demo.active or demo.demo_id != demo_id):
            raise CollectionBusy("演示已结束或已切换，请刷新状态")
        if demo and demo.active:
            demo.finish("CANCELLED", "已取消动态对准演示")
        return demo.snapshot() if demo else None

    @synchronized
    def start_collection(self, request, *, internal=False):
        if not internal:
            self._require_auto_mast_off("启动双车数据采集")
        if request.scene_id != self.current_scene.scene_id:
            raise CollectionBusy("场景已切换，请重新选择采集点位")
        self.require_collection_free("ugv_01", allow_link_compare=internal)
        if (self.coordinator.state.active
                or any(tid in self.external_terms or self.terminals[tid].state != TaskState.IDLE
                       or self.terminals[tid].task_id for tid in PAIR_IDS)):
            raise CollectionBusy("双车采集要求两车待命且没有其他协同任务")
        self.collection = DualCollect(self, request)
        self._replay_register(self.collection.run_id)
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
        if terminal_id == REFERENCE_ID and self.auto_mast.mode != "off" and not external:
            raise CollectionBusy(f"{REFERENCE_ID} 是自动升杆的固定参考端，模式开启期间不接新任务")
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
            f"向 {terminal_id} 下发{TASK_NAMES[req.task_type.value]}任务（{len(req.waypoints)} 个航点）",
            req.model_dump(exclude_none=True),
        )
        run_id = None
        if self.history and not external:
            req = req.model_copy(update={"task_id": req.task_id or uuid.uuid4().hex})
            run_id = self.history.start("vts_web", req.task_type.value, self.current_scene.scene_id, [terminal_id])
            self.local_runs[(terminal_id, req.task_id)] = run_id
            self._replay_register(run_id)
        try:
            result = term.assign_task(req, self.current_scene, self.dynamic_obstacles)
            if terminal_id == ADAPTIVE_ID:
                # 新任务是人工干预：自动恢复立即退出，不再自动 resume 旧任务。
                self.auto_mast.on_manual_intervention("下发新任务")
            return result
        except (TerrainUnreachableError, ValueError) as exc:
            if run_id:
                self.local_runs.pop((terminal_id, req.task_id), None)
                self.finish_local_run(run_id, term, req.task_id, "FAILED", str(exc), never_started=True)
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
            # 先退出选点并重规划，不能沿空路径恢复并误判到达原航点。
            if terminal_id == ADAPTIVE_ID:
                self.auto_mast.on_manual_intervention("人工指令 RESUME")
            term.resume()
        elif req.command == CommandType.CANCEL:
            if terminal_id in self.external_terms:
                self.capture_external_outcome(terminal_id, "CANCELLED", "本地取消")
            run_id = self.local_runs.pop((terminal_id, term.task_id), None)
            if run_id:
                self.finish_local_run(run_id, term, term.task_id, "CANCELLED", "本地取消")
            term.cancel()
        elif req.command == CommandType.RETURN_CHARGE:
            result = term.start_return_charge(self.current_scene, self.dynamic_obstacles, reason="平台强制返航充电")
            if terminal_id == ADAPTIVE_ID:
                self.auto_mast.on_manual_intervention("人工返航充电")
            return result
        elif req.command == CommandType.RECOVER:
            term.recover()
        if terminal_id == ADAPTIVE_ID and req.command in (
                CommandType.PAUSE, CommandType.CANCEL, CommandType.RECOVER):
            # 人工暂停/取消/恢复优先级高于自动恢复：控制器退出且不自动 resume。
            self.auto_mast.on_manual_intervention(f"人工指令 {req.command.value}")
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
        if terminal_id == ADAPTIVE_ID:
            self.auto_mast.on_manual_intervention("低电返航注入")
        term.set_battery(battery_pct, self.current_scene, self.dynamic_obstacles)
        return {"terminal_id": terminal_id, "battery_pct": term.battery_pct, "task_state": term.state.value}

    @synchronized
    def inject_loc_loss(self, terminal_id: str, message: str = "定位信号丢失（模拟故障）") -> Dict[str, Any]:
        term = self.get_terminal(terminal_id)
        if terminal_id == ADAPTIVE_ID:
            self.auto_mast.on_manual_intervention("定位丢失故障注入")
        term.trigger_error("LOCALIZATION_LOST", message)
        return {"terminal_id": terminal_id, "task_state": term.state.value}

    @synchronized
    def assign_coop_task(self, req: CoopTaskRequest) -> Dict[str, Any]:
        self._require_auto_mast_off("启动车狗协同任务")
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
        if not internal:
            self.require_collection_free("ugv_01")
        if mode == "ugv_pair_auto" and self.coordinator.state.active:
            raise ValueError("请先结束车狗协同任务，再开启双车天线对齐")
        self.alignment_mode = mode
        if mode == "ugv_pair_auto":
            # 新对准会话：t0 = 此刻仿真时间；记下两车当前杆高，之后任一杆高或
            # 目标杆高变化 > 0.05 m 即判定为“含升杆”会话。
            self._align_session_t0 = self.sim_time_s
            self._align_session_mast = False
            self._align_session_recorded = False
            self._align_session_saw_unaligned = False
            self._align_start_lift = {tid: self.terminals[tid].lift_height for tid in PAIR_IDS}
            self._align_start_target_lift = {tid: self.terminals[tid].target_lift_height for tid in PAIR_IDS}
            self.update_pair_alignment()
        else:
            self.pair_alignment = None
            self._align_session_t0 = None
            if self.auto_mast.mode == "off":
                self._reset_link_flip_tracking()

    def _track_align_session(self) -> None:
        """对准会话跟踪：首次对齐完成时记耗时；会话内杆高变化记含升杆。

        t1 = 此后首次“对齐完成”的仿真时刻。含升杆会话里，“对齐完成”指云台已对齐
        且杆高已到位（与 DualCollect 的 ALIGNING 门槛一致：is_aligned 且杆高与
        目标差 < 0.01 m）——否则云台 1.5 s 先锁、杆还在升，含升杆档永远量不到
        专家验收的 7–10 s。纯转云台会话只看 is_aligned。
        另：进会话时已经对齐、之后什么都没发生，不记新耗时（否则开对准瞬间就
        记一个 0.0 s，之后再升杆也不会重记）。会话必须“做过对准工作”才算完成：
        中途有过未对齐（云台在转），或杆动过（升杆中）。
        """
        if self._align_session_t0 is None or self.pair_alignment is None:
            return
        if not self.pair_alignment["is_aligned"]:
            self._align_session_saw_unaligned = True
        for tid in PAIR_IDS:
            term = self.terminals[tid]
            if (abs(term.lift_height - self._align_start_lift.get(tid, term.lift_height)) > 0.05
                    or abs(term.target_lift_height - self._align_start_target_lift.get(tid, term.target_lift_height)) > 0.05):
                self._align_session_mast = True
                break
        if self._align_session_recorded or not self.pair_alignment["is_aligned"]:
            return
        if not self._align_session_saw_unaligned and not self._align_session_mast:
            return  # 进会话时已对齐且之后无动作：不记新耗时，保留上一次
        if any(abs(self.terminals[tid].lift_height - self.terminals[tid].target_lift_height) >= 0.01
               for tid in PAIR_IDS):
            return  # 杆还在动（无论是不是本会话引起的）：等杆停稳才算本次对准完成。
            # 否则云台 0.1 s 先锁、杆还在升，含升杆档量不到 7–10 s。
            # （关对准时云台会往手动目标回摆，重开对准只剩 0.1 s 重瞄，
            # 杆却要升 7 s——不等杆停稳，含升杆档永远是错的。）
        self._last_align_duration_s = round(self.sim_time_s - self._align_session_t0, 2)
        self._last_align_includes_mast = self._align_session_mast
        self._align_session_recorded = True

    def update_pair_alignment(self) -> None:
        terms = [self.terminals[tid] for tid in PAIR_IDS]
        threshold = (self.collection.request.alignment_threshold_deg
                     if self.collection and self.collection.active else ALIGN_THRESHOLD_DEG)
        self.pair_alignment = pair_metrics(terms, self.current_scene, self.dynamic_obstacles, threshold)
        # 链路 4 字段随 20 Hz 步进更新（参数见 backend/link_config.json，假设值）。
        self.pair_alignment.update(link_metrics_for_pair(self.pair_alignment))
        # 本次对准耗时（第二阶段 P2-3）：对准关闭后保留上一次数字，不清零。
        self.pair_alignment["last_align_duration_s"] = self._last_align_duration_s
        self.pair_alignment["last_align_includes_mast"] = self._last_align_includes_mast
        for term in terms:
            error = self.pair_alignment[f"{term.terminal_id}_angle_error_deg"]
            term.align_state = "LOCKED" if error is not None and error < threshold else "ALIGNING"
        self._track_align_session()
        # _track_align_session 可能刚写出本次耗时，补进本步快照。
        self.pair_alignment["last_align_duration_s"] = self._last_align_duration_s
        self.pair_alignment["last_align_includes_mast"] = self._last_align_includes_mast
        self._log_link_flip()

    def link_display_snapshot(self) -> Dict[str, Any]:
        """第 4 步实时展示链路快照（只读，任何模式下都可算）。

        与自动升杆控制器 ``_measure``、双车对齐 ``update_pair_alignment``
        共用同一对函数 ``pair_metrics`` + ``link_metrics_for_pair``，
        同一姿态下数值必然一致（曲线与控制器同源，非对准模式也正常）。
        不写 ``pair_alignment``、不驱动云台、不发 MQTT、不改冻结行为：
        ``pair_alignment`` 仍只在双车对齐模式下存在（第 2 步口径不变）。
        冻结双端升杆（link_compare/双端高杆）与自主单端升杆
        （auto_mast 只升 ugv_01）靠双侧杆高字段区分展示。
        """
        terms = [self.terminals[tid] for tid in PAIR_IDS]
        threshold = (self.collection.request.alignment_threshold_deg
                     if self.collection and self.collection.active else ALIGN_THRESHOLD_DEG)
        metrics = pair_metrics(terms, self.current_scene, self.dynamic_obstacles, threshold)
        metrics.update(link_metrics_for_pair(metrics))
        metrics["sim_time_s"] = round(self.sim_time_s, 2)
        metrics["alignment_mode"] = self.alignment_mode
        metrics["auto_mast_mode"] = self.auto_mast.mode
        metrics["ugv_01_mast_m"] = round(terms[0].lift_height, 3)
        metrics["ugv_02_mast_m"] = round(terms[1].lift_height, 3)
        metrics["last_align_duration_s"] = self._last_align_duration_s
        metrics["last_align_includes_mast"] = self._last_align_includes_mast
        return metrics

    def link_heatmap(self, step_m: float = 1.0, mast_m: float = 2.2) -> Dict[str, Any]:
        """覆盖热力图网格（第 5 步，后端计算、前端只着色，按需调用）。

        与控制器/实时展示共用 pair_metrics + link_metrics_for_pair；
        附统一仿真时间 sim_time_s。只读，不改任何状态。
        """
        import copy as _copy
        from backend.engine.position_selection import compute_heatmap
        if not 0.5 <= step_m <= 2.0:
            raise ValueError(f"step_m 须在 [0.5, 2.0] m，当前 {step_m}")
        if not 0.8 <= mast_m <= 2.5:
            raise ValueError(f"mast_m 须在 [0.8, 2.5] m，当前 {mast_m}")
        # 只在锁内快照输入，网格计算在锁外做：热力图逐格计算不得阻塞
        # 20 Hz 仿真步进与状态/遥测请求（证据采集实测曾排队数秒）。
        with self.lock:
            cfg = self.auto_mast.config
            scene = self.current_scene
            obstacles = list(self.dynamic_obstacles)
            sim_time_s = self.sim_time_s
            trigger_snr_db, recovery_snr_db = cfg.trigger_snr_db, cfg.recovery_snr_db
            terms = []
            for tid in (ADAPTIVE_ID, REFERENCE_ID):
                term = _copy.copy(self.terminals[tid])
                term.pose = _copy.copy(term.pose)
                terms.append(term)
        return compute_heatmap(
            scene, obstacles, terms[0], terms[1],
            step_m=step_m, mast_m=mast_m, sim_time_s=sim_time_s,
            trigger_snr_db=trigger_snr_db,
            recovery_snr_db=recovery_snr_db)

    def _reset_link_flip_tracking(self) -> None:
        self._last_link_grade = self._last_link_los = self._last_link_rate_mbps = None
        self._last_link_path_loss_db = self._last_link_snr_db = None

    def _log_link_flip(self, pair=None) -> None:
        """链路等级 / LoS 翻转时记一条日志事件；平时不记，不刷屏。"""
        if pair is None:
            pair = self.pair_alignment
        if pair is None:
            return
        grade, los, rate = pair["link_grade"], pair["los_status"], pair["rate_mbps"]
        path_loss, snr = pair["path_loss_db"], pair["snr_db"]
        if self._last_link_grade is None:
            self._last_link_grade, self._last_link_los = grade, los
            self._last_link_rate_mbps, self._last_link_path_loss_db, self._last_link_snr_db = rate, path_loss, snr
            return
        if grade == self._last_link_grade and los == self._last_link_los:
            return
        prev_grade, prev_los, prev_rate = self._last_link_grade, self._last_link_los, self._last_link_rate_mbps
        prev_pl, prev_snr = self._last_link_path_loss_db, self._last_link_snr_db
        self._last_link_grade, self._last_link_los = grade, los
        self._last_link_rate_mbps, self._last_link_path_loss_db, self._last_link_snr_db = rate, path_loss, snr
        # P2-0：可见文案也要写路损 / SNR 的变化，不要只写“等级 优→优 · 速率 100→100”
        #（短距离速率恒撞封顶，导师看到会以为“什么都没变”）。
        # 2026-12-10：等级改由 SNR 定，翻转文案写等级变化（优→中→优），
        # 速率仍写“理论上限，封顶”，并注明“速率已封顶，看 SNR”。
        self.emit_event(
            "STATE_CHANGE", "LINK_GRADE_CHANGED", None,
            f"链路翻转：{prev_los}→{los} · 等级 {prev_grade}→{grade} · "
            f"路损 {prev_pl:.0f}→{path_loss:.0f} dB · "
            f"SNR {prev_snr:.0f}→{snr:.0f} dB · 速率 {prev_rate:.0f}→{rate:.0f} Mbps（理论上限，封顶；速率已封顶，看 SNR）",
            {"from_los": prev_los, "to_los": los, "from_grade": prev_grade, "to_grade": grade,
             "from_rate_mbps": prev_rate, "to_rate_mbps": rate,
             "from_path_loss_db": prev_pl, "to_path_loss_db": path_loss,
             "from_snr_db": prev_snr, "to_snr_db": snr,
             "path_loss_db": pair["path_loss_db"], "snr_db": pair["snr_db"]},
        )

    @synchronized
    def step(self, dt_real: float) -> None:
        dt_sim = dt_real * self.speed_multiplier
        self.sim_time_s += dt_sim
        self.wall_time_s += dt_real
        # Sub-step when speed multiplier is high to keep collision & waypoint accuracy crisp
        sub_steps = max(1, int(math.ceil(dt_sim / 0.05)))
        sub_dt = dt_sim / sub_steps
        for _ in range(sub_steps):
            self.coordinator.step(sub_dt, self.current_scene, self.dynamic_obstacles)
            auto = self.alignment_mode == "ugv_pair_auto"
            # 自动升杆监测/自动模式同样驱动双端云台对准（控制器自己算 SNR，
            # 不依赖 pair_alignment 是否更新）；冻结脚本模式不驱动。
            drive_gimbals = auto or self.auto_mast.drives_gimbals
            targets = pair_targets([self.terminals[tid] for tid in PAIR_IDS]) if drive_gimbals else {}
            self.traffic.begin_step()
            for term in sorted(self.terminals.values(), key=lambda node: node.traffic_order):
                term.step(sub_dt, self.current_scene, self.dynamic_obstacles, targets.get(term.terminal_id))
            self.traffic.separate_overlaps(self.current_scene, self.dynamic_obstacles)
            if auto:
                self.update_pair_alignment()
            elif self.auto_mast.mode != "off":
                # 第 4 步：非对准模式下自动升杆开启时，同样记录 LoS/等级
                # 翻转事件（决策时间轴的质量下降/恢复），只读计算，
                # 不写 pair_alignment、不改变控制器与 MQTT 口径。
                self._log_link_flip(self.link_display_snapshot())
            if self.dual_align_demo and self.dual_align_demo.active:
                self.dual_align_demo.step(sub_dt)
            if self.link_compare and self.link_compare.active:
                self.link_compare.step(sub_dt)
            self.auto_mast.step(sub_dt)
            if self.collection and self.collection.active:
                try:
                    self.collection.step(sub_dt)
                except sqlite3.Error as exc:
                    self.fail_collection_storage(exc)
            if getattr(self, "experiment", None) and self.experiment.active:
                self.experiment.step(sub_dt)
        for (tid, task_id), run_id in list(self.local_runs.items()):
            term = self.terminals[tid]
            if term.task_id != task_id:
                self.finish_local_run(self.local_runs.pop((tid, task_id)), term, task_id, "CANCELLED", "任务已被终止或替换")
            elif term.state == TaskState.ERROR and term.alert and term.alert.code != "PATH_BLOCKED":
                self.finish_local_run(self.local_runs.pop((tid, task_id)), term, task_id, "FAILED", term.alert.message)
        self._replay_tick()

    @synchronized
    def get_snapshot(self) -> Dict[str, Any]:
        return {
            "scene_id": self.current_scene.scene_id,
            "scene_name": self.current_scene.name,
            "speed_multiplier": self.speed_multiplier,
            "sim_time_s": round(self.sim_time_s, 2),
            "wall_time_s": round(self.wall_time_s, 2),
            "battery_profile": self.battery_profile,
            "timestamp_ms": int(time.time() * 1000),
            "obstacles": [o.model_dump() for o in self.dynamic_obstacles],
            "terminals": {tid: term.to_telemetry().model_dump() for tid, term in self.terminals.items()},
            "coop_state": self.coordinator.state.model_dump(),
            "alignment_mode": self.alignment_mode,
            "pair_alignment": self.pair_alignment,
            "link_state": self.link_display_snapshot(),
            "collection": self.collection.snapshot() if self.collection else None,
            "dual_align_demo": self.dual_align_demo.snapshot() if self.dual_align_demo else None,
            "link_compare": self.link_compare.snapshot() if self.link_compare else None,
            "experiment": self.experiment.snapshot() if getattr(self, "experiment", None) else None,
            "auto_mast": self.auto_mast.snapshot(),
            "link_params_status": backend_parameter_status(
                _dataclass_asdict(self.auto_mast.config)),
        }
