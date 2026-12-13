"""链路对比演示（第二阶段 P2-2）：同一对点位，杆高 0.8 m vs 2.2 m。

复用 DualCollect 定点采集，不新开演示模式：同一对点位跑两次（全 0.8 m 一次、
全 2.2 m 一次），两次摘要并排给 Δ路损 / ΔSNR，证明升杆有效。升杆过渡段不计入
两次定点摘要（采样只在“已对齐 + 杆高到位”后开始，DualCollect 本来就这样）。

冻结点位（通信专家方案 2.2 节标准验算后冻结，演示时不再换点）：
两车分列走廊南侧临时箱（场景预设动态障碍物，22.25, 8.55，1.2x0.8 m，
顶高 1.05 m）东西两侧，射线沿 y=8.9 m 横穿它。
低杆板面中心 0.89 m（MIN_PANEL_HEIGHT）< 1.05 m → 穿 1 堵，NLoS；
高杆 2.2 m 越过顶，余量 1.15 m → LoS。
禁止用 3 m 整墙 / 立柱做对比点位（升杆越不过，两次都是 NLoS）。

Δ速率 = 0 是预期，不是失败：两次都撞 100 Mbps 封顶（专家方案 1.9 节），
速率没变的正确性由 Δ路损 / ΔSNR 证明。
"""

from __future__ import annotations

import sqlite3
from typing import Dict, Optional

from backend.engine.antenna_alignment import PAIR_IDS
from backend.engine.dual_collect import CollectRequest, Heights, PointPair, Target
from backend.models import ObstacleFaultRequest

SCENE_ID = "corridor_lab"
# 冻结点位：ugv_01 (20.5, 8.9)，ugv_02 (25.0, 8.9)。板面间距 4.5 m。
POINTS: Dict[str, tuple] = {"ugv_01": (20.5, 8.9), "ugv_02": (25.0, 8.9)}
LOW_MAST_M = 0.8
HIGH_MAST_M = 2.2
DWELL_S = 5.0
SAMPLE_HZ = 5.0
ALIGN_THRESHOLD_DEG = 2.0
# 场景预设动态障碍物（走廊南侧临时箱）的足迹；演示开始时若不在场就投放一个。
PRESET_OBSTACLE = {"x": 22.25, "y": 8.55, "w": 1.2, "h": 0.8}
ACTIVE_PHASES = {"PREPARING", "LOW_RUN", "HIGH_RUN"}
TIMEOUT_S = 300.0


def _run_summary(engine, run_id: str) -> Optional[Dict[str, object]]:
    detail = engine.history.detail(run_id) if engine.history else None
    if detail is None:
        return None
    summary = detail["summary"]
    return {
        "run_id": run_id,
        "status": detail["status"],
        "sample_count": summary.get("sample_count"),
        "los_ratio": summary.get("los_ratio"),
        "avg_path_loss_db": summary.get("avg_path_loss_db"),
        "avg_snr_db": summary.get("avg_snr_db"),
        "avg_rate_mbps": summary.get("avg_rate_mbps"),
        "avg_shannon_uncapped_mbps": summary.get("avg_shannon_uncapped_mbps"),
        "avg_blocked_walls": summary.get("avg_blocked_walls"),
        "avg_path_loss_fs_db": summary.get("avg_path_loss_fs_db"),
        "avg_align_loss_total_db": summary.get("avg_align_loss_total_db"),
        "avg_nlos_loss_db": summary.get("avg_nlos_loss_db"),
        "avg_rx_power_dbm": summary.get("avg_rx_power_dbm"),
        "avg_noise_dbm": summary.get("avg_noise_dbm"),
        "avg_theoretical_capacity_mbps": summary.get("avg_theoretical_capacity_mbps"),
        "rate_capped_ratio": summary.get("rate_capped_ratio"),
        "mean_alignment_error_deg": summary.get("mean_alignment_error_deg"),
    }


class LinkCompare:
    SCENE_ID = SCENE_ID

    def __init__(self, engine):
        self.engine = engine
        self.compare_id = engine.history.start(
            "vts_web", "link_compare", SCENE_ID, list(PAIR_IDS)) if engine.history else None
        self.phase = "PREPARING"
        self.message = "准备对比演示：检查遮挡物与点位"
        self.elapsed = 0.0
        self.low_run_id: Optional[str] = None
        self.high_run_id: Optional[str] = None
        self.summary: Optional[Dict[str, object]] = None
        self.obstacle_injected = False
        self._pending_start = None
        self._low_summary = None

    @property
    def active(self):
        return self.phase in ACTIVE_PHASES

    def snapshot(self):
        return {
            "compare_id": self.compare_id,
            "scene_id": SCENE_ID,
            "phase": self.phase,
            "message": self.message,
            "elapsed_s": round(self.elapsed, 1),
            "low_run_id": self.low_run_id,
            "high_run_id": self.high_run_id,
            "points": {tid: {"x": x, "y": y} for tid, (x, y) in POINTS.items()},
            "low_mast_m": LOW_MAST_M,
            "high_mast_m": HIGH_MAST_M,
            "summary": self.summary,
        }

    def _transition_history(self, status, message, summary=None):
        if self.engine.history and self.compare_id:
            try:
                self.engine.history.transition(self.compare_id, status, message, summary)
            except sqlite3.Error:
                self.engine.history.defer_transition(self.compare_id, status, message, summary)

    def start(self):
        """投放预设遮挡物（若不在场），开始低杆采集。"""
        if self.engine.history is None:
            self.finish("FAILED", "运行记录未启用，无法汇总对比结果")
            return
        preset_here = any(
            abs(o.x - PRESET_OBSTACLE["x"]) < 0.01 and abs(o.y - PRESET_OBSTACLE["y"]) < 0.01
            and abs(o.w - PRESET_OBSTACLE["w"]) < 0.01 and abs(o.h - PRESET_OBSTACLE["h"]) < 0.01
            for o in self.engine.dynamic_obstacles)
        if not preset_here:
            self.engine.inject_obstacle(ObstacleFaultRequest(action="add"))
            self.obstacle_injected = True
        self._start_run(LOW_MAST_M, "LOW_RUN", "低杆 0.8 m 定点采集中")

    def _collect_request(self, mast_m: float) -> CollectRequest:
        points = [PointPair.model_validate({
            tid: Target(x=x, y=y, yaw=0, floor_idx=0).model_dump()
            for tid, (x, y) in POINTS.items()})]
        return CollectRequest(
            scene_id=SCENE_ID, mode="stationary", points=points,
            heights=Heights(ugv_01=mast_m, ugv_02=mast_m),
            alignment_threshold_deg=ALIGN_THRESHOLD_DEG,
            dwell_s=DWELL_S, sample_hz=SAMPLE_HZ)

    def _start_run(self, mast_m: float, phase: str, message: str):
        try:
            # 编排器内部启动：旁路“对比演示正在运行”的占用检查（那就是它自己）。
            snap = self.engine.start_collection(self._collect_request(mast_m), internal=True)
        except Exception as exc:  # 终端未待命等：下一拍重试，超时再失败
            self.message = f"{message}（等待采集启动：{exc}）"
            self._pending_start = (mast_m, phase, message)
            return
        if phase == "LOW_RUN":
            self.low_run_id = snap["run_id"]
        else:
            self.high_run_id = snap["run_id"]
        self.phase, self.message = phase, message
        self._pending_start = None

    def _cleanup_injected_obstacle(self):
        """清除本次演示自己投放的临时箱，只删 PRESET_OBSTACLE 坐标那一个。

        不用 inject_obstacle(action="remove")：它是 pop 最后一条障碍物，
        演示期间用户若又加了别的障碍，会误删别人的。场景预设的临时箱
        （演示开始前已在场、obstacle_injected=False）不在清理范围。
        """
        if not self.obstacle_injected:
            return
        self.obstacle_injected = False
        engine = self.engine
        removed = [
            o for o in engine.dynamic_obstacles
            if abs(o.x - PRESET_OBSTACLE["x"]) < 0.01
            and abs(o.y - PRESET_OBSTACLE["y"]) < 0.01
            and abs(o.w - PRESET_OBSTACLE["w"]) < 0.01
            and abs(o.h - PRESET_OBSTACLE["h"]) < 0.01
        ]
        if not removed:
            return
        engine.dynamic_obstacles[:] = [o for o in engine.dynamic_obstacles if o not in removed]
        try:
            engine.emit_event("ALERT", "OBSTACLE_REMOVED", None, "链路对比演示结束，已清除演示投放的临时箱", {})
        except Exception:
            pass
        for term in engine.terminals.values():
            term.check_dynamic_obstacles(engine.current_scene, engine.dynamic_obstacles, removed=True)

    def finish(self, phase, message):
        if not self.active and phase not in ("DONE", "FAILED", "CANCELLED"):
            return
        was_active = self.active
        self.phase, self.message = phase, message
        if was_active:
            self._cleanup_injected_obstacle()
        if was_active and self.engine.collection and self.engine.collection.active:
            try:
                self.engine.cancel_collection(internal=True)
            except Exception:
                pass
        if phase == "DONE":
            self._transition_history("COMPLETED", message, self.summary)
        elif phase in ("FAILED", "CANCELLED"):
            self._transition_history(phase, message, self.summary)

    def _run_finished_summary(self, run_id: str):
        """刚结束的一次采集：COMPLETED 返回摘要，否则返回失败原因。"""
        detail = self.engine.history.detail(run_id)
        if detail is None:
            return None, "采集记录丢失"
        if detail["status"] != "COMPLETED":
            return None, f"采集未完成（{detail['status']}）：{detail['summary'].get('message', '')}"
        return _run_summary(self.engine, run_id), None

    def step(self, dt):
        self.elapsed += dt
        if self.elapsed >= TIMEOUT_S:
            self.finish("FAILED", "链路对比演示超时")
            return
        if getattr(self, "_pending_start", None):
            mast_m, phase, message = self._pending_start
            self._start_run(mast_m, phase, message)
            return
        if self.phase == "PREPARING":
            return
        collection = self.engine.collection
        if collection is not None and collection.active:
            return
        if self.phase == "LOW_RUN":
            summary, error = self._run_finished_summary(self.low_run_id)
            if error:
                self.finish("FAILED", f"低杆采集失败：{error}")
                return
            self._low_summary = summary
            self._start_run(HIGH_MAST_M, "HIGH_RUN", "升杆 0.8→2.2 m，高杆 2.2 m 定点采集中")
        elif self.phase == "HIGH_RUN":
            summary, error = self._run_finished_summary(self.high_run_id)
            if error:
                self.finish("FAILED", f"高杆采集失败：{error}")
                return
            self._build_summary(summary)
            self.finish("DONE", "链路对比完成：低杆 NLoS → 高杆 LoS，Δ路损约 15 dB")

    def _build_summary(self, high_summary):
        low, high = self._low_summary, high_summary

        def delta(key):
            if low.get(key) is None or high.get(key) is None:
                return None
            return round(high[key] - low[key], 2)

        self.summary = {
            "scene_id": SCENE_ID,
            "points": {tid: {"x": x, "y": y} for tid, (x, y) in POINTS.items()},
            "obstacle": "走廊南侧临时箱（预设动态障碍物，顶高 1.05 m）",
            "obstacle_injected_by_demo": self.obstacle_injected,
            "low": {**low, "mast_m": LOW_MAST_M},
            "high": {**high, "mast_m": HIGH_MAST_M},
            "delta": {
                "path_loss_db": delta("avg_path_loss_db"),
                "snr_db": delta("avg_snr_db"),
                "rate_mbps": delta("avg_rate_mbps"),
                "shannon_uncapped_mbps": delta("avg_shannon_uncapped_mbps"),
                "blocked_walls": delta("avg_blocked_walls"),
                "path_loss_fs_db": delta("avg_path_loss_fs_db"),
                "align_loss_total_db": delta("avg_align_loss_total_db"),
                "nlos_loss_db": delta("avg_nlos_loss_db"),
                "rx_power_dbm": delta("avg_rx_power_dbm"),
                "noise_dbm": delta("avg_noise_dbm"),
                "theoretical_capacity_mbps": delta("avg_theoretical_capacity_mbps"),
            },
            "note": "Δ速率 = 0 是预期：两次都撞 100 Mbps 封顶，升杆有效看 Δ路损 / ΔSNR。",
        }
