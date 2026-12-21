"""通信感知自主升杆恢复闭环（VTS 第 2 步）+ 通信感知选点（第 5 步）。

第 5 步：升杆到位验证仍失败时（原 FAILED_HOLD 的验证失败支），在
position_selection_enabled 开启时进入选点阶段：算法实时计算附近
候选（backend/engine/position_selection.py）→ 降杆移动到较优位置
→ 复测（低杆先测、未过升杆再测，>恢复门限持续 1 s 确认）→ 续行
原任务或保持停车报告。无可达恢复点时保持原停车位置报告失败。
选点是失败后新增阶段，不改升杆策略本身；开关关闭时行为与第 2 步
完全一致。每次 episode 最多选点移动 1 次。

自适应端 ugv_01、固定参考端 ugv_02。控制器每监测周期自己调用
``pair_metrics`` + ``link_metrics_for_pair`` 算实时 SNR，不依赖
``alignment_mode`` 是否开启（pair_alignment 只在双车对齐模式下更新）。

决策只由实时 SNR 驱动：SNR 低于触发门限持续一段时间才触发，停车复测后
直接升至目标杆高，SNR 高于恢复门限持续一段时间才确认恢复并自动继续
原任务。本模块不做位置搜索、路径重规划、双端协同、自动降杆或强化学习，
代码中也没有针对任何固定点位 / 障碍物坐标 / 障碍物 ID 的判断。

门限是“演示质量门限”（相对质量门限），不是真实链路中断门限；速率
100 Mbps 只是链路模型的封顶值，判定看 SNR 不看速率。

三种模式：
- ``off``：冻结脚本模式（默认），控制器关闭，现有链路对比演示
  （link_compare）原样保留，默认行为与改动前一致；
- ``monitor``：仅监测，记录触发与指标，不停车、不升杆；
- ``auto``：自动恢复，停车 → 复测 → 升杆 → 验证 → 保持高杆继续任务。

监测 / 自动模式下控制器会驱动双端云台对准（复用 pair_targets，由
simulator 在 step 时下发）：不对准时对准损耗会主导 SNR，无法区分遮挡与
对准问题，因此云台未对准（双侧角误差超过对准门限）时只显示“对准中”，
不累计触发 / 恢复计时。冻结脚本模式不驱动云台。
"""

from __future__ import annotations

import copy
import math
from dataclasses import asdict, dataclass, fields
from typing import Any, Dict, Optional

from backend.engine.antenna_alignment import PAIR_IDS, pair_metrics
from backend.engine.link_model import link_metrics_for_pair
from backend.engine.position_selection import evaluate_candidates
from backend.engine.pathfinder import path_intersects_obstacles
from backend.models import TaskState, TaskType

ADAPTIVE_ID = PAIR_IDS[0]   # ugv_01：双车对齐主车，链路指标挂 ugv_01 节点
REFERENCE_ID = PAIR_IDS[1]  # ugv_02：固定参考端，不升杆、不接新任务

MODES = ("off", "monitor", "auto")
THRESHOLD_LABEL = "演示质量门限（相对质量门限，非真实中断门限）"

PHASE_LABELS = {
    "OFF": "已关闭（冻结脚本模式）",
    "MONITORING": "监测中",
    "DEGRADED_CONFIRMING": "SNR 低于触发门限，确认中",
    "STOPPING": "已自动暂停任务，等待停稳",
    "RECHECK": "停稳复测中",
    "RAISING": "升杆中",
    "VERIFYING": "升杆到位，验证恢复中",
    "TRIGGERED_HOLD": "已触发（仅记录，等待 SNR 恢复）",
    "COOLDOWN": "恢复冷却中",
    "FAILED_HOLD": "恢复失败，保持停车等待人工处理",
    "POSITION_SELECTION": "升杆无效，通信感知选点中",
    "LOWERING_FOR_MOVE": "已选点，降杆准备移动",
    "MOVING_TO_CANDIDATE": "移动到选点位置中",
    "POSITION_VERIFYING": "选点位置复测中",
}

# 正在执行自动恢复、人工干预应立即退出的阶段。
_ACTIVE_RECOVERY_PHASES = ("STOPPING", "RECHECK", "RAISING", "VERIFYING")
# 第 5 步选点阶段：同样人工干预优先、数据失效判失败。
_SELECTION_PHASES = ("POSITION_SELECTION", "LOWERING_FOR_MOVE",
                     "MOVING_TO_CANDIDATE", "POSITION_VERIFYING")


class AutoMastBusy(ValueError):
    """与链路对比 / 采集 / 协同等占用冲突（API 层映射 409）。"""


@dataclass
class AutoMastConfig:
    """可配置相对质量门限与时序（统一仿真时间，单位：dB / s / m）。"""

    target_snr_db: float = 70.0        # 目标 SNR（演示质量门限）
    trigger_snr_db: float = 60.0       # SNR < 60 dB 持续 trigger_hold_s 触发
    recovery_snr_db: float = 65.0      # SNR > 65 dB 持续 recovery_hold_s 确认恢复
    trigger_hold_s: float = 1.0
    recovery_hold_s: float = 1.0
    monitor_period_s: float = 0.1      # 监测周期 100 ms
    cooldown_s: float = 3.0            # 恢复冷却 3 s
    target_mast_m: float = 2.2         # 直接升至 2.2 m，不逐级寻优
    raise_timeout_s: float = 15.0      # 升杆超时未到位允许额外重试一次
    verify_timeout_s: float = 5.0      # 到位后验证窗口内未持续恢复判失败
    stopping_timeout_s: float = 5.0
    align_threshold_deg: float = 2.0   # 双侧角误差均不超过此值才判定 SNR
    align_timeout_s: float = 10.0      # 停车后云台长时间不对准判失败
    triggered_hold_timeout_s: float = 30.0  # 仅记录/仅监测长期未恢复（含滞回区间）超时退出
    data_timeout_s: float = 5.0        # 通信数据失效（SNR 非有限/测量异常）持续超时退出
    # 第 5 步通信感知选点（升杆验证失败后新增阶段；0 关闭=第 2 步语义）
    position_selection_enabled: float = 1.0
    candidate_grid_step_m: float = 0.5     # 候选网格步长
    candidate_max_travel_m: float = 15.0   # "附近"移动路径长上限
    candidate_snr_margin_db: float = 0.5   # 预测须高于恢复门限的裕量
    selection_display_hold_s: float = 2.0  # 选点展示/人工取消窗口
    candidate_move_timeout_s: float = 60.0  # 选点移动超时

    def validate(self) -> None:
        if not self.trigger_snr_db < self.recovery_snr_db <= self.target_snr_db:
            raise ValueError(
                "门限关系非法：须 trigger_snr_db < recovery_snr_db <= target_snr_db"
                f"（当前 {self.trigger_snr_db} / {self.recovery_snr_db} / {self.target_snr_db}）")
        if not 0.8 < self.target_mast_m <= 2.5:
            raise ValueError(f"target_mast_m 须在 (0.8, 2.5] m，当前 {self.target_mast_m}")
        if not 0.01 <= self.monitor_period_s <= 1.0:
            raise ValueError(f"monitor_period_s 须在 [0.01, 1.0] s，当前 {self.monitor_period_s}")
        for name in ("trigger_hold_s", "recovery_hold_s", "cooldown_s"):
            if getattr(self, name) < 0:
                raise ValueError(f"{name} 不能为负，当前 {getattr(self, name)}")
        for name in ("raise_timeout_s", "verify_timeout_s", "stopping_timeout_s", "align_timeout_s",
                     "triggered_hold_timeout_s", "data_timeout_s"):
            if getattr(self, name) <= 0:
                raise ValueError(f"{name} 须为正，当前 {getattr(self, name)}")
        if not 0 < self.align_threshold_deg <= 30.0:
            raise ValueError(f"align_threshold_deg 须在 (0, 30]°，当前 {self.align_threshold_deg}")
        if self.position_selection_enabled not in (0.0, 1.0):
            raise ValueError("position_selection_enabled 须为 0 或 1，"
                             f"当前 {self.position_selection_enabled}")
        if not 0.25 <= self.candidate_grid_step_m <= 2.0:
            raise ValueError(f"candidate_grid_step_m 须在 [0.25, 2.0] m，当前 {self.candidate_grid_step_m}")
        if not 1.0 <= self.candidate_max_travel_m <= 60.0:
            raise ValueError(f"candidate_max_travel_m 须在 [1, 60] m，当前 {self.candidate_max_travel_m}")
        if not 0.0 <= self.candidate_snr_margin_db <= 5.0:
            raise ValueError(f"candidate_snr_margin_db 须在 [0, 5] dB，当前 {self.candidate_snr_margin_db}")
        if not 0.0 <= self.selection_display_hold_s <= 30.0:
            raise ValueError(f"selection_display_hold_s 须在 [0, 30] s，当前 {self.selection_display_hold_s}")
        if not 5.0 <= self.candidate_move_timeout_s <= 600.0:
            raise ValueError(f"candidate_move_timeout_s 须在 [5, 600] s，当前 {self.candidate_move_timeout_s}")

    @classmethod
    def from_overrides(cls, base: "AutoMastConfig", overrides: Optional[Dict[str, Any]]) -> "AutoMastConfig":
        if not overrides:
            cfg = cls(**asdict(base))
            cfg.validate()
            return cfg
        known = {f.name for f in fields(cls)}
        unknown = sorted(set(overrides) - known)
        if unknown:
            raise ValueError(f"未知 auto_mast 配置项：{', '.join(unknown)}")
        values = asdict(base)
        for key, value in overrides.items():
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise ValueError(f"auto_mast 配置 {key} 须为数字，当前 {value!r}")
            values[key] = float(value)
        cfg = cls(**values)
        cfg.validate()
        return cfg


def _cause(metrics: Dict[str, Any]) -> tuple:
    """结合几何判定解释原因：只有 NLoS 且穿墙数 > 0 才说是遮挡。"""
    if metrics["los_status"] == "NLoS" and metrics["blocked_walls"] > 0:
        return ("obstruction",
                f"遮挡（NLoS，射线穿过 {metrics['blocked_walls']} 堵墙/遮挡物）")
    return ("undetermined",
            "未判定遮挡（LoS 下 SNR 下降，可能为距离/对准等因素）")


class AutoMastController:
    """独立控制器挂在 engine 上，由 simulator 每子步 step(sub_dt) 推进。"""

    def __init__(self, engine):
        self.engine = engine
        self.mode = "off"
        self.config = AutoMastConfig()
        self.phase = "OFF"
        self.message = "冻结脚本模式：自动升杆控制器关闭"
        self.episodes: list = []
        self._episode_seq = 0
        self._current: Optional[Dict[str, Any]] = None
        self._last_metrics: Optional[Dict[str, Any]] = None
        self._sample_accum_s = 0.0
        self._degraded_s = 0.0
        self._recovery_s = 0.0
        self._phase_s = 0.0
        self._cooldown_remaining_s = 0.0
        self._auto_paused = False
        self._invalid_s = 0.0
        self._data_valid = True
        self._selection_path = None
        self._selection_resume_state = None
        self._selection_move_start_distance_m = None

    # ------------------------------------------------------------------ 接口
    @property
    def drives_gimbals(self) -> bool:
        """监测/自动模式驱动双端云台对准；冻结脚本模式不驱动。"""
        return self.mode != "off"

    @property
    def _term(self):
        return self.engine.terminals[ADAPTIVE_ID]

    def set_mode(self, mode: str, config_overrides: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
        if mode not in MODES:
            raise ValueError(f"未知 auto_mast 模式：{mode!r}，只允许 {'|'.join(MODES)}")
        new_config = AutoMastConfig.from_overrides(self.config, config_overrides)
        if mode != "off":
            self._check_mutual_exclusion()
        if mode == self.mode and new_config == self.config:
            return self.snapshot()
        # 模式/配置切换即人工干预：关闭未完 episode，不自动 resume 已自动暂停的任务。
        self._abort_selection_detour()
        self._close_current_episode("mode_switched", "模式/配置切换，控制器退出本次恢复")
        self._term.allow_high_mast_travel = False  # 模式切换清除高杆行驶许可
        self.mode = mode
        self.config = new_config
        self._reset_timers()
        self._auto_paused = False
        if mode == "off":
            self.phase = "OFF"
            self.message = "冻结脚本模式：自动升杆控制器关闭（链路对比演示可用）"
            self._last_metrics = None
        else:
            self.phase = "MONITORING"
            self.message = ("仅监测：记录触发与指标，不停车不升杆" if mode == "monitor"
                            else "自动恢复：SNR 触发后停车、升杆、验证并继续原任务")
        self.engine.emit_event(
            "STATE_CHANGE", "AUTO_MAST_MODE_CHANGED", ADAPTIVE_ID,
            f"通信感知自动升杆模式切换为 {mode}（{THRESHOLD_LABEL}）",
            {"mode": mode, "config": asdict(self.config), "threshold_label": THRESHOLD_LABEL})
        return self.snapshot()

    def reset(self) -> None:
        """场景切换/仿真复位：控制器复位到冻结脚本模式并清空 episode。"""
        self.mode = "off"
        self.phase = "OFF"
        self.message = "冻结脚本模式：自动升杆控制器关闭"
        self.episodes = []
        self._episode_seq = 0
        self._current = None
        self._last_metrics = None
        self._auto_paused = False
        self._invalid_s = 0.0
        self._data_valid = True
        self._selection_path = None
        self._selection_resume_state = None
        self._selection_move_start_distance_m = None
        term = self.engine.terminals.get(ADAPTIVE_ID)
        if term is not None:
            term.allow_high_mast_travel = False
        self._reset_timers()

    def on_manual_intervention(self, reason: str) -> None:
        """人工暂停/取消/新任务等优先级高于自动恢复：立即退出，不再自动 resume。"""
        if self.phase in _ACTIVE_RECOVERY_PHASES + _SELECTION_PHASES:
            self._term.allow_high_mast_travel = False
            self._abort_selection_detour()
            if self._current is not None and self._current.get("position_selection"):
                self._current["position_selection"]["status"] = "manual_override"
            self._close_current_episode("manual_override", reason)
            self._auto_paused = False
            self._enter_monitoring(f"人工干预（{reason}），控制器已退出本次恢复，不自动继续任务")
            self.engine.emit_event(
                "ALERT", "AUTO_MAST_MANUAL_OVERRIDE", ADAPTIVE_ID,
                f"人工干预优先：{reason}，自动升杆恢复已退出", {"reason": reason})
        elif self.phase == "FAILED_HOLD":
            self._term.allow_high_mast_travel = False
            self._current = None
            self._auto_paused = False
            self._enter_monitoring(f"人工处理（{reason}），失败保持已解除")
        elif self.phase == "DEGRADED_CONFIRMING":
            self._degraded_s = 0.0
            self._enter_monitoring(f"人工干预（{reason}），触发确认已清零")
        elif self.phase == "TRIGGERED_HOLD" and self.mode == "auto":
            # 无任务/人工暂停时仅记录的 episode 被新任务/人工恢复取代：
            # 重新监测评估，使随后移动任务仍可走完整自动恢复闭环。
            self._close_current_episode("superseded_by_manual_action", reason)
            self._enter_monitoring(f"人工动作（{reason}）取代仅记录 episode，重新监测")

    def snapshot(self) -> Dict[str, Any]:
        term = self._term
        return {
            "mode": self.mode,
            "phase": self.phase,
            "phase_label": PHASE_LABELS.get(self.phase, self.phase),
            "message": self.message,
            "adaptive_terminal_id": ADAPTIVE_ID,
            "reference_terminal_id": REFERENCE_ID,
            "threshold_label": THRESHOLD_LABEL,
            "config": asdict(self.config),
            "sim_time_s": round(self.engine.sim_time_s, 2),
            "metrics": copy.deepcopy(self._last_metrics),
            "mast_height_m": round(term.lift_height, 2),
            "target_mast_height_m": round(term.target_lift_height, 2),
            "allow_high_mast_travel": bool(getattr(term, "allow_high_mast_travel", False)),
            "terminal_state": term.state.value,
            "task_id": term.task_id,
            "run_id": self.engine.local_runs.get((ADAPTIVE_ID, term.task_id)),
            "data_valid": self._data_valid,
            "invalid_duration_s": round(self._invalid_s, 2),
            "episode_count": len(self.episodes),
            "latest_episode": copy.deepcopy(self.episodes[-1]) if self.episodes else None,
            "episodes": copy.deepcopy(self.episodes[-10:]),
            "note": "速率 100 Mbps 仅为链路模型封顶，触发/恢复判定看 SNR。",
            # 目标质量裕量与通信质量等级裕量分离：前者相对演示质量门限
            # （目标/触发/恢复），后者在 pair 预算 link_margin_grade_db。
            "quality_margins": self._quality_margins(),
            "position_selection": copy.deepcopy(
                self.episodes[-1].get("position_selection")
                if self.episodes else None),
            "threshold_kind": "演示质量门限（相对质量门限，非真实中断）",
        }

    def _quality_margins(self) -> Dict[str, Any]:
        metrics = self._last_metrics or {}
        snr = metrics.get("snr_db")
        cfg = self.config
        def margin(threshold):
            return round(snr - threshold, 2) if isinstance(snr, (int, float)) else None
        return {
            "snr_db": snr,
            "target_snr_db": cfg.target_snr_db,
            "trigger_snr_db": cfg.trigger_snr_db,
            "recovery_snr_db": cfg.recovery_snr_db,
            "trigger_hold_s": cfg.trigger_hold_s,
            "recovery_hold_s": cfg.recovery_hold_s,
            "margin_to_target_db": margin(cfg.target_snr_db),
            "margin_to_trigger_db": margin(cfg.trigger_snr_db),
            "margin_to_recovery_db": margin(cfg.recovery_snr_db),
            "label": "演示质量门限（目标70/触发<60持续1s/恢复>65持续1s，相对门限，非真实中断）",
        }

    # ------------------------------------------------------------------ 内部
    def _check_mutual_exclusion(self) -> None:
        engine = self.engine
        if engine.link_compare and engine.link_compare.active:
            raise AutoMastBusy("链路对比演示正在运行，请先结束对比演示再切自动升杆模式")
        if engine.collection and engine.collection.active:
            raise AutoMastBusy("双车数据采集正在运行，请先结束采集再切自动升杆模式")
        if engine.dual_align_demo and engine.dual_align_demo.active:
            raise AutoMastBusy("双车动态对准演示正在运行，请先结束演示再切自动升杆模式")
        if engine.coordinator.state.active:
            raise AutoMastBusy("车狗协同任务正在运行，请先结束协同任务再切自动升杆模式")
        if any(tid in engine.external_terms for tid in PAIR_IDS):
            raise AutoMastBusy("无人车正在执行上位平台导航，不能切自动升杆模式")
        ref = engine.terminals[REFERENCE_ID]
        if ref.task_id or ref.state not in (TaskState.IDLE,):
            raise AutoMastBusy(f"固定参考端 {REFERENCE_ID} 须待命且无任务")

    def _reset_timers(self) -> None:
        self._sample_accum_s = 0.0
        self._degraded_s = 0.0
        self._recovery_s = 0.0
        self._phase_s = 0.0
        self._cooldown_remaining_s = 0.0

    def _enter_monitoring(self, message: str) -> None:
        self.phase = "MONITORING" if self.mode != "off" else "OFF"
        self.message = message
        self._degraded_s = 0.0
        self._recovery_s = 0.0
        self._phase_s = 0.0

    def _close_current_episode(self, outcome: str, note: str) -> None:
        ep = self._current
        if ep is not None and ep["status"] == "active":
            ep["status"] = outcome
            ep["outcome"] = outcome
            ep["note"] = note
        self._current = None

    def _measure(self) -> Dict[str, Any]:
        engine = self.engine
        terms = [engine.terminals[tid] for tid in PAIR_IDS]
        metrics = pair_metrics(terms, engine.current_scene, engine.dynamic_obstacles,
                               self.config.align_threshold_deg)
        metrics.update(link_metrics_for_pair(metrics))
        errors = [metrics[f"{tid}_angle_error_deg"] for tid in PAIR_IDS]
        metrics["align_ok"] = all(
            e is not None and e <= self.config.align_threshold_deg for e in errors)
        metrics["distance_3d_m"] = round(metrics["distance_3d_m"], 3)
        for tid in PAIR_IDS:
            key = f"{tid}_angle_error_deg"
            metrics[key] = None if metrics[key] is None else round(metrics[key], 3)
        metrics["sim_time_s"] = round(engine.sim_time_s, 2)
        self._last_metrics = metrics
        return metrics

    def step(self, dt: float) -> None:
        if self.mode == "off" or dt <= 0:
            return
        self._sample_accum_s += dt
        period = self.config.monitor_period_s
        # 浮点容差：0.05 子步累加到 0.1 监测周期不漏拍。
        while self._sample_accum_s >= period - 1e-9:
            self._sample_accum_s = max(0.0, self._sample_accum_s - period)
            self._sample(period)

    @staticmethod
    def _metrics_valid(metrics) -> bool:
        if not isinstance(metrics, dict):
            return False
        snr = metrics.get("snr_db")
        if isinstance(snr, bool) or not isinstance(snr, (int, float)) or not math.isfinite(snr):
            return False
        if metrics.get("los_status") not in ("LoS", "NLoS"):
            return False
        walls = metrics.get("blocked_walls")
        return isinstance(walls, int) and not isinstance(walls, bool) and walls >= 0

    def _sample(self, dt: float) -> None:
        try:
            metrics = self._measure()
        except Exception:
            metrics = None
        if not self._metrics_valid(metrics):
            self._data_valid = False
            self._invalid_s += dt
            self._on_invalid_data(dt)
            return
        self._data_valid = True
        self._invalid_s = 0.0
        handler = {
            "MONITORING": self._in_monitoring,
            "DEGRADED_CONFIRMING": self._in_degraded,
            "STOPPING": self._in_stopping,
            "RECHECK": self._in_recheck,
            "RAISING": self._in_raising,
            "VERIFYING": self._in_verifying,
            "TRIGGERED_HOLD": self._in_triggered_hold,
            "COOLDOWN": self._in_cooldown,
            "FAILED_HOLD": self._in_failed_hold,
            "POSITION_SELECTION": self._in_position_selection,
            "LOWERING_FOR_MOVE": self._in_lowering_for_move,
            "MOVING_TO_CANDIDATE": self._in_moving_to_candidate,
            "POSITION_VERIFYING": self._in_position_verifying,
        }.get(self.phase)
        if handler is not None:
            handler(dt, metrics)

    def _on_invalid_data(self, dt: float) -> None:
        """通信数据失效：不累计触发/恢复计时，持续超时后退出（活动恢复判失败停车）。"""
        if self.phase in ("COOLDOWN", "FAILED_HOLD", "OFF"):
            return
        self.message = (f"通信数据失效（SNR 无效/测量异常）已持续 {self._invalid_s:.1f} s，"
                        f"暂不判定，超时 {self.config.data_timeout_s:.0f} s 后退出")
        if self._invalid_s < self.config.data_timeout_s - 1e-9:
            return
        if self.phase in _ACTIVE_RECOVERY_PHASES + _SELECTION_PHASES:
            self._fail(
                f"通信数据失效持续 {self.config.data_timeout_s:.0f} s，无法确认链路恢复，保持停车",
                {"snr_db": (self._last_metrics or {}).get("snr_db")})
        elif self.phase == "TRIGGERED_HOLD":
            self._close_current_episode(
                "data_timeout_unrecovered",
                f"通信数据失效持续 {self.config.data_timeout_s:.0f} s，仅记录 episode 超时退出")
            self._enter_cooldown("通信数据失效超时，仅记录 episode 已退出，冷却中")
        else:
            self._enter_monitoring("通信数据失效超时，触发确认已清零，恢复监测")

    # -------------------------------------------------------------- 各阶段
    def _in_monitoring(self, dt, metrics):
        if not metrics["align_ok"]:
            self.message = "云台对准中，暂不判定 SNR（避免对准损耗误触发）"
            self._degraded_s = 0.0
            return
        if metrics["snr_db"] < self.config.trigger_snr_db:
            self.phase = "DEGRADED_CONFIRMING"
            self._degraded_s = 0.0
            self._phase_s = 0.0
            self.message = (f"SNR {metrics['snr_db']:.1f} dB < 触发门限 "
                            f"{self.config.trigger_snr_db:.0f} dB（{THRESHOLD_LABEL}），确认中")
        else:
            self.message = (f"监测中：SNR {metrics['snr_db']:.1f} dB · {metrics['los_status']}"
                            f" · 穿墙 {metrics['blocked_walls']} 堵")

    def _in_degraded(self, dt, metrics):
        if not metrics["align_ok"]:
            # 车辆转弯时云台短时跟不上：暂停计时不累计也不清零，避免转弯
            # 把已确认的低 SNR 全部抹掉；长时间不对准则放弃本次确认。
            self._phase_s += dt
            self.message = "触发确认中：云台对准中，计时暂停"
            if self._phase_s >= self.config.align_timeout_s:
                self._enter_monitoring("云台长时间未对准，触发确认清零")
            return
        self._phase_s = 0.0
        if metrics["snr_db"] >= self.config.trigger_snr_db:
            self._enter_monitoring("SNR 已回到触发门限以上，触发确认清零（短时跌落不触发）")
            return
        self._degraded_s += dt
        if self._degraded_s >= self.config.trigger_hold_s - 1e-9:
            self._on_trigger(metrics)

    def _on_trigger(self, metrics):
        engine, term, cfg = self.engine, self._term, self.config
        self._episode_seq += 1
        cause_code, cause = _cause(metrics)
        ep = {
            "episode_id": self._episode_seq,
            "mode": self.mode,
            "status": "active",
            "outcome": None,
            "trigger_sim_time_s": round(engine.sim_time_s, 2),
            "recovered_sim_time_s": None,
            "mast_raise_count": 0,
            "snr_trigger_db": metrics["snr_db"],
            "snr_before_db": None,
            "snr_after_db": None,
            "improvement_db": None,
            "failure_reason": None,
            "cause_code": cause_code,
            "cause": cause,
            "los_status_trigger": metrics["los_status"],
            "blocked_walls_trigger": metrics["blocked_walls"],
            "trigger_position": {"x": round(term.pose.x, 3), "y": round(term.pose.y, 3)},
            "stop_position": None,
            "task_id": term.task_id,
            "run_id": engine.local_runs.get((ADAPTIVE_ID, term.task_id)),
            "current_wp_idx_at_trigger": term.current_wp_idx,
            "current_wp_idx_at_stop": None,
            "mast_before_m": round(term.lift_height, 2),
            "mast_after_m": None,
            "thresholds": {
                "target_snr_db": cfg.target_snr_db,
                "trigger_snr_db": cfg.trigger_snr_db,
                "recovery_snr_db": cfg.recovery_snr_db,
                "trigger_hold_s": cfg.trigger_hold_s,
                "recovery_hold_s": cfg.recovery_hold_s,
                "cooldown_s": cfg.cooldown_s,
                "target_mast_m": cfg.target_mast_m,
            },
            "threshold_label": THRESHOLD_LABEL,
            "note": None,
            "position_selection": None,
        }
        self.episodes.append(ep)
        self._current = ep
        self._recovery_s = 0.0
        self._phase_s = 0.0
        engine.emit_event(
            "ALERT", "AUTO_MAST_TRIGGERED", ADAPTIVE_ID,
            f"SNR {metrics['snr_db']:.1f} dB 持续低于触发门限 {cfg.trigger_snr_db:.0f} dB"
            f"（{THRESHOLD_LABEL}）：{cause}",
            {"episode_id": ep["episode_id"], "snr_db": metrics["snr_db"],
             "los_status": metrics["los_status"], "blocked_walls": metrics["blocked_walls"],
             "cause_code": cause_code, "mode": self.mode})

        if self.mode == "monitor":
            ep["snr_before_db"] = metrics["snr_db"]
            self.phase = "TRIGGERED_HOLD"
            self.message = "仅监测已触发：已记录，不停车不升杆，等待 SNR 恢复"
            return
        # 自动模式下无任务/人工暂停/上位任务等：只记录不升杆（设计选择，见设计说明）。
        recorded_reason = None
        if ADAPTIVE_ID in engine.external_terms:
            recorded_reason = "上位平台任务执行中，控制器不接管，仅记录"
        elif term.task_type == TaskType.AUTO_CHARGE:
            recorded_reason = "返航充电任务执行中，控制器不接管，仅记录"
        elif not term.task_id or term.state == TaskState.IDLE:
            recorded_reason = "终端无任务（IDLE），仅记录不升杆"
        elif term.state == TaskState.PAUSED:
            recorded_reason = "任务已被人工暂停，人工优先，仅记录不升杆"
        elif term.state not in (TaskState.MOVING, TaskState.DWELLING, TaskState.RETURNING):
            recorded_reason = f"终端状态 {term.state.value} 不可自动恢复，仅记录"
        if recorded_reason:
            ep["snr_before_db"] = metrics["snr_db"]
            ep["note"] = recorded_reason
            self.phase = "TRIGGERED_HOLD"
            self.message = f"已触发但{recorded_reason}"
            return
        # 暂停原移动任务，等停稳后复测。旧高杆许可先清除，升杆/验证期间
        # 禁止移动，恢复成功后才重新置位。
        term.allow_high_mast_travel = False
        term.pause()
        self._auto_paused = term.state == TaskState.PAUSED
        self.phase = "STOPPING"
        self.message = "已自动暂停原任务，等待停稳后复测链路"

    def _task_consistent(self) -> bool:
        """恢复过程中任务被取消/替换/异常时退出，绝不自动 resume。"""
        ep, term = self._current, self._term
        if ep is None:
            return False
        if term.task_id != ep["task_id"] or term.state in (TaskState.IDLE, TaskState.ERROR):
            if self.phase in _SELECTION_PHASES and term.state == TaskState.ERROR \
                    and term.task_id == ep["task_id"]:
                alert = term.alert.message if term.alert else "终端异常"
                self._fail(f"选点移动受阻（{alert}），保持停车报告",
                           self._last_metrics or {})
                return False
            self._term.allow_high_mast_travel = False
            self._close_current_episode(
                "aborted_task_ended",
                f"任务已结束/被替换（状态 {term.state.value}），控制器退出且不自动继续")
            self._auto_paused = False
            self._enter_monitoring("原任务已结束/被替换，自动恢复退出，不自动继续任务")
            return False
        return True

    def _in_stopping(self, dt, metrics):
        if not self._task_consistent():
            return
        term = self._term
        self._phase_s += dt
        if term.state == TaskState.PAUSED and abs(term.speed_mps) < 1e-9:
            ep = self._current
            ep["stop_position"] = {"x": round(term.pose.x, 3), "y": round(term.pose.y, 3)}
            ep["current_wp_idx_at_stop"] = term.current_wp_idx
            ep["snr_before_db"] = metrics["snr_db"]
            ep["mast_before_m"] = round(term.lift_height, 2)
            self.phase = "RECHECK"
            self._phase_s = 0.0
            self._recovery_s = 0.0
            self.message = (f"已停稳于 ({term.pose.x:.2f}, {term.pose.y:.2f})，"
                            f"升杆前 SNR {metrics['snr_db']:.1f} dB，复测中")
            self.engine.emit_event(
                "STATE_CHANGE", "AUTO_MAST_STOPPED", ADAPTIVE_ID,
                f"自动恢复已停车复测：升杆前 SNR {metrics['snr_db']:.1f} dB",
                {"episode_id": ep["episode_id"], "snr_before_db": metrics["snr_db"],
                 "stop_position": ep["stop_position"]})
        elif self._phase_s >= self.config.stopping_timeout_s:
            self._fail(f"自动暂停后 {self.config.stopping_timeout_s:.0f} s 未停稳", metrics)

    def _in_recheck(self, dt, metrics):
        if not self._task_consistent():
            return
        cfg = self.config
        self._phase_s += dt
        if not metrics["align_ok"]:
            self.message = "停稳复测：云台对准中"
            if self._phase_s >= cfg.align_timeout_s:
                self._fail("停车后云台长时间未对准，无法判定链路", metrics)
            return
        if metrics["snr_db"] > cfg.recovery_snr_db:
            self._recovery_s += dt
            self.message = (f"停稳复测 SNR {metrics['snr_db']:.1f} dB 已高于恢复门限 "
                            f"{cfg.recovery_snr_db:.0f} dB，持续确认中（不升杆）")
            if self._recovery_s >= cfg.recovery_hold_s - 1e-9:
                self._recover(metrics, raised=False)
            return
        # 停稳后仍未恢复：同一停车位置直接升至目标杆高。
        self._start_raise(metrics)

    def _start_raise(self, metrics):
        ep, term, cfg = self._current, self._term, self.config
        ep["mast_raise_count"] += 1
        term.target_lift_height = cfg.target_mast_m
        self.phase = "RAISING"
        self._phase_s = 0.0
        self.message = (f"升杆中：{term.lift_height:.2f} → {cfg.target_mast_m:.2f} m"
                        f"（第 {ep['mast_raise_count']} 次）")
        self.engine.emit_event(
            "STATE_CHANGE", "AUTO_MAST_RAISING", ADAPTIVE_ID,
            f"自动恢复升杆至 {cfg.target_mast_m:.2f} m（第 {ep['mast_raise_count']} 次）",
            {"episode_id": ep["episode_id"], "mast_raise_count": ep["mast_raise_count"],
             "target_mast_m": cfg.target_mast_m, "snr_before_db": ep["snr_before_db"]})

    def _in_raising(self, dt, metrics):
        if not self._task_consistent():
            return
        term, cfg, ep = self._term, self.config, self._current
        self._phase_s += dt
        if term.lift_height >= cfg.target_mast_m - 0.01:
            ep["mast_after_m"] = round(term.lift_height, 2)
            self.phase = "VERIFYING"
            self._phase_s = 0.0
            self._recovery_s = 0.0
            self.message = f"杆高已到位 {term.lift_height:.2f} m，验证 SNR 恢复中"
            return
        self.message = f"升杆中：当前 {term.lift_height:.2f} / 目标 {cfg.target_mast_m:.2f} m"
        if self._phase_s >= cfg.raise_timeout_s:
            if ep["mast_raise_count"] < 2:
                # 动作执行失败允许额外重试一次；每次异常最多一次有效升杆。
                self._start_raise(metrics)
                self.message = "升杆超时未到位，额外重试一次"
            else:
                self._fail(f"升杆重试后仍超时未到位（当前 {term.lift_height:.2f} m）", metrics)

    def _in_verifying(self, dt, metrics):
        if not self._task_consistent():
            return
        cfg = self.config
        self._phase_s += dt
        if metrics["align_ok"] and metrics["snr_db"] > cfg.recovery_snr_db:
            self._recovery_s += dt
            self.message = (f"验证恢复：SNR {metrics['snr_db']:.1f} dB > 恢复门限 "
                            f"{cfg.recovery_snr_db:.0f} dB，持续确认中")
            if self._recovery_s >= cfg.recovery_hold_s - 1e-9:
                self._recover(metrics, raised=True)
            return
        if not metrics["align_ok"]:
            self.message = "验证恢复：云台对准中"
            if self._phase_s >= cfg.verify_timeout_s + cfg.align_timeout_s:
                self._fail("升杆到位后云台长时间未对准，无法确认恢复", metrics)
            return
        self._recovery_s = 0.0
        self.message = (f"验证恢复：SNR {metrics['snr_db']:.1f} dB 仍未高于恢复门限 "
                        f"{cfg.recovery_snr_db:.0f} dB（{THRESHOLD_LABEL}）")
        if self._phase_s >= cfg.verify_timeout_s:
            reason = (f"升至 {cfg.target_mast_m:.2f} m 后 SNR {metrics['snr_db']:.1f} dB "
                      f"仍未持续高于恢复门限 {cfg.recovery_snr_db:.0f} dB"
                      f"（{THRESHOLD_LABEL}）")
            ep = self._current
            if cfg.position_selection_enabled and ep is not None \
                    and ep.get("position_selection") is None:
                self._start_position_selection(metrics, reason)
            else:
                self._fail(f"{reason}，保持停车", metrics)

    # ---------------------------------------------------- 第 5 步选点阶段
    def _abort_selection_detour(self) -> None:
        term = self.engine.terminals.get(ADAPTIVE_ID)
        if term is not None and (getattr(term, "_detour_active", False)
                                 or getattr(term, "detour_arrived", False)):
            term.abort_detour(self.engine.current_scene,
                              self.engine.dynamic_obstacles,
                              resume_state=self._selection_resume_state)
        self._selection_path = None

    def _start_position_selection(self, metrics, verify_fail_reason: str) -> None:
        """升杆验证失败 → 实时计算候选；无解保持停车报告，有解展示后移动。"""
        engine, term, cfg, ep = self.engine, self._term, self.config, self._current
        self._selection_resume_state = term._paused_from_state
        # 选点续行目前只支持普通航点；不可异地驻留或把返航当成未完成航点。
        if self._selection_resume_state != TaskState.MOVING:
            self._fail(f"{verify_fail_reason}，非航点行驶阶段不换位，保持停车", metrics)
            return
        return_goal = None
        if term.current_wp_idx < len(term.waypoints):
            wp = term.waypoints[term.current_wp_idx]
            return_goal = (wp.x, wp.y, wp.floor_idx or 0)
        peers = []
        for tid, gap in ((REFERENCE_ID, 1.15), ("dog_01", 1.25)):
            peer = engine.terminals[tid]
            peers.append((peer.pose.x, peer.pose.y, peer.floor_idx, gap))
        result = evaluate_candidates(
            engine.current_scene, engine.dynamic_obstacles, term,
            engine.terminals[REFERENCE_ID], peers,
            recovery_snr_db=cfg.recovery_snr_db,
            target_mast_m=cfg.target_mast_m,
            grid_step_m=cfg.candidate_grid_step_m,
            max_travel_m=cfg.candidate_max_travel_m,
            snr_margin_db=cfg.candidate_snr_margin_db,
            return_goal=return_goal)
        selected = result["selected"]
        ps = {
            "status": "selected" if selected else "no_solution",
            "trigger_reason": verify_fail_reason,
            "verify_failed_snr_db": metrics["snr_db"],
            "started_sim_time_s": round(engine.sim_time_s, 2),
            "stop_position": {"x": round(term.pose.x, 3),
                              "y": round(term.pose.y, 3)},
            "grid_step_m": result["grid_step_m"],
            "max_travel_m": result["max_travel_m"],
            "snr_margin_db": result["snr_margin_db"],
            "score_formula": result["score_formula"],
            "counts": result["counts"],
            "top_candidates": result["top_candidates"],
            "selected": ({k: v for k, v in selected.items()
                          if not k.startswith("_")} if selected else None),
            "move_started_sim_time_s": None,
            "arrived_sim_time_s": None,
            "actual_move_distance_m": None,
            "retest_stage": None,
            "retest_snr_db": None,
            "retest_mast_m": None,
            "recovered_sim_time_s": None,
            "note": "候选由算法实时计算（网格预测+A*可达+评分），未硬编码点位；"
                    "预测假设双端云台理想对准，复测以实测 SNR 为准。",
        }
        ep["position_selection"] = ps
        if selected is None:
            counts = result["counts"]
            reason = (f"{verify_fail_reason}；通信感知选点无可达恢复点"
                      f"（{cfg.candidate_max_travel_m:.0f} m 内评估 "
                      f"{counts['grid_cells']} 格、预测达标 "
                      f"{counts['predicted_feasible']} 格、A* 验证通过 0 个），"
                      f"保持停车报告失败")
            engine.emit_event(
                "ALERT", "AUTO_MAST_POSITION_NO_SOLUTION", ADAPTIVE_ID,
                f"通信感知选点无解：{reason}",
                {"episode_id": ep["episode_id"], "counts": counts,
                 "verify_failed_snr_db": metrics["snr_db"]})
            self._fail(reason, metrics)
            return
        self._selection_path = selected["_path"]
        self.phase = "POSITION_SELECTION"
        self._phase_s = 0.0
        self._recovery_s = 0.0
        self.message = (
            f"升杆无效，选点 ({selected['x']:.2f}, {selected['y']:.2f})："
            f"预测 SNR 高杆 {selected['predicted_snr_high_db']:.1f} / "
            f"低杆 {selected['predicted_snr_low_db']:.1f} dB · "
            f"{selected['los_status']} · 路径 {selected['path_length_m']:.1f} m · "
            f"评分 {selected['score']:.1f}，{cfg.selection_display_hold_s:.0f} s 后降杆移动"
            f"（人工取消优先）")
        engine.emit_event(
            "STATE_CHANGE", "AUTO_MAST_POSITION_SELECTED", ADAPTIVE_ID,
            f"升杆验证失败，通信感知选点 ({selected['x']:.2f}, "
            f"{selected['y']:.2f}) 预测 SNR {selected['predicted_snr_high_db']:.1f} dB"
            f"（{selected['los_status']}，路径 {selected['path_length_m']:.1f} m，"
            f"评分 {selected['score']:.1f}）",
            {"episode_id": ep["episode_id"], "selected": ps["selected"],
             "top_candidates": ps["top_candidates"], "counts": result["counts"],
             "verify_failed_snr_db": metrics["snr_db"]})

    def _in_position_selection(self, dt, metrics):
        if not self._task_consistent():
            return
        self._phase_s += dt
        if self._phase_s >= self.config.selection_display_hold_s - 1e-9:
            self._term.target_lift_height = 0.8
            self.phase = "LOWERING_FOR_MOVE"
            self._phase_s = 0.0
            self.message = "已选点，降杆至 0.8 m 后移动（安全策略：不带高杆移动）"

    def _in_lowering_for_move(self, dt, metrics):
        if not self._task_consistent():
            return
        term, cfg, ep = self._term, self.config, self._current
        self._phase_s += dt
        if term.lift_height <= 0.81:
            ps = ep["position_selection"]
            # 展示候选及降杆期间可能新增临时障碍物，发车前重新验证。
            if path_intersects_obstacles(self.engine.current_scene, self._selection_path,
                                         self.engine.dynamic_obstacles):
                ps["status"] = "failed"
                self._fail("选点路线已被临时障碍物阻断，保持停车", metrics)
                return
            ps["status"] = "moving"
            ps["move_started_sim_time_s"] = round(self.engine.sim_time_s, 2)
            self._selection_move_start_distance_m = \
                term.execution_snapshot()["distance_m"]
            term.start_detour(self._selection_path)
            self.phase = "MOVING_TO_CANDIDATE"
            self._phase_s = 0.0
            sel = ps["selected"]
            self.message = (f"移动到选点 ({sel['x']:.2f}, {sel['y']:.2f}) 中"
                            f"（路径 {sel['path_length_m']:.1f} m，低杆行驶）")
            self.engine.emit_event(
                "STATE_CHANGE", "AUTO_MAST_POSITION_MOVING", ADAPTIVE_ID,
                f"选点移动开始：前往 ({sel['x']:.2f}, {sel['y']:.2f})，"
                f"路径 {sel['path_length_m']:.1f} m",
                {"episode_id": ep["episode_id"], "selected": sel})
            return
        self.message = f"降杆中：当前 {term.lift_height:.2f} / 目标 0.80 m"
        if self._phase_s >= cfg.raise_timeout_s:
            ep["position_selection"]["status"] = "failed"
            self._fail(f"选点移动前降杆超时（当前 {term.lift_height:.2f} m），保持停车",
                       metrics)

    def _in_moving_to_candidate(self, dt, metrics):
        if not self._task_consistent():
            return
        term, cfg, ep = self._term, self.config, self._current
        self._phase_s += dt
        if term.detour_arrived:
            # 保留到达标记，直至重规划成功或人工中止；复测期间路径为空。
            ps = ep["position_selection"]
            ps["status"] = "verifying"
            ps["arrived_sim_time_s"] = round(self.engine.sim_time_s, 2)
            ps["actual_move_distance_m"] = round(
                term.execution_snapshot()["distance_m"]
                - (self._selection_move_start_distance_m or 0.0), 2)
            ps["retest_stage"] = "low"
            self.phase = "POSITION_VERIFYING"
            self._phase_s = 0.0
            self._recovery_s = 0.0
            self.message = (f"已到达选点 ({term.pose.x:.2f}, {term.pose.y:.2f})，"
                            f"实际移动 {ps['actual_move_distance_m']:.1f} m，低杆复测中")
            self.engine.emit_event(
                "STATE_CHANGE", "AUTO_MAST_POSITION_ARRIVED", ADAPTIVE_ID,
                f"已到达选点位置，实际移动 {ps['actual_move_distance_m']:.1f} m，复测中",
                {"episode_id": ep["episode_id"],
                 "actual_move_distance_m": ps["actual_move_distance_m"]})
            return
        sel = ep["position_selection"]["selected"]
        self.message = (f"移动到选点 ({sel['x']:.2f}, {sel['y']:.2f}) 中"
                        f"（当前 ({term.pose.x:.1f}, {term.pose.y:.1f})，"
                        f"SNR {metrics['snr_db']:.1f} dB）")
        if self._phase_s >= cfg.candidate_move_timeout_s:
            ep["position_selection"]["status"] = "failed"
            self._fail(f"选点移动超时 {cfg.candidate_move_timeout_s:.0f} s 未到达，保持停车",
                       metrics)

    def _in_position_verifying(self, dt, metrics):
        if not self._task_consistent():
            return
        term, cfg, ep = self._term, self.config, self._current
        ps = ep["position_selection"]
        self._phase_s += dt
        # 高杆复测段升杆期间不计验证超时（升杆约 7 s > 验证窗口 5 s）。
        if ps["retest_stage"] == "high" and not ps.get("mast_at_target"):
            if term.lift_height < cfg.target_mast_m - 0.01:
                self.message = (f"选点复测升杆中：当前 {term.lift_height:.2f} / "
                                f"目标 {cfg.target_mast_m:.2f} m")
                if self._phase_s >= cfg.raise_timeout_s:
                    ps["status"] = "failed"
                    self._fail("选点位置升杆超时，无法确认恢复，保持停车", metrics)
                return
            ps["mast_at_target"] = True
            self._phase_s = 0.0
            self._recovery_s = 0.0
        if metrics["align_ok"] and metrics["snr_db"] > cfg.recovery_snr_db:
            self._recovery_s += dt
            self.message = (f"选点复测（{'低杆' if ps['retest_stage'] == 'low' else '高杆'}）："
                            f"SNR {metrics['snr_db']:.1f} dB > 恢复门限 "
                            f"{cfg.recovery_snr_db:.0f} dB，持续确认中")
            if self._recovery_s >= cfg.recovery_hold_s - 1e-9:
                self._recover_after_position(metrics)
            return
        if not metrics["align_ok"]:
            self._recovery_s = 0.0
            self.message = "选点复测：云台对准中"
            if self._phase_s >= cfg.verify_timeout_s + cfg.align_timeout_s:
                ps["status"] = "failed"
                self._fail("选点位置云台长时间未对准，无法确认恢复，保持停车", metrics)
            return
        self._recovery_s = 0.0
        stage_label = "低杆" if ps["retest_stage"] == "low" else "高杆"
        self.message = (f"选点复测（{stage_label}）：SNR {metrics['snr_db']:.1f} dB "
                        f"仍未高于恢复门限 {cfg.recovery_snr_db:.0f} dB")
        if self._phase_s >= cfg.verify_timeout_s:
            if ps["retest_stage"] == "low":
                ps["retest_stage"] = "high"
                term.target_lift_height = cfg.target_mast_m
                self._phase_s = 0.0
                self.message = (f"选点低杆复测未恢复，升至 {cfg.target_mast_m:.2f} m 再复测")
                self.engine.emit_event(
                    "STATE_CHANGE", "AUTO_MAST_POSITION_RAISING", ADAPTIVE_ID,
                    f"选点低杆复测 SNR {metrics['snr_db']:.1f} dB 未恢复，"
                    f"升杆至 {cfg.target_mast_m:.2f} m 再复测",
                    {"episode_id": ep["episode_id"], "snr_db": metrics["snr_db"]})
            else:
                ps["status"] = "failed"
                ps["retest_snr_db"] = metrics["snr_db"]
                ps["retest_mast_m"] = round(term.lift_height, 2)
                self._fail(
                    f"选点移动后复测 SNR {metrics['snr_db']:.1f} dB 仍未持续高于"
                    f"恢复门限 {cfg.recovery_snr_db:.0f} dB（{THRESHOLD_LABEL}），"
                    f"保持停车报告（本次只选点移动 1 次）", metrics)

    def _recover_after_position(self, metrics):
        ep, term, cfg = self._current, self._term, self.config
        ps = ep["position_selection"]
        ps["status"] = "recovered"
        ps["retest_snr_db"] = metrics["snr_db"]
        ps["retest_mast_m"] = round(term.lift_height, 2)
        ps["recovered_sim_time_s"] = round(self.engine.sim_time_s, 2)
        ep["status"] = "recovered"
        ep["outcome"] = "recovered_after_position_selection"
        ep["recovered_sim_time_s"] = round(self.engine.sim_time_s, 2)
        ep["snr_after_db"] = metrics["snr_db"]
        ep["mast_after_m"] = round(term.lift_height, 2)
        if ep["snr_before_db"] is not None:
            ep["improvement_db"] = round(metrics["snr_db"] - ep["snr_before_db"], 2)
        term.allow_high_mast_travel = bool(term.lift_height > 0.9)
        resumed = False
        if self._auto_paused and term.task_id == ep["task_id"]:
            resumed = term.resume_to_current_waypoint(
                self.engine.current_scene, self.engine.dynamic_obstacles)
        self._auto_paused = False
        self._selection_path = None
        sel = ps["selected"]
        if not resumed and term.task_id == ep["task_id"] \
                and term.state == TaskState.PAUSED:
            ps["status"] = "recovered_resume_failed"
            self._fail("选点复测通信已恢复，但原航点不可达，保持停车报告", metrics)
            return
        self.engine.emit_event(
            "STATE_CHANGE", "AUTO_MAST_POSITION_RECOVERED", ADAPTIVE_ID,
            f"选点恢复成功：移动 {ps['actual_move_distance_m']} m 至 "
            f"({sel['x']:.2f}, {sel['y']:.2f})，复测 SNR {metrics['snr_db']:.1f} dB"
            f"（杆高 {term.lift_height:.2f} m）"
            f"{'，继续原任务' if resumed else ''}",
            {"episode_id": ep["episode_id"], "selected": sel,
             "actual_move_distance_m": ps["actual_move_distance_m"],
             "retest_snr_db": metrics["snr_db"],
             "retest_mast_m": ps["retest_mast_m"], "resumed": resumed})
        self._enter_cooldown(
            f"选点已恢复：SNR {ep['snr_before_db']} → {metrics['snr_db']:.1f} dB，"
            f"移动 {ps['actual_move_distance_m']} m，"
            f"{'保持高杆' if term.lift_height > 0.9 else '保持低杆'}继续原任务，冷却中")


    def _in_triggered_hold(self, dt, metrics):
        cfg = self.config
        self._phase_s += dt
        if metrics["align_ok"] and metrics["snr_db"] > cfg.recovery_snr_db:
            self._recovery_s += dt
            if self._recovery_s >= cfg.recovery_hold_s - 1e-9:
                ep = self._current
                ep["status"] = "recovered"
                ep["outcome"] = ("monitor_recovered" if self.mode == "monitor"
                                 else "recorded_only_recovered")
                ep["recovered_sim_time_s"] = round(self.engine.sim_time_s, 2)
                ep["snr_after_db"] = metrics["snr_db"]
                ep["mast_after_m"] = round(self._term.lift_height, 2)
                if ep["snr_before_db"] is not None:
                    ep["improvement_db"] = round(metrics["snr_db"] - ep["snr_before_db"], 2)
                self._enter_cooldown("SNR 已恢复（仅记录，未停车未升杆），冷却中")
            return
        if metrics["align_ok"]:
            self._recovery_s = 0.0
        if self._phase_s >= cfg.triggered_hold_timeout_s - 1e-9:
            # 长期未恢复（含滞回区间）：超时退出并冷却，之后重新监测评估，
            # 避免 episode 无限挂起或刷屏。
            ep = self._current
            if ep is not None:
                ep["status"] = "hold_timeout_unrecovered"
                ep["outcome"] = "hold_timeout_unrecovered"
                ep["snr_after_db"] = metrics["snr_db"]
                ep["note"] = (f"触发后 {cfg.triggered_hold_timeout_s:.0f} s 仍未持续高于恢复门限 "
                              f"{cfg.recovery_snr_db:.0f} dB（{THRESHOLD_LABEL}），超时退出并冷却后重新评估")
            self._enter_cooldown("仅记录/仅监测长期未恢复，超时退出，冷却中")
            self.engine.emit_event(
                "ALERT", "AUTO_MAST_HOLD_TIMEOUT", ADAPTIVE_ID,
                f"触发后长期未恢复（当前 SNR {metrics['snr_db']:.1f} dB），episode 超时退出",
                {"episode_id": ep["episode_id"] if ep else None,
                 "snr_db": metrics["snr_db"]})

    def _in_cooldown(self, dt, metrics):
        self._cooldown_remaining_s -= dt
        if self._cooldown_remaining_s <= 0:
            self._current = None
            self._enter_monitoring("冷却结束，恢复监测")

    def _in_failed_hold(self, dt, metrics):
        self.message = (f"恢复失败，保持停车等待人工处理/切模式复位"
                        f"（当前 SNR {metrics['snr_db']:.1f} dB）")

    # -------------------------------------------------------------- 收尾
    def _recover(self, metrics, *, raised: bool):
        ep, term, cfg = self._current, self._term, self.config
        ep["status"] = "recovered"
        ep["outcome"] = "recovered_after_raise" if raised else "recovered_without_raise"
        ep["recovered_sim_time_s"] = round(self.engine.sim_time_s, 2)
        ep["snr_after_db"] = metrics["snr_db"]
        ep["mast_after_m"] = round(term.lift_height, 2)
        if ep["snr_before_db"] is not None:
            ep["improvement_db"] = round(metrics["snr_db"] - ep["snr_before_db"], 2)
        # 豁免标志只由本控制器在恢复成功后置位；已在高杆复测恢复
        # （未再升杆）同样置位，低杆恢复不置位。
        term.allow_high_mast_travel = bool(raised or term.lift_height > 0.9)
        resumed = False
        if self._auto_paused and term.state == TaskState.PAUSED and term.task_id == ep["task_id"]:
            term.resume()
            resumed = term.state != TaskState.PAUSED
        self._auto_paused = False
        self.engine.emit_event(
            "STATE_CHANGE", "AUTO_MAST_RECOVERED", ADAPTIVE_ID,
            f"自动恢复成功：SNR {ep['snr_before_db']} → {metrics['snr_db']:.1f} dB"
            f"（改善 {ep['improvement_db']} dB），{'保持高杆' if raised else '未升杆'}"
            f"{'自动继续原任务' if resumed else ''}",
            {"episode_id": ep["episode_id"], "snr_before_db": ep["snr_before_db"],
             "snr_after_db": metrics["snr_db"], "improvement_db": ep["improvement_db"],
             "mast_raise_count": ep["mast_raise_count"], "resumed": resumed})
        self._enter_cooldown(
            f"已恢复：SNR {ep['snr_before_db']} → {metrics['snr_db']:.1f} dB，"
            f"{'保持高杆继续原任务' if raised else '未升杆继续原任务'}，冷却中")

    def _enter_cooldown(self, message: str):
        self.phase = "COOLDOWN"
        self.message = message
        self._cooldown_remaining_s = self.config.cooldown_s
        self._recovery_s = 0.0
        self._phase_s = 0.0
        if self._cooldown_remaining_s <= 0:
            self._current = None
            self._enter_monitoring("恢复监测")

    def _fail(self, reason: str, metrics):
        ep = self._current
        term = self._term
        term.allow_high_mast_travel = False
        self._abort_selection_detour()
        self._auto_paused = False
        if term.state in (TaskState.MOVING, TaskState.DWELLING, TaskState.RETURNING):
            term.pause()  # 失败保持停车：尽力停车，不带高杆许可继续移动
        if ep is not None:
            ep["status"] = "failed"
            ep["outcome"] = "failed_hold"
            ep["failure_reason"] = reason
            ep["snr_after_db"] = metrics.get("snr_db")
            if ep["snr_before_db"] is not None and isinstance(metrics.get("snr_db"), (int, float)):
                ep["improvement_db"] = round(metrics["snr_db"] - ep["snr_before_db"], 2)
            ep["mast_after_m"] = round(self._term.lift_height, 2)
        self.phase = "FAILED_HOLD"
        self.message = f"恢复失败：{reason}"
        self.engine.emit_event(
            "ALERT", "AUTO_MAST_FAILED", ADAPTIVE_ID,
            f"自动升杆恢复失败：{reason}",
            {"episode_id": ep["episode_id"] if ep else None, "failure_reason": reason,
             "snr_after_db": metrics.get("snr_db"),
             "mast_raise_count": ep["mast_raise_count"] if ep else None})
