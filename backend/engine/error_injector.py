"""误差注入器（方案 §4.1–§4.2，只在 VTS 替身侧）。

插在真值位姿与上报位姿之间：NavisStandin._pose() 的返回值经本模块
处理后再上报。采集程序与实车链路永远不注入——本模块只存在于
backend/engine/，collector/ 不引用它。

分档（σ 为单轴标准差，见方案 §4.1 表）：

| 档位   | 静态 σ | 动态 σ | τ     | 航向 σ | 时钟偏移 | 漂移     | 丢定位概率 |
|--------|--------|--------|-------|--------|----------|----------|------------|
| off    | 0      | 0      | —     | 0      | 0        | 0        | 0          |
| low    | ±1 cm  | ±5 cm  | 10 s  | 0.5°   | 20 ms    | 0        | 0.2%       |
| medium | ±1 cm  | ±10 cm | 7 s   | 0.5°   | 50 ms    | 0        | 1%         |
| high   | ±1 cm  | ±10 cm | 5 s   | 0.5°   | 50 ms    | 1 ms/s   | 2%         |

噪声模型（方案 §4.2）：
- 静态抖动：白高斯，每帧独立（x/y 各一）；航向另给 σ_yaw。
- 动态慢变：一阶 Gauss-Markov（OU 过程）e_{k+1} = a·e_k + w_k，
  a = exp(−dt/τ)，w_k 方差按 σ²(1−a²) 配。不用纯随机游走（会无界
  漂移）也不用白噪声冒充慢变。dt 取位姿帧自带的 timestamp_mono_ms
  之差，与墙钟调用频率解耦，单测可复现。
- 协方差联动：上报 covariance_trace = base_trace + 2·σ_static²
  + (e_x² + e_y²)（双轴求和；注入 10 cm 慢变时 trace ≈ 0.02 m²，
  超过 off 档 SETTLE 门限 0.0025 m²、低于 medium/high 档门限 0.025 m²
  （分层判定，方案 §3.2）；注入档开高时停稳更难通过、重采率上升，
  不许为了“好看”把协方差与注入解耦）。
- 时钟偏移/漂移：上报 timestamp_utc_ms 整体平移 offset_ms；
  high 档再加线性漂移 1 ms/s（自注入启动起计）。odom 与 radio 共用
  同一偏移源：本注入器是替身侧唯一的时钟偏移源，采集端经 odom 帧
  标定的 clock_offset_ms 即由此而来，radio 样本时间戳与之对齐。
- 偶发丢定位：按 Bernoulli 概率丢帧（WS 50 Hz 通道不发该帧），
  下一成功帧置 localization_status=DEGRADED 一帧；连续丢帧 ≥5 帧
  （100 ms）时改为发出一帧 LOST（协方差 0.01 m²），触发状态机
  ABORTED。HTTP 位姿查询不丢帧（轮询兜底通道，只做噪声与时钟）。

开关：enabled（默认 False）+ profile（off|low|medium|high）。
开关状态经 NavisStandin 进 run_manifest.json（采集端启动时向替身
查询）与遥测 extra.error_injection，不许静默注入。
"""

from __future__ import annotations

import math
import random
import threading
from typing import Any, Dict, Optional

# 定位丢失时的上报协方差（与 navis_standin.COVARIANCE_LOST_M2 同值）。
COVARIANCE_LOST_M2 = 0.01

# 连续丢帧 ≥5 帧（50 Hz 下 100 ms）即置 LOST。
LOST_AFTER_CONSECUTIVE_DROPS = 5

PROFILES: Dict[str, Dict[str, float]] = {
    "off": {
        "static_sigma_m": 0.0, "dynamic_sigma_m": 0.0, "tau_s": 10.0,
        "yaw_sigma_deg": 0.0, "clock_offset_ms": 0.0,
        "clock_drift_ms_per_s": 0.0, "drop_prob": 0.0,
    },
    "low": {
        "static_sigma_m": 0.01, "dynamic_sigma_m": 0.05, "tau_s": 10.0,
        "yaw_sigma_deg": 0.5, "clock_offset_ms": 20.0,
        "clock_drift_ms_per_s": 0.0, "drop_prob": 0.002,
    },
    "medium": {
        "static_sigma_m": 0.01, "dynamic_sigma_m": 0.10, "tau_s": 7.0,
        "yaw_sigma_deg": 0.5, "clock_offset_ms": 50.0,
        "clock_drift_ms_per_s": 0.0, "drop_prob": 0.01,
    },
    "high": {
        "static_sigma_m": 0.01, "dynamic_sigma_m": 0.10, "tau_s": 5.0,
        "yaw_sigma_deg": 0.5, "clock_offset_ms": 50.0,
        "clock_drift_ms_per_s": 1.0, "drop_prob": 0.02,
    },
}


def _normalize_angle(deg: float) -> float:
    while deg > 180.0:
        deg -= 360.0
    while deg < -180.0:
        deg += 360.0
    return deg


class _TerminalState:
    """单终端注入状态（OU 慢变误差 + 丢帧计数 + 时钟起点）。"""

    def __init__(self) -> None:
        self.ou_x = 0.0
        self.ou_y = 0.0
        self.last_mono_ms: Optional[float] = None
        self.start_mono_ms: Optional[float] = None
        self.consec_drops = 0
        self.degraded_next = False
        self.frames_total = 0
        self.dropped_total = 0
        self.lost_total = 0


class ErrorInjector:
    """VTS 替身侧误差注入器（有状态：OU 过程 + 丢帧计数按终端分别记）。"""

    def __init__(self, enabled: bool = False, profile: str = "off",
                 seed: int = 20261210) -> None:
        self._lock = threading.Lock()
        self._seed = seed
        self._rng = random.Random(seed)
        self._states: Dict[str, _TerminalState] = {}
        self.enabled = bool(enabled)
        self.profile = profile
        self._validate_profile(profile)

    # -- 配置 --
    @staticmethod
    def _validate_profile(profile: str) -> None:
        if profile not in PROFILES:
            raise ValueError(f"未知误差注入档位：{profile!r}（off|low|medium|high）")

    @property
    def params(self) -> Dict[str, float]:
        return dict(PROFILES[self.profile])

    def configure(self, *, enabled: Optional[bool] = None,
                  profile: Optional[str] = None,
                  seed: Optional[int] = None) -> Dict[str, Any]:
        """一键开关 / 换档。换档或重设种子时复位全部终端状态
        （OU 误差与丢帧计数不跨档位沿用）。"""
        with self._lock:
            if profile is not None:
                self._validate_profile(profile)
                self.profile = profile
            if enabled is not None:
                self.enabled = bool(enabled)
            if not self.enabled:
                self.profile = "off"
            if seed is not None:
                self._seed = seed
                self._rng = random.Random(seed)
            self._states.clear()
            return self.status_locked()

    @property
    def clock_offset_ms(self) -> float:
        """当前时钟偏移（含 high 档漂移）：odom 与 radio 共用的同一偏移源。
        以最早一帧的单调时间为起点；尚无帧时返回档位基础偏移。"""
        with self._lock:
            return self._current_offset_locked()

    def _current_offset_locked(self) -> float:
        p = PROFILES[self.profile]
        if not self.enabled:
            return 0.0
        drift = p["clock_drift_ms_per_s"]
        if drift == 0.0:
            return float(p["clock_offset_ms"])
        starts = [s.start_mono_ms for s in self._states.values()
                  if s.start_mono_ms is not None]
        if not starts:
            return float(p["clock_offset_ms"])
        # 漂移按“注入启动后流逝”计：最早起点到最新帧的时间跨度。
        latest = max((s.last_mono_ms or 0.0) for s in self._states.values())
        elapsed_s = max(0.0, (latest - min(starts)) / 1000.0)
        return float(p["clock_offset_ms"]) + drift * elapsed_s

    def status(self) -> Dict[str, Any]:
        with self._lock:
            return self.status_locked()

    def status_locked(self) -> Dict[str, Any]:
        p = PROFILES[self.profile] if self.enabled else PROFILES["off"]
        return {
            "enabled": self.enabled,
            "profile": self.profile if self.enabled else "off",
            "static_sigma_m": p["static_sigma_m"],
            "dynamic_sigma_m": p["dynamic_sigma_m"],
            "tau_s": p["tau_s"],
            "yaw_sigma_deg": p["yaw_sigma_deg"],
            "clock_offset_ms": self._current_offset_locked(),
            "clock_drift_ms_per_s": p["clock_drift_ms_per_s"],
            "drop_prob": p["drop_prob"],
            "seed": self._seed,
            "terminals": {
                tid: {"frames_total": st.frames_total,
                      "dropped_total": st.dropped_total,
                      "lost_total": st.lost_total,
                      "consec_drops": st.consec_drops}
                for tid, st in self._states.items()
            },
        }

    def describe(self) -> Dict[str, Any]:
        """进 run_manifest.json / result.metadata 的开关状态（不含逐终端计数）。"""
        st = self.status()
        st.pop("terminals", None)
        return st

    # -- 注入 --
    def apply(self, pose: Dict[str, Any], terminal_id: str = "ugv_01",
              *, allow_drop: bool = False) -> Optional[Dict[str, Any]]:
        """对一帧真值位姿加注入，返回上报位姿；丢帧时返回 None
        （仅 allow_drop=True 的 WS 50 Hz 通道会丢帧；HTTP 查询永不丢帧）。
        连续丢帧 ≥5 帧时返回一帧 LOST 而不是 None，以触发状态机 ABORTED。
        关闭（enabled=False 或 profile=off）时原样返回，不改任何字段。"""
        with self._lock:
            if not self.enabled or self.profile == "off":
                return dict(pose)
            p = PROFILES[self.profile]
            st = self._states.setdefault(terminal_id, _TerminalState())
            mono_ms = float(pose.get("timestamp_mono_ms", 0))
            if st.start_mono_ms is None:
                st.start_mono_ms = mono_ms
                st.last_mono_ms = mono_ms
            dt = max(0.0, (mono_ms - (st.last_mono_ms or mono_ms)) / 1000.0)
            st.last_mono_ms = mono_ms
            st.frames_total += 1

            # 动态慢变 OU：e_{k+1} = a·e_k + w_k，w 方差 σ²(1−a²)。
            sigma_d = p["dynamic_sigma_m"]
            if sigma_d > 0.0 and dt > 0.0:
                a = math.exp(-dt / p["tau_s"])
                w_std = sigma_d * math.sqrt(max(0.0, 1.0 - a * a))
                st.ou_x = a * st.ou_x + self._rng.gauss(0.0, w_std)
                st.ou_y = a * st.ou_y + self._rng.gauss(0.0, w_std)
            elif sigma_d == 0.0:
                st.ou_x = st.ou_y = 0.0

            # 静态白高斯（每帧独立）+ 航向抖动。
            sigma_s = p["static_sigma_m"]
            nx = self._rng.gauss(0.0, sigma_s) if sigma_s > 0.0 else 0.0
            ny = self._rng.gauss(0.0, sigma_s) if sigma_s > 0.0 else 0.0
            nyaw = self._rng.gauss(0.0, p["yaw_sigma_deg"]) if p["yaw_sigma_deg"] > 0.0 else 0.0

            # 时钟偏移/漂移（odom 与 radio 同一偏移源）。
            offset = self._current_offset_locked()

            out = dict(pose)
            out["x"] = round(float(pose["x"]) + nx + st.ou_x, 6)
            out["y"] = round(float(pose["y"]) + ny + st.ou_y, 6)
            out["yaw"] = round(_normalize_angle(float(pose["yaw"]) + nyaw), 6)
            # 协方差联动（双轴求和）：base + 2σ_static² + (e_x²+e_y²)。
            base = float(pose.get("covariance_trace", 0.0))
            out["covariance_trace"] = round(
                base + 2.0 * sigma_s * sigma_s + st.ou_x ** 2 + st.ou_y ** 2, 6)
            out["timestamp_utc_ms"] = int(pose["timestamp_utc_ms"]) + int(round(offset))

            # 偶发丢定位（仅 WS 通道）：丢帧不发，下一成功帧置 DEGRADED 一帧；
            # 连续丢帧 ≥5 帧改为发出一帧 LOST，触发状态机 ABORTED。
            if allow_drop and p["drop_prob"] > 0.0 and self._rng.random() < p["drop_prob"]:
                st.consec_drops += 1
                st.dropped_total += 1
                st.degraded_next = True
                if st.consec_drops >= LOST_AFTER_CONSECUTIVE_DROPS:
                    st.consec_drops = 0
                    st.lost_total += 1
                    out["localization_status"] = "LOST"
                    out["covariance_trace"] = COVARIANCE_LOST_M2
                    return out
                return None
            st.consec_drops = 0
            if st.degraded_next:
                st.degraded_next = False
                out["localization_status"] = "DEGRADED"
            return out
