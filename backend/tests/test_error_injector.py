"""误差注入器测试（方案 §4.1–§4.2）。

覆盖：默认关闭原样返回；分档参数；静态白高斯独立性；
OU 慢变稳态 σ 与自相关（不用随机游走/白噪声冒充）；
协方差联动（10 cm 慢变 → trace ≈ 0.02 m²，超 SETTLE 门限）；
时钟偏移/漂移；丢帧 Bernoulli + ≥5 连丢置 LOST。
统计断言用固定种子 + 宽容差，避免 flaky。
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from backend.engine.error_injector import (
    COVARIANCE_LOST_M2, PROFILES, ErrorInjector,
)


def _pose(mono_ms: int = 100000, x: float = 10.0, y: float = 7.5,
          yaw: float = 90.0, cov: float = 0.0004) -> dict:
    return {"terminal_id": "ugv_01", "x": x, "y": y, "yaw": yaw,
            "floor_idx": 0, "linear_vel": 0.0, "angular_vel": 0.0,
            "covariance_trace": cov, "localization_status": "OK",
            "task_state": "IDLE",
            "timestamp_mono_ms": mono_ms, "timestamp_utc_ms": mono_ms + 500000}


def test_off_returns_pose_unchanged():
    inj = ErrorInjector()
    pose = _pose()
    out = inj.apply(pose)
    assert out == pose
    assert inj.status()["enabled"] is False
    assert inj.status()["profile"] == "off"


def test_profiles_match_spec_table():
    # 2026-12-11 冻结：静态 σ 统一 1.0 cm，航向抖动 σ_yaw 统一 0.5°；
    # OU 慢变、时钟偏移/漂移、丢定位概率不变（方案 §4.1）。
    assert PROFILES["low"]["static_sigma_m"] == 0.01
    assert PROFILES["low"]["dynamic_sigma_m"] == 0.05
    assert PROFILES["low"]["yaw_sigma_deg"] == 0.5
    assert PROFILES["low"]["clock_offset_ms"] == 20.0
    assert PROFILES["low"]["drop_prob"] == 0.002
    assert PROFILES["medium"]["static_sigma_m"] == 0.01
    assert PROFILES["medium"]["dynamic_sigma_m"] == 0.10
    assert PROFILES["medium"]["yaw_sigma_deg"] == 0.5
    assert PROFILES["medium"]["clock_offset_ms"] == 50.0
    assert PROFILES["medium"]["drop_prob"] == 0.01
    assert PROFILES["high"]["static_sigma_m"] == 0.01
    assert PROFILES["high"]["dynamic_sigma_m"] == 0.10
    assert PROFILES["high"]["yaw_sigma_deg"] == 0.5
    assert PROFILES["high"]["clock_drift_ms_per_s"] == 1.0
    assert PROFILES["high"]["drop_prob"] == 0.02


def test_unknown_profile_rejected():
    inj = ErrorInjector()
    try:
        inj.configure(profile="extreme")
    except ValueError:
        return
    raise AssertionError("未知档位应报错")


def test_static_noise_is_white_gaussian():
    """静态抖动：白高斯，每帧独立。OU 慢变分量（τ=10 s）在帧间差分中
    几乎抵消，故用差分检验白噪声：差分均值 ≈0、标准差 ≈√2·σ_s、
    滞后 1 自相关 ≈0；总方差 ≈ σ_s²+σ_d²。"""
    inj = ErrorInjector(enabled=True, profile="low", seed=7)
    errs = []
    for i in range(10000):  # 50 Hz × 200 s（OU τ=10 s，需长窗样本方差才收敛）
        out = inj.apply(_pose(mono_ms=100000 + i * 20), allow_drop=False)
        errs.append(out["x"] - 10.0)
    mean = sum(errs) / len(errs)
    var = sum((e - mean) ** 2 for e in errs) / len(errs)
    # low 档静态 σ=1 cm，OU 慢变 σ=5 cm 叠加：总方差 ≈ 0.01²+0.05²；
    # 200 s 窗内 OU 有效独立样本仅 ~10，方差估计波动大，只作宽 sanity。
    assert 0.0015 < var < 0.0055, var
    diffs = [errs[i] - errs[i - 1] for i in range(1, len(errs))]
    dmean = sum(diffs) / len(diffs)
    dvar = sum((d - dmean) ** 2 for d in diffs) / len(diffs)
    assert abs(dmean) < 0.001, dmean
    assert 0.0001 < dvar < 0.0005, dvar  # 期望 ≈2σ_s²=0.0002（+OU 差分小量）
    lag1 = sum((diffs[i] - dmean) * (diffs[i - 1] - dmean) for i in range(1, len(diffs)))
    lag1 /= sum((d - dmean) ** 2 for d in diffs)
    # 差分白噪声的滞后 1 自相关理论值 −0.5（OU 差分贡献可忽略）。
    assert -0.6 < lag1 < -0.4, lag1


def test_ou_steady_state_sigma_and_no_random_walk():
    """OU 慢变：长时稳态 σ≈10 cm（medium），且不无界漂移：
    400 s 后 |e| 仍在 3σ 内；白噪声冒充会在同样时长上方差大得多。"""
    inj = ErrorInjector(enabled=True, profile="medium", seed=11)
    # 只取 OU 分量：用 yaw=0、静态噪声关不掉——改用协方差反推 OU 幅值：
    # trace − base − 2σ_s² = e_x²+e_y²，长期均值 ≈ 2σ_d² = 0.02。
    traces = []
    for i in range(20000):  # 50 Hz × 400 s
        out = inj.apply(_pose(mono_ms=100000 + i * 20), allow_drop=False)
        traces.append(out["covariance_trace"])
    ou_sq = [t - 0.0004 - 2 * 0.01 ** 2 for t in traces[1000:]]
    mean_sq = sum(ou_sq) / len(ou_sq)
    assert 0.012 < mean_sq < 0.030, mean_sq  # 期望 2σ_d² = 0.02
    assert max(ou_sq) < 0.30, max(ou_sq)  # 无无界漂移（随机游走 400 s 后方差 ~1 m²）


def test_covariance_linkage_exceeds_settle_threshold():
    """协方差联动：注入 10 cm 慢变时 trace ≈ 0.02 m²，超过 off 档
    SETTLE 门限 0.0025 m²、低于 medium 档分层门限 0.025 m²（方案 §3.2）；
    协方差与注入不解耦，档位越高 trace 越大是正确行为。"""
    inj = ErrorInjector(enabled=True, profile="medium", seed=3)
    traces = []
    for i in range(5000):
        out = inj.apply(_pose(mono_ms=100000 + i * 20), allow_drop=False)
        traces.append(out["covariance_trace"])
    mean_trace = sum(traces[1000:]) / len(traces[1000:])
    assert 0.015 < mean_trace < 0.028, mean_trace
    assert mean_trace > 0.0025  # 超过 off 档门限
    assert mean_trace < 0.025  # 低于 medium 档分层门限


def test_clock_offset_and_drift_shared_source():
    inj = ErrorInjector(enabled=True, profile="high", seed=5)
    first = inj.apply(_pose(mono_ms=100000), allow_drop=False)
    assert first["timestamp_utc_ms"] - 600000 == 50  # 基础偏移 50 ms
    later = inj.apply(_pose(mono_ms=100000 + 10000 * 20), allow_drop=False)
    # 200 s 后漂移 +200 ms（1 ms/s），总偏移 ≈250 ms。
    assert later["timestamp_utc_ms"] - 800000 == 250
    assert inj.clock_offset_ms == 250.0


def test_drop_is_bernoulli_and_lost_after_five_consecutive():
    """丢帧率 ≈ 档位概率；连续丢帧 ≥5 帧改为发 LOST 帧（不静默丢完）。"""
    inj = ErrorInjector(enabled=True, profile="high", seed=21)
    dropped = lost = degraded = total = 0
    prev_status = "OK"
    for i in range(20000):
        out = inj.apply(_pose(mono_ms=100000 + i * 20), allow_drop=True)
        total += 1
        if out is None:
            dropped += 1
        elif out["localization_status"] == "LOST":
            lost += 1
            assert out["covariance_trace"] == COVARIANCE_LOST_M2
        elif out["localization_status"] == "DEGRADED":
            degraded += 1
        prev_status = out["localization_status"] if out else prev_status
    rate = dropped / total
    assert 0.010 < rate < 0.032, rate  # high 档 2%
    assert lost >= 0  # 5 连丢概率极低，本轮可能为 0；LOST 路径由下式单测覆盖
    # 每次丢帧段后下一成功帧置 DEGRADED 一帧：DEGRADED 数 ≈ 丢帧段数。
    assert 0 < degraded <= dropped, (degraded, dropped)


def test_five_consecutive_drops_force_lost_frame():
    """前 5 次必丢、第 6 次起放行：第 5 次应返回 LOST 帧，
    第 6 次为紧跟的 DEGRADED 帧。"""
    inj = ErrorInjector(enabled=True, profile="high", seed=1)
    inj._rng = _DropFirstNRng(inj._rng, n_drop=5)
    outs = [inj.apply(_pose(mono_ms=100000 + i * 20), allow_drop=True)
            for i in range(7)]
    assert outs[0] is None and outs[3] is None
    assert outs[4] is not None and outs[4]["localization_status"] == "LOST"
    assert outs[5] is not None and outs[5]["localization_status"] == "DEGRADED"
    assert outs[6] is not None and outs[6]["localization_status"] == "OK"


class _DropFirstNRng:
    """包一层 Random：前 n 次 random() 返回 0（必丢），之后返回 1（放行）。"""

    def __init__(self, inner, n_drop: int = 5):
        self._inner = inner
        self._n = n_drop
        self._calls = 0

    def random(self):
        self._calls += 1
        return 0.0 if self._calls <= self._n else 1.0

    def gauss(self, mu, sigma):
        return self._inner.gauss(mu, sigma)


def test_configure_resets_state_and_switches_off():
    inj = ErrorInjector(enabled=True, profile="low", seed=9)
    for i in range(10):
        inj.apply(_pose(mono_ms=100000 + i * 20), allow_drop=False)
    inj.configure(enabled=False)
    assert inj.status()["enabled"] is False
    assert inj.apply(_pose()) == _pose()
    inj.configure(enabled=True, profile="medium")
    assert inj.status()["profile"] == "medium"
