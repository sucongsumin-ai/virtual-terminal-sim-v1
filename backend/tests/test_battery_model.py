"""电量双档模型测试（方案 §2.4）。

demo 档必须与旧 terminal._update_battery 的加速值完全一致；
realistic 档按真实功率模型；双时钟分开记。
"""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from backend.engine.battery_model import (
    BatteryModel, charge_budget_minutes, charge_minutes, estimate_points, voltage_v,
)
from backend.engine.simulator import SimulationEngine


def test_demo_rates_match_legacy_values():
    # UGV 移动 1.2 %/min、静置 0.5 %/min、充电 +3.0 %/min（旧值）。
    m = BatteryModel(100.0, "demo")
    m.step(60.0, "moving")
    assert m.soc_pct == 98.8
    m = BatteryModel(100.0, "demo")
    m.step(60.0, "idle")
    assert m.soc_pct == 99.5
    m = BatteryModel(20.0, "demo")
    m.step(60.0, "charging")
    assert m.soc_pct == 23.0
    # 机器狗分档：平地 1.8、楼梯 2.5、静置 0.6。
    m = BatteryModel(100.0, "demo")
    m.step(60.0, "moving", is_dog=True)
    assert m.soc_pct == 98.2
    m = BatteryModel(100.0, "demo")
    m.step(60.0, "moving", is_dog=True, dog_on_stairs=True)
    assert m.soc_pct == 97.5


def test_realistic_power_model():
    # 行驶 250 W：1 h 耗 250/1152 = 21.7%。
    m = BatteryModel(90.0, "realistic")
    m.step(3600.0, "moving")
    assert abs(m.soc_pct - 68.3) < 0.05
    # 充电 770 W：1.5 h 充满。
    m = BatteryModel(0.0, "realistic")
    m.step(5400.0, "charging")
    assert m.soc_pct == 100.0
    # 静置采集 60 W：1 h 耗 5.2%。
    m = BatteryModel(100.0, "realistic")
    m.step(3600.0, "idle")
    assert abs(m.soc_pct - 94.79) < 0.05


def test_charge_budget_20_to_90():
    assert charge_minutes(20.0, 90.0) == pytest.approx(63.0)  # 线性 63 min
    lo, hi = charge_budget_minutes(20.0, 90.0)
    assert (lo, hi) == pytest.approx((73.0, 78.0))  # +恒压段 10–15 min，预算 70–80 min


def test_voltage_placeholder_formula():
    assert voltage_v(0.0) == 45.5
    assert voltage_v(50.0) == 47.25
    assert voltage_v(100.0) == 49.0


def test_estimate_points_order_of_magnitude():
    est = estimate_points(250)
    assert est["feasible"] is True
    est500 = estimate_points(500)
    assert est500["feasible"] is True
    # 方案 §2.4 例数（15 s 行驶 + 14 s 升杆 + 10 s 采集）：1.6–2.5 Wh/点 → 320–500 点。
    scheme = estimate_points(400, point_spacing_m=12.0, speed_mps=0.8, dwell_s=10.0)
    assert 1.0 < scheme["energy_per_point_wh"] < 2.5
    assert 250 <= scheme["max_points"] <= 800


def test_dual_clock_sim_vs_wall():
    engine = SimulationEngine()
    assert engine.battery_profile == "demo"
    engine.set_speed(5.0)
    engine.step(0.05)  # 墙钟 0.05 s，仿真 0.25 s
    assert abs(engine.sim_time_s - 0.25) < 1e-9
    assert abs(engine.wall_time_s - 0.05) < 1e-9


def test_battery_profile_switch_keeps_soc():
    engine = SimulationEngine()
    term = engine.terminals["ugv_01"]
    soc_before = term.battery_pct
    engine.set_battery_profile("realistic")
    assert term.battery_profile == "realistic"
    assert term.battery_pct == soc_before
    assert term.to_telemetry().extra["battery_profile"] == "realistic"
    engine.set_battery_profile("demo")
    assert term.battery_profile == "demo"
