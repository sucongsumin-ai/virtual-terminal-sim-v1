"""双档电量模型：demo（演示加速）/ realistic（真实功率）。

纯标准库、无外部依赖，供 backend 与 collector 两边复用（单源）。

约定（方案 §2.4）：
- 双时钟：sim_time_s（运动/任务逻辑）与 wall_time_s（墙钟）分开记；
  speed_multiplier 只缩放 dt_sim，能量积分一律用 dt_sim × 真实功率。
- realistic 档：容量 1152 Wh（48 V × 24 Ah）；P_load 分档均为占位值，
  待真车实测后替换：行驶约 250 W、静置采集约 60 W（含工控机 + B210）、
  升杆峰值约 80 W、充电平均约 770 W；电压 V(soc)=45.5+3.5×soc 为占位式。
- 充电 0–100% 按 1.5 h 计；20%→90%（70% 容量 = 806 Wh）线性约 63 min，
  另加恒压段 10–15 min，预算按 70–80 min 取。充满判据 soc ≥ 99.9%。
- demo 档（默认）：保留既有加速值（充电 +3.0 %/min、UGV 移动耗电
  1.2 %/min、静置 0.5 %/min；机器狗移动 1.8–2.5 %/min、静置 0.6 %/min），
  日常评审与既有回归测试默认用此档。
- 两档都保留，不二选一；真实档不得直接替换演示档。
"""

from __future__ import annotations

import math
from dataclasses import dataclass

CAPACITY_WH = 1152.0  # 48 V × 24 Ah（占位容量，待实测替换）
CHARGE_FULL_HOURS = 1.5  # 0–100% 充电时长（占位，待实测替换）
CHARGE_FULL_SOC = 99.9  # 充满判据 soc ≥ 99.9%

# realistic 档 P_load 分档（占位，单位 W，待实测替换）。
P_MOVING_W = 250.0
P_IDLE_COLLECT_W = 60.0
P_MAST_PEAK_W = 80.0
P_CHARGE_AVG_W = 770.0  # ≈ 1152 Wh / 1.5 h

# demo 档既有加速值（%/min），与 terminal.py 旧 _update_battery 完全一致。
DEMO_CHARGE_PCT_PER_MIN = 3.0
DEMO_UGV_MOVING_PCT_PER_MIN = 1.2
DEMO_UGV_IDLE_PCT_PER_MIN = 0.5
DEMO_DOG_MOVING_FLAT_PCT_PER_MIN = 1.8
DEMO_DOG_MOVING_STAIRS_PCT_PER_MIN = 2.5
DEMO_DOG_IDLE_PCT_PER_MIN = 0.6


def voltage_v(soc_pct: float) -> float:
    """占位电压式 V(soc)=45.5+3.5×soc（soc 为 0–1），待实测换表。"""
    soc = max(0.0, min(1.0, soc_pct / 100.0))
    return round(45.5 + 3.5 * soc, 2)


def charge_minutes(from_soc_pct: float, to_soc_pct: float) -> float:
    """realistic 档线性充电耗时（分钟，不含恒压段；20%→90% 约 63 min）。"""
    delta = max(0.0, to_soc_pct - from_soc_pct)
    return delta / 100.0 * CHARGE_FULL_HOURS * 60.0


def charge_budget_minutes(from_soc_pct: float, to_soc_pct: float) -> tuple[float, float]:
    """回充预算区间（分钟）：线性值 + 恒压段 10–15 min。20%→90% 为 73–78 min。"""
    linear = charge_minutes(from_soc_pct, to_soc_pct)
    return (linear + 10.0, linear + 15.0)


@dataclass
class BatteryModel:
    """单终端电量模型。soc_pct 为 0–100；profile 为 demo|realistic。"""

    soc_pct: float = 100.0
    profile: str = "demo"  # demo | realistic
    capacity_wh: float = CAPACITY_WH

    def __post_init__(self) -> None:
        if self.profile not in ("demo", "realistic"):
            raise ValueError(f"未知 battery_profile: {self.profile!r}，只允许 demo|realistic")
        self.soc_pct = max(0.0, min(100.0, float(self.soc_pct)))

    @property
    def voltage(self) -> float:
        return voltage_v(self.soc_pct)

    @property
    def is_full(self) -> bool:
        return self.soc_pct >= CHARGE_FULL_SOC

    def load_power_w(self, state: str, *, mast_moving: bool = False) -> float:
        """当前状态的负载功率（W，占位分档）。state: moving|idle|charging。"""
        if state == "charging":
            return -P_CHARGE_AVG_W  # 负号表示充电输入
        if state == "moving":
            return P_MOVING_W
        if mast_moving:
            return P_MAST_PEAK_W
        return P_IDLE_COLLECT_W

    def step(self, dt_sim_s: float, state: str, *, mast_moving: bool = False,
             is_dog: bool = False, dog_on_stairs: bool = False) -> float:
        """按 dt_sim（仿真秒）推进一格，返回更新后的 soc_pct。

        demo 档：沿用既有 %/min 加速值（dt_sim 已含倍速缩放），与旧
        terminal.py `_update_battery` 完全一致。
        realistic 档：soc_pct -= P_load × dt_sim / capacity_wh × 100。
        """
        if dt_sim_s <= 0:
            return self.soc_pct
        if self.profile == "demo":
            mins = dt_sim_s / 60.0
            if state == "charging":
                rate = DEMO_CHARGE_PCT_PER_MIN
                self.soc_pct = min(100.0, self.soc_pct + rate * mins)
            elif state == "moving":
                if is_dog:
                    rate = (DEMO_DOG_MOVING_STAIRS_PCT_PER_MIN if dog_on_stairs
                            else DEMO_DOG_MOVING_FLAT_PCT_PER_MIN)
                else:
                    rate = DEMO_UGV_MOVING_PCT_PER_MIN
                self.soc_pct = max(0.0, self.soc_pct - rate * mins)
            else:
                rate = DEMO_DOG_IDLE_PCT_PER_MIN if is_dog else DEMO_UGV_IDLE_PCT_PER_MIN
                self.soc_pct = max(0.0, self.soc_pct - rate * mins)
        else:
            power_w = self.load_power_w(state, mast_moving=mast_moving)
            # 充电功率为负（能量输入），其余为正（消耗）。
            # 能量 Wh = P(W) × dt(s) / 3600；soc_pct -= 能量 / 容量 × 100。
            self.soc_pct = max(0.0, min(100.0,
                                         self.soc_pct - power_w * dt_sim_s / 3600.0
                                         / self.capacity_wh * 100.0))
        return self.soc_pct


def estimate_points(points: int, *, point_spacing_m: float = 10.0,
                    speed_mps: float = 0.8, mast_from_m: float = 0.8,
                    mast_to_m: float = 2.2, mast_speed_mps: float = 0.2,
                    dwell_s: float = 3.0, usable_soc_from: float = 90.0,
                    usable_soc_to: float = 20.0,
                    capacity_wh: float = CAPACITY_WH) -> dict:
    """realistic 档单次出车可测点数快进测算（公式估算，非实测结论）。

    单点能耗 ≈ 行驶段 + 升杆段 + 采集段（方案 §2.4 公式）。
    只加速墙钟推进，不改能量积分语义：这里直接按能量积分公式解析计算。
    """
    travel_s = point_spacing_m / max(speed_mps, 1e-6)
    mast_s = abs(mast_to_m - mast_from_m) / max(mast_speed_mps, 1e-6)
    energy_per_point_wh = (P_MOVING_W * travel_s + P_MAST_PEAK_W * mast_s
                           + P_IDLE_COLLECT_W * dwell_s) / 3600.0
    usable_wh = capacity_wh * (usable_soc_from - usable_soc_to) / 100.0
    max_points = int(usable_wh // energy_per_point_wh) if energy_per_point_wh > 0 else 0
    total_energy_wh = energy_per_point_wh * points
    total_time_s = points * (travel_s + mast_s + dwell_s)
    return {
        "points": points,
        "energy_per_point_wh": round(energy_per_point_wh, 3),
        "usable_wh": round(usable_wh, 1),
        "max_points": max_points,
        "total_energy_wh": round(total_energy_wh, 1),
        "total_time_sim_s": round(total_time_s, 1),
        "total_time_sim_min": round(total_time_s / 60.0, 1),
        "feasible": total_energy_wh <= usable_wh,
        "charge_budget_20_to_90_min": [round(v, 1) for v in charge_budget_minutes(20.0, 90.0)],
        "note": "占位功率分档（行驶 250 W / 静置 60 W / 升杆峰值 80 W），待实测替换；"
                "单次出车 250–500 点量级为保守口径，低于 250 点说明假设要重标定。",
    }
