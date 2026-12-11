"""VTS 后端电量模型：复用 collector/battery_model.py 的单源实现。

backend 与 collector 共用同一份模型（纯标准库），避免两边分档漂移。
"""

from __future__ import annotations

import sys
from pathlib import Path

# 允许以 backend.* 包形式导入时找到顶层 collector 包。
_REPO_ROOT = Path(__file__).resolve().parents[2]
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))

from collector.battery_model import (  # noqa: E402
    CAPACITY_WH,
    CHARGE_FULL_HOURS,
    CHARGE_FULL_SOC,
    P_CHARGE_AVG_W,
    P_IDLE_COLLECT_W,
    P_MAST_PEAK_W,
    P_MOVING_W,
    BatteryModel,
    charge_budget_minutes,
    charge_minutes,
    estimate_points,
    voltage_v,
)

__all__ = [
    "CAPACITY_WH", "CHARGE_FULL_HOURS", "CHARGE_FULL_SOC",
    "P_CHARGE_AVG_W", "P_IDLE_COLLECT_W", "P_MAST_PEAK_W", "P_MOVING_W",
    "BatteryModel", "charge_budget_minutes", "charge_minutes",
    "estimate_points", "voltage_v",
]
