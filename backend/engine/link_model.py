"""3D 几何链路级模型：路损 / SNR / 可达速率（理论上限）/ 链路等级。

纯函数、无状态、可单测。输入是 ``antenna_alignment.pair_metrics`` 已有的
距离 / 对准角误差 / LoS 状态，输出并进 ``pair_alignment`` 快照。

公式（通信专家方案 2.2 节，dB 域相加）：

    自由空间路损 PL_fs(d) = 32.44 + 20*log10(f_MHz) + 20*log10(d_km)
    对准损耗 L_align = 12*(θ_err/θ_3dB)^2 ，双侧相加，单侧上限 20 dB
    NLoS 附加（第二阶段，数墙）：首堵 15 dB，每多一堵 +8 dB，附加总值上限 30 dB
    （1 堵 15、2 堵 23、3 堵及以上 30）；wall_count 缺省时按一阶段二值兼容（NLoS 计 15 dB）
    总路损 PL = PL_fs + L_align_1 + L_align_2 + NLoS 附加
    噪声底 N = -174 + 10*log10(B_Hz) + NF  (dBm)
    SNR = Pt + Gt + Gr - PL - N  (dB)
    可达速率 R = min(100 Mbps, B * log2(1 + 10^(SNR/10)))
    香农未封顶值 R_uncapped = B * log2(1 + 10^(SNR/10))，只作对照，不进等级判定
    链路等级改由 SNR 定（2026-12-10，速率恒 100 Mbps 分析推荐第一步）：
    SNR >= 60 dB 为“优”，40-60 dB 为“中”，<40 dB 为“差”
    （旧判定“R >= 50 Mbps 为优”已作废：演示区间 SNR 40-76 dB 时香农速率
    全撞 100 Mbps 封顶，速率/等级恒为“优”，没有信息量；见
    方案/速率恒100Mbps-通信专家分析.md。速率阈值 grade_rate_* 保留在
    link_config.json 作兼容，等级判定不再用它们。）

全部参数集中在 ``backend/link_config.json``，均为假设值，不是实测数据。
边界：只做 3D 几何链路级，不做物理层基带，不模拟 USRP 实时基带波形与编解码。

注意：在 5.8 GHz / 20 MHz、场景最长 60 m 下，香农速率很容易撞到 100 Mbps
封顶——演示时必须同时看 SNR 和路损，不能只看速率。
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any, Dict, Optional

_CONFIG_PATH = Path(__file__).resolve().parent.parent / "link_config.json"
_CONFIG_CACHE: Optional[Dict[str, Any]] = None


def load_link_config(path: Optional[Path] = None) -> Dict[str, Any]:
    """读取链路参数（假设值）。结果缓存，改参数文件后需重启后端。"""
    global _CONFIG_CACHE
    if path is None and _CONFIG_CACHE is not None:
        return _CONFIG_CACHE
    target = Path(path) if path is not None else _CONFIG_PATH
    with target.open(encoding="utf-8") as handle:
        config = json.load(handle)
    if path is None:
        _CONFIG_CACHE = config
    return config


def _align_loss_db(angle_error_deg: Optional[float], beamwidth_deg: float, cap_db: float) -> float:
    # 对准角误差缺失（两板面中心重合的退化情形）按最差计，封顶处理。
    error = 90.0 if angle_error_deg is None else abs(angle_error_deg)
    return min(cap_db, 12.0 * (error / beamwidth_deg) ** 2)


def nlos_extra_loss_db(wall_count, config) -> float:
    """NLoS 附加损耗（假设值）：首堵 15 dB，每多一堵 +8 dB，附加总值上限 30 dB。"""
    if wall_count is None or wall_count <= 0:
        return 0.0
    first = config.get("nlos_first_wall_db", config["nlos_extra_loss_db"])
    per_extra = config.get("nlos_per_extra_wall_db", 0.0)
    cap = config.get("nlos_max_extra_db", first)
    return min(first + per_extra * (wall_count - 1), cap)


def compute_link(
    distance_m: float,
    angle_error_a_deg: Optional[float],
    angle_error_b_deg: Optional[float],
    los_status: str,
    config: Optional[Dict[str, Any]] = None,
    wall_count: Optional[int] = None,
) -> Dict[str, Any]:
    """算一条双车链路的路损 / SNR / 可达速率（理论上限）/ 香农未封顶值 / 等级。

    ``distance_m`` 为两板面中心三维距离；``angle_error_*_deg`` 为双侧对准角
    误差；``los_status`` 为 ``"LoS"`` 或 ``"NLoS"``；``wall_count`` 为穿墙数
    （缺省时按 ``los_status`` 二值兼容：NLoS 计首堵 15 dB，不破坏旧调用）。
    """
    cfg = config if config is not None else load_link_config()
    freq_mhz = cfg["frequency_ghz"] * 1000.0
    bandwidth_hz = cfg["bandwidth_mhz"] * 1e6
    distance_km = max(float(distance_m), 0.1) / 1000.0

    path_loss_fs = 32.44 + 20.0 * math.log10(freq_mhz) + 20.0 * math.log10(distance_km)
    align_loss = _align_loss_db(angle_error_a_deg, cfg["beamwidth_3db_deg"], cfg["align_loss_cap_db"])
    align_loss += _align_loss_db(angle_error_b_deg, cfg["beamwidth_3db_deg"], cfg["align_loss_cap_db"])
    if los_status == "NLoS":
        walls = 1 if wall_count is None else max(1, wall_count)
        nlos_loss = nlos_extra_loss_db(walls, cfg)
    else:
        nlos_loss = 0.0
    path_loss_db = path_loss_fs + align_loss + nlos_loss

    noise_dbm = -174.0 + 10.0 * math.log10(bandwidth_hz) + cfg["noise_figure_db"]
    snr_db = cfg["tx_power_dbm"] + cfg["tx_gain_dbi"] + cfg["rx_gain_dbi"] - path_loss_db - noise_dbm

    shannon_mbps = bandwidth_hz * math.log2(1.0 + 10.0 ** (snr_db / 10.0)) / 1e6
    rate_mbps = min(cfg["rate_cap_mbps"], max(0.0, shannon_mbps))

    # 等级改由 SNR 定，不由速率定（阈值见 link_config.json，假设值）。
    grade_good = cfg.get("grade_snr_good_db", 60)
    grade_fair = cfg.get("grade_snr_fair_db", 40)
    if snr_db >= grade_good:
        link_grade = "优"
    elif snr_db >= grade_fair:
        link_grade = "中"
    else:
        link_grade = "差"

    return {
        "path_loss_db": round(path_loss_db, 2),
        "snr_db": round(snr_db, 2),
        "rate_mbps": round(rate_mbps, 2),
        # 香农未封顶值：只作对照（CSV / 卡片脚注），不是可达速率。
        "shannon_uncapped_mbps": round(max(0.0, shannon_mbps), 2),
        "link_grade": link_grade,
    }


def link_metrics_for_pair(pair_metrics: Dict[str, Any],
                          config: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    """把 ``pair_metrics`` 的输出换算成链路 4 字段，供快照并入。"""
    return compute_link(
        pair_metrics["distance_3d_m"],
        pair_metrics["ugv_01_angle_error_deg"],
        pair_metrics["ugv_02_angle_error_deg"],
        pair_metrics["los_status"],
        config,
        wall_count=pair_metrics.get("blocked_walls"),
    )
