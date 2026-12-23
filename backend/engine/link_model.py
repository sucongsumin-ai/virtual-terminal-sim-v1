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

import hashlib
import json
import math
from pathlib import Path
from typing import Any, Dict, Optional

_CONFIG_PATH = Path(__file__).resolve().parent.parent / "link_config.json"
_CONFIG_CACHE: Optional[Dict[str, Any]] = None
_LOADED_SHA256: Optional[str] = None
_FILE_STATE_CACHE: Dict[str, Any] = {}


def load_link_config(path: Optional[Path] = None) -> Dict[str, Any]:
    """读取链路参数（假设值）。结果缓存，改参数文件后需重启后端。

    ``backend/link_config.json`` 是唯一有效通信参数源；首次加载时记录
    实际加载指纹，供参数快照比对文件指纹、标记 params_stale（第 8 步）。
    """
    global _CONFIG_CACHE, _LOADED_SHA256
    if path is None and _CONFIG_CACHE is not None:
        return _CONFIG_CACHE
    target = Path(path) if path is not None else _CONFIG_PATH
    raw = target.read_bytes()
    config = json.loads(raw.decode("utf-8"))
    if path is None:
        _CONFIG_CACHE = config
        _LOADED_SHA256 = hashlib.sha256(raw).hexdigest()
    return config


def loaded_link_config_state() -> Optional[Dict[str, Any]]:
    """已加载参数状态；尚未加载返回 None（不强制加载、不伪造指纹）。"""
    if _CONFIG_CACHE is None or _LOADED_SHA256 is None:
        return None
    return {"config": dict(_CONFIG_CACHE), "loaded_sha256": _LOADED_SHA256}


def current_file_sha256(path: Optional[Path] = None) -> Optional[str]:
    """当前 link_config.json 文件指纹（按 mtime/size 缓存，遥测逐帧可查）。"""
    target = Path(path) if path is not None else _CONFIG_PATH
    try:
        stat = target.stat()
    except OSError:
        return None
    key = str(target)
    cached = _FILE_STATE_CACHE.get(key)
    stamp = (stat.st_mtime_ns, stat.st_size)
    if cached and cached[0] == stamp:
        return cached[1]
    try:
        digest = hashlib.sha256(target.read_bytes()).hexdigest()
    except OSError:
        return None
    _FILE_STATE_CACHE[key] = (stamp, digest)
    return digest


def effective_link_config():
    from backend.engine.device_profiles import active, radio_config
    return radio_config(load_link_config(), active())


def pattern_loss(error, width, cap, pattern):
    if not pattern or error is None:
        return _align_loss_db(error, width, cap)
    x = min(18., abs(error) / 10)
    i = min(int(x), 17)
    return pattern[i] + (pattern[i + 1] - pattern[i]) * (x - i)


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


def snr_grade(snr_db, good, fair):
    if snr_db >= good:
        return "优"
    if snr_db >= fair:
        return "中"
    return "差"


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
    cfg = config if config is not None else effective_link_config()
    freq_mhz = cfg["frequency_ghz"] * 1000.0
    bandwidth_hz = cfg["bandwidth_mhz"] * 1e6
    distance_km = max(float(distance_m), 0.1) / 1000.0

    path_loss_fs = 32.44 + 20.0 * math.log10(freq_mhz) + 20.0 * math.log10(distance_km)
    align_loss_a = pattern_loss(angle_error_a_deg, cfg["beamwidth_3db_deg"], cfg["align_loss_cap_db"], cfg.get("tx_pattern"))
    align_loss_b = pattern_loss(angle_error_b_deg, cfg.get("rx_beamwidth_deg", cfg["beamwidth_3db_deg"]), cfg["align_loss_cap_db"], cfg.get("rx_pattern"))
    align_loss = align_loss_a + align_loss_b
    if los_status == "NLoS":
        walls = 1 if wall_count is None else max(1, wall_count)
        nlos_loss = nlos_extra_loss_db(walls, cfg)
    else:
        nlos_loss = 0.0
    path_loss_db = path_loss_fs + align_loss + nlos_loss

    noise_dbm = -174.0 + 10.0 * math.log10(bandwidth_hz) + cfg["noise_figure_db"]
    rx_power_dbm = cfg["tx_power_dbm"] + cfg["tx_gain_dbi"] + cfg["rx_gain_dbi"] - path_loss_db
    snr_db = rx_power_dbm - noise_dbm

    shannon_mbps = bandwidth_hz * math.log2(1.0 + 10.0 ** (snr_db / 10.0)) / 1e6
    rate_mbps = min(cfg["rate_cap_mbps"], max(0.0, shannon_mbps))

    # 等级改由 SNR 定，不由速率定（阈值见 link_config.json，假设值）。
    grade_good = cfg.get("grade_snr_good_db", 60)
    grade_fair = cfg.get("grade_snr_fair_db", 40)
    link_grade = snr_grade(snr_db, grade_good, grade_fair)

    # 旧五字段数值与舍入不变；以下分解量由本计算过程直接输出（第 8 步），
    # 前端只展示、不重复实现公式。总路损含遮挡附加：
    # path_loss_db = path_loss_fs_db + align_loss_a_db + align_loss_b_db + nlos_loss_db。
    return {
        "path_loss_db": round(path_loss_db, 2),
        "snr_db": round(snr_db, 2),
        "rate_mbps": round(rate_mbps, 2),
        # 香农未封顶值：只作对照（CSV / 卡片脚注），不是可达速率。
        "shannon_uncapped_mbps": round(max(0.0, shannon_mbps), 2),
        "link_grade": link_grade,
        "path_loss_fs_db": round(path_loss_fs, 2),
        "align_loss_a_db": round(align_loss_a, 2),
        "align_loss_b_db": round(align_loss_b, 2),
        "align_loss_total_db": round(align_loss, 2),
        "nlos_loss_db": round(nlos_loss, 2),
        "tx_power_dbm": cfg["tx_power_dbm"],
        "tx_gain_dbi": cfg["tx_gain_dbi"],
        "rx_gain_dbi": cfg["rx_gain_dbi"],
        "rx_power_dbm": round(rx_power_dbm, 2),
        "noise_dbm": round(noise_dbm, 2),
        "noise_figure_db": cfg["noise_figure_db"],
        "frequency_ghz": cfg["frequency_ghz"],
        "bandwidth_mhz": cfg["bandwidth_mhz"],
        # 理论容量 = 香农未封顶值；rate_mbps 是其封顶后数值（仅模型封顶）。
        "theoretical_capacity_mbps": round(max(0.0, shannon_mbps), 2),
        "rate_cap_mbps": cfg["rate_cap_mbps"],
        "rate_capped": bool(shannon_mbps > cfg["rate_cap_mbps"]),
        # 通信质量等级（展示分级）阈值与到“优”下限裕量；与自动恢复
        # 演示质量门限（目标/触发/恢复）是两套东西，字段分离。
        "grade_snr_good_db": grade_good,
        "grade_snr_fair_db": grade_fair,
        "link_margin_grade_db": round(snr_db - grade_good, 2),
        "parameter_source_label": cfg.get("source", "模型假设·未核实"),
    }


def link_metrics_for_pair(pair_metrics: Dict[str, Any],
                          config: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    """把 ``pair_metrics`` 的输出换算成链路字段（含预算分解），供快照并入。"""
    return compute_link(
        pair_metrics["distance_3d_m"],
        pair_metrics["ugv_01_angle_error_deg"],
        pair_metrics["ugv_02_angle_error_deg"],
        pair_metrics["los_status"],
        config,
        wall_count=pair_metrics.get("blocked_walls"),
    )
