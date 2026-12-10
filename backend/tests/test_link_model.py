from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from backend.engine.link_model import compute_link, load_link_config


def test_aligned_10m_los() -> None:
    """对准 10 m LoS：路损最小、SNR 最高、速率撞 100 Mbps 封顶、等级优。"""
    cfg = load_link_config()
    out = compute_link(10.0, 0.0, 0.0, "LoS", cfg)
    assert out["link_grade"] == "优"
    assert out["rate_mbps"] == cfg["rate_cap_mbps"]
    # 数量级核对（通信专家方案 2.2 节算例）：路损约 68 dB、SNR 约 64 dB。
    assert 67.0 < out["path_loss_db"] < 69.0
    assert 63.0 < out["snr_db"] < 65.0
    return out


def test_blocked_30m_nlos() -> None:
    """遮挡 30 m NLoS：比 10 m LoS 路损更高、SNR 更低（单调变化）。"""
    cfg = load_link_config()
    base = compute_link(10.0, 0.0, 0.0, "LoS", cfg)
    out = compute_link(30.0, 0.0, 0.0, "NLoS", cfg)
    assert out["path_loss_db"] > base["path_loss_db"]
    assert out["snr_db"] < base["snr_db"]
    # NLoS 附加损耗正好是配置的首堵值（15 dB）：同距离 LoS 与 NLoS 只差这一笔。
    los_same_dist = compute_link(30.0, 0.0, 0.0, "LoS", cfg)
    assert abs((out["path_loss_db"] - los_same_dist["path_loss_db"])
               - cfg["nlos_first_wall_db"]) < 0.01
    assert out["rate_mbps"] <= cfg["rate_cap_mbps"]
    return out


def test_two_walls_extra_23db() -> None:
    """数墙（第二阶段 P2-1）：穿 2 堵，NLoS 附加正好 23 dB（首堵 15 + 每增 8）。"""
    cfg = load_link_config()
    los = compute_link(30.0, 0.0, 0.0, "LoS", cfg)
    two = compute_link(30.0, 0.0, 0.0, "NLoS", cfg, wall_count=2)
    one = compute_link(30.0, 0.0, 0.0, "NLoS", cfg, wall_count=1)
    assert abs((two["path_loss_db"] - los["path_loss_db"]) - 23.0) < 0.01
    # 1 堵与 2 堵同距离只差 8.0 dB，SNR 差同值反向。
    assert abs((two["path_loss_db"] - one["path_loss_db"]) - 8.0) < 0.01
    assert abs((one["snr_db"] - two["snr_db"]) - 8.0) < 0.01
    return two


def test_four_walls_capped_30db() -> None:
    """数墙（第二阶段 P2-1）：穿 4 堵，NLoS 附加封顶 30 dB（15+8*3=39 → 30）。"""
    cfg = load_link_config()
    los = compute_link(30.0, 0.0, 0.0, "LoS", cfg)
    four = compute_link(30.0, 0.0, 0.0, "NLoS", cfg, wall_count=4)
    three = compute_link(30.0, 0.0, 0.0, "NLoS", cfg, wall_count=3)
    assert abs((four["path_loss_db"] - los["path_loss_db"]) - 30.0) < 0.01
    assert abs((three["path_loss_db"] - los["path_loss_db"]) - 30.0) < 0.01
    assert four["path_loss_db"] == three["path_loss_db"]
    return four


def test_grade_by_snr_good_mid_poor() -> None:
    """等级改由 SNR 定（2026-12-10 速率恒 100 Mbps 推荐第一步）：
    优 SNR>=60 dB、中 40-60 dB、差 <40 dB；三档速率仍全撞 100 Mbps 封顶。"""
    cfg = load_link_config()
    good = compute_link(10.0, 0.0, 0.0, "LoS", cfg)      # SNR 约 64 dB
    mid = compute_link(30.0, 0.0, 0.0, "LoS", cfg)       # SNR 约 55 dB
    poor = compute_link(30.0, 0.0, 0.0, "NLoS", cfg)     # SNR 约 40 dB（39.74）
    assert good["link_grade"] == "优", good
    assert mid["link_grade"] == "中", mid
    assert poor["link_grade"] == "差", poor
    # 三档速率仍恒为封顶值：等级动，速率不动，正是本次要改的现象。
    assert good["rate_mbps"] == mid["rate_mbps"] == poor["rate_mbps"] == cfg["rate_cap_mbps"]
    # 香农未封顶值是动的，可作对照。
    assert good["shannon_uncapped_mbps"] > mid["shannon_uncapped_mbps"] > poor["shannon_uncapped_mbps"]
    return good


def test_demo_points_grade_good_mid_good() -> None:
    """演示三点位（通信专家分析 1.3 节实测）：开阔 76.46 dB 优、
    NLoS 56.29 dB 中、升杆后 71.29 dB 优——等级绿→黄→绿。"""
    cfg = load_link_config()
    # 用距离/视距复现三点位的 SNR：LoS 约 71-74 dB、NLoS 约 56 dB。
    open_los = compute_link(3.2, 0.0, 0.0, "LoS", cfg)   # SNR 约 74 dB
    nlos = compute_link(4.46, 0.0, 0.0, "NLoS", cfg, wall_count=1)  # SNR 约 56 dB
    after_mast = compute_link(4.46, 0.0, 0.0, "LoS", cfg)  # SNR 约 71 dB
    assert open_los["link_grade"] == "优", open_los
    assert nlos["link_grade"] == "中", nlos
    assert after_mast["link_grade"] == "优", after_mast
    return nlos


def test_grade_boundary_60_and_40() -> None:
    """边界值（2026-12-10 评审后整改）：SNR 恰好 60.0 dB 判优、恰好 40.0 dB 判中。

    距离由公式反解（非凑数）：16.3628 m LoS 时未舍入 SNR 为 60.004 dB，
    显示 60.0 dB、等级优；29.0976 m NLoS（1 堵）时未舍入 SNR 为 40.004 dB，
    显示 40.0 dB、等级中。钉住“>=”边界本身，不只是档内取值。
    """
    cfg = load_link_config()
    at_60 = compute_link(16.3628, 0.0, 0.0, "LoS", cfg)
    at_40 = compute_link(29.0976, 0.0, 0.0, "NLoS", cfg)
    assert at_60["snr_db"] == 60.0, at_60
    assert at_60["link_grade"] == "优", at_60
    assert at_40["snr_db"] == 40.0, at_40
    assert at_40["link_grade"] == "中", at_40
    return at_60


def test_misaligned_10deg() -> None:
    """对准误差 10°：比同条件对准时路损更高、SNR 更低（单调变化）。"""
    cfg = load_link_config()
    aligned = compute_link(30.0, 0.0, 0.0, "NLoS", cfg)
    out = compute_link(30.0, 10.0, 0.0, "NLoS", cfg)
    assert out["path_loss_db"] > aligned["path_loss_db"]
    assert out["snr_db"] < aligned["snr_db"]
    # 单侧 10° 对准损耗 = 12*(10/20)^2 = 3 dB（通信专家方案 2.2 节公式）。
    assert abs((out["path_loss_db"] - aligned["path_loss_db"]) - 3.0) < 0.01
    assert out["link_grade"] in ("优", "中", "差")
    return out


def test_table_row4_single10deg_nlos() -> None:
    """算例表第 4 行（2026-12-10 核查更正）：30 m、单侧 10°、NLoS。

    逐项算：自由空间路损 77.25 dB + 单侧 10° 对准损耗 3.00 dB
    + NLoS 首堵 15 dB = 路损 95.25 dB；SNR = 20+8+8-95.25+96 = 36.74 dB。
    原表写的约 101 dB / 约 31 dB 是数算错（相当于对准损耗约 8.75 dB，
    单侧要 17.3°、双侧各要 12.25° 才对得上），已在《通信专家-方案.md》
    2.2 节更正为约 95 dB / 约 37 dB。本用例把更正后的数钉住。
    """
    cfg = load_link_config()
    out = compute_link(30.0, 10.0, 0.0, "NLoS", cfg)
    assert out["path_loss_db"] == 95.25, out
    assert out["snr_db"] == 36.74, out
    assert out["rate_mbps"] == cfg["rate_cap_mbps"], out
    assert out["link_grade"] == "差", out
    return out


if __name__ == "__main__":
    tests = [test_aligned_10m_los, test_blocked_30m_nlos, test_misaligned_10deg,
             test_two_walls_extra_23db, test_four_walls_capped_30db,
             test_grade_by_snr_good_mid_poor, test_demo_points_grade_good_mid_good,
             test_grade_boundary_60_and_40, test_table_row4_single10deg_nlos]
    for fn in tests:
        result = fn()
        print(f"[PASS] {fn.__name__} -> 路损 {result['path_loss_db']} dB, "
              f"SNR {result['snr_db']} dB, 速率 {result['rate_mbps']} Mbps "
              f"(理论上限), 香农未封顶 {result['shannon_uncapped_mbps']} Mbps, "
              f"等级 {result['link_grade']}")
    print(f"All {len(tests)} link model test cases passed.")
