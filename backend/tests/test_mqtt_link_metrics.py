"""MQTT 链路 4 指标测试（第二阶段 P2-4）：仅 ugv_01、有 pair_alignment 时 1 s 上报。

不依赖真实 broker：用假 publish 函数抓包，验证 _publish_measurements 的行为。
上位平台侧的联调验证等同门，这里只验实现。
"""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from backend.adapter.platform_v2_mqtt import (
    LINK_GRADE_CODES,
    PlatformV2Config,
    PlatformV2ProtocolHandler,
)
from backend.engine.simulator import SimulationEngine


def _make_handler(engine, terminal_id, published):
    def publish(topic, payload):
        published.append((topic, payload))

    handler = PlatformV2ProtocolHandler(
        engine, PlatformV2Config(enabled=True), publish, terminal_id=terminal_id)
    handler.on_connected(now_mono=0.0)
    published.clear()  # 去掉 register + heartbeat，只看 measurement
    return handler


def _measurements(published, metric=None):
    out = [p for _, p in published if p.get("kind") == "measurement"]
    return [p for p in out if metric is None or p["metric"] == metric]


def test_link_metrics_only_ugv01_with_alignment() -> None:
    """ugv_01 有对准快照时发 4 个链路指标；ugv_02 不发；值与快照一致。"""
    engine = SimulationEngine()
    engine.switch_scene("corridor_lab")
    engine.set_alignment_mode("ugv_pair_auto")
    for _ in range(40):  # 2 s：云台对齐
        engine.step(0.05)
    assert engine.pair_alignment is not None
    assert engine.pair_alignment["is_aligned"]

    published = []
    handler = _make_handler(engine, "ugv_01", published)
    handler.tick(now_mono=1.0, now_utc=1000.0)
    link = {p["metric"]: p for p in _measurements(published)}
    for metric in ("path_loss_db", "snr_db", "rate_mbps", "link_grade_code"):
        assert metric in link, sorted(link)
    pair = engine.pair_alignment
    assert link["path_loss_db"]["value"] == round(pair["path_loss_db"], 2)
    assert link["snr_db"]["value"] == round(pair["snr_db"], 2)
    assert link["rate_mbps"]["value"] == round(pair["rate_mbps"], 2)
    assert link["link_grade_code"]["value"] == float(LINK_GRADE_CODES[pair["link_grade"]])
    assert link["link_grade_code"]["value"] == 2.0  # 短距离等级恒为优
    assert link["path_loss_db"]["unit"] == "dB"
    assert link["rate_mbps"]["unit"] == "Mbps"
    assert link["link_grade_code"]["unit"] == "code"
    assert all(p["node_id"] == "ugv-01" for p in link.values())
    assert all(p["sequence"] == 0 for p in link.values())

    # ugv_02 同一时刻不发链路指标（只发自己的常规指标）。
    published2 = []
    handler2 = _make_handler(engine, "ugv_02", published2)
    handler2.tick(now_mono=1.0, now_utc=1000.0)
    assert _measurements(published2, "path_loss_db") == []
    assert _measurements(published2, "link_grade_code") == []


def test_link_metrics_stop_when_alignment_off() -> None:
    """对准关闭后停止上报，不发陈旧值；1 s 间隔内不重复发。"""
    engine = SimulationEngine()
    engine.switch_scene("corridor_lab")
    engine.set_alignment_mode("ugv_pair_auto")
    for _ in range(40):
        engine.step(0.05)
    published = []
    handler = _make_handler(engine, "ugv_01", published)
    handler.tick(now_mono=1.0, now_utc=1000.0)
    assert len(_measurements(published, "path_loss_db")) == 1
    handler.tick(now_mono=1.5, now_utc=1000.5)  # 未到 1 s，不发
    assert len(_measurements(published, "path_loss_db")) == 1
    handler.tick(now_mono=2.0, now_utc=1001.0)  # 到 1 s，再发一次
    assert len(_measurements(published, "path_loss_db")) == 2

    engine.set_alignment_mode("off")
    assert engine.pair_alignment is None
    handler.tick(now_mono=3.0, now_utc=1002.0)
    assert len(_measurements(published, "path_loss_db")) == 2  # 不发陈旧值


def test_link_metrics_absent_without_alignment() -> None:
    """从未开对准时，ugv_01 也不发链路指标。"""
    engine = SimulationEngine()
    engine.switch_scene("corridor_lab")
    assert engine.pair_alignment is None
    published = []
    handler = _make_handler(engine, "ugv_01", published)
    handler.tick(now_mono=1.0, now_utc=1000.0)
    assert _measurements(published, "path_loss_db") == []
    assert _measurements(published, "snr_db") == []
    assert _measurements(published, "rate_mbps") == []
    assert _measurements(published, "link_grade_code") == []
    assert _measurements(published)  # 常规指标照常发


if __name__ == "__main__":
    tests = [
        test_link_metrics_only_ugv01_with_alignment,
        test_link_metrics_stop_when_alignment_off,
        test_link_metrics_absent_without_alignment,
    ]
    for fn in tests:
        fn()
        print(f"[PASS] {fn.__name__}")
    print(f"All {len(tests)} MQTT link metric test cases passed.")
