"""RadioDriver：USRP B210 射频驱动抽象（方案 §3.3）。

接口：open / start_capture / stop_capture / snapshot_link / close。
- MockRadioDriver（VTS 替身）：不产生假 IQ。调现有 link_model.compute_link
  生成占位链路值；SigMF 数据段写全零或合成正弦占位，并强制打标
  synthetic:true, source:simulated_link_model。
- UhdRadioDriver（实车）：只留接口占位，阶段 1 不阻塞。
时钟：预留 clock_source（internal|gpsdo|external_10mhz_1pps）与 clock_locked，
阶段 1 默认 internal + 主机 NTP/单调时钟双时间戳。
"""

from __future__ import annotations

import math
import struct
from abc import ABC, abstractmethod
from typing import Any, Dict, Optional

try:
    from backend.engine.link_model import compute_link as _backend_compute_link
except Exception:  # 采集程序独立部署时（无 backend 包）用本地同式占位实现
    _backend_compute_link = None


def _local_compute_link(distance_m: float, err_a_deg: Optional[float],
                        err_b_deg: Optional[float], los_status: str,
                        wall_count: Optional[int] = None) -> Dict[str, Any]:
    """与 backend/engine/link_model.compute_link 同式的本地占位实现
    （5.8 GHz/20 MHz，参数见 backend/link_config.json，均为假设值）。"""
    freq_mhz, bw_hz = 5800.0, 20e6
    dist_km = max(float(distance_m), 0.1) / 1000.0
    pl_fs = 32.44 + 20 * math.log10(freq_mhz) + 20 * math.log10(dist_km)

    def align_loss(err):
        e = 90.0 if err is None else abs(err)
        return min(20.0, 12.0 * (e / 30.0) ** 2)

    nlos = 0.0
    if los_status == "NLoS":
        walls = 1 if wall_count is None else max(1, wall_count)
        nlos = min(15.0 + 8.0 * (walls - 1), 30.0)
    pl = pl_fs + align_loss(err_a_deg) + align_loss(err_b_deg) + nlos
    noise_dbm = -174.0 + 10 * math.log10(bw_hz) + 5.0
    snr = 20.0 + 10.0 + 10.0 - pl - noise_dbm
    shannon = bw_hz * math.log2(1.0 + 10 ** (snr / 10.0)) / 1e6
    rate = min(100.0, max(0.0, shannon))
    grade = "优" if snr >= 60 else ("中" if snr >= 40 else "差")
    return {"path_loss_db": round(pl, 2), "snr_db": round(snr, 2),
            "rate_mbps": round(rate, 2), "shannon_uncapped_mbps": round(max(0.0, shannon), 2),
            "link_grade": grade}


def compute_link_values(distance_m: float, err_a_deg: Optional[float],
                        err_b_deg: Optional[float], los_status: str,
                        wall_count: Optional[int] = None) -> Dict[str, Any]:
    if _backend_compute_link is not None:
        return _backend_compute_link(distance_m, err_a_deg, err_b_deg, los_status,
                                     wall_count=wall_count)
    return _local_compute_link(distance_m, err_a_deg, err_b_deg, los_status, wall_count)


def bearing_and_elevation(from_pose: Dict[str, Any], from_mast_m: float,
                          to_pose: Dict[str, Any], to_mast_m: float) -> tuple[float, float, float]:
    """从 from 天线指向 to 天线：距离（3D，杆高=天线高，占位）、方位角、俯仰角。"""
    dx = to_pose["x"] - from_pose["x"]
    dy = to_pose["y"] - from_pose["y"]
    dz = max(0.89, to_mast_m) - max(0.89, from_mast_m)
    dist = math.sqrt(dx * dx + dy * dy + dz * dz)
    bearing = math.degrees(math.atan2(dy, dx))
    horiz = math.hypot(dx, dy)
    elev = math.degrees(math.atan2(dz, horiz)) if horiz > 1e-9 else 0.0
    return dist, bearing, elev


def angle_error_deg(actual_deg: float, target_deg: float) -> float:
    return (actual_deg - target_deg + 180.0) % 360.0 - 180.0


class RadioDriver(ABC):
    def __init__(self, clock_source: str = "internal", clock_locked: bool = False) -> None:
        if clock_source not in ("internal", "gpsdo", "external_10mhz_1pps"):
            raise ValueError(f"未知 clock_source: {clock_source!r}")
        self.clock_source = clock_source
        self.clock_locked = clock_locked
        self.rf_params: Dict[str, Any] = {}
        self._capturing: Optional[str] = None

    @abstractmethod
    def open(self, rf_params: Dict[str, Any]) -> None:
        ...

    @abstractmethod
    def start_capture(self, point_id: str) -> None:
        ...

    @abstractmethod
    def stop_capture(self) -> Dict[str, Any]:
        """返回 {'meta': SigMF global, 'data': bytes}。"""
        ...

    @abstractmethod
    def snapshot_link(self, **kwargs) -> Dict[str, Any]:
        ...

    @abstractmethod
    def close(self) -> None:
        ...


class MockRadioDriver(RadioDriver):
    """VTS 替身驱动：链路值来自仿真链路模型，IQ 为占位数据，强制打标 synthetic。"""

    MOCK_SAMPLES = 1024  # 占位数据段长度（int16 采样数），非真实采集率数据

    def open(self, rf_params: Dict[str, Any]) -> None:
        self.rf_params = dict(rf_params)

    def start_capture(self, point_id: str) -> None:
        self._capturing = point_id

    def stop_capture(self) -> Dict[str, Any]:
        if self._capturing is None:
            raise RuntimeError("未开始采集就调用 stop_capture")
        point_id = self._capturing
        self._capturing = None
        meta = {
            "global": {
                "core:datatype": "ci16_le",
                "core:sample_rate": self.rf_params.get("sample_rate_hz", 20000000),
                "core:hw": "MockRadioDriver (VTS standin)",
                "core:freq": self.rf_params.get("freq_hz", 5800000000),
                "core:version": "1.0.0",
            },
            "captures": [{"core:sample_start": 0,
                          "core:frequency": self.rf_params.get("freq_hz", 5800000000)}],
            "annotations": [{"core:sample_start": 0, "core:sample_count": self.MOCK_SAMPLES,
                            "synthetic": True, "source": "simulated_link_model",
                            "comment": "占位数据：合成正弦，非真实 IQ；真车切 UhdRadioDriver"}],
        }
        # 合成正弦占位（幅度 1000 的 int16 正弦，一对 IQ 交织）。
        data = b"".join(struct.pack("<hh", int(1000 * math.sin(2 * math.pi * i / 64)),
                                    int(1000 * math.cos(2 * math.pi * i / 64)))
                        for i in range(self.MOCK_SAMPLES))
        return {"point_id": point_id, "meta": meta, "data": data}

    def snapshot_link(self, *, pose_a: Dict[str, Any], mast_a_m: float,
                      gimbal_a: Dict[str, float],
                      pose_b: Dict[str, Any], mast_b_m: float,
                      gimbal_b: Optional[Dict[str, float]] = None,
                      los_status: str = "LoS",
                      wall_count: int = 0) -> Dict[str, Any]:
        dist, bearing, _ = bearing_and_elevation(pose_a, mast_a_m, pose_b, mast_b_m)
        # 采集替身只按方位误差计损耗，俯仰仍用于对准控制。底盘 yaw 和云台
        # 体坐标 yaw_deg 均为度；先转到世界系，再取最短角差。旧 XY 输入按朝东。
        err_a = angle_error_deg(pose_a.get("yaw", 0.0) + gimbal_a["yaw_deg"], bearing)
        # 单车固定锚点沿用对准假设；双车采样缺失由状态机处理，不降级成锚点。
        err_b = 0.0 if gimbal_b is None else angle_error_deg(
            pose_b.get("yaw", 0.0) + gimbal_b["yaw_deg"], bearing + 180.0)
        link = compute_link_values(dist, err_a, err_b, los_status, wall_count=wall_count)
        link.update({
            "distance_3d_m": round(dist, 3),
            "los_status": los_status,
            "blocked_walls": wall_count,
            "angle_error_a_deg": round(err_a, 2),
            "angle_error_b_deg": round(err_b, 2),
            "angle_error_model": "world_yaw_only",
            "alignment_b_source": "assumed_aligned" if gimbal_b is None else "peer_telemetry",
            "synthetic": True,
            "source": "simulated_link_model",
        })
        return link

    def close(self) -> None:
        self._capturing = None


class UhdRadioDriver(RadioDriver):
    """实车 B210 驱动：阶段 3 只留接口占位 + 切换复核路径，真车未到不实现。

    切换复核路径（阶段 3，见 collector/main.py 预检）：
    - 配置切换：collector/config.yaml 里 rf.driver: mock -> uhd（只改配置）。
    - 驱动加载失败时：open() 在此明确抛错，main 预检捕获后拒绝启动并
      返回非零退出码，绝不静默回落 MockRadioDriver 冒充实采。
    - 真车到货后在此实现 UHD 采样（device_args / clock_source / 采样进程
      + 有界队列，见方案 §3.1/§3.3），接口与 Mock 一致，状态机零改动。
    """

    _NOT_CONNECTED_MSG = (
        "UhdRadioDriver 未接通：真车 B210 / UHD 尚未接入（阶段 3 只留接口占位）。"
        "拒绝启动，不回落 Mock 冒充实采。真车到货后实现 UHD 采样再切 "
        "rf.driver=uhd。"
    )

    def open(self, rf_params: Dict[str, Any]) -> None:
        raise NotImplementedError(self._NOT_CONNECTED_MSG)

    def start_capture(self, point_id: str) -> None:
        raise NotImplementedError(self._NOT_CONNECTED_MSG)

    def stop_capture(self) -> Dict[str, Any]:
        raise NotImplementedError(self._NOT_CONNECTED_MSG)

    def snapshot_link(self, **kwargs) -> Dict[str, Any]:
        raise NotImplementedError(self._NOT_CONNECTED_MSG)

    def close(self) -> None:
        pass


DRIVER_NAMES = ("mock", "uhd")


def create_radio_driver(name: str, clock_source: str = "internal",
                        clock_locked: bool = False) -> RadioDriver:
    """按配置名建驱动（切换只改配置，不改调用方）。

    - "mock"：VTS 替身驱动（链路占位值 + 合成正弦，强制打标 synthetic）。
    - "uhd"：实车 B210 驱动占位；真车未到时 open() 明确抛错，调用方
      （main 预检）必须拒绝启动，绝不静默回落 mock。
    未知名直接 ValueError，不猜测。
    """
    if name == "mock":
        return MockRadioDriver(clock_source=clock_source, clock_locked=clock_locked)
    if name == "uhd":
        return UhdRadioDriver(clock_source=clock_source, clock_locked=clock_locked)
    raise ValueError(f"未知 radio 驱动 {name!r}，只允许 {list(DRIVER_NAMES)}")
