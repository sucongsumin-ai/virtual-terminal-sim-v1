"""Shared manual overrides and read-only snapshots from local instrument adapters."""

import json
import math
import os
import threading
import time
from pathlib import Path

ROOT = Path(
    os.getenv("VTS_DEVICE_DIR")
    or Path(__file__).resolve().parents[2] / "runtime" / "devices"
)
LOCK = threading.RLock()
IDENTITY = {"model": ["型号", ""], "serial": ["设备编号", ""]}
MOTION = {
    **IDENTITY,
    "maxSpeed": ["限速 m/s", None, 0.1, 15],
    "height": ["天线安装高度 m", 1.2, 0.3, 3],
    "yawRate": ["云台速度 °/s", 60, 0.1, 720],
    "lag": ["控制延迟 ms", 60, 0, 3000],
    "drift": ["间距波动 ±m", 0.2, 0, 2],
    "liftRate": ["升杆速度 m/s", 0.2, 0.01, 2],
    "maxHeight": ["升杆上限 m", 2.5, 0.8, 3],
    "length": ["机身长 m · 记录", None, 0.01, 10],
    "width": ["机身宽 m · 记录", None, 0.01, 10],
    "mass": ["质量 kg · 记录", None, 0.01, 3000],
}
DOG = {
    **MOTION,
    "tilt": ["俯仰幅度 °", 15, 1, 30],
    "gait": ["步态频率 Hz", 1.1, 0.1, 8],
    "drop": ["匍匐降低 m", 0.3, 0, 1],
    "bodyLoss": ["机身遮挡 dB", 4, 0, 50],
}
RADIO = {
    **IDENTITY,
    "freq": ["调谐频率 GHz", None, 0.001, 10],
    "bw": ["模拟带宽 MHz", None, 0.001, 100],
    "rateMsps": ["IQ 采样率 MS/s · 记录", None, 0.001, 200],
    "rfGain": ["射频增益 dB · 记录", None, -100, 150],
    "clock": ["时钟源 · 记录", ""],
    "channel": ["通道 · 记录", 0, 0, 1],
    "cable": ["馈线损耗 dB", 0, 0, 60],
}
ANT = {
    **IDENTITY,
    "gain": ["参考增益 dBi", None, -30, 50],
    "beam": ["半功率波束宽度 °", None, 0.1, 360],
    "gains": ["各状态相对增益 dB（逗号分隔）", "", -60, 60],
    "pattern": ["0、10…180° 相对损耗 dB（19 项）", "", 0, 120],
    "switchMs": ["切换均值 ms", 30, 1, 300],
    "settle": ["稳定均值 ms", 15, 1, 200],
}
SCHEMA = {
    "ugv_01": ["机器车 1", MOTION],
    "ugv_02": ["机器车 2", MOTION],
    "dog_01": ["机器狗", DOG],
    "tx": ["B210 发射", {**RADIO, "power": ["标定输出功率 dBm", None, -30, 30]}],
    "rx": ["B210 接收", {**RADIO, "nf": ["噪声系数 dB", None, 0, 40]}],
    "relay": [
        "B210 中继",
        {
            **RADIO,
            "delay": ["转发处理 ms", 3, 0, 50],
            "power": ["标定输出功率 dBm", None, -30, 30],
            "nf": ["噪声系数 dB", None, 0, 40],
        },
    ],
    "ant_tx": ["流态天线 · 发射", ANT],
    "ant_rx": [
        "流态天线 · 接收",
        {
            **ANT,
            "timings": ["切换与稳定耗时样本 ms · JSON", ""],
            "responses": ["各状态复信道响应 · JSON", ""],
        },
    ],
    "ant_relay": ["流态天线 · 中继", ANT],
    "env": [
        "传播环境",
        {
            "wall": ["首堵墙 dB", 15, 0, 80],
            "additional": ["每增一堵 dB", 8, 0, 80],
            "cap": ["累计墙损耗上限 dB", 30, 0, 200],
            "floor": ["楼板损耗 dB", 18, 0, 80],
            "glass": ["玻璃板 dB", 5, 0, 60],
            "concrete": ["墙板 dB", 23, 0, 60],
            "rack": ["货架 dB", 14, 0, 60],
        },
    ],
}
_next = 0
_status = {}


def checked(device, data):
    if device not in SCHEMA or not isinstance(data, dict):
        raise ValueError("未知设备或格式错误")
    result = {}
    for k, v in data.items():
        if k not in SCHEMA[device][1]:
            raise ValueError(f"{device} 不支持 {k}")
        if v is None or v == "":
            continue
        spec = SCHEMA[device][1][k]
        if k in ("timings", "responses"):
            rows = json.loads(v) if isinstance(v, str) else v
            if not isinstance(rows, list) or len(json.dumps(rows)) > 16000:
                raise ValueError("标定表格式或长度错误")

            def pair(x, lo, hi):
                return (
                    isinstance(x, list)
                    and len(x) == 2
                    and all(type(n) in (float, int) and lo <= n <= hi for n in x)
                )

            if k == "timings":
                if not 1 <= len(rows) <= 256 or not all(
                    pair(x, 0, 10000) for x in rows
                ):
                    raise ValueError("请输入 1–256 组 [切换毫秒,稳定毫秒]")
            elif not 2 <= len(rows) <= 8 or not all(
                isinstance(s, list)
                and 2 <= len(s) <= 32
                and len(s) == len(rows[0])
                and all(pair(x, -1e6, 1e6) for x in s)
                and any(abs(n) > 1e-12 for x in s for n in x)
                for s in rows
            ):
                raise ValueError(
                    "请输入 2–8 个状态，每状态含等长的 2–32 个 [实部,虚部]，不能全为零"
                )
            result[k] = json.dumps(rows, separators=(",", ":"))
            continue
        if len(spec) == 2:
            if not isinstance(v, str) or len(v) > 100:
                raise ValueError(spec[0] + " 格式错误")
            result[k] = v.strip()
            continue
        if k in ("gains", "pattern"):
            seq = v.replace("，", ",").split(",") if isinstance(v, str) else v
            if not isinstance(seq, list) or not (
                len(seq) == 19 if k == "pattern" else 2 <= len(seq) <= 8
            ):
                raise ValueError("方向图需要 19 项，状态增益需要 2–8 项")
            vals = [float(x) for x in seq]
        else:
            vals = [float(v)]
        if any(not spec[2] <= x <= spec[3] for x in vals):
            raise ValueError(f"{spec[0]} 范围 {spec[2]}–{spec[3]}")
        if k == "channel" and vals[0] not in (0, 1):
            raise ValueError("通道应为 0 或 1")
        result[k] = vals if k in ("gains", "pattern") else vals[0]
    return result


def read(path):
    if path.stat().st_size > 65536:
        raise ValueError("快照超过 64 KB")
    return json.loads(path.read_text(encoding="utf-8-sig"))


def write(path, data):
    path.parent.mkdir(exist_ok=True, parents=True)
    tmp = path.with_suffix(f".{os.getpid()}.{threading.get_ident()}.tmp")
    tmp.write_text(
        json.dumps(data, ensure_ascii=False, allow_nan=False), encoding="utf-8"
    )
    tmp.replace(path)


def publish(device, values, source, timestamp=None):
    stamp = time.time() if timestamp is None else float(timestamp)
    if not math.isfinite(stamp) or stamp > time.time() + 2:
        raise ValueError("时间戳错误")
    values = checked(device, values)
    write(ROOT / (device + ".json"), dict(time=stamp, source=source, values=values))


def update(device, values, revision):
    values = checked(device, values)
    with LOCK:
        snapshot = profiles(True)
        if snapshot["warning"]:
            raise ValueError(snapshot["warning"])
        if revision != snapshot["revision"]:
            raise ValueError("设备参数已被其他用户修改，请刷新后重试")
        manual = dict(snapshot["manual"], **{device: values})
        write(ROOT / "manual.json", dict(manual=manual, revision=revision + 1))
        return profiles(True)


def profiles(force=False):
    global _next, _status
    with LOCK:
        if not force and time.monotonic() < _next and _status:
            return _status
        path = ROOT / "manual.json"
        warning = None
        try:
            raw = read(path) if path.exists() else {}
            if (
                not isinstance(raw, dict)
                or not isinstance(raw.get("manual", {}), dict)
                or type(raw.get("revision", 0)) is not int
            ):
                raise ValueError()
            for device, data in raw.get("manual", {}).items():
                checked(device, data)
        except (TypeError, ValueError, OSError, OverflowError):
            raw = {}
            warning = "设备手填配置损坏，已用默认值或在线值。请检查 runtime/devices/manual.json"
        manual, info, effective = {}, {}, {}
        for device in SCHEMA:
            manual[device] = checked(device, raw.get("manual", {}).get(device, {}))
            path = ROOT / (device + ".json")
            auto = {}
            if path.exists():
                try:
                    sample = read(path)
                    stamp = float(sample["time"])
                    if not math.isfinite(stamp) or stamp > time.time() + 2:
                        raise ValueError("时间戳异常")
                    values = checked(device, sample["values"])
                    fresh = time.time() - stamp < 10
                    info[device] = dict(
                        time=stamp,
                        source=str(sample["source"])[:80],
                        fresh=fresh,
                        values=values,
                    )
                    if fresh:
                        auto = values
                except (OSError, KeyError, TypeError, ValueError, OverflowError):
                    info[device] = {"error": "设备快照格式异常"}
            effective[device] = {**auto, **manual[device]}
        _status = dict(
            warning=warning,
            schema=SCHEMA,
            manual=manual,
            devices=info,
            effective=effective,
            revision=raw.get("revision", 0),
        )
        _next = time.monotonic() + 1
        return _status


def active():
    return profiles()["effective"]


def radio_config(base, devices, tx="tx", rx="rx"):
    out = dict(base)
    a, b = devices[tx], devices[rx]
    ta, ra = devices["ant_" + tx], devices["ant_" + rx]
    out["rx_beamwidth_deg"] = base["beamwidth_3db_deg"]
    for k, value in {
        "frequency_ghz": a.get("freq", b.get("freq")),
        "bandwidth_mhz": b.get("bw", a.get("bw")),
        "tx_power_dbm": a.get("power"),
        "noise_figure_db": b.get("nf"),
        "tx_gain_dbi": ta.get("gain"),
        "rx_gain_dbi": ra.get("gain"),
        "beamwidth_3db_deg": ta.get("beam"),
        "rx_beamwidth_deg": ra.get("beam"),
        "tx_pattern": ta.get("pattern"),
        "rx_pattern": ra.get("pattern"),
        "nlos_first_wall_db": devices["env"].get("wall"),
        "nlos_per_extra_wall_db": devices["env"].get("additional"),
        "nlos_max_extra_db": devices["env"].get("cap"),
    }.items():
        if value is not None:
            out[k] = value
    out["tx_gain_dbi"] -= a.get("cable", 0)
    out["rx_gain_dbi"] -= b.get("cable", 0)
    if any(devices[k] for k in (tx, rx, "ant_" + tx, "ant_" + rx, "env")):
        out["source"] = "设备参数与传播模型 · 非实测信号"
    return out
