"""Read explicitly configured devices without sending any motion or RF commands."""

import argparse
import json
import re
import threading
import time
import urllib.parse
import urllib.request
from pathlib import Path

from backend.engine import device_profiles as dp
from backend.engine.communication_lab import SCHEMA
from backend.lab_api import publish_sample
from collector.lab_bridge import read_b210


def extract(record, key):
    value = record
    for item in key.split("."):
        value = value[int(item)] if isinstance(value, list) else value[item]
    return value


def ingest(spec, record):
    """Map an adapter's typed JSON into one complete profile or one metric vector."""
    if not isinstance(record, dict):
        raise ValueError("需要 JSON 对象")
    target = spec["target"]
    stamp = record.get("time") if "values" in record else None
    if spec.get("time_field"):
        stamp = float(extract(record, spec["time_field"])) * float(
            spec.get("time_scale", 1)
        )
    source = spec.get("name") or spec["type"] + " / " + target
    mapping = spec.get("fields")
    if mapping:
        if target in SCHEMA["tasks"]:
            if not isinstance(mapping, list):
                raise ValueError("任务指标映射必须按顺序列出")
            values = [extract(record, key) if key else None for key in mapping]
        else:
            values = {key: extract(record, name) for key, name in mapping.items()}
            for key, factor in spec.get("scale", {}).items():
                values[key] = float(values[key]) * float(factor)
    else:
        values = record.get("values", record)
    if target in SCHEMA["tasks"]:
        publish_sample(target, values, source, stamp)
    else:
        if not values:
            raise ValueError("设备返回了空参数")
        dp.publish(target, values, source, stamp)


def decode(raw):
    if len(raw) > 65536:
        raise ValueError("单条消息超过 64 KB")
    return json.loads(raw.decode("utf-8-sig"))


def read_http(spec):
    url = spec["url"]
    parsed = urllib.parse.urlsplit(url)
    if parsed.scheme not in ("http", "https") or not parsed.hostname:
        raise ValueError("请配置 HTTP 或 HTTPS 设备地址")
    req = urllib.request.Request(url, headers={"Accept": "application/json"})
    with urllib.request.urlopen(req, timeout=2) as response:
        return decode(response.read(65537))


def serial_records(spec, stop):
    import serial

    port = spec["port"]
    if not re.fullmatch(r"COM[1-9][0-9]*|/dev/tty[A-Za-z0-9_.-]+", port):
        raise ValueError("串口名称无效")
    with serial.Serial(port, int(spec.get("baud", 115200)), timeout=1) as link:
        while not stop.is_set():
            raw = link.read_until(b"\n", size=65537)
            if not raw:
                continue
            if not raw.endswith(b"\n"):
                raise ValueError("串口消息需要换行结束")
            try:
                yield decode(raw)
            except (ValueError, UnicodeError):
                print(port, "跳过格式错误的串口消息", flush=True)


def records(spec, stop):
    kind = spec["type"]
    if kind == "serial":
        yield from serial_records(spec, stop)
        return
    interval = min(5.0, max(0.1, float(spec.get("interval", 1))))
    if kind == "uhd":
        import uhd

        serial = str(spec["serial"])
        if not serial.isalnum() or spec["target"] not in ("tx", "rx", "relay"):
            raise ValueError("UHD 自动读取需要指定 B210 序列号和射频角色")
        radio = uhd.usrp.MultiUSRP("type=b200,serial=" + serial)

        def read():
            return read_b210(radio, spec["target"], int(spec.get("channel", 0)))
    elif kind == "http":

        def read():
            return read_http(spec)
    else:
        raise ValueError("支持 http、serial 和 uhd")
    while not stop.is_set():
        yield read()
        stop.wait(interval)


def monitor(spec, stop):
    name = spec["target"]
    ready = False
    last_error = None
    while not stop.is_set():
        try:
            for record in records(spec, stop):
                ingest(spec, record)
                if not ready:
                    print(name, "已收到有效数据", flush=True)
                    ready = True
                    last_error = None
        except Exception as exc:
            ready = False
            error = f"{type(exc).__name__}: {exc}"
            if last_error != error:
                print(name, error, "稍后自动重连", flush=True)
                last_error = error
            stop.wait(3)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", type=Path, default=dp.ROOT / "inputs.json")
    args = parser.parse_args()
    specs = dp.read(args.config)
    targets = set()
    for spec in specs:
        key = spec["target"]
        if key in targets or (key not in dp.SCHEMA and key not in SCHEMA["tasks"]):
            raise ValueError("未知或重复目标 " + key)
        if spec["type"] not in ("serial", "uhd", "http"):
            raise ValueError("不支持的采集类型")
        targets.add(key)
    if not targets:
        raise SystemExit("未配置任何设备")
    stop = threading.Event()
    workers = [
        threading.Thread(target=monitor, args=(spec, stop), daemon=True)
        for spec in specs
    ]
    try:
        for worker in workers:
            worker.start()
        print("只读采集已启动。按 Ctrl+C 结束。", flush=True)
        while not stop.wait(1):
            pass
    except KeyboardInterrupt:
        stop.set()
        for worker in workers:
            worker.join(timeout=2)


if __name__ == "__main__":
    main()
