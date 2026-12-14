"""HTTP interface for independent trials and local device adapters."""

import json
import os
import hmac
import subprocess
import sys
import threading
from pathlib import Path
import math
import time
from urllib.parse import urlsplit

from fastapi import APIRouter, HTTPException, Request
from pydantic import BaseModel, Field

from backend.engine import device_profiles as dp
from backend.engine.communication_lab import SCHEMA, simulate


_probe_lock = threading.Lock()


class Probe(BaseModel):
    serial: str = Field(default="", pattern=r"^[a-zA-Z0-9]{0,48}$")
    channel: int = Field(default=0, ge=0, le=1)


class Report(BaseModel):
    source: str = Field(min_length=1, max_length=80)
    time: float | None = None
    values: dict | list


class Change(BaseModel):
    revision: int = Field(ge=0)
    values: dict


def publish_sample(task, values, source, timestamp=None):
    """Call from the local acquisition process with a complete or partial metric vector."""
    if task not in SCHEMA["tasks"]:
        raise ValueError("未知实验")
    stamp = time.time() if timestamp is None else timestamp
    row = validate_sample(task, {"time": stamp, "values": values, "source": source})
    dp.write(dp.ROOT / (task + ".json"), row)


def validate_sample(task, row):
    values = row["values"]
    if not isinstance(values, list) or len(values) != len(
        SCHEMA["tasks"][task]["metrics"]
    ):
        raise ValueError("指标数量错误")
    if not any(v is not None for v in values) or any(
        v is not None and (type(v) not in (int, float) or not math.isfinite(v))
        for v in values
    ):
        raise ValueError("指标格式错误")
    stamp = float(row["time"])
    if not math.isfinite(stamp) or stamp > time.time() + 2:
        raise ValueError("时间戳错误")
    return {"time": stamp, "values": values, "source": str(row["source"])[:80]}


def lab_router(engine):
    api = APIRouter(prefix="/api/v1/lab")

    @api.post("/report/{target}")
    def report(target: str, body: Report, request: Request):
        # Device hosts may send telemetry only when the administrator has enabled an explicit token.
        secret = os.getenv("VTS_LAB_TOKEN")
        auth = request.headers.get("authorization", "")
        if secret:
            if not hmac.compare_digest(auth.encode(), ("Bearer " + secret).encode()):
                raise HTTPException(403, "采集凭据错误")
        elif request.client.host not in ("127.0.0.1", "::1") or request.headers.get(
            "origin"
        ):
            raise HTTPException(
                403, "默认只接受本机采集进程，远程采集需配置 VTS_LAB_TOKEN"
            )
        try:
            if target in dp.SCHEMA:
                dp.publish(target, body.values, body.source, body.time)
            elif target in SCHEMA["tasks"]:
                publish_sample(target, body.values, body.source, body.time)
            else:
                raise HTTPException(404, "未知上报目标")
        except (ValueError, TypeError, OverflowError) as exc:
            raise HTTPException(422, str(exc)) from exc
        return {"accepted": True}

    @api.get("/devices")
    def devices():
        return dp.profiles()

    @api.put("/devices/{device}")
    def save(device: str, change: Change, request: Request):
        origin = request.headers.get("origin")
        if origin and urlsplit(origin).netloc != request.headers.get("host"):
            raise HTTPException(403, "请从平台页面保存")
        try:
            return dp.update(device, change.values, change.revision)
        except (ValueError, TypeError, OverflowError) as exc:
            raise HTTPException(422, str(exc)) from exc

    @api.post("/devices/{device}/probe")
    def probe(device: str, spec: Probe, request: Request):
        origin = request.headers.get("origin")
        if request.client.host not in ("127.0.0.1", "::1") or (
            origin and urlsplit(origin).netloc != request.headers.get("host")
        ):
            raise HTTPException(403, "请在服务器本机通过 127.0.0.1 读取")
        if device not in ("rx", "tx", "relay"):
            raise HTTPException(422, "仅可读取 B210")
        if not _probe_lock.acquire(False):
            raise HTTPException(409, "正在读取设备")
        try:
            result = subprocess.run(
                [
                    sys.executable,
                    "-m",
                    "collector.lab_bridge",
                    device,
                    "--once",
                    "--serial",
                    spec.serial,
                    "--channel",
                    str(spec.channel),
                ],
                cwd=Path(__file__).resolve().parents[1],
                capture_output=True,
                timeout=15,
                encoding="utf8",
                errors="replace",
                creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
            )
            for line in result.stdout.splitlines():
                if line.startswith("VTS_SAMPLE="):
                    return dp.checked(device, json.loads(line.split("=", 1)[1]))
            if "UHD Python" in result.stderr:
                raise HTTPException(503, "当前后端 Python 未安装 UHD 或其运行库不可用")
            raise HTTPException(
                503, "无法读取唯一的 B210，请检查 USB、设备占用、序列号及通道"
            )
        except subprocess.TimeoutExpired:
            raise HTTPException(504, "UHD 读取超时")
        finally:
            _probe_lock.release()

    @api.get("/schema")
    def schema():
        return SCHEMA

    @api.get("/{task}/latest")
    def latest(task: str):
        if task not in SCHEMA["tasks"]:
            raise HTTPException(404, "未知任务")
        try:
            row = validate_sample(task, dp.read(dp.ROOT / (task + ".json")))
        except FileNotFoundError:
            return {"status": "waiting"}
        except (OSError, KeyError, ValueError, TypeError, OverflowError):
            return {"status": "invalid"}
        if time.time() - row["time"] > 3:
            return {"status": "stale", "time": row["time"]}
        return {"status": "online", **row}

    @api.post("/{task}/simulate")
    def run(task: str, settings: dict):
        if task not in SCHEMA["tasks"]:
            raise HTTPException(404, "未知任务")
        try:
            return simulate(task, settings, engine.scenes)
        except (TypeError, ValueError, OverflowError) as exc:
            raise HTTPException(422, str(exc)) from exc

    return api
