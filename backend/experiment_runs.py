"""Workbook v0.2.4 experiment gateway for the software templates."""

import json
import logging
import math
from dataclasses import dataclass, field
from datetime import UTC, datetime
from pathlib import Path
from threading import Lock
from time import monotonic
from typing import Annotated, Literal
from uuid import uuid4

from fastapi import APIRouter, BackgroundTasks, HTTPException, Query
from pydantic import BaseModel, ConfigDict, Field, JsonValue

from backend.engine.communication_lab import MISSIONS, SCHEMA, simulate, validate
from backend.engine.device_profiles import profiles

CONTRACT = json.loads(
    Path(__file__)
    .with_name("engine")
    .joinpath("lab_contract.json")
    .read_text(encoding="utf-8")
)
CONTRACT["settings"].update(message_wait_s="messageWait", delivery_deadline_s="deliveryLimit")
for code, spec in MISSIONS["tasks"].items():
    CONTRACT["metrics"][code] = spec["metric_keys"]
    CONTRACT["last_metrics"][code] = list(range(len(spec["metric_keys"])))
RECIPE_VERSION = "vts-lab-1"
FINAL = {"COMPLETED", "FAILED", "CANCELLED"}
MAX_RUNS = 32
MAX_ACTIVE = 2
Id = Annotated[
    str, Field(min_length=1, max_length=64, pattern=r"^[A-Za-z0-9][A-Za-z0-9_-]*$")
]
log = logging.getLogger(__name__)


class RequestModel(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True)


class Scene(RequestModel):
    scene_id: str | None = None
    map_id: str | None = None
    revision: str | None = None
    frame: Literal["map"] | None = None
    waypoints: list[dict[str, JsonValue]] | None = None


class Capture(RequestModel):
    rate_hz: float | None = Field(default=None, ge=1, le=10)
    metric_ids: list[str] | None = Field(default=None, min_length=1, max_length=20)
    duration_s: float | None = Field(default=None, gt=0, allow_inf_nan=False)
    sync_mode: str | None = None
    sample_rate_sps: float | None = None
    waveform_ref: str | None = None
    clock_error_bound_ns: float | None = None


class Parameters(RequestModel):
    task_code: str
    execution_mode: Literal["software", "hardware"]
    recipe_version: str | None = None
    experiment_id: Id | None = None
    scene: Scene | None = None
    capture: Capture = Field(default_factory=Capture)
    settings: dict[str, JsonValue] = Field(default_factory=dict)
    repeats: int = Field(default=1, ge=1, le=5)
    participants: list[dict[str, JsonValue]] | None = None
    conditions: list[dict[str, JsonValue]] | None = None
    execution: dict[str, JsonValue] | None = None


class RunRequest(RequestModel):
    operation: Literal["experiment.run"]
    task_id: Id | None = None
    timeout_s: float = Field(default=30, gt=0, allow_inf_nan=False)
    parameters: Parameters


def reject(status, code, message):
    raise HTTPException(status, {"code": code, "message": message})


def stamp():
    return datetime.now(UTC).isoformat(timespec="milliseconds").replace("+00:00", "Z")


def software_settings(params):
    if params.task_code not in SCHEMA["tasks"]:
        reject(422, "UNKNOWN_TASK", "未知 task_code，请使用已登记的 S 或 N 系列任务编号")
    if params.execution_mode == "hardware":
        reject(
            503,
            "HARDWARE_NOT_AVAILABLE",
            "统一实验接口尚未接入实物动作编排，未下发指令",
        )
    if params.recipe_version not in (None, RECIPE_VERSION):
        reject(422, "UNKNOWN_RECIPE_VERSION", "当前服务未发布请求的任务模板版本")

    unsupported = [
        key
        for key in ("participants", "conditions", "execution")
        if getattr(params, key)
    ]
    unsupported += [
        "capture." + key
        for key in params.capture.model_dump(exclude_none=True)
        if key not in {"rate_hz", "metric_ids"}
    ]
    if params.scene:
        unsupported += [
            "scene." + key
            for key in params.scene.model_dump(exclude_none=True)
            if key not in {"scene_id", "frame"}
        ]
    if unsupported:
        reject(
            422,
            "UNSUPPORTED_SIMULATION_FEATURE",
            "当前仿真模板尚未实现：" + ", ".join(unsupported),
        )

    task = params.task_code
    spec = SCHEMA["tasks"][task]
    config = {"repeats": params.repeats}
    if params.capture.rate_hz is not None:
        config["rate"] = params.capture.rate_hz
    for key, value in params.settings.items():
        model_key = CONTRACT["settings"].get(key)
        if model_key not in spec["config"]:
            reject(422, "UNSUPPORTED_SETTING", f"当前任务不支持 settings.{key}")
        choices = CONTRACT["choices"].get(key)
        if choices is not None:
            if not isinstance(value, str) or value not in choices:
                reject(
                    422,
                    "INVALID_SETTING",
                    f"settings.{key} 必须是 {', '.join(choices)} 之一",
                )
            value = choices[value]
        elif model_key in {"heights", "distances"}:
            if not isinstance(value, list) or not all(
                type(v) in (int, float) for v in value
            ):
                reject(422, "INVALID_SETTING", f"settings.{key} 必须是数字数组")
            value = ",".join(map(str, value))
        elif model_key == "base":
            if not isinstance(value, str) or value not in "12345678" or len(value) != 1:
                reject(
                    422, "INVALID_STATE_ID", "仿真 fixed_state_id 使用字符串编号 1–8"
                )
            value = int(value)
        config[model_key] = value

    scene_id = params.scene.scene_id if params.scene else None
    scene_default = spec["scene"]
    if scene_id and scene_id != scene_default:
        scene_control = next(
            (k for k in ("site", "heightSite") if k in spec["config"]), None
        )
        if scene_id != "open_range" or scene_control is None:
            reject(422, "UNSUPPORTED_SCENE", "该任务没有在指定场景登记仿真路线或布点")
        config[scene_control] = "室外试验场"

    metrics = CONTRACT["metrics"][task]
    selected = params.capture.metric_ids or metrics
    if len(set(selected)) != len(selected) or any(
        metric not in metrics for metric in selected
    ):
        reject(
            422,
            "INVALID_METRIC_IDS",
            "指标重复或不适用于此任务，请使用指标字典及任务映射",
        )
    try:
        resolved, scene_id = validate(task, config)
    except (TypeError, ValueError, OverflowError) as exc:
        reject(422, "INVALID_SETTING", str(exc))
    return vars(resolved), scene_id, tuple(metrics.index(metric) for metric in selected)


def units_for(task):
    # The model and workbook list the same ordered metrics. Dimensionless values use 1.
    return [
        label.rsplit("（", 1)[-1][:-1] if label.endswith("）") else "1"
        for label in SCHEMA["tasks"][task]["metrics"]
    ]


def public_settings(config):
    settings = {}
    for key, model_key in CONTRACT["settings"].items():
        if model_key not in config:
            continue
        value = config[model_key]
        if key == "fixed_state_id":
            value = str(value)
        elif model_key in {"distances", "heights"}:
            value = [float(part) for part in value.replace("，", ",").split(",")]
        elif key in CONTRACT["choices"]:
            value = next(
                name
                for name, option in CONTRACT["choices"][key].items()
                if option == value
            )
        settings[key] = value
    return settings


def condition_ids(stages):
    first_stage_by_run = {}
    return [
        f"condition-{i - first_stage_by_run.setdefault(stage['run'], i) + 1:02d}"
        for i, stage in enumerate(stages)
    ]


def summarize(data, selected):
    task = data["id"]
    frames, stages = data["frames"], data["stages"]
    metrics, units = CONTRACT["metrics"][task], units_for(task)
    last = CONTRACT["last_metrics"].get(task, [])
    conditions = condition_ids(stages)
    summaries = []
    for i, stage in enumerate(stages):
        stop = stages[i + 1]["start"] if i + 1 < len(stages) else len(frames)
        rows = frames[stage["start"] : stop]
        for idx in selected:
            values = [
                frame["values"][idx]
                for frame in rows
                if frame["values"][idx] is not None
            ]
            value = (
                rows[-1]["values"][idx]
                if idx in last
                else (math.fsum(values) / len(values) if values else None)
            )
            row = {
                "metric": metrics[idx],
                "unit": units[idx],
                "value": value,
                "condition_id": conditions[i],
                "repeat_index": stage["run"],
                "source": "simulated",
                "sample_count": len(values),
            }
            if value is None:
                row["missing_reason"] = "当前模型在此条件下没有有效样本"
            summaries.append(row)
    return summaries


@dataclass
class Run:
    signature: str
    task_id: str
    experiment_id: str
    task_code: str
    deadline: float
    effective: dict
    selected: tuple
    state: str = "QUEUED"
    accepted_at: str = field(default_factory=stamp)
    started_at: str | None = None
    finished_at: str | None = None
    error: str | None = None
    error_code: str | None = None
    data: dict | None = None
    results: list = field(default_factory=list)

    def detail(self):
        state = self.state
        return {
            "task_id": self.task_id,
            "experiment_id": self.experiment_id,
            "task_code": self.task_code,
            "recipe_version": RECIPE_VERSION,
            "state": state,
            "accepted_at": self.accepted_at,
            "started_at": self.started_at,
            "finished_at": self.finished_at,
            "stopped": True if state in FINAL else None,
            "error": self.error,
            "error_code": self.error_code,
            "phase_id": state,
            "progress_pct": 100
            if state == "COMPLETED"
            else (0 if state == "QUEUED" else None),
            "effective_parameters": self.effective,
            "children": [],
            "metric_results": self.results,
            **({"mission_runs": self.data["mission_runs"]}
               if self.data and "mission_runs" in self.data else {}),
            "artifacts": [],
        }


def experiment_runs_router(engine):
    api = APIRouter(prefix="/experiment-runs", tags=["通信实验统一接口"])
    runs = {}
    lock = Lock()
    boot_id = uuid4().hex

    def lookup(task_id):
        run = runs.get(task_id)
        if run is None:
            reject(404, "RUN_NOT_FOUND", "未找到此运行记录")
        return run

    def calculate(run, config, snapshot):
        def deadline():
            if monotonic() >= run.deadline:
                raise TimeoutError

        with lock:
            run.state = "RUNNING"
            run.started_at = stamp()
        try:
            deadline()
            data = simulate(
                run.task_code, config, engine.scenes, snapshot, check_deadline=deadline
            )
            results = summarize(data, run.selected)
            deadline()
            with lock:
                run.effective = {**run.effective, "link": data["link"]}
                run.data, run.results = data, results
                run.state, run.finished_at = "COMPLETED", stamp()
            return
        except TimeoutError:
            code, message = "RUN_TIMEOUT", "仿真计算超出任务时限"
        except (ValueError, TypeError, OverflowError) as exc:
            code, message = "SIMULATION_FAILED", str(exc)
        except Exception:
            log.exception("Experiment calculation failed: %s", run.task_id)
            code, message = "SIMULATION_FAILED", "仿真计算失败"
        with lock:
            run.error_code, run.error = code, message
            run.state, run.finished_at = "FAILED", stamp()

    @api.post("", status_code=202)
    def submit(request: RunRequest, background: BackgroundTasks):
        task_id = request.task_id or uuid4().hex
        params = request.parameters
        try:
            signature = json.dumps(
                request.model_dump(exclude={"task_id"}), sort_keys=True, allow_nan=False
            )
        except ValueError:
            reject(422, "INVALID_SETTING", "数值必须有限")
        with lock:
            if task_id in runs:
                run = runs[task_id]
                if signature != run.signature:
                    reject(409, "TASK_ID_CONFLICT", "同一 task_id 已用于不同参数")
                return {"task_id": task_id, "state": run.state}
            config, scene_id, selected = software_settings(params)
            if sum(run.state not in FINAL for run in runs.values()) >= MAX_ACTIVE:
                reject(503, "QUEUE_FULL", "仿真任务正在计算，请稍后重试")
            snapshot = profiles()
            if len(runs) >= MAX_RUNS:
                del runs[next(key for key, run in runs.items() if run.state in FINAL)]
            run = Run(
                signature,
                task_id,
                params.experiment_id or task_id,
                params.task_code,
                monotonic() + request.timeout_s,
                {
                    "execution_mode": "software",
                    "scene": {"scene_id": scene_id},
                    "settings": public_settings(config),
                    "repeats": config["repeats"],
                    "capture": {
                        "rate_hz": config["rate"],
                        "metric_ids": [
                            CONTRACT["metrics"][params.task_code][i] for i in selected
                        ],
                    },
                    "profile_revision": snapshot["revision"],
                },
                selected,
            )
            runs[task_id] = run
        background.add_task(calculate, run, config, snapshot)
        return {"task_id": task_id, "state": "QUEUED"}

    @api.get("/{task_id}")
    def detail(task_id: str):
        with lock:
            return lookup(task_id).detail()

    @api.get("/{task_id}/measurements")
    def measurements(
        task_id: str, cursor: str | None = None, limit: int = Query(200, ge=1, le=1000)
    ):
        with lock:
            run = lookup(task_id)
            data = run.data
        if data is None:
            return {"samples": [], "next_cursor": None}
        prefix = task_id + ":"
        if cursor is not None and (
            not cursor.startswith(prefix)
            or len(cursor) > len(prefix) + 8
            or not cursor[len(prefix) :].isascii()
            or not cursor[len(prefix) :].isdigit()
        ):
            reject(422, "INVALID_CURSOR", "游标无效或不属于本次运行")
        offset = int(cursor[len(prefix) :]) if cursor is not None else 0
        frames = data["frames"]
        selected = run.selected
        total = len(frames) * len(selected)
        if offset > total:
            reject(422, "INVALID_CURSOR", "游标超出样本范围")
        samples, conditions = [], condition_ids(data["stages"])
        units, metrics = units_for(run.task_code), CONTRACT["metrics"][run.task_code]
        while offset < total and len(samples) < limit:
            sequence, column = divmod(offset, len(selected))
            offset += 1
            frame, idx = frames[sequence], selected[column]
            if frame["values"][idx] is None:
                continue
            stage = frame["stage"]
            samples.append(
                {
                    "stream_id": task_id,
                    "sequence": sequence,
                    "metric": metrics[idx],
                    "unit": units[idx],
                    "value": frame["values"][idx],
                    "node_id": "vts",
                    "device_id": "software-lab",
                    "boot_id": boot_id,
                    "captured_at": None,
                    "clock_source": "unknown",
                    "quality": "valid",
                    "source": "simulated",
                    "condition_id": conditions[stage],
                    "repeat_index": data["stages"][stage]["run"],
                }
            )
        return {
            "samples": samples,
            "next_cursor": f"{prefix}{offset}" if offset < total else None,
        }

    @api.get("/{task_id}/replay")
    def replay(task_id: str):
        with lock:
            data = lookup(task_id).data
        if data is None:
            reject(409, "REPLAY_UNAVAILABLE", "本次任务尚未生成可回放的数据")
        return data

    return api
