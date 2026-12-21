"""第 3 步自动实验模板：距离 / 高度 / 遮挡 / 移动四类统一编排。

复用边界（不重复建设）：
- 每个条件 = 一次现有 DualCollect 采集（engine.start_collection internal），
  采样、驻留/移动连续采样、天线对齐全部走采集器；
- 统计 = RunHistory 对 samples 的全程汇总（avg_snr / los_ratio / 路损分解），
  本模块只补低质量时长等条件级派生量（由已落盘样本重算）；
- 导出复用 RunHistory 样本与 samples_csv 列定义，条件级 CSV/JSON 在此拼装；
- 续跑沿用采集程序 trace-resume 的真相模型：checkpoint.json 为完成索引、
  events.jsonl 为全程事件日志（collector.traceability.read_events 读取去重），
  中断条件重跑新 run_id、旧 run 关闭为 CANCELLED，每条件只有一个最终结果；
- 策略对照是通用配置维度 strategy：fixed（固定杆高）/ monitor_only
  （仅监测）/ auto_mast（自动升杆），后两者映射现有 AutoMastController
  的 monitor / auto 模式，恢复策略与冻结参数不动。

口径：100 Mbps 仅模型封顶（理论上限）；低质量 = SNR < 60 dB 演示质量
触发门限（相对门限，非真实中断）；参数为模型假设·未核实。
"""

from __future__ import annotations

import csv
import io
import json
import os
import random
import time
from pathlib import Path
from typing import Any, Dict, List, Literal, Optional
from uuid import uuid4

from pydantic import BaseModel, Field, field_validator, model_validator

from backend.engine.antenna_alignment import PAIR_IDS
from backend.engine.dual_collect import CollectRequest, Heights, PointPair, Target
from backend.models import TaskRequest, TaskState, TaskType, WaypointInput
from backend.run_history import samples_csv, utc_now
from backend.version import code_version
from collector.traceability import read_events

TEMPLATES = ("distance", "height", "occlusion", "mobile")
STRATEGIES = ("fixed", "monitor_only", "auto_mast")
LOW_QUALITY_SNR_DB = 60.0  # 演示质量触发门限（相对门限，非真实中断）
ACTIVE_PHASES = {"DEPLOYING", "RUNNING", "SETTLING"}


class ExperimentCondition(BaseModel):
    condition_id: str = Field(pattern=r"^[A-Za-z0-9][A-Za-z0-9_-]{0,63}$")
    label: str = ""
    strategy: Literal["fixed", "monitor_only", "auto_mast"] = "fixed"
    mode: Literal["stationary", "mobile"] = "stationary"
    points: List[PointPair] = Field(min_length=1, max_length=64)
    heights: Heights = Field(default_factory=Heights)
    dwell_s: float = Field(default=3.0, ge=0.1, le=120)
    sample_hz: float = Field(default=5.0, ge=0.1, le=20)
    alignment_threshold_deg: float = Field(default=2.0, gt=0, le=15)
    params: Dict[str, Any] = Field(default_factory=dict)


class ExperimentRequest(BaseModel):
    template: Literal["distance", "height", "occlusion", "mobile"]
    scene_id: str
    conditions: List[ExperimentCondition] = Field(min_length=1, max_length=32)
    note: str = ""
    # 第 7 步批量实验固定种子：记录并在每条件启动前播种。当前四模板
    # 模型为确定性（无随机项），种子保证将来引入随机项时可复现；
    # 同配置同种子两次运行应逐样本一致（见批量对比报告）。
    seed: Optional[int] = None

    @model_validator(mode="after")
    def _unique_ids(self):
        ids = [c.condition_id for c in self.conditions]
        if len(ids) != len(set(ids)):
            raise ValueError("condition_id 必须唯一（每条件唯一标识）")
        return self


class BuildRequest(BaseModel):
    template: Literal["distance", "height", "occlusion", "mobile"]
    seed: Optional[int] = None
    values: Optional[List[float]] = Field(default=None, max_length=16)
    strategies: Optional[List[Literal["monitor_only", "auto_mast"]]] = None
    dwell_s: float = Field(default=3.0, ge=0.1, le=120)
    sample_hz: float = Field(default=5.0, ge=0.1, le=20)

    @field_validator("values")
    @classmethod
    def _finite(cls, v):
        if v is not None and any(not (0 < x < 100) for x in v):
            raise ValueError("values 须为 0–100 的有限数")
        return v


def _pair(a, b=None):
    d = {"ugv_01": Target(x=a[0], y=a[1]).model_dump()}
    if b is not None:
        d["ugv_02"] = Target(x=b[0], y=b[1]).model_dump()
    return PointPair.model_validate(d)


def build_experiment(req: BuildRequest) -> ExperimentRequest:
    """四类模板默认几何（后端生成，前端只传数值列表，不重复公式/几何）。"""
    dwell, hz = req.dwell_s, req.sample_hz
    if req.template == "distance":
        # 复用 campus_mixed 北主干道（第 6 步开阔距离扫描同线）：ugv_02 固定。
        values = req.values or [5, 10, 15, 20, 30]
        conds = [ExperimentCondition(
            condition_id=f"dist-{v:g}m".replace(".", "p"), label=f"间距 {v:g} m",
            points=[_pair((52.0 - v, 5.75), (52.0, 5.75))],
            dwell_s=dwell, sample_hz=hz,
            params={"distance_target_m": v, "ugv_01": [52.0 - v, 5.75],
                    "ugv_02": [52.0, 5.75], "mast_m": 0.8}) for v in values]
        return ExperimentRequest(template="distance", scene_id="campus_mixed",
                                 conditions=conds, seed=req.seed)
    if req.template == "height":
        # occlusion_compare 短遮挡箱（顶高 1.05 m）两侧定点，ugv_01 杆高扫描。
        values = req.values or [0.8, 1.2, 1.6, 2.2, 2.5]
        conds = [ExperimentCondition(
            condition_id=f"mast-{v:g}m".replace(".", "p"), label=f"ugv_01 杆高 {v:g} m",
            points=[_pair((17.0, 4.0), (21.5, 4.0))],
            heights=Heights(ugv_01=v, ugv_02=0.8),
            dwell_s=dwell, sample_hz=hz,
            params={"mast_ugv_01_m": v, "mast_ugv_02_m": 0.8,
                    "obstacle": "短遮挡箱 1.05 m", "ugv_01": [17.0, 4.0],
                    "ugv_02": [21.5, 4.0]}) for v in values]
        return ExperimentRequest(template="height", scene_id="occlusion_compare",
                                 conditions=conds, seed=req.seed)
    if req.template == "occlusion":
        # 多位置 × 多高度：短箱 / 长墙（16 m·3.0 m）各扫杆高 + 长墙沿线多位置。
        values = req.values or [0.8, 2.2]
        conds = []
        for v in values:
            conds.append(ExperimentCondition(
                condition_id=f"shortbox-{v:g}m".replace(".", "p"), label=f"短箱遮挡 · 杆高 {v:g} m",
                points=[_pair((17.0, 4.0), (21.5, 4.0))],
                heights=Heights(ugv_01=v, ugv_02=0.8), dwell_s=dwell, sample_hz=hz,
                params={"obstacle": "短遮挡箱 1.05 m", "mast_ugv_01_m": v}))
            conds.append(ExperimentCondition(
                condition_id=f"longwall-{v:g}m".replace(".", "p"), label=f"长墙遮挡 · 杆高 {v:g} m",
                points=[_pair((20.0, 12.5), (20.0, 7.5))],
                heights=Heights(ugv_01=v, ugv_02=0.8), dwell_s=dwell, sample_hz=hz,
                params={"obstacle": "长遮挡墙 16 m/3.0 m", "mast_ugv_01_m": v}))
        for x in (14.0, 20.0, 26.0):
            conds.append(ExperimentCondition(
                condition_id=f"alongwall-x{x:g}", label=f"长墙沿线 x={x:g} · 低杆",
                points=[_pair((x, 12.5), (20.0, 7.5))],
                dwell_s=dwell, sample_hz=hz,
                params={"obstacle": "长遮挡墙 16 m/3.0 m", "along_wall_x": x,
                        "mast_ugv_01_m": 0.8}))
        return ExperimentRequest(template="occlusion", scene_id="occlusion_compare",
                                 conditions=conds, seed=req.seed)
    # mobile：ugv_02 固定 (21.5,4.0)，ugv_01 沿 y=6.0 自东向西连续行驶，
    # 射线扫过短遮挡箱形成阴影段；相同外生条件、仅策略不同。
    strategies = req.strategies or ["monitor_only", "auto_mast"]
    conds = [ExperimentCondition(
        condition_id=f"mobile-{s}", label=("移动 · 仅监测" if s == "monitor_only"
                                           else "移动 · 自动升杆"),
        strategy=s, mode="mobile",
        points=[_pair((26.0, 6.0), (21.5, 4.0)), _pair((14.0, 6.0))],
        heights=Heights(ugv_01=0.8, ugv_02=0.8), dwell_s=dwell, sample_hz=hz,
        params={"trajectory": [[26.0, 6.0], [14.0, 6.0]],
                "ugv_02_fixed": [21.5, 4.0], "obstacle": "短遮挡箱 1.05 m",
                "strategy": s}) for s in strategies]
    return ExperimentRequest(template="mobile", scene_id="occlusion_compare",
                             conditions=conds, seed=req.seed)


def _atomic_json(path: Path, obj: Any) -> None:
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(obj, ensure_ascii=False, indent=1), encoding="utf-8")
    os.replace(tmp, path)


class ExperimentRun:
    """后端统一编排：逐条件跑 DualCollect，落盘 checkpoint/events 供续跑。"""

    def __init__(self, engine, request: ExperimentRequest, root: Path,
                 experiment_id: Optional[str] = None, resumed: bool = False):
        self.engine = engine
        self.request = request
        self.experiment_id = experiment_id or uuid4().hex[:16]
        self.dir = Path(root) / self.experiment_id
        if not resumed:
            self.dir.mkdir(parents=True, exist_ok=True)
        self.phase = "RUNNING"
        self.message = "实验启动"
        self.results: Dict[str, Dict[str, Any]] = {}
        self.current_id: Optional[str] = None
        self.current_run_id: Optional[str] = None
        self._deploy_ids: Dict[str, str] = {}
        self._cond_started_sim: Optional[float] = None
        self._episodes_before = 0
        self._settle_until_idle = False
        self.resumed = resumed
        self._summary_cache = None
        self._summary_cache_key = None
        self.created_at = utc_now()
        if not resumed:
            _atomic_json(self.dir / "config.json", {
                "experiment_id": self.experiment_id, "created_at": self.created_at,
                "seed": request.seed, "code_version": code_version(),
                "request": request.model_dump(),
                "parameter_snapshot": self._param_snapshot(),
                "truth_model": "checkpoint.json 为完成索引，events.jsonl 为全程事件日志；"
                               "每条件唯一最终结果（同采集程序 trace-resume 口径）",
                "notes": "100 Mbps 仅模型封顶；低质量=SNR<60 dB 演示质量触发门限"
                         "（相对门限，非真实中断）；参数模型假设·未核实"})
            self._event("experiment_started", template=request.template,
                        scene_id=request.scene_id, seed=request.seed,
                        code_version=code_version(),
                        condition_ids=[c.condition_id for c in request.conditions])
            self._write_checkpoint()

    # ---------- 落盘 / 事件 ----------
    def _param_snapshot(self):
        hist = self.engine.history
        return hist._parameter_snapshot() if hist else None

    def _event(self, kind: str, **fields):
        rec = {"seq_time": utc_now(), "sim_time_s": round(self.engine.sim_time_s, 3),
               "event": kind, **fields}
        with open(self.dir / "events.jsonl", "a", encoding="utf-8") as fh:
            fh.write(json.dumps(rec, ensure_ascii=False) + "\n")
            fh.flush()
            os.fsync(fh.fileno())

    def _write_checkpoint(self):
        _atomic_json(self.dir / "checkpoint.json", {
            "experiment_id": self.experiment_id, "phase": self.phase,
            "template": self.request.template, "scene_id": self.request.scene_id,
            "seed": self.request.seed, "code_version": code_version(),
            "completed_condition_ids": [c.condition_id for c in self.request.conditions
                                        if c.condition_id in self.results],
            "results": self.results, "updated_at": utc_now(),
            "sim_time_s": round(self.engine.sim_time_s, 3)})

    @classmethod
    def load_checkpoint(cls, engine, root: Path, experiment_id: str):
        """只读重建；导出和续跑均先读取，禁止在此修改历史记录。"""
        exp_dir = Path(root) / experiment_id
        if not (exp_dir / "config.json").exists():
            raise ValueError(f"实验记录不存在：{experiment_id}")
        config = json.loads((exp_dir / "config.json").read_text(encoding="utf-8"))
        request = ExperimentRequest.model_validate(config["request"])
        ckpt_path = exp_dir / "checkpoint.json"
        ckpt = json.loads(ckpt_path.read_text(encoding="utf-8")) if ckpt_path.exists() else {}
        events, torn = read_events(exp_dir / "events.jsonl")
        run = cls(engine, request, root, experiment_id=experiment_id, resumed=True)
        run.created_at = config.get("created_at", run.created_at)
        # checkpoint 为完成真相；events 只作交叉核对（去重后 completed 集合）。
        run.results = dict(ckpt.get("results") or {})
        event_completed = {e.get("condition_id") for e in events
                           if e.get("event") == "condition_completed"}
        run.resume_audit = {
            "checkpoint_completed": sorted(run.results),
            "events_completed": sorted(x for x in event_completed if x),
            "events_torn_tail": torn,
            "consistent": set(run.results) == {x for x in event_completed if x},
        }
        # 中断条件（started 未 completed）的旧采集 run 关闭，避免孤儿 RUNNING。
        started = {}
        for e in events:
            if e.get("event") == "condition_started" and e.get("run_id"):
                started[e["condition_id"]] = e["run_id"]
        run._started = started
        run.recorded_code_version = ckpt.get("code_version") or config.get("code_version")
        if len(run.results) == len(request.conditions):
            run.phase = "COMPLETED"
            run.message = "实验已完成（续跑核对：全部条件已有唯一最终结果）"
        else:
            run.phase = ckpt.get("phase") or "INTERRUPTED"
            if run.active:
                run.phase = "INTERRUPTED"
        return run

    def prepare_resume(self):
        """仅在续跑条件校验通过后关闭中断条件，记录真实的续跑事件。"""
        self.superseded = {}
        for cid, rid in self._started.items():
            if cid not in self.results and self.engine.history:
                detail = self.engine.history.detail(rid)
                if detail and detail["ended_at"] is None:
                    self.engine.history.transition(rid, "CANCELLED",
                                                   "实验中断续跑：旧条件 run 关闭重跑")
                    self.superseded[cid] = rid
        self._event("experiment_resumed", completed=sorted(self.results),
                    superseded=self.superseded, audit=self.resume_audit)
        if self.phase != "COMPLETED":
            self.phase = "RUNNING"

    # ---------- 编排 ----------
    @property
    def active(self):
        return self.phase in ACTIVE_PHASES

    def _next_condition(self):
        for cond in self.request.conditions:
            if cond.condition_id not in self.results:
                return cond
        return None

    def start(self):
        if self.phase == "COMPLETED":
            return self.snapshot()
        self._advance()
        return self.snapshot()

    def _advance(self):
        cond = self._next_condition()
        if cond is None:
            self._finish("COMPLETED", "全部条件完成")
            return
        self.current_id = cond.condition_id
        if cond.mode == "mobile":
            self._deploy(cond)
        else:
            self._start_condition(cond)

    def _deploy(self, cond):
        """移动条件先部署到轨迹起点（策略未开），到位后才开监测/自动。"""
        self.phase = "DEPLOYING"
        self.message = f"{cond.label}：部署到轨迹起点"
        first = cond.points[0]
        self._deploy_ids = {}
        for tid in PAIR_IDS:
            target = getattr(first, tid)
            if target is None:
                continue
            task_id = f"exp-{self.experiment_id[:8]}-{cond.condition_id}-deploy-{tid}"
            self._deploy_ids[tid] = task_id
            self.engine.terminals[tid].assign_task(
                TaskRequest(task_id=task_id, task_type=TaskType.WAYPOINT_DWELL,
                            waypoints=[WaypointInput(point_id="EXP_START",
                                                     **target.model_dump(),
                                                     dwell_sec=0)]),
                self.engine.current_scene, self.engine.dynamic_obstacles)
            self.engine.terminals[tid].target_lift_height = 0.8

    def _start_condition(self, cond):
        engine = self.engine
        if self.request.seed is not None:
            idx = [c.condition_id for c in self.request.conditions].index(
                cond.condition_id)
            random.seed(self.request.seed + idx)
        if cond.strategy in ("monitor_only", "auto_mast"):
            engine.set_auto_mast_mode(
                "monitor" if cond.strategy == "monitor_only" else "auto")
        self._episodes_before = len(engine.auto_mast.episodes)
        self._cond_started_sim = engine.sim_time_s
        collect = CollectRequest(
            scene_id=self.request.scene_id, mode=cond.mode, points=cond.points,
            heights=cond.heights,
            alignment_threshold_deg=cond.alignment_threshold_deg,
            dwell_s=cond.dwell_s, sample_hz=cond.sample_hz)
        try:
            snap = engine.start_collection(collect, internal=True)
        except Exception as exc:
            self._record_failure(cond, str(exc))
            return
        self.current_run_id = snap["run_id"]
        self.phase = "RUNNING"
        self.message = f"{cond.label}：采集中"
        self._event("condition_started", condition_id=cond.condition_id,
                    run_id=self.current_run_id, strategy=cond.strategy,
                    params=cond.params)

    def _record_failure(self, cond, error):
        self.results[cond.condition_id] = {
            "condition_id": cond.condition_id, "label": cond.label,
            "strategy": cond.strategy, "status": "FAILED", "error": error,
            "template": self.request.template, "scene_id": self.request.scene_id,
            "seed": self.request.seed, "code_version": code_version(),
            "run_id": None,
            "params": cond.params, "finished_at": utc_now()}
        self._event("condition_completed", condition_id=cond.condition_id,
                    status="FAILED", error=error)
        self._write_checkpoint()
        self._after_condition()

    def _after_condition(self):
        if self.engine.auto_mast.mode != "off":
            self.engine.set_auto_mast_mode("off")
        self.current_run_id = None
        self.phase = "SETTLING"
        self.message = "条件完成，等待双车待命后进入下一条件"
        self._settle_until_idle = True

    def _collect_result(self, cond):
        engine = self.engine
        detail = engine.history.detail(self.current_run_id, include_samples=True)
        samples = detail.get("samples") or []
        summary = detail.get("summary") or {}
        hz = cond.sample_hz
        low = [s for s in samples if (s.get("snr_db") is not None
                                      and s["snr_db"] < LOW_QUALITY_SNR_DB)]
        stopped = [s for s in samples
                   if (s.get("ugv_01") or {}).get("speed_mps", 1) < 0.05]
        dists = [s["distance_3d_m"] for s in samples if s.get("distance_3d_m")]
        episodes = engine.auto_mast.episodes[self._episodes_before:]
        result = {
            "condition_id": cond.condition_id, "label": cond.label,
            "strategy": cond.strategy, "mode": cond.mode,
            "template": self.request.template, "scene_id": self.request.scene_id,
            "seed": self.request.seed, "code_version": code_version(),
            "status": detail["status"], "run_id": self.current_run_id,
            "params": cond.params,
            "points": [p.model_dump() for p in cond.points],
            "heights": cond.heights.model_dump(),
            "sample_hz": hz, "dwell_s": cond.dwell_s,
            "sample_count": detail["sample_count"],
            "started_at": detail["started_at"], "ended_at": detail["ended_at"],
            "sim_started_s": round(self._cond_started_sim, 3)
            if self._cond_started_sim is not None else None,
            "sim_ended_s": round(engine.sim_time_s, 3),
            "duration_sim_s": round(engine.sim_time_s - self._cond_started_sim, 3)
            if self._cond_started_sim is not None else None,
            "avg_snr_db": summary.get("avg_snr_db"),
            "avg_path_loss_db": summary.get("avg_path_loss_db"),
            "avg_nlos_loss_db": summary.get("avg_nlos_loss_db"),
            "avg_blocked_walls": summary.get("avg_blocked_walls"),
            "los_ratio": summary.get("los_ratio"),
            "avg_rate_mbps_capped": summary.get("avg_rate_mbps"),
            "avg_distance_3d_m": round(sum(dists) / len(dists), 3) if dists else None,
            "min_snr_db": min((s["snr_db"] for s in samples
                               if s.get("snr_db") is not None), default=None),
            "low_quality_s": round(len(low) / hz, 3),
            "low_quality_ratio": round(len(low) / len(samples), 4) if samples else None,
            "stopped_s": round(len(stopped) / hz, 3),
            "auto_mast_episodes": episodes,
            "parameter_snapshot": detail.get("parameter_snapshot"),
        }
        self.results[cond.condition_id] = result
        self._event("condition_completed", condition_id=cond.condition_id,
                    run_id=self.current_run_id, status=detail["status"],
                    sample_count=detail["sample_count"],
                    avg_snr_db=result["avg_snr_db"])
        self._write_checkpoint()
        self._after_condition()

    def step(self, dt):
        if not self.active:
            return
        engine = self.engine
        cond = next((c for c in self.request.conditions
                     if c.condition_id == self.current_id), None)
        if self.phase == "DEPLOYING":
            if all(engine.terminals[tid].task_id is None
                   and engine.terminals[tid].state == TaskState.IDLE
                   for tid in self._deploy_ids):
                self._start_condition(cond)
            return
        if self.phase == "RUNNING":
            collection = engine.collection
            if collection is None or not collection.active:
                if cond is not None and self.current_run_id:
                    self._collect_result(cond)
            return
        if self.phase == "SETTLING":
            nxt = self._next_condition()
            # 移动部署直接下发任务，须等杆高降回行驶上限内；定点条件由
            # DualCollect 的 LOWERING 阶段处理，不在此重复等待。
            lift_ok = nxt is None or nxt.mode != "mobile" or all(
                engine.terminals[tid].lift_height <= 0.91 for tid in PAIR_IDS)
            if lift_ok and all(engine.terminals[tid].state == TaskState.IDLE
                               and not engine.terminals[tid].task_id
                               for tid in PAIR_IDS):
                self._advance()

    def cancel(self):
        if not self.active:
            return self.snapshot()
        if self.engine.collection and self.engine.collection.active:
            self.engine.cancel_collection(internal=True)
        for tid, task_id in self._deploy_ids.items():
            term = self.engine.terminals[tid]
            if term.task_id == task_id:
                term.cancel()
        if self.engine.auto_mast.mode != "off":
            self.engine.set_auto_mast_mode("off")
        self._finish("CANCELLED", "用户取消实验（已完成条件保留，可续跑）")
        return self.snapshot()

    def _finish(self, phase, message):
        self.phase, self.message = phase, message
        self.current_id = None
        self._event("experiment_finished", phase=phase, message=message,
                    completed=sorted(self.results))
        self._write_checkpoint()

    # ---------- 摘要 / 导出 ----------
    def summary(self):
        # 遥测 20 Hz 下发 snapshot：摘要按 (完成数, 阶段) 缓存，
        # 策略对照的样本分箱只算一次，不在每拍重读 DB。
        cache_key = (len(self.results), self.phase)
        if self._summary_cache_key == cache_key and self._summary_cache is not None:
            return self._summary_cache
        result = self._build_summary()
        self._summary_cache, self._summary_cache_key = result, cache_key
        return result

    def _build_summary(self):
        # 摘要不带参数快照全文（遥测高频下发）；快照在 checkpoint/导出中保留。
        rows = [{k: v for k, v in self.results[c.condition_id].items()
                 if k != "parameter_snapshot"}
                for c in self.request.conditions
                if c.condition_id in self.results]
        out = {"experiment_id": self.experiment_id, "template": self.request.template,
               "scene_id": self.request.scene_id, "phase": self.phase,
               "seed": self.request.seed, "code_version": code_version(),
               "conditions": rows,
               "curve": [{"condition_id": r["condition_id"], "label": r["label"],
                          "x": (r["params"].get("distance_target_m")
                                or r["params"].get("mast_ugv_01_m")
                                or r["params"].get("along_wall_x")),
                          "avg_snr_db": r.get("avg_snr_db"),
                          "los_ratio": r.get("los_ratio"),
                          "low_quality_s": r.get("low_quality_s")} for r in rows],
               "note": "100 Mbps 仅模型封顶；低质量=SNR<60 dB 演示质量触发门限"
                       "（相对门限，非真实中断）；参数模型假设·未核实"}
        monitor = next((r for r in rows if r["strategy"] == "monitor_only"), None)
        auto = next((r for r in rows if r["strategy"] == "auto_mast"), None)
        if monitor and auto:
            out["strategy_compare"] = self._strategy_compare(monitor, auto)
        return out

    def _strategy_compare(self, monitor, auto):
        """相同外生条件对照：低质量时长/占比、任务耗时、停车代价、同位置改善。"""
        def bins(run_id):
            detail = self.engine.history.detail(run_id, include_samples=True)
            agg: Dict[float, List[float]] = {}
            for s in (detail or {}).get("samples") or []:
                x = ((s.get("ugv_01") or {}).get("pose") or {}).get("x")
                if x is None or s.get("snr_db") is None:
                    continue
                agg.setdefault(round(x * 2) / 2, []).append(s["snr_db"])
            return {k: sum(v) / len(v) for k, v in agg.items()}

        mb, ab = bins(monitor["run_id"]), bins(auto["run_id"])
        same_pos = [{"x_bin_m": k, "monitor_snr_db": round(mb[k], 2),
                     "auto_snr_db": round(ab[k], 2),
                     "delta_db": round(ab[k] - mb[k], 2)}
                    for k in sorted(set(mb) & set(ab))]
        shadow = [r for r in same_pos if r["monitor_snr_db"] < LOW_QUALITY_SNR_DB]
        return {
            "monitor_only": {k: monitor.get(k) for k in
                             ("low_quality_s", "low_quality_ratio",
                              "duration_sim_s", "stopped_s", "avg_snr_db",
                              "min_snr_db", "sample_count")},
            "auto_mast": {k: auto.get(k) for k in
                          ("low_quality_s", "low_quality_ratio",
                           "duration_sim_s", "stopped_s", "avg_snr_db",
                           "min_snr_db", "sample_count")},
            "extra_task_time_s": round((auto.get("duration_sim_s") or 0)
                                       - (monitor.get("duration_sim_s") or 0), 3),
            "same_position_bins": same_pos,
            "shadow_bins_mean_delta_db": round(
                sum(r["delta_db"] for r in shadow) / len(shadow), 2) if shadow else None,
            "interpretation": "按实测解释：自动升杆以停车/升杆时间为代价换取阴影段"
                              "同位置 SNR 改善与低质量时长变化；不宣称综合更优。",
        }

    def export_json(self):
        # 不能把全量样本或参数塞回高频遥测共用的摘要缓存。
        data = self._build_summary()
        data["config"] = self.request.model_dump()
        if hasattr(self, "recorded_code_version"):
            data["code_version"] = self.recorded_code_version
        for row in data["conditions"]:
            row["parameter_snapshot"] = self.results[row["condition_id"]].get("parameter_snapshot")
            if row.get("run_id"):
                detail = self.engine.history.detail(row["run_id"],
                                                    include_samples=True)
                row["samples"] = (detail or {}).get("samples") or []
        return data

    def export_csv(self) -> str:
        """条件级摘要 CSV（样本级导出复用 /runs/{run_id}/export）。"""
        cols = ["template", "scene_id", "seed", "code_version",
                "condition_id", "label", "strategy", "status", "error", "run_id",
                "sample_count", "avg_distance_3d_m", "avg_snr_db", "min_snr_db",
                "avg_path_loss_db", "avg_nlos_loss_db", "avg_blocked_walls",
                "los_ratio", "low_quality_s", "low_quality_ratio", "stopped_s",
                "duration_sim_s", "sim_started_s", "sim_ended_s",
                "started_at", "ended_at"]
        buf = io.StringIO(newline="")
        writer = csv.DictWriter(buf, fieldnames=cols, extrasaction="ignore")
        writer.writeheader()
        for row in self.summary()["conditions"]:
            writer.writerow(row)
        return buf.getvalue()

    def snapshot(self):
        total = len(self.request.conditions)
        return {
            "experiment_id": self.experiment_id, "template": self.request.template,
            "scene_id": self.request.scene_id, "phase": self.phase,
            "message": self.message, "current_condition_id": self.current_id,
            "current_run_id": self.current_run_id,
            "completed": len(self.results), "total": total,
            "progress": round(len(self.results) / total, 3) if total else 1,
            "resumed": self.resumed,
            "conditions": [{"condition_id": c.condition_id, "label": c.label,
                            "strategy": c.strategy,
                            "status": (self.results.get(c.condition_id) or {})
                            .get("status", "RUNNING" if c.condition_id == self.current_id
                                 else "PENDING"),
                            "avg_snr_db": (self.results.get(c.condition_id) or {})
                            .get("avg_snr_db"),
                            "los_ratio": (self.results.get(c.condition_id) or {})
                            .get("los_ratio"),
                            "low_quality_s": (self.results.get(c.condition_id) or {})
                            .get("low_quality_s"),
                            "run_id": (self.results.get(c.condition_id) or {})
                            .get("run_id")}
                           for c in self.request.conditions],
            "summary": self.summary() if self.results else None,
        }


def experiment_root(engine) -> Path:
    env = os.environ.get("VTS_EXPERIMENT_DIR")
    if env:
        return Path(env)
    root = getattr(engine, "experiment_dir", None)
    if root:
        return Path(root)
    return Path(__file__).resolve().parents[2] / "runtime" / "experiments"


def list_experiments(engine) -> List[Dict[str, Any]]:
    root = experiment_root(engine)
    items = []
    if root.exists():
        for d in sorted(root.iterdir(), reverse=True):
            ckpt = d / "checkpoint.json"
            if not ckpt.exists():
                continue
            try:
                data = json.loads(ckpt.read_text(encoding="utf-8"))
            except (OSError, json.JSONDecodeError):
                continue
            items.append({"experiment_id": d.name, "template": data.get("template"),
                          "scene_id": data.get("scene_id"), "phase": data.get("phase"),
                          "completed": len(data.get("completed_condition_ids") or []),
                          "updated_at": data.get("updated_at")})
    return items[:50]
