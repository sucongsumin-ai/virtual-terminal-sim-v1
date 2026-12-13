"""第 7 步批量实验无前端入口：复用第 3 步四类模板统一编排。

用法（在仓库根目录）：
  python -m backend.batch_experiments --config batch.json --workdir runtime/batch-1
  python -m backend.batch_experiments --templates distance,height,occlusion,mobile \
      --seed 42 --dwell-s 1 --workdir runtime/batch-1
  # 强制中断（模拟 kill：不做收尾，退出码 3）后同 workdir 续跑：
  python -m backend.batch_experiments --templates height --seed 42 \
      --workdir runtime/batch-1 --interrupt-after-conditions 1
  python -m backend.batch_experiments --workdir runtime/batch-1 --resume
  # 同配置同种子两次独立运行对比：
  python -m backend.batch_experiments --compare runtime/batch-a runtime/batch-b

口径：仅虚拟终端；原通信模型/策略/冻结参数不变；100 Mbps 仅模型封顶；
低质量=SNR<60 dB 演示质量触发门限（相对门限，非真实中断）。
每条件实际配置、场景、种子、代码版本、run ID 都落盘（config.json /
checkpoint.json / batch_summary.json|csv）。失败条件记录原因并继续
后续条件（失败隔离），不拖垮整批。中断续跑：已完成实验/条件跳过，
中断条件重跑新 run，每条件唯一最终结果（沿用第 3 步真相模型）。
"""

from __future__ import annotations

import argparse
import csv
import io
import json
import os
import random
from pathlib import Path
from typing import Any, Dict, List, Optional

from backend.engine.experiments import (BuildRequest, ExperimentRequest,
                                        build_experiment)
from backend.engine.simulator import SimulationEngine
from backend.run_history import RunHistory, utc_now
from backend.version import code_version

DT = 0.05
SUMMARY_COLS = ["template", "scene_id", "seed", "code_version",
                "experiment_id", "condition_id", "label", "strategy",
                "status", "error", "run_id", "sample_count", "avg_snr_db",
                "min_snr_db", "los_ratio", "low_quality_s", "stopped_s",
                "duration_sim_s", "avg_path_loss_db", "avg_blocked_walls"]


class BatchInterrupted(Exception):
    """模拟强制中断：调用方不做收尾直接退出（checkpoint 已落盘）。"""


def _atomic_json(path: Path, obj: Any) -> None:
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(obj, ensure_ascii=False, indent=1),
                   encoding="utf-8")
    os.replace(tmp, path)


def default_config(templates, seed=42, dwell_s=3.0, sample_hz=5.0):
    return {"seed": seed, "jobs": [
        {"template": t, "dwell_s": dwell_s, "sample_hz": sample_hz}
        for t in templates]}


def job_request(job: Dict[str, Any], seed: Optional[int]) -> ExperimentRequest:
    """job 或为模板构建参数，或为完整 conditions（自定义/失败隔离用）。"""
    if job.get("conditions"):
        req = ExperimentRequest.model_validate(
            {k: job[k] for k in ("template", "scene_id", "conditions")
             if k in job} | {"seed": job.get("seed", seed),
                             "note": job.get("note", "batch")})
        return req
    return build_experiment(BuildRequest(
        template=job["template"], values=job.get("values"),
        strategies=job.get("strategies"),
        dwell_s=job.get("dwell_s", 3.0), sample_hz=job.get("sample_hz", 5.0),
        seed=job.get("seed", seed)))


class BatchRunner:
    def __init__(self, workdir: Path, config: Optional[Dict[str, Any]] = None):
        self.workdir = Path(workdir)
        self.workdir.mkdir(parents=True, exist_ok=True)
        self.state_path = self.workdir / "batch_state.json"
        if config is None:
            if not self.state_path.exists():
                raise ValueError(f"续跑需已有 batch_state.json：{self.state_path}")
            self.state = json.loads(self.state_path.read_text(encoding="utf-8"))
        else:
            self.state = {
                "created_at": utc_now(), "code_version": code_version(),
                "config": config, "jobs": [
                    {"index": i, "template": job["template"],
                     "status": "PENDING", "experiment_id": None,
                     "error": None}
                    for i, job in enumerate(config["jobs"])],
            }
            self._save_state()
        self.engine: Optional[SimulationEngine] = None

    def _save_state(self):
        self.state["updated_at"] = utc_now()
        _atomic_json(self.state_path, self.state)

    def _open_engine(self, scene_id: str) -> SimulationEngine:
        engine = SimulationEngine()
        engine.history = RunHistory(self.workdir / "vts-runs.sqlite3")
        engine.experiment_dir = self.workdir / "experiments"
        engine.switch_scene(scene_id)
        return engine

    def run(self, interrupt_after_conditions: Optional[int] = None,
            interrupt_after_sim_s: Optional[float] = None,
            max_sim_s_per_job: float = 3600.0) -> Dict[str, Any]:
        seed = self.state["config"].get("seed")
        if seed is not None:
            random.seed(seed)
        completed_conditions = 0
        for job_state, job in zip(self.state["jobs"],
                                  self.state["config"]["jobs"]):
            if job_state["status"] in ("COMPLETED", "FAILED"):
                continue  # 续跑：已结束 job 跳过，不重跑不重计
            try:
                request = job_request(job, seed)
            except Exception as exc:  # 配置错误隔离：记因继续下一 job
                job_state.update(status="FAILED", error=f"配置错误：{exc}")
                self._save_state()
                continue
            engine = self._open_engine(request.scene_id)
            self.engine = engine
            try:
                if job_state.get("experiment_id"):
                    snap = engine.resume_experiment(job_state["experiment_id"])
                else:
                    snap = engine.start_experiment(request)
                    job_state["experiment_id"] = snap["experiment_id"]
                    job_state["status"] = "RUNNING"
                    self._save_state()
                steps = int(max_sim_s_per_job / DT)
                job_steps = 0
                for _ in range(steps):
                    job_steps += 1
                    if (interrupt_after_sim_s is not None
                            and job_steps * DT >= interrupt_after_sim_s):
                        raise BatchInterrupted(
                            f"强制中断（job 仿真 {job_steps * DT:.1f}s，"
                            "条件进行中）")
                    if not engine.experiment.active:
                        break
                    before = len(engine.experiment.results)
                    engine.step(DT)
                    if len(engine.experiment.results) > before:
                        completed_conditions += 1
                        if (interrupt_after_conditions is not None
                                and completed_conditions
                                >= interrupt_after_conditions):
                            # 模拟强制中断：不关 history、不收尾，
                            # checkpoint/events 已逐条件落盘。
                            raise BatchInterrupted(
                                f"强制中断（已完成 {completed_conditions} 条件）")
                exp = engine.experiment
                if exp.active:
                    job_state.update(
                        status="FAILED",
                        error=f"超过单 job 仿真上限 {max_sim_s_per_job}s 未完成")
                else:
                    failed = [r for r in exp.results.values()
                              if r.get("status") == "FAILED"]
                    job_state["status"] = exp.phase
                    job_state["error"] = (
                        f"{len(failed)} 条件失败（已隔离，见汇总 error 列）"
                        if failed else None)
                self._save_state()
            except BatchInterrupted:
                raise
            except Exception as exc:  # job 级失败隔离
                job_state.update(status="FAILED", error=str(exc))
                self._save_state()
            finally:
                # 仅释放 DB 句柄；中断条件 run 保持未结束，续跑重开
                # RunHistory 时标 FAILED 并重跑（与进程被 kill 后重启同口径）。
                try:
                    engine.history.close()
                except Exception:
                    pass
                self.engine = None
        return self.write_summary()

    def collect_rows(self) -> List[Dict[str, Any]]:
        """从各实验 checkpoint 汇总逐条件行（真相源，不靠内存）。"""
        rows = []
        for job_state in self.state["jobs"]:
            exp_id = job_state.get("experiment_id")
            if not exp_id:
                rows.append({"template": job_state["template"],
                             "status": job_state["status"],
                             "error": job_state.get("error"),
                             "experiment_id": None, "condition_id": None})
                continue
            ckpt_path = (self.workdir / "experiments" / exp_id
                         / "checkpoint.json")
            if not ckpt_path.exists():
                rows.append({"template": job_state["template"],
                             "status": "MISSING_CHECKPOINT",
                             "error": f"checkpoint 不存在：{ckpt_path}",
                             "experiment_id": exp_id, "condition_id": None})
                continue
            ckpt = json.loads(ckpt_path.read_text(encoding="utf-8"))
            for result in ckpt.get("results", {}).values():
                rows.append({**result, "experiment_id": exp_id})
        return rows

    def write_summary(self) -> Dict[str, Any]:
        rows = self.collect_rows()
        summary = {
            "generated_at": utc_now(), "code_version": code_version(),
            "seed": self.state["config"].get("seed"),
            "config": self.state["config"], "jobs": self.state["jobs"],
            "conditions": rows,
            "counts": {
                "jobs": len(self.state["jobs"]),
                "conditions": len(rows),
                "completed": sum(1 for r in rows
                                 if r.get("status") == "COMPLETED"),
                "failed": sum(1 for r in rows if r.get("status") == "FAILED"),
            },
            "note": "100 Mbps 仅模型封顶；低质量=SNR<60 dB 演示质量触发门限"
                    "（相对门限，非真实中断）；参数模型假设·未核实",
        }
        _atomic_json(self.workdir / "batch_summary.json", summary)
        buf = io.StringIO(newline="")
        writer = csv.DictWriter(buf, fieldnames=SUMMARY_COLS,
                                extrasaction="ignore")
        writer.writeheader()
        for row in rows:
            writer.writerow(row)
        (self.workdir / "batch_summary.csv").write_text(
            buf.getvalue(), encoding="utf-8")
        return summary


def _load_run_samples(workdir: Path, run_id: str):
    history = RunHistory(workdir / "vts-runs.sqlite3")
    try:
        detail = history.detail(run_id, include_samples=True)
        replay = history.replay(run_id)
        return detail, replay
    finally:
        history.close()


def compare_batches(dir_a: Path, dir_b: Path) -> Dict[str, Any]:
    """同配置同种子两次独立运行对比：轨迹/事件/关键指标 + 误差 + 排除项。"""
    dir_a, dir_b = Path(dir_a), Path(dir_b)
    sum_a = json.loads((dir_a / "batch_summary.json").read_text("utf-8"))
    sum_b = json.loads((dir_b / "batch_summary.json").read_text("utf-8"))
    rows_a = {(r["template"], r["condition_id"]): r
              for r in sum_a["conditions"] if r.get("condition_id")}
    rows_b = {(r["template"], r["condition_id"]): r
              for r in sum_b["conditions"] if r.get("condition_id")}
    metric_keys = ("avg_snr_db", "min_snr_db", "los_ratio", "low_quality_s",
                   "stopped_s", "duration_sim_s", "avg_path_loss_db",
                   "sample_count")
    conditions = []
    max_pose_err = max_snr_err = 0.0
    for key in sorted(set(rows_a) | set(rows_b)):
        a, b = rows_a.get(key), rows_b.get(key)
        entry: Dict[str, Any] = {"template": key[0], "condition_id": key[1],
                                 "present_a": a is not None,
                                 "present_b": b is not None}
        if a and b:
            entry["status_a"], entry["status_b"] = a["status"], b["status"]
            entry["metric_deltas"] = {
                k: (None if a.get(k) is None or b.get(k) is None
                    else round(abs(a[k] - b[k]), 6)) for k in metric_keys}
            if a.get("run_id") and b.get("run_id"):
                det_a, rep_a = _load_run_samples(dir_a, a["run_id"])
                det_b, rep_b = _load_run_samples(dir_b, b["run_id"])
                sa = (det_a or {}).get("samples") or []
                sb = (det_b or {}).get("samples") or []
                entry["samples_a"], entry["samples_b"] = len(sa), len(sb)
                pose_err = snr_err = 0.0
                for x, y in zip(sa, sb):
                    for tid in ("ugv_01", "ugv_02"):
                        for axis in ("x", "y", "z"):
                            pose_err = max(pose_err, abs(
                                x[tid]["pose"][axis] - y[tid]["pose"][axis]))
                        pose_err = max(pose_err, abs(
                            x[tid]["lift_height"] - y[tid]["lift_height"]))
                    if x.get("snr_db") is not None and y.get("snr_db") is not None:
                        snr_err = max(snr_err, abs(x["snr_db"] - y["snr_db"]))
                entry["trajectory_max_pose_err_m"] = round(pose_err, 6)
                entry["trajectory_max_snr_err_db"] = round(snr_err, 6)
                max_pose_err = max(max_pose_err, pose_err)
                max_snr_err = max(max_snr_err, snr_err)
                ev_a = [(e["event_type"], e["sim_time_s"])
                        for e in (rep_a or {}).get("decision_events", [])]
                ev_b = [(e["event_type"], e["sim_time_s"])
                        for e in (rep_b or {}).get("decision_events", [])]
                # 事件仿真时间为引擎绝对时间，两次独立运行起点相同才可比；
                # 类型序列为硬对比，时间差单列。
                entry["decision_event_types_a"] = [t for t, _ in ev_a]
                entry["decision_event_types_b"] = [t for t, _ in ev_b]
                entry["decision_event_types_equal"] = (
                    entry["decision_event_types_a"]
                    == entry["decision_event_types_b"])
                entry["decision_event_time_deltas_s"] = [
                    round(abs(x[1] - y[1]), 3)
                    for x, y in zip(ev_a, ev_b)
                    if x[1] is not None and y[1] is not None]
        conditions.append(entry)
    return {
        "dir_a": str(dir_a), "dir_b": str(dir_b),
        "seed_a": sum_a.get("seed"), "seed_b": sum_b.get("seed"),
        "code_version_a": sum_a.get("code_version"),
        "code_version_b": sum_b.get("code_version"),
        "config_equal": sum_a.get("config") == sum_b.get("config"),
        "conditions": conditions,
        "max_trajectory_pose_err_m": round(max_pose_err, 6),
        "max_trajectory_snr_err_db": round(max_snr_err, 6),
        "exclusions": [
            "run_id / experiment_id（每次运行新生成 UUID，不参与对比）",
            "墙钟时间 started_at/ended_at/timestamp（真实流逝，不可复现）",
            "参数快照中的文件指纹相同才可比，生成时间不比",
            "回放帧 wall_time_s（墙钟）不比，sim_time_s 轨迹参与对比",
            "当前四模板模型无随机项：种子已记录并播种，但无随机源消费它；"
            "一致性来自确定性模型，不宣称随机复现",
        ],
        "note": "误差为两次独立运行逐样本最大绝对差；0 表示逐样本一致",
    }


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="VTS 第 7 步批量实验（无前端）")
    parser.add_argument("--config", help="批量配置 JSON 文件")
    parser.add_argument("--templates", help="逗号分隔模板，如 distance,height,occlusion,mobile")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--dwell-s", type=float, default=3.0)
    parser.add_argument("--sample-hz", type=float, default=5.0)
    parser.add_argument("--workdir", required=True)
    parser.add_argument("--resume", action="store_true", help="同 workdir 续跑")
    parser.add_argument("--interrupt-after-conditions", type=int, default=None,
                        help="完成 N 条件后模拟强制中断（退出码 3，不收尾）")
    parser.add_argument("--interrupt-after-sim-s", type=float, default=None,
                        help="job 仿真 N 秒后模拟强制中断（条件进行中）")
    parser.add_argument("--compare", nargs=2, metavar=("DIR_A", "DIR_B"),
                        help="对比两次批量运行并写 compare.json 到 DIR_B")
    args = parser.parse_args(argv)
    if args.compare:
        result = compare_batches(Path(args.compare[0]), Path(args.compare[1]))
        out = Path(args.compare[1]) / "compare.json"
        _atomic_json(out, result)
        print(json.dumps({k: result[k] for k in (
            "config_equal", "seed_a", "seed_b", "max_trajectory_pose_err_m",
            "max_trajectory_snr_err_db")}, ensure_ascii=False))
        print(f"对比报告：{out}")
        return 0
    if args.resume:
        runner = BatchRunner(Path(args.workdir))
    else:
        if args.config:
            config = json.loads(Path(args.config).read_text(encoding="utf-8"))
        elif args.templates:
            config = default_config(
                [t.strip() for t in args.templates.split(",") if t.strip()],
                seed=args.seed, dwell_s=args.dwell_s,
                sample_hz=args.sample_hz)
        else:
            parser.error("需 --config 或 --templates（或 --resume）")
        runner = BatchRunner(Path(args.workdir), config)
    try:
        summary = runner.run(
            interrupt_after_conditions=args.interrupt_after_conditions,
            interrupt_after_sim_s=args.interrupt_after_sim_s)
    except BatchInterrupted as exc:
        print(f"已强制中断：{exc}（checkpoint 已落盘，可 --resume 续跑）")
        return 3
    print(json.dumps(summary["counts"], ensure_ascii=False))
    for job in summary["jobs"]:
        print(f"{job['template']}: {job['status']} "
              f"experiment={job.get('experiment_id')} error={job.get('error')}")
    print(f"汇总：{Path(args.workdir) / 'batch_summary.json'} / .csv")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
