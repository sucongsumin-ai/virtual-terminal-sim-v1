"""采集数据追溯与断点恢复的单一真相工具。

真相模型（2026-12-12 首单）：
- measurements.jsonl 是最终记录的唯一真相：每点有且仅有一条最终记录
  （qc_flag ∈ OK / DEGRADED / SKIP）。已完成 / 降级 / 跳过状态一律
  从测量日志重建。
- checkpoint.json 只是恢复索引（next_point_index 等），可由测量日志
  重新推导；两者不一致时以测量日志为准，checkpoint 不覆盖日志。
- run_manifest.json 记录代码版本、链路配置指纹与有序计划点，
  使一份数据能自证来源；读不到的版本标 "unknown"，不伪造。
旧格式（无 traceability / 无顶层 synthetic / checkpoint 无降级列表）
一律可读：重建逻辑只依赖 point_id / qc_flag / skip_reason 等旧字段。
"""

from __future__ import annotations

import hashlib
import json
import math
import subprocess
from pathlib import Path
from typing import Any, Dict, List, Optional

FINAL_QC_FLAGS = ("OK", "DEGRADED", "SKIP")
EVENT_LOG_NAME = "events.jsonl"


def git_code_info(repo_root: str | Path) -> Dict[str, Any]:
    """实际代码提交与未提交修改标记；读不到标 unknown，不伪造。"""
    root = str(repo_root)
    try:
        commit = subprocess.run(
            ["git", "-C", root, "rev-parse", "HEAD"],
            capture_output=True, text=True, timeout=10, check=True).stdout.strip()
        status = subprocess.run(
            ["git", "-C", root, "status", "--porcelain"],
            capture_output=True, text=True, timeout=10, check=True).stdout
        branch = subprocess.run(
            ["git", "-C", root, "rev-parse", "--abbrev-ref", "HEAD"],
            capture_output=True, text=True, timeout=10, check=True).stdout.strip()
        return {"commit": commit or "unknown", "branch": branch or "unknown",
                "dirty": bool(status.strip())}
    except Exception:
        return {"commit": "unknown", "branch": "unknown", "dirty": "unknown"}


def link_config_info(path: str | Path,
                     collector_rf: Optional[Dict[str, Any]] = None,
                     auto_mast_config: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    """统一参数快照：指纹+数值+来源类别/核实状态（第 8 步）。

    旧字段 path/sha256/params 保持兼容。生效参数以 link_config.json 为
    唯一源；若同进程后端已加载参数（缓存），以实际加载指纹/数值为准，
    文件已改未重启时标 params_stale=true；无法得知后端加载指纹时
    params_stale=None 且 params_stale_known=false，不静默假装未过期。
    采集器 rf 仅记录元数据，不驱动链路模型，参与同名漂移检测。
    """
    p = Path(path)
    try:
        raw = p.read_bytes()
        data = json.loads(raw.decode("utf-8"))
        file_sha = hashlib.sha256(raw).hexdigest()
    except Exception:
        return {"path": "backend/link_config.json", "sha256": "unknown",
                "params": {}, "params_stale": None, "params_stale_known": False}
    config, config_sha, loaded_sha = data, file_sha, None
    try:
        from backend.engine.link_model import loaded_link_config_state
        state = loaded_link_config_state()
        if state:
            config = state["config"]
            loaded_sha = state["loaded_sha256"]
            config_sha = loaded_sha
    except Exception:
        pass
    try:
        from backend.engine.link_params import build_parameter_snapshot
        return build_parameter_snapshot(
            config=config, config_sha256=config_sha,
            file_sha256=file_sha, loaded_sha256=loaded_sha,
            collector_rf=collector_rf,
            collector_rf_source="采集任务 rf（记录元数据，不驱动链路模型）"
            if collector_rf else None,
            auto_mast_config=auto_mast_config,
            registry_path=p.parent / "link_param_registry.json")
    except Exception:
        snapshot = {k: v for k, v in config.items()
                    if not k.startswith("_") and isinstance(v, (int, float, str, bool))}
        return {"path": "backend/link_config.json", "sha256": config_sha,
                "params": snapshot, "file_sha256": file_sha,
                "loaded_sha256": loaded_sha,
                "params_stale": (loaded_sha != file_sha) if loaded_sha else None,
                "params_stale_known": loaded_sha is not None}


def planned_points(task: Dict[str, Any]) -> List[Dict[str, Any]]:
    """有序计划点 ID/坐标（与状态机 point_id 缺省规则一致）。"""
    out = []
    for i, pt in enumerate(task.get("points", [])):
        out.append({
            "index": i,
            "point_id": pt.get("point_id", f"P{i + 1:03d}"),
            "x": pt.get("x"), "y": pt.get("y"),
            "yaw_deg": pt.get("yaw_deg", 0.0),
            "mast_height_m": pt.get("mast_height_m"),
        })
    return out


def read_measurements(path: str | Path) -> tuple[List[Dict[str, Any]], bool]:
    """读 measurements.jsonl；返回 (记录列表, 是否有撕裂尾行)。

    断电/强杀可能留下半行 JSON：只忽略尾部撕裂行，中间坏行也跳过
    并标记（不静默当作不存在的最终记录由调用方决定）。
    """
    p = Path(path)
    if not p.exists():
        return [], False
    records: List[Dict[str, Any]] = []
    torn = False
    for line in p.read_text(encoding="utf-8", errors="replace").splitlines():
        if not line.strip():
            continue
        try:
            records.append(json.loads(line))
        except json.JSONDecodeError:
            torn = True
    return records, torn


def read_events(path: str | Path) -> tuple[List[Dict[str, Any]], bool]:
    """读 events.jsonl；返回 (事件列表, 是否有撕裂/坏行)。

    事件日志只承载全程统计事件（重试、停稳样本、会话与不完整标记），
    不承载最终点位结局——最终结局的唯一真相仍是 measurements.jsonl。
    """
    p = Path(path)
    if not p.exists():
        return [], False
    events: List[Dict[str, Any]] = []
    torn = False
    for line in p.read_text(encoding="utf-8", errors="replace").splitlines():
        if not line.strip():
            continue
        try:
            rec = json.loads(line)
        except json.JSONDecodeError:
            torn = True
            continue
        if isinstance(rec, dict):
            events.append(rec)
        else:
            torn = True
    return events, torn


def settle_p95_wall_s(durations_wall_s: List[float]) -> float:
    """既有停稳 P95 定义（不改口径）：升序后取 ceil(0.95*n)-1 下标，
    单位墙钟秒，四舍五入到 2 位小数；无样本为 0.0。"""
    if not durations_wall_s:
        return 0.0
    ordered = sorted(durations_wall_s)
    return round(ordered[max(0, math.ceil(0.95 * len(ordered)) - 1)], 2)


def summarize_statistics(events: List[Dict[str, Any]], *,
                         extra_incomplete_reasons: Optional[List[str]] = None,
                         torn_tail: bool = False) -> Dict[str, Any]:
    """按稳定 event_id 去重后重算全程 retries_total 与停稳 P95。

    - retries_total 沿用既有定义：失败 attempt 总数（含最终导致 SKIP 的
      那次失败，事件以 will_retry 区分是否真的再试）；每笔计数失败一条
      retry 事件。
    - 停稳样本沿用既有定义：SETTLE 判定通过的尝试一条 settle_sample
      事件，用时为墙钟秒（duration_wall_s，duration_unit=wall_second）；
      中断时未完成的停稳/测量不产生样本。P95 对全程样本一次计算，
      不平均分段 P95，进程停机时间不进任何样本。
    - 同一 event_id 重放只计首条；同 ID 不同内容、seq 缺口/冲突、
      缺 event_id、撕裂尾行、显式不完整标记都会令统计标不完整，
      已确认部分保留，不补猜缺失部分。
    """
    reasons: List[str] = []

    def _flag(reason: str) -> None:
        if reason and reason not in reasons:
            reasons.append(reason)

    for reason in extra_incomplete_reasons or []:
        _flag(str(reason))
    if torn_tail:
        _flag("event_log_torn_or_bad_line")

    seen: Dict[str, Dict[str, Any]] = {}
    seq_owner: Dict[int, str] = {}
    retries = 0
    settle_durations: List[float] = []
    for ev in events:
        event_id = ev.get("event_id")
        if not event_id:
            _flag("event_missing_event_id")
            continue
        if event_id in seen:
            if seen[event_id] != ev:
                _flag("event_id_conflict")
            continue  # 同事件重放：不重计
        seen[event_id] = ev
        seq = ev.get("seq")
        if isinstance(seq, int):
            owner = seq_owner.get(seq)
            if owner is not None and owner != event_id:
                _flag("event_seq_conflict")
            seq_owner.setdefault(seq, event_id)
        else:
            _flag("event_missing_seq")
        etype = ev.get("event_type")
        if etype == "retry":
            retries += 1
        elif etype == "settle_sample":
            dur = ev.get("duration_wall_s")
            if isinstance(dur, (int, float)) and dur >= 0:
                settle_durations.append(float(dur))
            else:
                _flag("settle_sample_missing_duration")
        elif etype in ("session_started", "statistics_incomplete"):
            for reason in ev.get("statistics_incomplete_reasons") or []:
                _flag(str(reason))
    if seq_owner:
        expected = set(range(0, max(seq_owner) + 1))
        if set(seq_owner) != expected:
            _flag("event_seq_gap")
    return {
        "retries_total": retries,
        "settle_sample_count": len(settle_durations),
        "settle_times_wall_s": settle_durations,
        "settle_p95_s": settle_p95_wall_s(settle_durations),
        "settle_p95_unit": "wall_second",
        "statistics_complete": not reasons,
        "statistics_incomplete_reasons": reasons,
        "statistics_source": EVENT_LOG_NAME,
        "event_count": len(seen),
    }


def final_outcomes(records: List[Dict[str, Any]]) -> Dict[str, Dict[str, Any]]:
    """每点最终结局（首条最终记录为准，后续重复最终记录不覆盖）。"""
    outcomes: Dict[str, Dict[str, Any]] = {}
    for rec in records:
        pid = rec.get("point_id")
        if pid and rec.get("qc_flag") in FINAL_QC_FLAGS and pid not in outcomes:
            outcomes[pid] = rec
    return outcomes


def reconstruct_resume(run_dir: str | Path,
                       planned_ids: List[str]) -> Optional[Dict[str, Any]]:
    """从测量日志（真相）+ checkpoint（索引）重建恢复状态。

    无测量日志且无 checkpoint 时返回 None（新任务）。
    next_point_index = 第一个尚无最终结局的计划点下标；
    全部完成时为 len(planned_ids)。
    """
    run_dir = Path(run_dir)
    records, torn = read_measurements(run_dir / "measurements.jsonl")
    ckpt_path = run_dir / "checkpoint.json"
    ckpt: Dict[str, Any] = {}
    if ckpt_path.exists():
        try:
            ckpt = json.loads(ckpt_path.read_text(encoding="utf-8"))
        except json.JSONDecodeError:
            ckpt = {}
    events_path = run_dir / EVENT_LOG_NAME
    events, events_torn = read_events(events_path)
    if not records and not ckpt and not events:
        return None
    # 旧 run / 断档：已有最终记录或 checkpoint 却无事件日志，前半段
    # 重试与停稳样本无法确认——标统计不完整，保留可用部分，不补猜。
    extra_reasons = []
    if (records or ckpt) and not events_path.exists():
        extra_reasons.append("legacy_run_without_event_log")
    statistics = summarize_statistics(
        events, extra_incomplete_reasons=extra_reasons,
        torn_tail=events_torn)
    outcomes = final_outcomes(records)
    completed = [pid for pid in planned_ids
                 if outcomes.get(pid, {}).get("qc_flag") in ("OK", "DEGRADED")]
    degraded = [pid for pid in planned_ids
                if outcomes.get(pid, {}).get("qc_flag") == "DEGRADED"]
    skipped = [pid for pid in planned_ids
               if outcomes.get(pid, {}).get("qc_flag") == "SKIP"]
    skip_reasons = {pid: outcomes[pid].get("skip_reason") for pid in skipped}
    # 旧 checkpoint 可能记了日志里没有的跳过原因（旧顺序先写 checkpoint
    # 后写日志时强杀）：仅补原因，不凭 checkpoint 造最终结局。
    for pid, reason in (ckpt.get("skip_reasons") or {}).items():
        skip_reasons.setdefault(pid, reason)
    next_index = len(planned_ids)
    for i, pid in enumerate(planned_ids):
        if pid not in outcomes:
            next_index = i
            break
    return {
        "next_point_index": next_index,
        "completed_point_ids": completed,
        "degraded_point_ids": degraded,
        "skipped_point_ids": skipped,
        "skip_reasons": skip_reasons,
        "final_outcomes": {pid: rec.get("qc_flag") for pid, rec in outcomes.items()},
        "torn_tail": torn,
        "truth_source": "measurements.jsonl",
        "statistics": statistics,
        "_final_records": [outcomes[pid] for pid in planned_ids if pid in outcomes],
    }
