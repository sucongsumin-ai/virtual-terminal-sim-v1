"""RunWriter：三层落盘（方案 §3.4，唯一一套格式）。

runs/<run_id>/ 下：
- run_manifest.json（任务级元数据，含 clock_source/clock_locked、error_injection、
  battery、rf、动态杆臂、地图校验和）
- measurements.jsonl（每点一次一行：点级字段 + 嵌入的逐样本链路行；
  最终点位结局的唯一真相）
- events.jsonl（全程统计事件日志：每笔计数失败 retry、每个通过的停稳
  样本 settle_sample、会话与统计不完整标记；稳定 event_id 去重，
  断点恢复后据此重算 retries_total 与停稳 P95，不承载最终结局）
- odom_50hz.csv（固定列，批量刷盘每 5 s 或 256 帧；完成后可 gzip 为 .csv.gz，
  以压缩版为准，不与原始 .csv 同时保留两份）
- SigMF（.sigmf-meta / .sigmf-data，每点每次 attempt 一对）
不用 Parquet、不装 pyarrow。检查点原子写（临时文件 + rename + fsync）。
"""

from __future__ import annotations

import gzip
import hashlib
import json
import shutil
import threading
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Dict, List, Optional

from collector.traceability import EVENT_LOG_NAME, summarize_statistics

ODOM_HEADER = ("timestamp_mono_ms,timestamp_utc_ms,clock_offset_ms,x,y,yaw_deg,"
               "linear_vel_mps,angular_vel_radps,covariance_trace_m2,localization_status")


def utc_now_iso() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds").replace("+00:00", "Z")


class RunWriter:
    def __init__(self, run_root: str | Path, run_id: str, manifest: Dict[str, Any],
                 gzip_odom: bool = True) -> None:
        self.run_id = run_id
        self.run_dir = Path(run_root) / run_id
        self.run_dir.mkdir(parents=True, exist_ok=True)
        self.manifest_path = self.run_dir / "run_manifest.json"
        self.measurements_path = self.run_dir / "measurements.jsonl"
        self.events_path = self.run_dir / EVENT_LOG_NAME
        self.odom_path = self.run_dir / "odom_50hz.csv"
        self.checkpoint_path = self.run_dir / "checkpoint.json"
        self.gzip_odom = gzip_odom
        # 旧 run / 断档判定必须在本次写 manifest 之前取：已有 manifest /
        # 测量日志 / checkpoint 却没有事件日志，说明前半段统计事件
        # 无从确认（旧代码或日志丢失），标统计不完整，不补猜。
        self._preexisting_run = (self.manifest_path.exists()
                                 or self.measurements_path.exists()
                                 or self.checkpoint_path.exists())
        self._had_event_log = self.events_path.exists()
        self.manifest: Dict[str, Any] = dict(manifest)
        # 续跑同一 run：保留原 manifest 的追溯字段与创建时间，
        # 不让恢复进程把代码版本/计划点改写成恢复时刻的值。
        if self.manifest_path.exists():
            try:
                old = json.loads(self.manifest_path.read_text(encoding="utf-8"))
            except (json.JSONDecodeError, OSError):
                old = {}
            for key in ("traceability", "planned_points", "created_at_utc"):
                if key in old:
                    self.manifest[key] = old[key]
        self.manifest.setdefault("run_id", run_id)
        self.manifest.setdefault("schema_version", 1)
        self.manifest.setdefault("created_at_utc", utc_now_iso())
        # 最终记录幂等：启动时从已有测量日志载入已有最终结局的点，
        # 同一点的最终记录只写一次（断电在日志与 checkpoint 之间也不重复）。
        self._final_point_ids: set = set()
        self._load_existing_finals()
        self._lock = threading.Lock()
        self._meas_lock = threading.Lock()
        self._event_lock = threading.Lock()
        self._events: List[Dict[str, Any]] = []
        self._event_ids: set = set()
        self._next_event_seq = 0
        self._event_incomplete_reasons: List[str] = []
        if self._preexisting_run and not self._had_event_log:
            self._event_incomplete_reasons.append(
                "legacy_run_without_event_log")
        self._load_existing_events()
        self._odom_buf: List[str] = []
        self._odom_frames_since_flush = 0
        self._odom_total = 0
        # 续跑同一 run：已有轨迹不截断。已有 .csv 直接续写；
        # 只有 .csv.gz（已 finalize 后再续）先解压回 .csv 再续写。
        gz_path = self.run_dir / "odom_50hz.csv.gz"
        if not self.odom_path.exists() and gz_path.exists():
            with gzip.open(gz_path, "rb") as src, self.odom_path.open("wb") as dst:
                shutil.copyfileobj(src, dst)
            gz_path.unlink()
        self._odom_started = (self.odom_path.exists()
                              and self.odom_path.stat().st_size > 0)
        self._write_manifest()
        # 会话标记：证明事件日志自本段起连续记录；若本段发现旧 run /
        # 撕裂尾行，不完整原因随会话事件持久化，后续恢复不会误报完整。
        self.append_event({
            "event_type": "session_started",
            "resumed_existing_run": self._preexisting_run,
            "statistics_incomplete_reasons":
                list(self._event_incomplete_reasons),
        })

    # -- manifest --
    def _atomic_write_json(self, path: Path, obj: Dict[str, Any]) -> None:
        tmp = path.with_suffix(path.suffix + ".tmp")
        with tmp.open("w", encoding="utf-8") as fh:
            json.dump(obj, fh, ensure_ascii=False, indent=2)
            fh.flush()
            import os
            os.fsync(fh.fileno())
        tmp.replace(path)

    def _write_manifest(self) -> None:
        self._atomic_write_json(self.manifest_path, self.manifest)

    def update_manifest(self, **fields: Any) -> None:
        with self._lock:
            self.manifest.update(fields)
            self._write_manifest()

    # -- measurements --
    def _load_existing_finals(self) -> None:
        if not self.measurements_path.exists():
            return
        raw = self.measurements_path.read_bytes()
        lines = raw.split(b"\n")
        valid_end = 0
        offset = 0
        for line in lines:
            offset += len(line) + 1
            if not line.strip():
                valid_end = min(offset, len(raw))
                continue
            try:
                rec = json.loads(line.decode("utf-8"))
            except (json.JSONDecodeError, UnicodeDecodeError):
                break  # 撕裂尾行：截断到上一条完整记录之后
            valid_end = min(offset, len(raw))
            if rec.get("qc_flag") in ("OK", "DEGRADED", "SKIP") and rec.get("point_id"):
                self._final_point_ids.add(rec["point_id"])
        if valid_end < len(raw):
            with self.measurements_path.open("r+b") as fh:
                fh.truncate(valid_end)

    def append_measurement(self, record: Dict[str, Any]) -> bool:
        """追加最终记录；同点已有最终记录则拒绝重复并返回 False。"""
        with self._meas_lock:
            pid = record.get("point_id")
            is_final = record.get("qc_flag") in ("OK", "DEGRADED", "SKIP")
            if is_final and pid in self._final_point_ids:
                return False
            with self.measurements_path.open("a", encoding="utf-8") as fh:
                fh.write(json.dumps(record, ensure_ascii=False) + "\n")
                fh.flush()
                import os
                os.fsync(fh.fileno())
            if is_final and pid:
                self._final_point_ids.add(pid)
            return True

    def fsync_measurements(self) -> None:
        with self._meas_lock:
            if self.measurements_path.exists():
                import os
                fd = os.open(self.measurements_path, os.O_RDWR)
                try:
                    os.fsync(fd)
                finally:
                    os.close(fd)

    # -- 全程统计事件日志（events.jsonl）--
    def _load_existing_events(self) -> None:
        if not self.events_path.exists():
            return
        raw = self.events_path.read_bytes()
        lines = raw.split(b"\n")
        valid_end = 0
        offset = 0
        torn = False
        for line in lines:
            offset += len(line) + 1
            if not line.strip():
                valid_end = min(offset, len(raw))
                continue
            try:
                rec = json.loads(line.decode("utf-8"))
                if not isinstance(rec, dict):
                    raise ValueError("event is not an object")
            except (json.JSONDecodeError, UnicodeDecodeError, ValueError):
                torn = True
                break  # 撕裂尾行：截断到上一条完整事件之后
            valid_end = min(offset, len(raw))
            self._events.append(rec)
            if rec.get("event_id"):
                self._event_ids.add(rec["event_id"])
            if isinstance(rec.get("seq"), int):
                self._next_event_seq = max(self._next_event_seq,
                                           rec["seq"] + 1)
        if torn:
            if "event_log_torn_tail_truncated" not in \
                    self._event_incomplete_reasons:
                self._event_incomplete_reasons.append(
                    "event_log_torn_tail_truncated")
            if valid_end < len(raw):
                with self.events_path.open("r+b") as fh:
                    fh.truncate(valid_end)

    def append_event(self, event: Dict[str, Any]) -> Optional[Dict[str, Any]]:
        """追加统计事件并 fsync；同 event_id 重放拒绝重复并返回 None。

        正常调用不传 event_id/seq：由 writer 按已有日志的下一序号分配
        稳定标识 f"{run_id}:evt-{seq:06d}"，恢复后新事件序号续增，
        与中断前事件天然区分；重放同一条已落盘事件则同 ID 去重。
        """
        with self._event_lock:
            rec = dict(event)
            event_id = rec.get("event_id")
            if event_id and event_id in self._event_ids:
                return None
            if not isinstance(rec.get("seq"), int):
                rec["seq"] = self._next_event_seq
            if not event_id:
                rec["event_id"] = f"{self.run_id}:evt-{rec['seq']:06d}"
                if rec["event_id"] in self._event_ids:
                    return None
            rec.setdefault("run_id", self.run_id)
            rec.setdefault("timestamp_utc", utc_now_iso())
            with self.events_path.open("a", encoding="utf-8") as fh:
                fh.write(json.dumps(rec, ensure_ascii=False) + "\n")
                fh.flush()
                import os
                os.fsync(fh.fileno())
            self._events.append(rec)
            self._event_ids.add(rec["event_id"])
            self._next_event_seq = max(self._next_event_seq, rec["seq"] + 1)
            return rec

    @property
    def events(self) -> List[Dict[str, Any]]:
        return [dict(e) for e in self._events]

    def statistics_summary(self) -> Dict[str, Any]:
        """从持久化事件日志重算全程统计（恢复与连续运行同一口径）。"""
        return summarize_statistics(
            self._events,
            extra_incomplete_reasons=list(self._event_incomplete_reasons))

    def measurement_count(self) -> int:
        if not self.measurements_path.exists():
            return 0
        with self.measurements_path.open(encoding="utf-8") as fh:
            return sum(1 for _ in fh)

    # -- odom --
    def append_odom(self, pose: Dict[str, Any], clock_offset_ms: float) -> None:
        row = (f"{int(pose['timestamp_mono_ms'])},{int(pose['timestamp_utc_ms'])},"
               f"{int(round(clock_offset_ms))},{pose['x']:.6f},{pose['y']:.6f},"
               f"{pose['yaw']:.6f},{pose.get('linear_vel', 0.0):.6f},"
               f"{pose.get('angular_vel', 0.0):.6f},{pose.get('covariance_trace', 0.0):.6f},"
               f"{pose.get('localization_status', 'OK')}")
        with self._lock:
            if not self._odom_started:
                with self.odom_path.open("w", encoding="utf-8") as fh:
                    fh.write(ODOM_HEADER + "\n")
                self._odom_started = True
            self._odom_buf.append(row)
            self._odom_frames_since_flush += 1
            self._odom_total += 1
            if self._odom_frames_since_flush >= 256:
                self._flush_odom_locked()

    def flush_odom(self) -> None:
        with self._lock:
            self._flush_odom_locked()

    def _flush_odom_locked(self) -> None:
        if not self._odom_buf:
            return
        with self.odom_path.open("a", encoding="utf-8") as fh:
            fh.write("\n".join(self._odom_buf) + "\n")
            fh.flush()
            import os
            os.fsync(fh.fileno())
        self._odom_buf.clear()
        self._odom_frames_since_flush = 0

    def finalize_odom(self) -> Optional[str]:
        """刷盘并 gzip：返回最终轨迹文件相对路径（以 .csv.gz 为准）。"""
        self.flush_odom()
        if not self.gzip_odom or not self.odom_path.exists():
            return "odom_50hz.csv" if self.odom_path.exists() else None
        gz_path = self.run_dir / "odom_50hz.csv.gz"
        with self.odom_path.open("rb") as src, gzip.open(gz_path, "wb") as dst:
            shutil.copyfileobj(src, dst)
        self.odom_path.unlink()  # 不与原始 .csv 同时保留两份
        return "odom_50hz.csv.gz"

    # -- SigMF --
    def write_sigmf(self, point_id: str, attempt: int, meta: Dict[str, Any],
                    data: bytes) -> Dict[str, str]:
        meta_name = f"{point_id}_{attempt}.sigmf-meta"
        data_name = f"{point_id}_{attempt}.sigmf-data"
        # 原子写：强杀不留下半个 SigMF 被最终记录引用。
        for name, payload in ((meta_name, json.dumps(
                meta, ensure_ascii=False, indent=2).encode("utf-8")),
                              (data_name, data)):
            tmp = self.run_dir / (name + ".tmp")
            tmp.write_bytes(payload)
            tmp.replace(self.run_dir / name)
        return {"meta_file": meta_name, "data_file": data_name}

    # -- 检查点（断点恢复，方案 §3.2）--
    def write_checkpoint(self, state: Dict[str, Any]) -> None:
        self._atomic_write_json(self.checkpoint_path, state)

    def load_checkpoint(self) -> Optional[Dict[str, Any]]:
        if not self.checkpoint_path.exists():
            return None
        return json.loads(self.checkpoint_path.read_text(encoding="utf-8"))

    def result_path(self) -> Path:
        return self.run_dir / "result.json"

    def write_result(self, metadata: Dict[str, Any]) -> None:
        self._atomic_write_json(self.result_path(), metadata)

    @property
    def odom_total(self) -> int:
        return self._odom_total
