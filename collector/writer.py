"""RunWriter：三层落盘（方案 §3.4，唯一一套格式）。

runs/<run_id>/ 下：
- run_manifest.json（任务级元数据，含 clock_source/clock_locked、error_injection、
  battery、rf、动态杆臂、地图校验和）
- measurements.jsonl（每点一次一行：点级字段 + 嵌入的逐样本链路行）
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
        self.odom_path = self.run_dir / "odom_50hz.csv"
        self.checkpoint_path = self.run_dir / "checkpoint.json"
        self.gzip_odom = gzip_odom
        self.manifest: Dict[str, Any] = dict(manifest)
        self.manifest.setdefault("run_id", run_id)
        self.manifest.setdefault("schema_version", 1)
        self.manifest.setdefault("created_at_utc", utc_now_iso())
        self._lock = threading.Lock()
        self._meas_lock = threading.Lock()
        self._odom_buf: List[str] = []
        self._odom_frames_since_flush = 0
        self._odom_total = 0
        self._odom_started = False
        self._write_manifest()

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
    def append_measurement(self, record: Dict[str, Any]) -> None:
        with self._meas_lock:
            with self.measurements_path.open("a", encoding="utf-8") as fh:
                fh.write(json.dumps(record, ensure_ascii=False) + "\n")

    def fsync_measurements(self) -> None:
        with self._meas_lock:
            if self.measurements_path.exists():
                import os
                fd = os.open(self.measurements_path, os.O_RDWR)
                try:
                    os.fsync(fd)
                finally:
                    os.close(fd)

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
        (self.run_dir / meta_name).write_text(
            json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")
        (self.run_dir / data_name).write_bytes(data)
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
