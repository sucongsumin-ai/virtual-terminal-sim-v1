"""Persistent simulator task outcomes and measurement samples."""

import csv
import io
import json
import sqlite3
import os
from contextlib import closing
from datetime import datetime, timezone
from pathlib import Path
from queue import Empty, Full, Queue
from threading import Lock, RLock, Thread
from uuid import uuid4

from backend.engine.task_summary import clean_message


ACTIVE = ("PLANNING", "LOWERING", "MOVING", "ALIGNING", "COLLECTING", "NEXT_POINT", "RUNNING", "AUTH_PENDING")


def claim_database(path):
    # Keep the lock file in place so all processes lock the same inode.
    handle = path.with_name(path.name + ".lock").open("a+b")
    try:
        if os.name == "nt":
            import msvcrt
            handle.seek(0)
            msvcrt.locking(handle.fileno(), msvcrt.LK_NBLCK, 1)
        else:
            import fcntl
            fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError as exc:
        handle.close()
        raise RuntimeError(f"运行记录数据库已有实例占用：{path}") from exc
    return handle


def utc_now():
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


class RunHistory:
    def __init__(self, path):
        self.lock = RLock()
        self.sample_lock = Lock()
        self.sampling_runs = set()
        self.sample_errors = {}
        self.deferred_transitions = {}
        self.pending = Queue(maxsize=256)
        self.path = None if str(path) == ":memory:" else Path(path).resolve()
        self.memory_uri = f"file:vts-runs-{uuid4().hex}?mode=memory&cache=shared" if not self.path else None
        self.owner = claim_database(self.path) if self.path else None
        self.db = None
        try:
            self.db = sqlite3.connect(self.path or self.memory_uri, uri=not self.path,
                                      check_same_thread=False, timeout=1)
            self._install()
        except BaseException:
            try:
                if self.db is not None:
                    self.db.close()
            finally:
                if self.owner:
                    self.owner.close()
            raise
        self.writer = Thread(target=self._write_samples, name="vts-sample-writer", daemon=True)
        self.writer.start()

    def _install(self):
        self.db.row_factory = sqlite3.Row
        self.db.executescript("""
            PRAGMA journal_mode=WAL;
            PRAGMA foreign_keys=ON;
            CREATE TABLE IF NOT EXISTS runs (
                run_id TEXT PRIMARY KEY, source TEXT NOT NULL, external_task_id TEXT,
                task_type TEXT NOT NULL, scene TEXT NOT NULL, nodes TEXT NOT NULL,
                status TEXT NOT NULL, started_at TEXT NOT NULL, ended_at TEXT,
                summary TEXT NOT NULL DEFAULT '{}'
            );
            CREATE TABLE IF NOT EXISTS events (
                id INTEGER PRIMARY KEY, run_id TEXT NOT NULL REFERENCES runs(run_id),
                timestamp TEXT NOT NULL, status TEXT NOT NULL, message TEXT NOT NULL
            );
            CREATE TABLE IF NOT EXISTS samples (
                id INTEGER PRIMARY KEY, run_id TEXT NOT NULL REFERENCES runs(run_id),
                payload TEXT NOT NULL
            );
            CREATE INDEX IF NOT EXISTS events_run ON events(run_id, id);
            CREATE INDEX IF NOT EXISTS samples_run ON samples(run_id, id);
            CREATE INDEX IF NOT EXISTS runs_started ON runs(started_at DESC, run_id DESC);
        """)
        pending = self.db.execute("SELECT run_id FROM runs WHERE ended_at IS NULL").fetchall()
        for row in pending:
            self.transition(row["run_id"], "FAILED", "仿真后端重启，未完成任务已中断")

    def start(self, source, task_type, scene, nodes, external_task_id=None, status="RUNNING"):
        run_id, stamp = uuid4().hex, utc_now()
        with self.lock, self.db:
            self.db.execute(
                "INSERT INTO runs VALUES (?, ?, ?, ?, ?, ?, ?, ?, NULL, '{}')",
                (run_id, source, external_task_id, task_type, scene, json.dumps(nodes), status, stamp),
            )
            self.db.execute("INSERT INTO events(run_id,timestamp,status,message) VALUES (?,?,?,?)",
                            (run_id, stamp, status, "任务已登记"))
        if task_type == "dual_ugv_collect" and status in ACTIVE:
            with self.sample_lock:
                self.sampling_runs.add(run_id)
        return run_id

    def transition(self, run_id, status, message="", summary=None, *, task_id=None):
        if status not in ACTIVE:
            self.seal_samples(run_id)
        stamp = utc_now()
        with self.lock, self.db:
            row = self.db.execute("SELECT status,started_at,task_type,external_task_id FROM runs WHERE run_id=? AND ended_at IS NULL",
                                  (run_id,)).fetchone()
            if row is None:
                return
            message = clean_message(message, task_id or row["external_task_id"])
            if status not in ACTIVE:
                elapsed = (datetime.fromisoformat(stamp) - datetime.fromisoformat(row["started_at"])).total_seconds()
                data = {"duration_s": max(0, elapsed), "sample_count": 0, **(summary or {})}
                if row["task_type"] == "dual_ugv_collect":
                    metrics = self.db.execute("""
                        SELECT COUNT(*) AS sample_count, AVG(los = 'LoS') AS los_ratio,
                               AVG(aligned) AS aligned_ratio,
                               AVG(rate_mbps) AS avg_rate_mbps,
                               AVG(shannon_uncapped_mbps) AS avg_shannon_uncapped_mbps,
                               AVG(path_loss_db) AS avg_path_loss_db,
                               AVG(snr_db) AS avg_snr_db,
                               AVG(blocked_walls) AS avg_blocked_walls,
                               (TOTAL(error_a) + TOTAL(error_b)) /
                                   NULLIF(COUNT(error_a) + COUNT(error_b), 0) AS mean_alignment_error_deg
                        FROM (SELECT json_extract(payload, '$.los_status') AS los,
                                     json_extract(payload, '$.is_aligned') AS aligned,
                                     json_extract(payload, '$.rate_mbps') AS rate_mbps,
                                     json_extract(payload, '$.shannon_uncapped_mbps') AS shannon_uncapped_mbps,
                                     json_extract(payload, '$.path_loss_db') AS path_loss_db,
                                     json_extract(payload, '$.snr_db') AS snr_db,
                                     json_extract(payload, '$.blocked_walls') AS blocked_walls,
                                     json_extract(payload, '$.angle_error_deg.ugv_01') AS error_a,
                                     json_extract(payload, '$.angle_error_deg.ugv_02') AS error_b
                              FROM samples WHERE run_id=?)
                    """, (run_id,)).fetchone()
                    data.update(dict(metrics))
                    duration = data.get("elapsed_sim_s", data["duration_s"])
                    parts = [message, f"耗时 {duration:.1f}s", f"采样 {data['sample_count']} 条"]
                    if data["los_ratio"] is not None:
                        parts.append(f"视距占比 {data['los_ratio']:.0%}")
                    if data["avg_path_loss_db"] is not None:
                        parts.append(f"平均路损 {data['avg_path_loss_db']:.1f} dB")
                    if data["avg_snr_db"] is not None:
                        parts.append(f"平均 SNR {data['avg_snr_db']:.1f} dB")
                    if data["avg_rate_mbps"] is not None:
                        parts.append(f"平均速率 {data['avg_rate_mbps']:.0f} Mbps（理论上限）")
                    if data.get("avg_shannon_uncapped_mbps") is not None:
                        parts.append(f"香农理论值（未封顶）{data['avg_shannon_uncapped_mbps']:.0f} Mbps")
                    if data["avg_blocked_walls"] is not None:
                        parts.append(f"平均穿墙数 {data['avg_blocked_walls']:.1f} 堵")
                    if data["mean_alignment_error_deg"] is not None:
                        parts.append(f"平均对齐误差 {data['mean_alignment_error_deg']:.2f}°")
                    message = " · ".join(part for part in parts if part)
                data["message"] = clean_message(data.get("message") or message, task_id or row["external_task_id"])
                self.db.execute("UPDATE runs SET status=?,ended_at=?,summary=? WHERE run_id=?",
                                (status, stamp, json.dumps(data), run_id))
            else:
                self.db.execute("UPDATE runs SET status=? WHERE run_id=?", (status, run_id))
            self.db.execute("INSERT INTO events(run_id,timestamp,status,message) VALUES (?,?,?,?)",
                            (run_id, stamp, status, message))

    def sample(self, run_id, payload):
        with self.sample_lock:
            if run_id not in self.sampling_runs:
                raise ValueError("采集记录已结束或不存在")
            if run_id in self.sample_errors:
                raise sqlite3.OperationalError(self.sample_errors[run_id])
            try:
                self.pending.put_nowait((run_id, json.dumps(payload, allow_nan=False)))
            except Full as exc:
                raise sqlite3.OperationalError("采样写入队列已满") from exc

    def _write_samples(self):
        while True:
            try:
                first = self.pending.get(timeout=0.5)
            except Empty:
                self._retry_transitions()
                continue
            if first is None:
                self.pending.task_done()
                self._retry_transitions()
                return
            batch = [first]
            while len(batch) < 32:
                try:
                    batch.append(self.pending.get_nowait())
                except Empty:
                    break
            try:
                with self.lock, self.db:
                    self.db.executemany(
                        "INSERT INTO samples(run_id,payload) SELECT run_id,? FROM runs "
                        "WHERE run_id=? AND ended_at IS NULL",
                        ((payload, run_id) for run_id, payload in batch),
                    )
            except sqlite3.Error as exc:
                with self.sample_lock:
                    for run_id, _ in batch:
                        self.sample_errors[run_id] = str(exc)
            finally:
                for _ in batch:
                    self.pending.task_done()

    def defer_transition(self, run_id, status, message, summary=None):
        with self.sample_lock:
            self.deferred_transitions[run_id] = (status, message, summary)

    def _retry_transitions(self):
        with self.sample_lock:
            pending = list(self.deferred_transitions.items())
        for run_id, update in pending:
            try:
                self.transition(run_id, *update)
            except sqlite3.Error:
                continue
            with self.sample_lock:
                if self.deferred_transitions.get(run_id) == update:
                    self.deferred_transitions.pop(run_id, None)

    def sample_error(self, run_id):
        with self.sample_lock:
            return self.sample_errors.get(run_id)

    def seal_samples(self, run_id):
        with self.sample_lock:
            active = run_id in self.sampling_runs
            self.sampling_runs.discard(run_id)
        if active:
            self.pending.join()
        with self.sample_lock:
            return self.sample_errors.pop(run_id, None)

    def _samples(self, run_id):
        return [json.loads(row[0]) for row in self.db.execute(
            "SELECT payload FROM samples WHERE run_id=? ORDER BY id", (run_id,))]

    @staticmethod
    def _record(row):
        return {**dict(row), "nodes": json.loads(row["nodes"]), "summary": json.loads(row["summary"])}

    def list(self, filters, limit=50, offset=0):
        keys = ("source", "task_type", "scene", "status")
        selected = [(key, filters[key]) for key in keys if filters.get(key)]
        where = " WHERE " + " AND ".join(f"{key}=?" for key, _ in selected) if selected else ""
        params = tuple(value for _, value in selected)
        with self.lock:
            total = self.db.execute("SELECT COUNT(*) FROM runs" + where, params).fetchone()[0]
            rows = self.db.execute("SELECT * FROM runs" + where +
                                   " ORDER BY started_at DESC, run_id DESC LIMIT ? OFFSET ?",
                                   (*params, limit, offset))
            return {"items": [self._record(row) for row in rows], "total": total}

    def detail(self, run_id, include_samples=False):
        with self.lock:
            data, _ = self._read_record(self.db, run_id)
            if data is not None and include_samples:
                data["samples"] = self._samples(run_id)
            return data

    def _read_record(self, db, run_id):
        db.row_factory = sqlite3.Row
        row = db.execute("SELECT * FROM runs WHERE run_id=?", (run_id,)).fetchone()
        if row is None:
            return None, 0
        data = self._record(row)
        data["events"] = [{**dict(event), "message": clean_message(event["message"], data["external_task_id"])}
                          for event in db.execute(
                              "SELECT timestamp,status,message FROM events WHERE run_id=? ORDER BY id", (run_id,))]
        if data["events"] and data["ended_at"] is not None:
            data["summary"].setdefault("message", data["events"][-1]["message"])
        data["sample_count"], cutoff = db.execute(
            "SELECT COUNT(*), COALESCE(MAX(id), 0) FROM samples WHERE run_id=?", (run_id,)).fetchone()
        return data, cutoff

    def _reader(self):
        db = sqlite3.connect(self.path.as_uri() + "?mode=ro" if self.path else self.memory_uri,
                             uri=True, timeout=1)
        db.execute("PRAGMA query_only=ON")
        return db

    def export_snapshot(self, run_id):
        with closing(self._reader()) as db:
            db.execute("BEGIN")
            return self._read_record(db, run_id)

    def export_chunks(self, data, cutoff, output_format):
        csv_output = output_format == "csv"
        yield samples_csv([]) if csv_output else json.dumps(data, ensure_ascii=False)[:-1] + ',"samples":['
        cursor = 0
        while cursor < cutoff:
            # Release the WAL read snapshot before yielding to a slow downloader.
            with closing(self._reader()) as db:
                rows = db.execute(
                    "SELECT id,payload FROM samples WHERE run_id=? AND id>? AND id<=? ORDER BY id LIMIT 256",
                    (data["run_id"], cursor, cutoff)).fetchall()
            if not rows:
                break
            if csv_output:
                yield samples_csv((json.loads(payload) for _, payload in rows), header=False)
            else:
                yield ("," if cursor else "") + ",".join(payload for _, payload in rows)
            cursor = rows[-1][0]
        if not csv_output:
            yield "]}"

    def close(self):
        self.pending.join()
        self.pending.put(None)
        self.writer.join()
        try:
            with self.lock:
                self.db.close()
        finally:
            if self.owner:
                self.owner.close()


def samples_csv(samples, *, header=True):
    ids = ("ugv_01", "ugv_02")
    axes = ("x", "y", "z", "roll", "pitch", "yaw")
    actuator = ("lift_height", "gimbal_yaw", "gimbal_pitch", "speed_mps")
    common = ("timestamp", "elapsed_sim_s", "point_index", "distance_3d_m", "is_aligned", "los_status",
              "blocked_walls", "path_loss_db", "snr_db", "rate_mbps", "shannon_uncapped_mbps")
    output = io.StringIO(newline="")
    writer = csv.writer(output)
    if header:
        writer.writerow([*common, *(f"{tid}_{key}" for tid in ids for key in (*axes, *actuator, "angle_error_deg"))])
    for sample in samples:
        writer.writerow([*(sample.get(key) for key in common),
                         *(value for tid in ids for value in (
                             *(sample[tid]["pose"][axis] for axis in axes),
                             *(sample[tid][key] for key in actuator), sample["angle_error_deg"][tid]))])
    return output.getvalue()
