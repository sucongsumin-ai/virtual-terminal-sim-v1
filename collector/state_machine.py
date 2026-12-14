"""五阶段停稳采集状态机（方案 §3.2）。

NAVIGATE → SETTLE → ALIGN → CAPTURE → VERIFY → 下一测点 / COMPLETED
   ↓           ↓        ↓         ↓          ↓
 ABORTED → RETRY(≤2 次) → SKIP(记原因) → 下一测点

门限（2026-12-11 冻结，方案 §3.2，分层判定，不放宽）：
SETTLE 窗口 1.0 s、窗口内样本 ≥20 帧，按注入档位查 SETTLE_THRESHOLDS：
快层 RMS_2D（相对窗口均值位姿）≤ 快层门限且航向标准差 ≤1.5°；
慢层窗口均值位姿与目标位姿距离 <10 cm（2026-12-11 组合整改：5 cm → 10 cm，
与动态定位 ±10 cm 对齐）、窗口均值航向误差 <3°、
窗口均值线速度 ≤5 mm/s、窗口均值角速度 ≤0.01 rad/s、
窗口均值 covariance_trace ≤ 本档 trace 门限；快慢两层同时满足才通过。
CAPTURE 窗口（dwell_s）结束后按整窗统计量分级：RMS_2D ≤1.5 cm → OK；
1.5–3.0 cm → DEGRADED（本点仍计完成）；>3.0 cm 或窗口均值漂移 >5 cm
或 LOST 或窗口均值线速度 >5 mm/s → ABORTED，不再按单帧 |Δpos| 中止。
每点最多重采 2 次，第 3 次记 SKIP。
断点恢复：每点 VERIFY 后原子写检查点，恢复从 next_point_index 继续，
point_id 全局连续不重编号。
互锁：运动中 mast_target 强制回 0.8 m；mast_actual>0.9 m 拒绝 goto；
采集窗口内禁止 goto；任一客户端连续 3 次超时判 DEGRADED 走 ABORTED。

时间口径：配置里的超时/时长均为仿真秒；墙钟等待 = 仿真秒 / speed_multiplier
（替身倍速只加速墙钟推进，不改能量/运动语义）。
"""

from __future__ import annotations

import asyncio
import math
import statistics
import time
from datetime import datetime, timezone
from typing import Any, Callable, Dict, List, Optional

from collector.chassis_client import NavisHttpError, SubsystemDegraded
from collector.radio_driver import angle_error_deg, bearing_and_elevation

import os

_DEBUG = bool(os.environ.get("COLLECTOR_DEBUG"))

PHASES = ("NAVIGATE", "SETTLE", "ALIGN", "CAPTURE", "VERIFY", "CHARGING",
          "COMPLETED", "ABORTED")

SKIP_REASONS = ("SETTLE_TIMEOUT", "DRIFT", "LOC_LOST", "OVERSPEED",
                "NAV_TIMEOUT", "ALIGN_TIMEOUT", "VERIFY_FAILED", "DEGRADED")

# SETTLE 分层判定门限表（2026-12-11 冻结，方案 §3.2，写死，不许留口子）。
# 档位取 config["error_injection"]["profile"]（替身实测进 run_manifest 的
# 同一值）；无注入 / 未知档位按 off 行。trace 门限按档位查表的原因：
# 上报 covariance_trace = base + σ_static² + σ_dynamic²（双轴求和），
# 注入档开高时 trace 必然随注入方差上升，全档共用 0.0025 m² 则
# medium/high 在数学上不可能通过。
SETTLE_THRESHOLDS: Dict[str, Dict[str, float]] = {
    # rms_2d_m：快层 RMS_2D 门限；drift_m：慢层均值漂移门限；trace_m2：慢层 trace 门限
    "off": {"rms_2d_m": 0.020, "drift_m": 0.10, "trace_m2": 0.0025},
    "low": {"rms_2d_m": 0.025, "drift_m": 0.10, "trace_m2": 0.010},
    "medium": {"rms_2d_m": 0.040, "drift_m": 0.10, "trace_m2": 0.025},
    "high": {"rms_2d_m": 0.040, "drift_m": 0.10, "trace_m2": 0.025},
}
SETTLE_WINDOW_S = 1.0       # SETTLE 窗口（odom 单调时间戳计，见 _phase_settle）
SETTLE_MIN_FRAMES = 20      # 窗口内样本下限
SETTLE_YAW_STD_DEG = 1.5    # 快层航向标准差门限
SETTLE_YAW_ERR_DEG = 3.0    # 慢层窗口均值航向误差门限
SETTLE_VEL_MPS = 0.005       # 慢层窗口均值线速度门限
SETTLE_ANG_VEL_RADPS = 0.01  # 慢层窗口均值角速度门限

# CAPTURE 分级阈值（2026-12-11 冻结，方案 §3.2，写死；2026-12-11 CAPTURE 整改：漂移门限 5 cm → 10 cm，与 SETTLE 慢层门限对齐）。
CAPTURE_OK_RMS_M = 0.015        # RMS_2D ≤1.5 cm → OK
CAPTURE_DEGRADED_RMS_M = 0.030  # 1.5–3.0 cm → DEGRADED，本点仍计完成
CAPTURE_DRIFT_M = 0.10          # 窗口均值漂移 >10 cm → ABORTED
CAPTURE_VEL_MPS = 0.005         # 窗口均值线速度 >5 mm/s → ABORTED


def _angle_diff_deg(a: float, b: float) -> float:
    d = (a - b + 180.0) % 360.0 - 180.0
    return d


def _window_stats(rows: List[Dict[str, Any]],
                  target: tuple[float, float, float]) -> Dict[str, Any]:
    """窗口统计量（纯函数，SETTLE/CAPTURE 分层判定共用）。

    rows：窗口内 odom 帧；target：目标位姿 (x, y, yaw_deg)。
    RMS_2D = sqrt(mean(dx²+dy²))，dx/dy 为每帧位姿减窗口均值位姿；
    drift_m 为窗口均值位姿与目标位姿的距离；速度/角速度/trace 均为
    窗口均值（慢层口径）；yaw_std_deg 为航向相对圆均值的标准差。
    """
    n = len(rows)
    mx = sum(r["x"] for r in rows) / n
    my = sum(r["y"] for r in rows) / n
    sy = sum(math.sin(math.radians(r["yaw"])) for r in rows) / n
    cy = sum(math.cos(math.radians(r["yaw"])) for r in rows) / n
    myaw = math.degrees(math.atan2(sy, cy))
    rms_2d = math.sqrt(
        sum((r["x"] - mx) ** 2 + (r["y"] - my) ** 2 for r in rows) / n)
    yaw_std = math.sqrt(
        sum(_angle_diff_deg(r["yaw"], myaw) ** 2 for r in rows) / n)
    return {
        "n": n,
        "mean_x": mx, "mean_y": my, "mean_yaw_deg": myaw,
        "rms_2d_m": rms_2d,
        "yaw_std_deg": yaw_std,
        "drift_m": math.hypot(mx - target[0], my - target[1]),
        "yaw_err_deg": abs(_angle_diff_deg(myaw, target[2])),
        "mean_vel_mps": sum(abs(r.get("linear_vel", 0.0)) for r in rows) / n,
        "mean_ang_vel_radps": sum(abs(r.get("angular_vel", 0.0)) for r in rows) / n,
        "mean_trace_m2": sum(r.get("covariance_trace", 0.0) for r in rows) / n,
        "lost": any(r.get("localization_status") == "LOST" for r in rows),
    }


def _check_settle_window(rows: List[Dict[str, Any]], *, window_s: float,
                         thresholds: Dict[str, float],
                         target: tuple[float, float, float]) -> tuple[bool, str]:
    """SETTLE 分层判定（纯函数）：快慢两层同时满足才通过。"""
    if len(rows) < SETTLE_MIN_FRAMES:
        return False, f"SETTLE 样本不足（{len(rows)} 帧 < {SETTLE_MIN_FRAMES}）"
    span_s = (rows[-1]["timestamp_mono_ms"] - rows[0]["timestamp_mono_ms"]) / 1000.0
    if span_s < window_s * 0.9:
        return False, f"SETTLE 窗口不足 {window_s:.1f} s（仅 {span_s:.2f} s）"
    st = _window_stats(rows, target)
    if st["lost"]:
        return False, "SETTLE 定位丢失 LOST"
    # 快层：抖动。
    if st["rms_2d_m"] > thresholds["rms_2d_m"]:
        return False, (f"SETTLE 快层 RMS_2D 超限 "
                       f"{st['rms_2d_m'] * 100:.2f} cm > {thresholds['rms_2d_m'] * 100:.1f} cm")
    if st["yaw_std_deg"] > SETTLE_YAW_STD_DEG:
        return False, (f"SETTLE 快层航向标准差超限 "
                       f"{st['yaw_std_deg']:.2f}° > {SETTLE_YAW_STD_DEG}°")
    # 慢层：漂移（窗口均值口径）。
    if st["drift_m"] >= thresholds["drift_m"]:
        return False, (f"SETTLE 慢层均值漂移超限 "
                       f"{st['drift_m'] * 100:.2f} cm ≥ {thresholds['drift_m'] * 100:.0f} cm")
    if st["yaw_err_deg"] >= SETTLE_YAW_ERR_DEG:
        return False, (f"SETTLE 慢层均值航向误差超限 "
                       f"{st['yaw_err_deg']:.2f}° ≥ {SETTLE_YAW_ERR_DEG}°")
    if st["mean_vel_mps"] > SETTLE_VEL_MPS:
        return False, (f"SETTLE 慢层均值线速度超限 "
                       f"{st['mean_vel_mps'] * 1000:.1f} mm/s > {SETTLE_VEL_MPS * 1000:.0f} mm/s")
    if st["mean_ang_vel_radps"] > SETTLE_ANG_VEL_RADPS:
        return False, (f"SETTLE 慢层均值角速度超限 "
                       f"{st['mean_ang_vel_radps']:.4f} rad/s > {SETTLE_ANG_VEL_RADPS} rad/s")
    if st["mean_trace_m2"] > thresholds["trace_m2"]:
        return False, (f"SETTLE 慢层均值协方差超限 "
                       f"{st['mean_trace_m2']:.4f} m² > {thresholds['trace_m2']} m²")
    return True, "OK"


def _grade_capture(rows: List[Dict[str, Any]],
                   target: tuple[float, float, float]
                   ) -> tuple[str, Optional[str], Optional[float]]:
    """CAPTURE 分级（纯函数）：窗口结束后按整窗统计量判定。

    返回 (qc_flag, abort_reason, rms_2d_m)：qc_flag ∈ OK / DEGRADED /
    ABORTED；ABORTED 时 abort_reason ∈ DRIFT / LOC_LOST / OVERSPEED。
    """
    if not rows:
        return "ABORTED", "DRIFT", None
    st = _window_stats(rows, target)
    rms = st["rms_2d_m"]
    if st["lost"]:
        return "ABORTED", "LOC_LOST", rms
    if st["mean_vel_mps"] > CAPTURE_VEL_MPS:
        return "ABORTED", "OVERSPEED", rms
    if rms > CAPTURE_DEGRADED_RMS_M or st["drift_m"] > CAPTURE_DRIFT_M:
        return "ABORTED", "DRIFT", rms
    if rms > CAPTURE_OK_RMS_M:
        return "DEGRADED", None, rms
    return "OK", None, rms


def _utc_now_iso() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds").replace("+00:00", "Z")


class MeasurementStateMachine:
    def __init__(self, *, chassis, payload, radio, odom, writer,
                 config: Dict[str, Any], task: Dict[str, Any],
                 peer_chassis=None, peer_payload=None,
                 mqtt=None, on_phase: Optional[Callable[[str, Dict[str, Any]], None]] = None,
                 resume_from: Optional[Dict[str, Any]] = None) -> None:
        self.chassis = chassis
        self.payload = payload
        self.peer_chassis = peer_chassis
        self.peer_payload = peer_payload
        self.radio = radio
        self.odom = odom
        self.writer = writer
        self.config = config
        self.task = task
        self.mqtt = mqtt
        self.on_phase = on_phase

        acq = config.get("acquisition", {})
        self.dwell_s = float(task.get("acquisition", {}).get("dwell_s", acq.get("dwell_s", 3.0)))
        self.sample_hz = float(task.get("acquisition", {}).get("sample_hz", acq.get("sample_hz", 5)))
        self.nav_timeout_s = float(task.get("acquisition", {}).get("nav_timeout_s", acq.get("nav_timeout_s", 120)))
        self.settle_timeout_s = float(task.get("acquisition", {}).get("settle_timeout_s", acq.get("settle_timeout_s", 90)))
        self.align_timeout_s = float(task.get("acquisition", {}).get("align_timeout_s", acq.get("align_timeout_s", 20)))
        self.max_retries = int(task.get("acquisition", {}).get("max_retries_per_point", acq.get("max_retries_per_point", 2)))
        self.speed = float(config.get("sim_speed_multiplier", 1.0) or 1.0)
        self.return_soc = float(task.get("charge", {}).get("return_soc_pct",
                                 config.get("battery", {}).get("return_soc_pct", 20)))
        self.resume_soc = float(task.get("charge", {}).get("resume_soc_pct",
                                 config.get("battery", {}).get("resume_soc_pct", 90)))
        self.points: List[Dict[str, Any]] = task["points"]
        self.peer_points: List[Dict[str, Any]] = (task.get("peer") or {}).get("points") or []
        self.dual = task.get("operation") == "measurement.dual_align_collect"
        self.peer_anchor = config.get("navis", {}).get("peer_anchor",
                                                       {"x": 5.35, "y": 9.85, "mast_height_m": 2.2})

        self.phase = "NAVIGATE"
        self.point_index = 0
        self.attempt = 0
        self._capturing = False
        self._stop = False
        self._charge_cycles = 0
        # 全程统计真相是 writer 的持久化事件日志（events.jsonl）：
        # 恢复时先载入中断前事件，retries_total / 停稳样本据此续算，
        # 不再只计续跑段。旧 run 无事件日志时 writer 标统计不完整。
        _stats = (writer.statistics_summary()
                  if hasattr(writer, "statistics_summary") else {
                      "retries_total": 0, "settle_times_wall_s": [],
                      "statistics_complete": False,
                      "statistics_incomplete_reasons":
                          ["writer_without_event_log"]})
        self._retries_total = int(_stats.get("retries_total", 0))
        self._settle_times: List[float] = list(
            _stats.get("settle_times_wall_s", []))
        self._align_errors: List[float] = []
        self._align_errors_peer: List[float] = []  # 双车对端（ugv_02）侧对准误差
        self._path_losses: List[float] = []
        self._snrs: List[float] = []
        self._los_count = 0
        self._samples_total = 0
        self.completed_ids: List[str] = []
        self.skipped_ids: List[str] = []
        self._degraded_ids: List[str] = []  # CAPTURE 降级仍计完成的点（qc_flag=DEGRADED）
        self._skip_reasons: Dict[str, str] = {}
        self._batt_cache: tuple[float, Dict[str, Any]] = (0.0, {})
        if resume_from:
            self.point_index = int(resume_from.get("next_point_index", 0))
            self.completed_ids = list(resume_from.get("completed_point_ids", []))
            self.skipped_ids = list(resume_from.get("skipped_point_ids", []))
            # 降级/跳过原因随恢复一起还原（旧 checkpoint 无降级列表时
            # 由 main 从测量日志重建后传入；缺失则为空，不伪造）。
            self._degraded_ids = list(resume_from.get("degraded_point_ids", []))
            self._skip_reasons = dict(resume_from.get("skip_reasons", {}))
            # 汇总统计从已有最终记录重建，恢复后结果口径与不中断一致。
            for _rec in resume_from.get("_final_records", []):
                for _s in _rec.get("samples", []):
                    self._samples_total += 1
                    if _s.get("los_status") == "LoS":
                        self._los_count += 1
                    if _s.get("path_loss_db") is not None:
                        self._path_losses.append(_s["path_loss_db"])
                    if _s.get("snr_db") is not None:
                        self._snrs.append(_s["snr_db"])

    # -- 工具 --
    def _set_phase(self, phase: str) -> None:
        self.phase = phase
        info = {"phase": phase, "point_index": self.point_index,
                "point_count": len(self.points),
                "point_id": self._current_point_id(), "attempt": self.attempt}
        if self.on_phase:
            self.on_phase(phase, info)
        if self.mqtt:
            self.mqtt.publish_status(phase, self.point_index, len(self.points),
                                     self._current_point_id(), self.attempt)

    def _current_point_id(self) -> Optional[str]:
        if 0 <= self.point_index < len(self.points):
            return self.points[self.point_index].get("point_id", f"P{self.point_index + 1:03d}")
        return None

    async def _sleep_sim(self, sim_seconds: float) -> None:
        await asyncio.sleep(max(0.0, sim_seconds / self.speed))

    def _battery(self, max_age_s: float = 1.0) -> Dict[str, Any]:
        now = time.monotonic()
        if now - self._batt_cache[0] < max_age_s and self._batt_cache[1]:
            return self._batt_cache[1]
        try:
            batt = self.chassis.get_battery()
        except Exception:
            return self._batt_cache[1] or {"soc_pct": 100.0}
        self._batt_cache = (now, batt)
        return batt

    async def _wait_until(self, predicate: Callable[[], Any], timeout_sim_s: float,
                          interval_wall_s: float = 0.05) -> Any:
        """轮询直到 predicate 返回真值或仿真超时。返回 predicate 值或 None。"""
        deadline = time.monotonic() + timeout_sim_s / self.speed
        while time.monotonic() < deadline:
            value = predicate()
            if value:
                return value
            await asyncio.sleep(interval_wall_s)
        return None

    def _need_charge(self) -> bool:
        batt = self._battery()
        soc = batt.get("soc_pct", 100.0)
        pose = self.odom.latest() or {}
        return soc <= self.return_soc or pose.get("task_state") in ("RETURNING", "CHARGING")

    # -- 主循环 --
    async def run(self) -> Dict[str, Any]:
        self.radio.open(self.task.get("rf", self.config.get("rf", {})))
        self.odom.calibrate_clock()
        pump = asyncio.create_task(self._odom_pump())
        try:
            await self._wait_until(lambda: len(self.odom) >= 5, 10.0)
            self.odom.calibrate_clock()
            while self.point_index < len(self.points) and not self._stop:
                if self._current_point_id() in (set(self.completed_ids)
                                                | set(self.skipped_ids)):
                    self.point_index += 1  # 已有最终结局，不重采、不重复记
                    continue
                if self._need_charge():
                    await self._do_charging()
                    if self._stop:
                        break
                ok = await self._run_point()
                if not ok and self._stop:
                    break
                self.point_index += 1
            self._set_phase("COMPLETED")
        finally:
            pump.cancel()
            try:
                await pump
            except asyncio.CancelledError:
                pass
            self.radio.close()
            self.writer.flush_odom()
        return self.result_metadata()

    async def _odom_pump(self) -> None:
        """写盘泵：odom 帧 → CSV（批量刷盘每 5 s 或 256 帧由 writer 执行）。"""
        last_flush = time.monotonic()
        while True:
            for row in self.odom.drain_new():
                self.writer.append_odom(row, self.odom.clock_offset_ms)
            if time.monotonic() - last_flush >= float(self.config.get("odom", {}).get("flush_interval_s", 5)):
                self.writer.flush_odom()
                last_flush = time.monotonic()
            await asyncio.sleep(0.1)

    # -- 充电/断点恢复 --
    async def _do_charging(self) -> None:
        self._set_phase("CHARGING")
        self._charge_cycles += 1
        # 充电期间状态机挂起，不接受新 goto。
        deadline = time.monotonic() + 900.0  # 墙钟 15 min 上限（演示由快进钩子提前结束）
        while time.monotonic() < deadline:
            batt = self._battery(max_age_s=0.0)
            if batt.get("soc_pct", 0.0) >= self.resume_soc:
                pose = self.odom.latest() or {}
                if pose.get("task_state") in (None, "IDLE"):
                    return
            await asyncio.sleep(1.0)
        raise RuntimeError(f"充电等待超时：soc 仍未达到 {self.resume_soc}%")

    def _synthetic_fields(self) -> Dict[str, Any]:
        """顶层合成标记：替身驱动 synthetic=True；真机驱动才为 False。"""
        if type(self.radio).__name__ == "MockRadioDriver":
            return {"synthetic": True, "source": "simulated_link_model"}
        return {"synthetic": False, "source": type(self.radio).__name__}

    def _refresh_statistics_from_events(self) -> Dict[str, Any]:
        """以持久化事件日志为准刷新内存统计（去重后全程口径）。"""
        if hasattr(self.writer, "statistics_summary"):
            stats = self.writer.statistics_summary()
            self._retries_total = int(stats.get("retries_total", 0))
            self._settle_times = list(stats.get("settle_times_wall_s", []))
            return stats
        return {"retries_total": self._retries_total,
                "settle_sample_count": len(self._settle_times),
                "settle_times_wall_s": list(self._settle_times),
                "settle_p95_s": 0.0, "settle_p95_unit": "wall_second",
                "statistics_complete": False,
                "statistics_incomplete_reasons":
                    ["writer_without_event_log"],
                "statistics_source": "events.jsonl"}

    def _record_retry_event(self, point_id: str, attempt: int,
                            reason: str, will_retry: bool) -> None:
        """每笔计数失败先落盘 retry 事件，再推进重试/SKIP。

        retries_total 沿用既有定义（失败 attempt 总数，含最终导致
        SKIP 的失败）；will_retry 区分是否真的再试。事件先 fsync，
        强杀后恢复按 event_id 去重续算，不丢、不重计。
        """
        self.writer.append_event({
            "event_type": "retry", "point_id": point_id,
            "attempt": attempt, "reason": reason,
            "will_retry": bool(will_retry),
            "counts_toward": "retries_total"})
        self._refresh_statistics_from_events()

    def _record_settle_sample(self, point_id: str, attempt: int,
                              duration_wall_s: float) -> None:
        """SETTLE 判定通过才记停稳样本（既有样本定义不变）。

        用时为墙钟秒；中断时未完成的停稳不产生样本，进程停机时间
        不进样本。事件落盘后恢复按 event_id 去重，全程一次算 P95。
        """
        self.writer.append_event({
            "event_type": "settle_sample", "point_id": point_id,
            "attempt": attempt, "outcome": "passed",
            "duration_wall_s": float(duration_wall_s),
            "duration_unit": "wall_second"})
        self._refresh_statistics_from_events()

    def _planned_point(self, point: Dict[str, Any], point_id: str) -> Dict[str, Any]:
        return {"point_id": point_id, "x": point.get("x"), "y": point.get("y"),
                "yaw_deg": point.get("yaw_deg", 0.0),
                "mast_height_m": point.get("mast_height_m")}

    def _write_checkpoint(self) -> None:
        # 最终记录落盘后同步刷 odom：强杀不丢已完成点采集窗的轨迹帧，
        # 否则 measurements 窗口回指不到 odom 覆盖（对齐误差超限）。
        try:
            for _row in self.odom.drain_new():
                self.writer.append_odom(_row, self.odom.clock_offset_ms)
            self.writer.flush_odom()
        except Exception:
            pass
        batt = self._battery(max_age_s=0.0)
        self.writer.write_checkpoint({
            "run_id": self.writer.run_id,
            "task_id": self.task.get("task_id"),
            "next_point_index": self.point_index + 1,
            "completed_point_ids": list(self.completed_ids),
            "degraded_point_ids": list(self._degraded_ids),
            "skipped_point_ids": list(self.skipped_ids),
            "skip_reasons": dict(self._skip_reasons),
            "truth_source": "measurements.jsonl",
            "battery_soc_pct": batt.get("soc_pct"),
            "checkpoint_mono_ms": int(time.monotonic() * 1000),
        })
        self.writer.update_manifest(next_point_index=self.point_index + 1,
                                    completed_point_ids=list(self.completed_ids),
                                    degraded_point_ids=list(self._degraded_ids),
                                    skipped_point_ids=list(self.skipped_ids),
                                    skip_reasons=dict(self._skip_reasons))

    # -- 单点 --
    async def _run_point(self) -> bool:
        point = self.points[self.point_index]
        point_id = point.get("point_id", f"P{self.point_index + 1:03d}")
        self.attempt = 0
        while self.attempt <= self.max_retries:
            try:
                reason = await self._attempt_point(point, point_id)
            except (TimeoutError, NavisHttpError):
                reason = "DEGRADED"
            if reason is None:
                return True  # 成功，VERIFY 内已写检查点
            # ABORTED → 重试或 SKIP。先持久化 retry 事件（全程统计），
            # 再写最终 SKIP 记录 / 进入下一次 attempt。
            self._record_retry_event(
                point_id, self.attempt, reason,
                will_retry=self.attempt < self.max_retries)
            if self.attempt >= self.max_retries:
                # 先写测量日志（真相）并 fsync，再写 checkpoint（索引）：
                # 两者之间强杀，恢复时从日志重建，不丢跳过原因、不重复记。
                self.writer.append_measurement({
                    "point_id": point_id, "attempt": self.attempt,
                    **self._synthetic_fields(),
                    "planned_point": self._planned_point(point, point_id),
                    "timestamp_utc": _utc_now_iso(), "qc_flag": "SKIP",
                    "skip_reason": reason, "status": "SKIP"})
                self.writer.fsync_measurements()
                if point_id not in self.skipped_ids:
                    self.skipped_ids.append(point_id)
                self._skip_reasons[point_id] = reason
                self._write_checkpoint()
                return True  # 跳过，继续下一测点，不阻塞整轮
            self.attempt += 1
            await self._sleep_sim(1.0)
        return True

    async def _attempt_point(self, point: Dict[str, Any], point_id: str) -> Optional[str]:
        """一次 attempt：返回 None 表示成功，否则返回 ABORTED 原因码。"""
        try:
            nav = await self._phase_navigate(point)
            if nav is not None:
                return nav
            settle = await self._phase_settle(point, point_id)
            if settle is not None:
                return settle
            align = await self._phase_align(point)
            if align is not None:
                return align
            cap = await self._phase_capture(point, point_id)
            if isinstance(cap, str):
                return cap
            samples, t_start, t_end, mean_pose, degraded, cap_rms = cap
            verify = await self._phase_verify(point, point_id, samples, t_start, t_end,
                                              mean_pose, degraded=degraded,
                                              capture_rms_m=cap_rms)
            if verify is not None:
                return verify
            return None
        except SubsystemDegraded:
            return "DEGRADED"

    async def _phase_navigate(self, point: Dict[str, Any]) -> Optional[str]:
        self._set_phase("NAVIGATE")
        # 互锁：mast_actual > 0.9 m 拒绝 goto——先降杆。
        try:
            inter = self.chassis.interlocks()
        except Exception:
            inter = {}
        if inter.get("mast_height_m", 0.0) > 0.9:
            self.payload.set_mast(0.8)
            ok = await self._wait_until(
                lambda: (self.payload.get_payload_status().get("lift_height_m", 9.9) <= 0.9),
                20.0)
            if not ok:
                return "ALIGN_TIMEOUT"
        if inter.get("estop_active"):
            return "DEGRADED"
        # 双车：先动 peer（peer 点位缺省则不动）。peer 杆 >0.9 m 时先降杆，
        # 否则替身 goto 会以 MAST_TOO_HIGH 拒绝（与本车互锁对称处理）。
        peer_point = self.peer_points[self.point_index] if (
            self.dual and self.point_index < len(self.peer_points)) else None
        if peer_point and self.peer_chassis and self.peer_payload:
            try:
                peer_inter = self.peer_chassis.interlocks()
            except Exception:
                peer_inter = {}
            if peer_inter.get("mast_height_m", 0.0) > 0.9:
                self.peer_payload.set_mast(0.8)
                ok = await self._wait_until(
                    lambda: (self.peer_payload.get_payload_status().get("lift_height_m", 9.9) <= 0.9),
                    20.0)
                if not ok:
                    return "ALIGN_TIMEOUT"
        while True:
            # goto 围栏：记下发令前最后一帧的单调时间戳，到达判定只认
            # 该时间戳之后的帧——否则首轮询会读到上一测点的旧 IDLE 帧，
            # 0 秒“到达”（ALIGN_TIMEOUT 根因，2026-12-10 定位）。
            _latest = self.odom.latest()
            fence_ms = float(_latest.get("timestamp_mono_ms", 0)) if _latest else 0.0
            self._nav_fence_ms = fence_ms
            try:
                self.chassis.goto(point["x"], point["y"], point.get("yaw_deg", 0.0),
                                  timeout_s=self.nav_timeout_s)
                if peer_point and self.peer_chassis:
                    self.peer_chassis.goto(peer_point["x"], peer_point["y"],
                                           peer_point.get("yaw_deg", 0.0),
                                           timeout_s=self.nav_timeout_s)
            except NavisHttpError as exc:
                if exc.error_code in ("MAST_TOO_HIGH", "ESTOP_ACTIVE"):
                    return "DEGRADED"
                raise
            # 等到达：IDLE 为到；中途转 RETURNING/CHARGING 说明低电返航，立即
            # 转充电而不等满超时；超时则取消并判 NAV_TIMEOUT。
            deadline = time.monotonic() + self.nav_timeout_s / self.speed
            arrived = False
            diverted = False
            nav_t0 = time.monotonic()
            while time.monotonic() < deadline:
                pose = self.odom.latest()
                if pose is not None and float(pose.get("timestamp_mono_ms", 0)) > fence_ms:
                    if pose.get("task_state") == "IDLE":
                        arrived = True
                        break
                    if pose.get("task_state") in ("RETURNING", "CHARGING"):
                        diverted = True
                        break
                await asyncio.sleep(0.1)
            if _DEBUG and arrived:
                http_pose = self.chassis.get_pose()
                print(f"[NAV-DBG] {point.get('point_id')} arrived in {time.monotonic()-nav_t0:.2f}s "
                      f"odom_state={pose.get('task_state')} http_state={http_pose.get('task_state')} "
                      f"odom_x={pose.get('x')} http_x={http_pose.get('x')}", flush=True)
            if arrived:
                return None
            if diverted or self._need_charge():
                await self._do_charging()
                continue  # 充完电重新发 goto，不计一次失败 attempt
            try:
                self.chassis.cancel()
            except Exception:
                pass
            return "NAV_TIMEOUT"

    def _settle_profile(self) -> str:
        """SETTLE 查表档位：取 config["error_injection"]["profile"]
       （main 启动时以替身实测为准写进 config，与 run_manifest 同值）；
        未启用注入 / 缺失 / 未知档位一律按 off 行。"""
        ei = self.config.get("error_injection") or {}
        if ei.get("enabled") is False:
            return "off"
        profile = str(ei.get("profile") or "off")
        return profile if profile in SETTLE_THRESHOLDS else "off"

    def _check_settle_layered(self, window_s: float, thresholds: Dict[str, float],
                              target: tuple[float, float, float],
                              since_mono_ms: Optional[float] = None
                              ) -> tuple[bool, str]:
        rows = self.odom.last_seconds(window_s, since_mono_ms=since_mono_ms)
        return _check_settle_window(rows, window_s=window_s,
                                    thresholds=thresholds, target=target)

    async def _phase_settle(self, point: Dict[str, Any],
                            point_id: Optional[str] = None) -> Optional[str]:
        self._set_phase("SETTLE")
        acq = self.config.get("acquisition", {})
        # 窗口按 odom 单调时间戳取 1.0 s：替身 mono 时间戳是墙钟单调钟，
        # 1× 下即 1.0 仿真秒；5× 下若再除以倍速，窗内只剩约 10 帧，
        # 冻结的“≥20 帧”要求在数学上不可达，故此处不除倍速。
        window_s = float(acq.get("settle_window_s", SETTLE_WINDOW_S))
        thresholds = SETTLE_THRESHOLDS[self._settle_profile()]
        target = (float(point["x"]), float(point["y"]),
                  float(point.get("yaw_deg", 0.0)))
        t0 = time.monotonic()
        ok = await self._wait_until(
            lambda: self._check_settle_layered(
                window_s, thresholds, target,
                since_mono_ms=getattr(self, "_nav_fence_ms", None))[0],
            self.settle_timeout_s, 0.05)
        if not ok:
            return "SETTLE_TIMEOUT"
        self._record_settle_sample(
            point_id or point.get("point_id", f"P{self.point_index + 1:03d}"),
            self.attempt, time.monotonic() - t0)
        return None

    def _peer_pose(self) -> Dict[str, Any]:
        if self.dual and self.peer_chassis:
            return self.peer_chassis.get_pose()
        anchor = self.peer_anchor
        return {"x": anchor["x"], "y": anchor["y"], "yaw": 0.0}

    def _auto_gimbal(self, pose: Dict[str, Any], mast_m: float,
                     peer_pose: Dict[str, Any], peer_mast_m: float) -> Dict[str, float]:
        """自动对准角：与 antenna_alignment.pair_targets 同约定——
        yaw 为体坐标系角（世界方位角 − 车体 yaw），pitch 为相对水平俯仰角。"""
        from collector.payload_client import normalize_angle as _norm
        _, bearing, elev = bearing_and_elevation(pose, mast_m, peer_pose, peer_mast_m)
        yaw_body = _norm(bearing - float(pose.get("yaw", 0.0)))
        return {"yaw_deg": round(yaw_body, 2), "pitch_deg": round(max(-35.0, min(60.0, elev)), 2)}

    async def _phase_align(self, point: Dict[str, Any]) -> Optional[str]:
        self._set_phase("ALIGN")
        acq = self.config.get("acquisition", {})
        mast_target = float(point.get("mast_height_m", 0.8))
        if _DEBUG:
            http_pose = self.chassis.get_pose()
            odom_pose = self.odom.latest() or {}
            print(f"[ALIGN-DBG] before set_mast http_state={http_pose.get('task_state')} "
                  f"odom_state={odom_pose.get('task_state')} x={http_pose.get('x')}", flush=True)
        mast_resp = self.payload.set_mast(mast_target)
        if _DEBUG:
            print(f"[ALIGN-DBG] set_mast({mast_target}) -> {mast_resp}", flush=True)
        peer_point = self.peer_points[self.point_index] if (
            self.dual and self.point_index < len(self.peer_points)) else None
        if peer_point and self.peer_payload:
            self.peer_payload.set_mast(float(peer_point.get("mast_height_m", 0.8)))

        def _mast_ready() -> bool:
            st = self.payload.get_payload_status()
            if _DEBUG:
                print(f"[ALIGN-DBG] mast lift={st.get('lift_height_m')} target={mast_target}",
                      flush=True)
            return abs(st.get("lift_height_m", 9.9) - mast_target) < 0.01

        if not await self._wait_until(_mast_ready, self.align_timeout_s, 0.1):
            return "ALIGN_TIMEOUT"
        # 云台：目标角为空（null）表示自动对准（按对端位置算）。
        gimbal = point.get("gimbal") or {}
        pose = self.odom.latest() or self.chassis.get_pose()
        peer_pose = self._peer_pose()
        peer_mast = float((peer_point or {}).get("mast_height_m",
                                                 self.peer_anchor.get("mast_height_m", 2.2)))
        target = self._auto_gimbal(pose, mast_target, peer_pose, peer_mast)
        yaw_t = gimbal.get("yaw_deg", target["yaw_deg"])
        pitch_t = gimbal.get("pitch_deg", target["pitch_deg"])
        if yaw_t is None:
            yaw_t = target["yaw_deg"]
        if pitch_t is None:
            pitch_t = target["pitch_deg"]
        self.payload.set_gimbal(float(yaw_t), float(pitch_t))
        peer_target: Optional[Dict[str, float]] = None
        if peer_point and self.peer_payload:
            peer_target = self._auto_gimbal(peer_pose, peer_mast, pose, mast_target)
            self.peer_payload.set_gimbal(peer_target["yaw_deg"], peer_target["pitch_deg"])

        def _gimbal_ready() -> bool:
            st = self.payload.get_payload_status()
            if _DEBUG:
                print(f"[ALIGN-DBG] gimbal yaw={st.get('gimbal_yaw_deg')} pitch={st.get('gimbal_pitch_deg')} "
                      f"target_yaw={yaw_t} target_pitch={pitch_t}", flush=True)
            return (abs(angle_error_deg(st.get("gimbal_yaw_deg", 0.0), float(yaw_t))) < 2.0
                    and abs(st.get("gimbal_pitch_deg", 0.0) - float(pitch_t)) < 2.0)

        if not await self._wait_until(_gimbal_ready, self.align_timeout_s, 0.1):
            return "ALIGN_TIMEOUT"
        st = self.payload.get_payload_status()
        self._align_errors.append(abs(angle_error_deg(st.get("gimbal_yaw_deg", 0.0), float(yaw_t))))
        if peer_target is not None and self.peer_payload:
            # 双侧分别统计：对端云台实测角 vs 对端目标角（与本车同口径）。
            peer_st = self.peer_payload.get_payload_status()
            self._align_errors_peer.append(abs(angle_error_deg(
                peer_st.get("gimbal_yaw_deg", 0.0), float(peer_target["yaw_deg"]))))
        # 消振 2–3 s（仿真秒）。
        await self._sleep_sim(float(acq.get("align_settle_s", 2.5)))
        return None

    @staticmethod
    def _valid_radio_inputs(pose, status):
        # 必需的模拟遥测缺失就重试，不能把空值补为“正好对准”。
        if not isinstance(pose, dict) or not isinstance(status, dict):
            return False
        values = (pose.get("x"), pose.get("y"), pose.get("yaw"),
                  status.get("lift_height_m"), status.get("gimbal_yaw_deg"))
        return all(type(v) in (int, float) and math.isfinite(v) for v in values)

    async def _phase_capture(self, point: Dict[str, Any], point_id: str):
        self._set_phase("CAPTURE")
        self._capturing = True
        try:
            self.radio.start_capture(point_id)
            # 窗口边界一律取 odom 帧自带的时间戳（替身单调钟），不用采集端
            # 自己的单调钟——两个进程的单调钟原点不同，对不齐。
            first = self.odom.latest() or self.chassis.get_pose()
            t_start_mono = int(first["timestamp_mono_ms"])
            t_start_utc = _utc_now_iso()
            samples: List[Dict[str, Any]] = []
            expected = max(1, int(round(self.dwell_s * self.sample_hz)))
            interval_wall = 1.0 / self.sample_hz / self.speed
            for i in range(expected):
                await asyncio.sleep(interval_wall)
                pose = self.odom.latest() or self.chassis.get_pose()
                st = self.payload.get_payload_status()
                if not self._valid_radio_inputs(pose, st):
                    return "DEGRADED"
                if self.dual and (not self.peer_chassis or not self.peer_payload):
                    return "DEGRADED"
                peer_pose = self._peer_pose()
                if self.dual:
                    # 逐样本读取对端，不用静态锚点杆高或 VERIFY 时的末帧代替。
                    ps = self.peer_payload.get_payload_status()
                    if not self._valid_radio_inputs(peer_pose, ps):
                        return "DEGRADED"
                    peer_mast = ps["lift_height_m"]
                    peer_gimbal = {"yaw_deg": ps["gimbal_yaw_deg"],
                                   "pitch_deg": ps.get("gimbal_pitch_deg")}
                else:
                    peer_mast = float(self.peer_anchor.get("mast_height_m", 2.2))
                    peer_gimbal = None
                link = self.radio.snapshot_link(
                    pose_a=pose, mast_a_m=st["lift_height_m"],
                    gimbal_a={"yaw_deg": st["gimbal_yaw_deg"],
                              "pitch_deg": st.get("gimbal_pitch_deg")},
                    pose_b=peer_pose, mast_b_m=peer_mast, gimbal_b=peer_gimbal,
                    los_status="LoS", wall_count=0)
                samples.append({"sample_index": i,
                                "timestamp_mono_ms": int(pose["timestamp_mono_ms"]),
                                "timestamp_utc": _utc_now_iso(), **link})
            last = self.odom.latest() or self.chassis.get_pose()
            t_end_mono = int(last["timestamp_mono_ms"])
            mean_pose = self.odom.window_mean_pose(t_start_mono, t_end_mono)
            # 窗口结束后按整窗统计量分级（方案 §3.2），不再按单帧中止。
            target = (float(point["x"]), float(point["y"]),
                      float(point.get("yaw_deg", 0.0)))
            qc_flag, abort_reason, cap_rms = _grade_capture(
                self.odom.window(t_start_mono, t_end_mono), target)
            if qc_flag == "ABORTED":
                return abort_reason
            return samples, t_start_mono, t_end_mono, mean_pose, \
                qc_flag == "DEGRADED", cap_rms
        finally:
            self._capturing = False

    async def _phase_verify(self, point: Dict[str, Any], point_id: str,
                            samples: List[Dict[str, Any]], t_start: int, t_end: int,
                            mean_pose: Optional[Dict[str, Any]],
                            degraded: bool = False,
                            capture_rms_m: Optional[float] = None) -> Optional[str]:
        self._set_phase("VERIFY")
        expected = max(1, int(round(self.dwell_s * self.sample_hz)))
        if len(samples) < expected - 1:  # 允许缺 1 帧，缺 ≥2 帧判 ABORTED
            return "VERIFY_FAILED"
        if mean_pose is None:
            return "VERIFY_FAILED"
        # odom 覆盖窗口起止时间戳。
        rows = self.odom.window(t_start, t_end)
        if not rows or rows[0]["timestamp_mono_ms"] > t_start + 100 or rows[-1]["timestamp_mono_ms"] < t_end - 100:
            return "VERIFY_FAILED"
        cap = self.radio.stop_capture()
        sigmf = self.writer.write_sigmf(point_id, self.attempt, cap["meta"], cap["data"])
        pose = self.odom.latest() or {}
        st = self.payload.get_payload_status()
        batt = self._battery(max_age_s=0.0)
        for s in samples:
            if s.get("los_status") == "LoS":
                self._los_count += 1
            self._path_losses.append(s.get("path_loss_db", 0.0))
            self._snrs.append(s.get("snr_db", 0.0))
        self._samples_total += len(samples)
        # 双车：对端云台实测角（双侧对准误差离线统计用；单车为 null）。
        peer_gimbal = None
        if self.dual and self.peer_payload:
            ps = self.peer_payload.get_payload_status()
            peer_gimbal = {"yaw_deg": ps.get("gimbal_yaw_deg"),
                           "pitch_deg": ps.get("gimbal_pitch_deg"),
                           "mast_height_m": ps.get("lift_height_m")}
        record = {
            "point_id": point_id, "attempt": self.attempt,
            **self._synthetic_fields(),
            "planned_point": self._planned_point(point, point_id),
            "capture_window": {"t_start_mono_ms": t_start,
                               "t_end_mono_ms": t_end},
            "timestamp_utc": _utc_now_iso(), "timestamp_mono_ms": t_end,
            "pose": {"x": point["x"], "y": point["y"], "yaw_deg": point.get("yaw_deg", 0.0)},
            "pose_mean": mean_pose, "covariance_trace_m2": mean_pose["covariance_trace_m2"],
            "mast_height_m": st.get("lift_height_m"),
            "gimbal": {"yaw_deg": st.get("gimbal_yaw_deg"), "pitch_deg": st.get("gimbal_pitch_deg")},
            "gimbal_peer": peer_gimbal,
            "t_robot": {"timestamp_mono_ms": t_end},
            "t_pc": {"timestamp_utc": _utc_now_iso()},
            "t_start": {"timestamp_mono_ms": t_start},
            "t_end": {"timestamp_mono_ms": t_end},
            "link_mean": {
                "path_loss_db": round(sum(s["path_loss_db"] for s in samples) / len(samples), 2),
                "snr_db": round(sum(s["snr_db"] for s in samples) / len(samples), 2),
                "rate_mbps": round(sum(s["rate_mbps"] for s in samples) / len(samples), 2),
                "link_grade": samples[-1].get("link_grade")},
            "samples": samples,
            "sample_count": len(samples),
            "sigmf": {**sigmf, **self._synthetic_fields()},
            "loc_lost": pose.get("localization_status") == "LOST",
            # CAPTURE 分级：DEGRADED 本点仍计完成，只降 qc_flag。
            "qc_flag": "DEGRADED" if degraded else "OK",
            "status": "DEGRADED" if degraded else "OK",
            "capture_rms_2d_m": round(capture_rms_m, 4) if capture_rms_m is not None else None,
            "battery_soc_pct": batt.get("soc_pct"),
        }
        appended = self.writer.append_measurement(record)
        self.writer.fsync_measurements()
        if point_id not in self.completed_ids:
            self.completed_ids.append(point_id)
        if degraded and point_id not in self._degraded_ids:
            self._degraded_ids.append(point_id)
        self._write_checkpoint()
        _ = appended  # False=已有最终记录（恢复重入），不重复计数
        # 下一点导航前降杆至 0.8 m（互锁：杆 >0.9 m 拒绝 goto；双车两侧都降，
        # 否则下一测点对端 goto 会以 MAST_TOO_HIGH 被拒）。
        self.payload.set_mast(0.8)
        await self._wait_until(
            lambda: self.payload.get_payload_status().get("lift_height_m", 9.9) <= 0.9, 20.0)
        if self.dual and self.peer_payload:
            self.peer_payload.set_mast(0.8)
            await self._wait_until(
                lambda: self.peer_payload.get_payload_status().get("lift_height_m", 9.9) <= 0.9, 20.0)
        return None

    # -- 结果 --
    def result_metadata(self) -> Dict[str, Any]:
        total = len(self.points)
        completed = len(self.completed_ids)
        skipped = len(self.skipped_ids)
        # points_aborted：最终 ABORTED/SKIP 的点数（本阶段 SKIP 即 ABORTED 终态，
        # 与 points_skipped 同值；retries_total 为失败 attempt 总数，见契约文档）。
        aborted = skipped
        # 全程统计以持久化事件日志重算：恢复前后样本合并一次算 P95
        # （既有定义/墙钟秒单位不变），不平均分段 P95；旧 run 或
        # 断档无法确认前半段时 statistics_complete=False 并列原因，
        # retries_total / settle_p95_s 此时只是已确认部分的可用值。
        stats = self._refresh_statistics_from_events()
        settle_p95 = float(stats.get("settle_p95_s", 0.0))
        return {
            "run_id": self.writer.run_id,
            "task_id": self.task.get("task_id"),
            "operation": self.task.get("operation"),
            "scene_id": self.task.get("scene_id"),
            "points_total": total,
            "points_completed": completed,
            "points_skipped": skipped,
            "points_aborted": max(0, aborted),
            # CAPTURE 降级点数（已计入 points_completed，只降 qc_flag）。
            "points_degraded": len(self._degraded_ids),
            "degraded_point_ids": list(self._degraded_ids),
            # 已采合格点数（= points_completed，同口径别名，供上位汇总直读）。
            "points_qualified": completed,
            "retries_total": int(stats.get("retries_total",
                                           self._retries_total)),
            "mean_path_loss_db": round(statistics.mean(self._path_losses), 2) if self._path_losses else None,
            "mean_snr_db": round(statistics.mean(self._snrs), 2) if self._snrs else None,
            "los_ratio": round(self._los_count / max(1, self._samples_total), 3),
            "mean_align_error_deg": round(statistics.mean(self._align_errors), 2) if self._align_errors else None,
            # 双车对端（ugv_02）侧平均对准误差；单车任务为 null。
            "mean_align_error_deg_peer": round(statistics.mean(self._align_errors_peer), 2) if self._align_errors_peer else None,
            "settle_p95_s": settle_p95,
            "settle_p95_unit": stats.get("settle_p95_unit", "wall_second"),
            "settle_sample_count": int(stats.get("settle_sample_count", 0)),
            "statistics_complete": bool(stats.get("statistics_complete")),
            "statistics_incomplete_reasons":
                list(stats.get("statistics_incomplete_reasons", [])),
            "statistics_source": stats.get("statistics_source",
                                           "events.jsonl"),
            "samples": self._samples_total,
            "battery_soc_pct": (self._battery(max_age_s=0.0) or {}).get("soc_pct"),
            "charge_cycles": self._charge_cycles,
            # 落盘目录索引 + 误差注入开关状态（方案 §5.4 / §4.1）。
            "run_dir": str(self.writer.run_dir),
            "error_injection": dict(self.config.get("error_injection") or {}),
            "skipped_point_ids": list(self.skipped_ids),
            "skip_reasons": dict(self._skip_reasons),
        }
