"""OdomBuffer：50 Hz 里程计环形缓冲（方案 §3.1）。

独立线程 + collections.deque(maxlen=5000)，WS :9090/odom 只收只存，
不做业务判断；主循环按需快照读，不阻塞收包。
同时提供 SETTLE / CAPTURE 漂移判定用的窗口统计（纯函数式，便于单测）。
"""

from __future__ import annotations

import asyncio
import json
import math
import threading
import time
from collections import deque
from typing import Any, Deque, Dict, List, Optional

from collector.dialect import normalize_localization_status

try:
    import websockets
except ImportError:  # pragma: no cover
    websockets = None


def _angle_diff_deg(a: float, b: float) -> float:
    d = (a - b + 180.0) % 360.0 - 180.0
    return d


class OdomBuffer:
    def __init__(self, ws_base: str, terminal_id: str = "ugv_01", maxlen: int = 5000,
                 dialect: Optional[Dict[str, Any]] = None) -> None:
        self.ws_url = f"{ws_base.rstrip('/')}/odom"
        self.terminal_id = terminal_id
        self.maxlen = maxlen
        self.dialect = dialect
        self._buf: Deque[tuple[int, Dict[str, Any]]] = deque(maxlen=maxlen)
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._received = 0
        self._dropped_invalid = 0
        self._seq = 0  # 帧序号（单调递增，deque 绕回也不错位）
        self._drained_seq = -1  # 已被 drain_new() 取走的最大序号
        # 每轮开始前标定的钟差 clock_offset_ms = utc − mono（毫秒）。
        self.clock_offset_ms: float = 0.0
        self._clock_samples: List[float] = []

    # -- 写入（收包线程 / HTTP 兜底）--
    def push(self, pose: Dict[str, Any]) -> None:
        with self._lock:
            self._buf.append((self._seq, pose))
            self._seq += 1
            self._received += 1

    def calibrate_clock(self) -> float:
        """用最近 10 帧标定 clock_offset_ms = utc − mono。"""
        with self._lock:
            rows = [p for _, p in list(self._buf)[-10:]]
        if not rows:
            return self.clock_offset_ms
        offsets = [r["timestamp_utc_ms"] - r["timestamp_mono_ms"] for r in rows
                   if "timestamp_utc_ms" in r and "timestamp_mono_ms" in r]
        if offsets:
            offsets.sort()
            self.clock_offset_ms = float(offsets[len(offsets) // 2])
        return self.clock_offset_ms

    # -- 读取（主循环）--
    def latest(self) -> Optional[Dict[str, Any]]:
        with self._lock:
            return dict(self._buf[-1][1]) if self._buf else None

    def __len__(self) -> int:
        with self._lock:
            return len(self._buf)

    @property
    def received(self) -> int:
        return self._received

    def drain_new(self) -> List[Dict[str, Any]]:
        """取走自上次 drain 以来新到的帧（写盘泵用）。"""
        with self._lock:
            rows = [dict(p) for seq, p in self._buf if seq > self._drained_seq]
            if rows:
                self._drained_seq = self._seq - 1
        return rows

    def window(self, start_mono_ms: float, end_mono_ms: Optional[float] = None) -> List[Dict[str, Any]]:
        with self._lock:
            rows = [dict(p) for _, p in self._buf
                    if p.get("timestamp_mono_ms", 0) >= start_mono_ms
                    and (end_mono_ms is None or p.get("timestamp_mono_ms", 0) <= end_mono_ms)]
        return rows

    def last_seconds(self, seconds: float,
                     since_mono_ms: Optional[float] = None) -> List[Dict[str, Any]]:
        """最近 seconds 秒的帧；since_mono_ms 给出时只取该单调时间戳之后
        的帧（goto 围栏：排除发令前已缓存的旧帧，避免把上一测点的
        IDLE/静止帧误判为本次到达/静止）。"""
        latest = self.latest()
        if latest is None:
            return []
        start = latest["timestamp_mono_ms"] - seconds * 1000.0
        if since_mono_ms is not None:
            start = max(start, since_mono_ms + 1)
        return self.window(start)

    # -- 判定（方案 §3.2 门限）--
    def check_settle(self, *, window_s: float = 1.0, pos_m: float = 0.05,
                     yaw_deg: float = 3.0, vel_mps: float = 0.005,
                     ang_vel_radps: float = 0.01,
                     covariance_m2: float = 0.0025,
                     since_mono_ms: Optional[float] = None) -> tuple[bool, str]:
        """SETTLE：连续 window_s 同时满足才通过。返回 (ok, reason)。
        since_mono_ms 非空时窗口只含该时间戳之后的帧（goto 围栏）。"""
        rows = self.last_seconds(window_s, since_mono_ms=since_mono_ms)
        if len(rows) < 10:
            return False, f"SETTLE 样本不足（{len(rows)} 帧 < 10）"
        span_s = (rows[-1]["timestamp_mono_ms"] - rows[0]["timestamp_mono_ms"]) / 1000.0
        if span_s < window_s * 0.9:
            return False, f"SETTLE 窗口不足 {window_s:.1f} s（仅 {span_s:.2f} s）"
        x0, y0, yaw0 = rows[0]["x"], rows[0]["y"], rows[0]["yaw"]
        for r in rows:
            if math.hypot(r["x"] - x0, r["y"] - y0) >= pos_m:
                return False, f"SETTLE 位移超限 |Δpos|≥{pos_m} m"
            if abs(_angle_diff_deg(r["yaw"], yaw0)) >= yaw_deg:
                return False, f"SETTLE 航向超限 |Δyaw|≥{yaw_deg}°"
            if abs(r.get("linear_vel", 0.0)) > vel_mps:
                return False, f"SETTLE 线速度超限 |v|>{vel_mps} m/s"
            if abs(r.get("angular_vel", 0.0)) > ang_vel_radps:
                return False, f"SETTLE 角速度超限 |ω|>{ang_vel_radps} rad/s"
            if r.get("covariance_trace", 0.0) > covariance_m2:
                return False, f"SETTLE 协方差超限 trace>{covariance_m2} m²"
            if r.get("localization_status") == "LOST":
                return False, "SETTLE 定位丢失 LOST"
        return True, "OK"

    def max_drift_m(self, start_mono_ms: float) -> float:
        """窗口起点以来的最大位移（CAPTURE 漂移判定用）。"""
        rows = self.window(start_mono_ms)
        if not rows:
            return 0.0
        x0, y0 = rows[0]["x"], rows[0]["y"]
        return max(math.hypot(r["x"] - x0, r["y"] - y0) for r in rows)

    def window_mean_pose(self, start_mono_ms: float,
                         end_mono_ms: Optional[float] = None) -> Optional[Dict[str, Any]]:
        """窗口内 50 Hz 实际位姿均值与协方差（落盘用）。"""
        rows = self.window(start_mono_ms, end_mono_ms)
        if not rows:
            return None
        n = len(rows)
        mx = sum(r["x"] for r in rows) / n
        my = sum(r["y"] for r in rows) / n
        # yaw 用圆均值（最短角）。
        sy = sum(math.sin(math.radians(r["yaw"])) for r in rows) / n
        cy = sum(math.cos(math.radians(r["yaw"])) for r in rows) / n
        myaw = math.degrees(math.atan2(sy, cy))
        var = sum((r["x"] - mx) ** 2 + (r["y"] - my) ** 2 for r in rows) / n
        return {"x": round(mx, 6), "y": round(my, 6), "yaw_deg": round(myaw, 3),
                "covariance_trace_m2": round(var, 6), "samples": n,
                "mean_linear_vel_mps": round(sum(r.get("linear_vel", 0.0) for r in rows) / n, 6)}

    # -- WS 收包线程 --
    async def _run_ws(self) -> None:
        if websockets is None:
            raise RuntimeError("缺少 websockets 依赖，无法订阅 :9090/odom")
        while not self._stop.is_set():
            try:
                async with websockets.connect(self.ws_url, max_size=1 << 20) as ws:
                    async for msg in ws:
                        if self._stop.is_set():
                            return
                        try:
                            pose = json.loads(msg)
                        except json.JSONDecodeError:
                            self._dropped_invalid += 1
                            continue
                        if pose.get("terminal_id", self.terminal_id) != self.terminal_id:
                            continue
                        self.push(pose)
            except Exception:
                if self._stop.is_set():
                    return
                await asyncio.sleep(0.5)  # 断线重连

    def _thread_main(self) -> None:
        loop = asyncio.new_event_loop()
        asyncio.set_event_loop(loop)
        try:
            loop.run_until_complete(self._run_ws())
        finally:
            loop.close()

    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._thread_main, daemon=True,
                                        name="odom-ws")
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2.0)
            self._thread = None
