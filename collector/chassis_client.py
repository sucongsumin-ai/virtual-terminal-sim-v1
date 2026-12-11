"""ChassisClient：底盘客户端（方案 §2.3）。

只依赖 :8880 导航族 + :9090/odom。导航 + 里程计 + 电池 + 急停。
独立超时、独立重连、独立故障域；连续 3 次超时判 DEGRADED，走 ABORTED。
HTTP 用标准库 urllib，不引入新依赖。
"""

from __future__ import annotations

import json
import time
import urllib.error
import urllib.request
from pathlib import Path
from typing import Any, Dict, Optional

from collector.dialect import load_dialect, map_battery

MAX_CONSECUTIVE_TIMEOUTS = 3


class SubsystemDegraded(RuntimeError):
    """任一客户端连续 3 次超时：判 DEGRADED，状态机走 ABORTED。"""


class NavisHttpError(RuntimeError):
    def __init__(self, message: str, status: Optional[int] = None,
                 error_code: Optional[str] = None) -> None:
        super().__init__(message)
        self.status = status
        self.error_code = error_code


class _NavisHttp:
    """最小 HTTP  plumbing（urllib）：超时计数 + DEGRADED 判定。"""

    def __init__(self, http_base: str, prefix: str, timeouts: Dict[str, int]) -> None:
        self.base = http_base.rstrip("/")
        self.prefix = prefix
        self.timeouts = timeouts
        self.consecutive_timeouts = 0
        self.degraded = False

    def _timeout_s(self, name: str, default_ms: int = 5000) -> float:
        return self.timeouts.get(name, default_ms) / 1000.0

    def request(self, method: str, path: str, body: Optional[Dict[str, Any]] = None,
                timeout_name: str = "goto") -> Dict[str, Any]:
        url = f"{self.base}{self.prefix}{path}"
        data = json.dumps(body).encode("utf-8") if body is not None else None
        req = urllib.request.Request(url, data=data, method=method)
        req.add_header("Content-Type", "application/json")
        try:
            with urllib.request.urlopen(req, timeout=self._timeout_s(timeout_name)) as resp:
                self.consecutive_timeouts = 0
                self.degraded = False
                return json.loads(resp.read().decode("utf-8"))
        except urllib.error.HTTPError as exc:
            self.consecutive_timeouts = 0
            try:
                payload = json.loads(exc.read().decode("utf-8"))
            except Exception:
                payload = {}
            detail = payload.get("detail", payload) if isinstance(payload, dict) else payload
            code = detail.get("error_code") if isinstance(detail, dict) else None
            raise NavisHttpError(f"HTTP {exc.code} {method} {path}: {detail}",
                                 status=exc.code, error_code=code)
        except (TimeoutError, urllib.error.URLError) as exc:
            self.consecutive_timeouts += 1
            if self.consecutive_timeouts >= MAX_CONSECUTIVE_TIMEOUTS:
                self.degraded = True
                raise SubsystemDegraded(
                    f"底盘/上装接口连续 {MAX_CONSECUTIVE_TIMEOUTS} 次超时，判 DEGRADED") from exc
            raise TimeoutError(f"{method} {path} 超时（连续 {self.consecutive_timeouts} 次）") from exc


class ChassisClient:
    """底盘：导航 + 里程计 + 电池 + 急停。"""

    def __init__(self, http_base: str, terminal_id: str = "ugv_01",
                 dialect_path: str | Path | None = None,
                 timeouts: Optional[Dict[str, int]] = None) -> None:
        self.dialect = load_dialect(dialect_path)
        self.terminal_id = terminal_id
        self.http = _NavisHttp(http_base, str(self.dialect["transport"]["http_prefix"]),
                               timeouts or self.dialect["transport"]["timeout_ms"])
        self._last_task_id: Optional[str] = None

    @property
    def degraded(self) -> bool:
        return self.http.degraded

    @property
    def consecutive_timeouts(self) -> int:
        return self.http.consecutive_timeouts

    def health(self) -> Dict[str, Any]:
        return self.http.request("GET", "/health", timeout_name="odom")

    def get_pose(self) -> Dict[str, Any]:
        """位姿（内部键名，度+米+秒；Dialect 映射后返回，缺失必填键报错）。"""
        raw = self.http.request("GET", f"/pose?terminal_id={self.terminal_id}",
                                timeout_name="odom")
        pose_fields = self.dialect["fields"]["pose"]
        out: Dict[str, Any] = {}
        for internal, wire in pose_fields.items():
            if wire not in raw:
                raise ValueError(f"NAVIS pose 缺失必填字段 {wire!r}（Dialect 未映射，不猜测）")
            out[internal] = raw[wire]
        out["task_state"] = raw.get("task_state")
        out["terminal_id"] = raw.get("terminal_id", self.terminal_id)
        return out

    def get_battery(self) -> Dict[str, Any]:
        raw = self.http.request("GET", f"/battery?terminal_id={self.terminal_id}",
                                timeout_name="battery")
        # Dialect 映射只做“键名存在性”校验（缺失必填键报错，不猜测）；
        # 对外仍用 NAVIS 线上键名 soc_pct/voltage_v/current_a（状态机与遥测同口径）。
        map_battery({k: raw[k] for k in ("soc_pct", "voltage_v", "current_a", "charging",
                                         "charge_state") if k in raw}, self.dialect)
        return {
            "soc_pct": raw.get("soc_pct"),
            "voltage_v": raw.get("voltage_v"),
            "current_a": raw.get("current_a"),
            "charging": raw.get("charging"),
            "charge_state": raw.get("charge_state"),
            "battery_profile": raw.get("battery_profile"),
            "sim_time_s": raw.get("sim_time_s"),
            "wall_time_s": raw.get("wall_time_s"),
        }

    def get_scene(self) -> Dict[str, Any]:
        return self.http.request("GET", "/scene", timeout_name="odom")

    def goto(self, x: float, y: float, yaw: float, timeout_s: float = 120.0) -> Dict[str, Any]:
        resp = self.http.request("POST", "/navigation/goto",
                                 {"terminal_id": self.terminal_id, "x": x, "y": y,
                                  "yaw": yaw, "timeout_s": timeout_s}, timeout_name="goto")
        self._last_task_id = resp.get("task_id")
        return resp

    def cancel(self) -> Dict[str, Any]:
        return self.http.request("POST", "/navigation/cancel",
                                 {"terminal_id": self.terminal_id}, timeout_name="goto")

    def pause(self) -> Dict[str, Any]:
        return self.http.request("POST", "/navigation/pause",
                                 {"terminal_id": self.terminal_id}, timeout_name="goto")

    def resume(self) -> Dict[str, Any]:
        return self.http.request("POST", "/navigation/resume",
                                 {"terminal_id": self.terminal_id}, timeout_name="goto")

    def estop(self, active: bool = True) -> Dict[str, Any]:
        return self.http.request("POST", "/estop",
                                 {"terminal_id": self.terminal_id, "active": active},
                                 timeout_name="estop")

    def interlocks(self) -> Dict[str, Any]:
        return self.http.request("GET", f"/safety/interlocks?terminal_id={self.terminal_id}",
                                 timeout_name="odom")

    # -- 替身专用演示快进钩子（不属于 NAVIS 契约，真车没有）--
    def test_set_battery(self, soc_pct: float) -> Dict[str, Any]:
        return self.http.request("POST", "/test/battery",
                                 {"terminal_id": self.terminal_id, "soc_pct": soc_pct},
                                 timeout_name="battery")

    def test_set_speed(self, multiplier: float) -> Dict[str, Any]:
        return self.http.request("POST", "/test/speed",
                                 {"speed_multiplier": multiplier}, timeout_name="odom")

    def test_reset(self) -> Dict[str, Any]:
        return self.http.request("POST", "/test/reset", {}, timeout_name="odom")
