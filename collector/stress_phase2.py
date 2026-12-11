"""阶段 2 量化压测（方案 §4.3）：采集程序接 VTS 模拟驱动，off/low/medium/high
四档定点停稳测量 + 双车对准（off 档），出量化报表。

用法（仓库根目录，需 .venv）：
    .venv/bin/python collector/stress_phase2.py [--profiles off low medium high]
                                               [--skip-dual] [--speed 5.0]
                                               [--seed 20261210]
                                               [--out runs/stress_phase2_summary.json]

流程：自启 NAVIS 替身子进程（:8880/:9090，corridor_lab，5×）→ 每档：
复位 → 置电量 100% → 设倍速 → 设注入档位（固定种子，可复现）→
启动互锁监视（10 Hz 轮询两终端 interlocks，移动时杆 >0.9 m 记违规）→
跑 collector.main run（12 点）→ 离线分析 result.json + measurements.jsonl
+ odom_50hz.csv.gz。双车跑在 off 档做一次（双侧云台对准误差）。

离线对准误差（真值口径，非自指口径）：云台实测角 vs 按点位真值算出的
体坐标系目标角（世界方位角 − 车体 yaw），双侧分别统计；状态机内
mean_align_error_deg 是实测角 vs 噪声位姿算出的目标角（自指），只作参考。

不做相干虚拟阵列：定位重复 ±5 cm、动态 ±10 cm 远大于 5.8 GHz 半波长
2.59 cm，里程计精度不够做相干合成，只做非相干多点采样（方案 §0）。
"""

from __future__ import annotations

import argparse
import gzip
import json
import math
import statistics
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT))

HTTP_BASE = "http://127.0.0.1:8880"
PREFIX = "/urlApi"
SINGLE_SCENARIO = REPO_ROOT / "collector/scenarios/corridor_12pts_charge_demo.yaml"
DUAL_SCENARIO = REPO_ROOT / "collector/scenarios/stress_dual_12pts.yaml"
# 单车模式 Mock 链路对端锚点（与 collector/config.yaml peer_anchor 同值）。
PEER_ANCHOR = {"x": 5.35, "y": 9.85}

PROFILES = ("off", "low", "medium", "high")


def _http(method: str, path: str, body=None, timeout: float = 5.0):
    data = json.dumps(body).encode() if body is not None else None
    req = urllib.request.Request(f"{HTTP_BASE}{PREFIX}{path}", data=data, method=method)
    req.add_header("Content-Type", "application/json")
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return json.loads(resp.read().decode())


def _norm(deg: float) -> float:
    while deg > 180.0:
        deg -= 360.0
    while deg < -180.0:
        deg += 360.0
    return deg


def _p95(values):
    if not values:
        return None
    ordered = sorted(values)
    return round(ordered[max(0, math.ceil(0.95 * len(ordered)) - 1)], 3)


def _rms(values):
    if not values:
        return None
    return round(math.sqrt(sum(v * v for v in values) / len(values)), 3)


class InterlockMonitor:
    """10 Hz 轮询两终端互锁：移动时杆 >0.9 m 记违规（方案 §4.3 附加项）。"""

    def __init__(self) -> None:
        self.samples = 0
        self.violations: list[dict] = []
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def _poll_once(self) -> None:
        for tid in ("ugv_01", "ugv_02"):
            try:
                inter = _http("GET", f"/safety/interlocks?terminal_id={tid}", timeout=2.0)
            except Exception:
                continue
            self.samples += 1
            if inter.get("moving") and inter.get("mast_height_m", 0.0) > 0.9:
                self.violations.append({
                    "terminal_id": tid, "mast_height_m": inter.get("mast_height_m"),
                    "time_utc": datetime.now(timezone.utc).isoformat()})

    def _run(self) -> None:
        while not self._stop.is_set():
            self._poll_once()
            self._stop.wait(0.1)

    def start(self) -> None:
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self) -> dict:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=3.0)
        return {"samples": self.samples, "violations": len(self.violations),
                "violation_detail": self.violations[:5]}


def _analyze_odom(run_dir: Path) -> dict:
    """odom_50hz.csv(.gz)：帧间隔直方图（丢帧率）、LOST/DEGRADED 帧统计、
    LOST→恢复（下一 OK 帧）时间。"""
    gz = run_dir / "odom_50hz.csv.gz"
    csv = run_dir / "odom_50hz.csv"
    path = gz if gz.exists() else csv
    if not path.exists():
        return {"error": "缺少 odom 文件"}
    opener = gzip.open if path.suffix == ".gz" else open
    monos, statuses = [], []
    with opener(path, "rt", encoding="utf-8") as fh:
        fh.readline()
        for line in fh:
            if not line.strip():
                continue
            parts = line.strip().split(",")
            monos.append(int(parts[0]))
            statuses.append(parts[9])
    if len(monos) < 2:
        return {"rows": len(monos)}
    diffs = [b - a for a, b in zip(monos, monos[1:])]
    # 丢帧按帧间隔判定（间隔 >30 ms 记丢），不用名义 50 Hz × 时长反推：
    # WS 推流周期为 sleep(20 ms)+发送耗时，实测有效帧率约 48 Hz，
    # 用名义帧数反推会把发送耗时误算成丢帧。
    missing = sum(max(0, round(d / 20.0) - 1) for d in diffs)
    lost_idx = [i for i, s in enumerate(statuses) if s == "LOST"]
    degraded = sum(1 for s in statuses if s == "DEGRADED")
    recoveries = []
    for i in lost_idx:
        for j in range(i + 1, len(statuses)):
            if statuses[j] == "OK":
                recoveries.append((monos[j] - monos[i]) / 1000.0)
                break
    return {
        "rows": len(monos),
        "duration_s": round((monos[-1] - monos[0]) / 1000.0, 1),
        "effective_rate_hz": round(len(monos) / max(0.001, (monos[-1] - monos[0]) / 1000.0), 1),
        "missing_frames": missing,
        "drop_rate": round(missing / max(1, len(monos) + missing), 4),
        "max_gap_ms": max(diffs),
        "gaps_over_30ms": sum(1 for d in diffs if d > 30),
        "lost_frames": len(lost_idx),
        "degraded_frames": degraded,
        "lost_recovery_s_p95": _p95(recoveries),
        "lost_recovery_events": len(recoveries),
    }


def _analyze_align(run_dir: Path, dual: bool) -> dict:
    """双侧云台对准误差（真值口径）：实测角 vs 点位真值方位角。
    ugv_01 侧：目标体角 = bearing(测点→锚点) − 测点 yaw；
    ugv_02 侧：目标体角 = bearing(锚点→测点) − 对端 yaw（−90°）。"""
    meas_path = run_dir / "measurements.jsonl"
    if not meas_path.exists():
        return {"error": "缺少 measurements.jsonl"}
    err_a, err_b = [], []
    for line in meas_path.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        rec = json.loads(line)
        if rec.get("qc_flag") != "OK":
            continue
        pose = rec.get("pose") or {}
        gimbal = rec.get("gimbal") or {}
        if "yaw_deg" not in gimbal:
            continue
        bearing = math.degrees(math.atan2(PEER_ANCHOR["y"] - pose["y"],
                                          PEER_ANCHOR["x"] - pose["x"]))
        target_a = _norm(bearing - pose.get("yaw_deg", 0.0))
        err_a.append(abs(_norm(gimbal["yaw_deg"] - target_a)))
        if dual:
            peer = rec.get("gimbal_peer") or {}
            if "yaw_deg" in peer:
                back = math.degrees(math.atan2(pose["y"] - PEER_ANCHOR["y"],
                                               pose["x"] - PEER_ANCHOR["x"]))
                target_b = _norm(back - (-90.0))
                err_b.append(abs(_norm(peer["yaw_deg"] - target_b)))
    out = {"n_a": len(err_a), "rms_a_deg": _rms(err_a), "p95_a_deg": _p95(err_a),
           "max_a_deg": round(max(err_a), 2) if err_a else None}
    if dual:
        out.update({"n_b": len(err_b), "rms_b_deg": _rms(err_b),
                    "p95_b_deg": _p95(err_b),
                    "max_b_deg": round(max(err_b), 2) if err_b else None})
    return out


def _run_collector(scenario: Path, run_id: str, log_path: Path) -> tuple[int, float]:
    t0 = time.monotonic()
    with log_path.open("w", encoding="utf-8") as log:
        proc = subprocess.run(
            [sys.executable, "-m", "collector.main", "run",
             "--scenario", str(scenario), "--run-id", run_id],
            cwd=REPO_ROOT, stdout=log, stderr=subprocess.STDOUT, timeout=1500)
    return proc.returncode, round(time.monotonic() - t0, 1)


def _run_profile(profile: str, speed: float, seed: int, tag: str) -> dict:
    """单档压测：复位 → 置电/倍速/注入档 → 监视互锁 → 跑 12 点 → 离线分析。"""
    _http("POST", "/test/reset", {})
    _http("POST", "/test/speed", {"speed_multiplier": speed})
    _http("POST", "/test/battery", {"terminal_id": "ugv_01", "soc_pct": 100.0})
    _http("POST", "/test/battery", {"terminal_id": "ugv_02", "soc_pct": 100.0})
    inj = _http("POST", "/test/error-injection",
                {"enabled": profile != "off", "profile": profile, "seed": seed})
    assert inj["profile"] == profile, f"注入档位设置失败：{inj}"
    run_id = f"RUN_S2_{tag}_{datetime.now(timezone.utc).strftime('%Y%m%d_%H%M%S')}"
    monitor = InterlockMonitor()
    monitor.start()
    try:
        rc, wall_s = _run_collector(SINGLE_SCENARIO, run_id,
                                    REPO_ROOT / f"runs/stress_{tag}.log")
    finally:
        interlock = monitor.stop()
    run_dir = REPO_ROOT / "runs" / run_id
    result = json.loads((run_dir / "result.json").read_text(encoding="utf-8"))
    manifest = json.loads((run_dir / "run_manifest.json").read_text(encoding="utf-8"))
    skip_reasons: dict[str, int] = {}
    for line in (run_dir / "measurements.jsonl").read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        rec = json.loads(line)
        if rec.get("qc_flag") == "SKIP":
            reason = rec.get("skip_reason", "?")
            skip_reasons[reason] = skip_reasons.get(reason, 0) + 1
    total = result["points_total"]
    settle_p95_wall = result.get("settle_p95_s")
    # 状态机记的是墙钟秒；验收线是仿真秒（含 2–3 s 消振），按倍速换算后对照。
    settle_p95_sim = round(settle_p95_wall * speed, 2) if settle_p95_wall else None
    return {
        "profile": profile,
        "run_id": run_id,
        "run_dir": f"runs/{run_id}/",
        "returncode": rc,
        "wall_time_s": wall_s,
        "injection": manifest.get("error_injection"),
        "points_total": total,
        "points_completed": result["points_completed"],
        "points_skipped": result["points_skipped"],
        "retries_total": result["retries_total"],
        "retry_rate": round(result["retries_total"] / max(1, total), 4),
        "skip_reasons": skip_reasons,
        "settle_p95_s_wall": settle_p95_wall,
        "settle_p95_s": settle_p95_sim,
        "settle_p95_note": ("无通过样本（SETTLE 一次未通过）"
                            if not settle_p95_wall and result["points_completed"] == 0
                            else None),
        "mean_align_error_deg_self_ref": result.get("mean_align_error_deg"),
        "align_true_bearing": _analyze_align(run_dir, dual=False),
        "odom": _analyze_odom(run_dir),
        "interlock": interlock,
        "battery_soc_pct_end": result.get("battery_soc_pct"),
    }


def _run_dual_off(speed: float, seed: int) -> dict:
    _http("POST", "/test/reset", {})
    _http("POST", "/test/speed", {"speed_multiplier": speed})
    _http("POST", "/test/battery", {"terminal_id": "ugv_01", "soc_pct": 100.0})
    _http("POST", "/test/battery", {"terminal_id": "ugv_02", "soc_pct": 100.0})
    _http("POST", "/test/error-injection",
          {"enabled": False, "profile": "off", "seed": seed})
    run_id = f"RUN_S2_DUAL_OFF_{datetime.now(timezone.utc).strftime('%Y%m%d_%H%M%S')}"
    monitor = InterlockMonitor()
    monitor.start()
    try:
        rc, wall_s = _run_collector(DUAL_SCENARIO, run_id,
                                    REPO_ROOT / "runs/stress_dual_off.log")
    finally:
        interlock = monitor.stop()
    run_dir = REPO_ROOT / "runs" / run_id
    result = json.loads((run_dir / "result.json").read_text(encoding="utf-8"))
    settle_p95_wall = result.get("settle_p95_s")
    settle_p95_sim = round(settle_p95_wall * speed, 2) if settle_p95_wall else None
    return {
        "profile": "off-dual",
        "run_id": run_id,
        "run_dir": f"runs/{run_id}/",
        "returncode": rc,
        "wall_time_s": wall_s,
        "points_total": result["points_total"],
        "points_completed": result["points_completed"],
        "points_skipped": result["points_skipped"],
        "retries_total": result["retries_total"],
        "retry_rate": round(result["retries_total"] / max(1, result["points_total"]), 4),
        "settle_p95_s_wall": settle_p95_wall,
        "settle_p95_s": settle_p95_sim,
        "mean_align_error_deg_self_ref": result.get("mean_align_error_deg"),
        "mean_align_error_deg_peer_self_ref": result.get("mean_align_error_deg_peer"),
        "align_true_bearing": _analyze_align(run_dir, dual=True),
        "odom": _analyze_odom(run_dir),
        "interlock": interlock,
        "battery_soc_pct_end": result.get("battery_soc_pct"),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="阶段 2 量化压测（方案 §4.3）")
    parser.add_argument("--profiles", nargs="+", default=list(PROFILES),
                        choices=list(PROFILES))
    parser.add_argument("--skip-dual", action="store_true")
    parser.add_argument("--speed", type=float, default=5.0)
    parser.add_argument("--seed", type=int, default=20261210)
    parser.add_argument("--out", default="runs/stress_phase2_summary.json")
    args = parser.parse_args()

    server_log = (REPO_ROOT / "runs/stress_navis_server.log").open("w", encoding="utf-8")
    server = subprocess.Popen(
        [sys.executable, "-m", "backend.navis_server", "--scene", "corridor_lab",
         "--speed", str(args.speed)],
        cwd=REPO_ROOT, stdout=server_log, stderr=subprocess.STDOUT)
    try:
        deadline = time.time() + 60
        while time.time() < deadline:
            try:
                if _http("GET", "/health", timeout=2.0).get("status") == "ok":
                    break
            except Exception:
                time.sleep(0.5)
        else:
            print("替身启动超时", flush=True)
            return 1
        print(f"替身已启动（{args.speed}×，corridor_lab）", flush=True)
        summary = {"date": datetime.now(timezone.utc).isoformat(),
                   "speed_multiplier": args.speed, "seed": args.seed,
                   "scenario": "corridor_lab 12 点（corridor_12pts_charge_demo.yaml）",
                   "runs": []}
        for profile in args.profiles:
            print(f"=== 压测档位 {profile} ===", flush=True)
            summary["runs"].append(_run_profile(profile, args.speed, args.seed,
                                                profile.upper()))
            print(json.dumps(summary["runs"][-1], ensure_ascii=False, indent=2), flush=True)
        if not args.skip_dual:
            print("=== 双车对准 off 档 ===", flush=True)
            summary["runs"].append(_run_dual_off(args.speed, args.seed))
            print(json.dumps(summary["runs"][-1], ensure_ascii=False, indent=2), flush=True)
        out_path = Path(args.out)
        if not out_path.is_absolute():
            out_path = REPO_ROOT / out_path
        out_path.write_text(json.dumps(summary, ensure_ascii=False, indent=2),
                            encoding="utf-8")
        print(f"压测汇总：{out_path}", flush=True)
        return 0
    finally:
        server.terminate()
        try:
            server.wait(timeout=10)
        except subprocess.TimeoutExpired:
            server.kill()
        server_log.close()


if __name__ == "__main__":
    raise SystemExit(main())
