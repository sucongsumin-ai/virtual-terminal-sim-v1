"""采集程序 CLI（阶段 1：本地通过 CLI 或 Mock 指令独立驱动验收，不依赖上位平台）。

用法（仓库根目录）：
    # 1) 启动 NAVIS 替身（另一终端）
    .venv/bin/python -m backend.navis_server --scene corridor_lab --speed 5
    # 2) 单点→多点验收（12 点 + <20%→90% 回充续作断点恢复演示）
    .venv/bin/python -m collector.main run --scenario collector/scenarios/corridor_12pts_charge_demo.yaml
    # 3) realistic 档 250–500 点快进测算
    .venv/bin/python -m collector.main estimate --points 250 500
    # 4) 落盘校验
    .venv/bin/python -m collector.main check --run runs/<run_id>
"""

from __future__ import annotations

import argparse
import asyncio
import json
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import yaml

from collector.battery_model import estimate_points
from collector.chassis_client import ChassisClient
from collector.mqtt_bridge import MqttBridge
from collector.odom_buffer import OdomBuffer
from collector.payload_client import create_payload_client
from collector.radio_driver import create_radio_driver
from collector.state_machine import MeasurementStateMachine
from collector.traceability import (EVENT_LOG_NAME, git_code_info,
                                    link_config_info, planned_points,
                                    read_events, reconstruct_resume,
                                    summarize_statistics)
from collector.writer import RunWriter, utc_now_iso

REPO_ROOT = Path(__file__).resolve().parents[1]
COLLECTOR_DIR = REPO_ROOT / "collector"


def load_config(path: str | Path | None = None) -> dict:
    target = Path(path) if path is not None else COLLECTOR_DIR / "config.yaml"
    with target.open(encoding="utf-8") as fh:
        return yaml.safe_load(fh)


def load_task(path: str | Path) -> dict:
    target = Path(path)
    with target.open(encoding="utf-8") as fh:
        if target.suffix in (".yaml", ".yml"):
            return yaml.safe_load(fh)
        return json.load(fh)


def new_run_id() -> str:
    return "RUN_" + datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S")


def build_manifest(*, run_id: str, task: dict, config: dict,
                   scene: dict, resume_from: dict | None,
                   error_injection: dict | None = None) -> dict:
    rf = task.get("rf", config.get("rf", {}))
    batt_cfg = config.get("battery", {})
    charge = task.get("charge", {})
    # 误差注入开关状态以替身实测为准（启动时查询），查不到才用本地配置兜底。
    ei = dict(error_injection) if error_injection is not None else dict(
        config.get("error_injection") or {})
    ei["enabled"] = bool(ei.get("enabled", False))
    if not ei["enabled"]:
        ei["profile"] = "off"
    return {
        "run_id": run_id,
        "task_id": task.get("task_id"),
        "scene_id": task.get("scene_id"),
        "mode": task.get("mode", "stationary"),
        "source": "collector",
        "operation": task.get("operation"),
        "points_total": len(task.get("points", [])),
        "next_point_index": (resume_from or {}).get("next_point_index", 0),
        "resume_from_point_index": (resume_from or {}).get("next_point_index", 0),
        "completed_point_ids": (resume_from or {}).get("completed_point_ids", []),
        "degraded_point_ids": (resume_from or {}).get("degraded_point_ids", []),
        "skipped_point_ids": (resume_from or {}).get("skipped_point_ids", []),
        "skip_reasons": (resume_from or {}).get("skip_reasons", {}),
        # 追溯：实际代码提交/dirty、链路配置指纹与参数快照、有序计划点。
        # 真相模型：measurements.jsonl 为最终记录唯一真相，checkpoint 为索引。
        "traceability": {
            "code": git_code_info(REPO_ROOT),
            # 统一参数快照（与后端 run 历史同 schema）：指纹+数值+来源；
            # rf 实际值参与同名漂移检测，但不驱动链路模型。
            "link_config": link_config_info(
                REPO_ROOT / "backend" / "link_config.json", collector_rf=rf),
            "truth_source": "measurements.jsonl",
            "checkpoint_role": "resume_index_only",
            "statistics_source": EVENT_LOG_NAME,
        },
        "planned_points": planned_points(task),
        "rf": {"freq_hz": rf.get("freq_hz"), "bandwidth_hz": rf.get("bandwidth_hz"),
               "tx_gain_db": rf.get("tx_gain_db"), "rx_gain_db": rf.get("rx_gain_db"),
               "sample_rate_hz": rf.get("sample_rate_hz"),
               "capture_s": rf.get("capture_s")},
        "battery": {"capacity_wh": 1152,
                    "profile": batt_cfg.get("profile", "demo"),
                    "resume_soc_pct": charge.get("resume_soc_pct", batt_cfg.get("resume_soc_pct", 90)),
                    "return_soc_pct": charge.get("return_soc_pct", batt_cfg.get("return_soc_pct", 20))},
        "error_injection": ei,
        "clock_source": config.get("rf", {}).get("clock_source", "internal"),
        "clock_locked": bool(config.get("rf", {}).get("clock_locked", False)),
        # 阶段 3：记录本次实际生效的驱动选择（配置切换可追溯；落盘格式其余不变）。
        "drivers": {"radio": (config.get("rf", {}) or {}).get("driver", "mock"),
                    "payload": (config.get("payload", {}) or {}).get("driver", "navis_http"),
                    "chassis": "navis_http"},
        "map": {"name": scene.get("scene_id"), "sha256": scene.get("sha256")},
        "antenna_lever_arm": {
            "base_offset_m": 0.89,
            "phase_center_z_m": "max(0.89, lift_height_m)（随杆高变化的动态杆臂，占位）",
            "mast_x_offset_m": -0.04},
        "created_at_utc": utc_now_iso(),
        "schema_version": 1,
    }


async def _odom_http_fallback(chassis: ChassisClient, odom: OdomBuffer,
                              stop: asyncio.Event) -> None:
    """WS 迟迟无帧时的 HTTP 轮询兜底（20 Hz），不阻塞主流程。"""
    await asyncio.sleep(3.0)
    while not stop.is_set():
        if len(odom) >= 5:
            await asyncio.sleep(1.0)
            continue
        try:
            pose = await asyncio.to_thread(chassis.get_pose)
            odom.push(pose)
        except Exception:
            pass
        await asyncio.sleep(0.05)


async def _charge_demo_driver(chassis: ChassisClient, sm: MeasurementStateMachine,
                              inject_after_points: int, fast_forward_after_s: float,
                              stop: asyncio.Event) -> None:
    """验收演示驱动（仅替身演示用）：
    完成 inject_after_points 个点后置电量 19%（触发低电返航）；
    状态机进入 CHARGING 后 fast_forward_after_s 秒置电量 100%
    （模拟回充至 ≥90% 出桩，真实等待逻辑仍在状态机内跑）。
    """
    injected = False
    while not stop.is_set():
        if not injected and len(sm.completed_ids) >= inject_after_points:
            try:
                chassis.test_set_battery(19.0)
                print(f"[charge-demo] 已完成 {len(sm.completed_ids)} 点，置电量 19%（触发低电返航）",
                      flush=True)
            except Exception as exc:
                print(f"[charge-demo] 置电量失败：{exc}", flush=True)
            injected = True
        if injected and sm.phase == "CHARGING":
            await asyncio.sleep(fast_forward_after_s)
            try:
                chassis.test_set_battery(100.0)
                print("[charge-demo] 回充快进：置电量 100%（≥90% 出桩续作）", flush=True)
            except Exception as exc:
                print(f"[charge-demo] 回充快进失败：{exc}", flush=True)
            return
        if sm.phase == "COMPLETED":
            return
        await asyncio.sleep(0.2)


async def cmd_run(args) -> int:
    config = load_config(args.config)
    task = load_task(args.scenario or args.task)
    task.setdefault("task_id", task.get("task_id") or f"TASK_{int(time.time())}")
    task.setdefault("operation", "measurement.multi_point_collect")
    navis_cfg = config.get("navis", {})
    http_base = navis_cfg.get("http_base", "http://127.0.0.1:8880")
    ws_base = navis_cfg.get("ws_base", "ws://127.0.0.1:9090")
    terminal_id = navis_cfg.get("terminal_id", "ugv_01")

    chassis = ChassisClient(http_base, terminal_id)
    # -- 阶段 3 切换预检 1：底盘 health（真车 IP 切换后不通即拒绝启动）--
    try:
        chassis.health()
    except Exception as exc:
        print(f"[切换预检] 底盘未接通：GET {http_base}{chassis.http.prefix}/health 失败：{exc}。"
              "拒绝启动（未接通真车/替身时不许继续跑）。请核对 navis.http_base/ws_base，"
              "或确认替身/真车已启动。", flush=True)
        return 1
    # 替身倍速（仅演示快进）：经 NAVIS /test/speed 设置。
    speed = float(config.get("sim_speed_multiplier", 1.0) or 1.0)
    try:
        chassis.test_set_speed(speed)
    except Exception as exc:
        print(f"设置替身倍速失败（继续用当前倍速）：{exc}", flush=True)
    odom = OdomBuffer(ws_base, terminal_id,
                      maxlen=int(config.get("odom", {}).get("buffer_maxlen", 5000)))

    def _is_moving() -> bool:
        pose = odom.latest()
        return bool(pose and pose.get("task_state") in ("MOVING", "RETURNING"))

    # -- 阶段 3 切换预检 2：上装驱动（配置切换；串口/网口占位未接通即拒绝启动）--
    payload_cfg = config.get("payload", {}) or {}
    payload_name = args.payload_driver or payload_cfg.get("driver", "navis_http")
    try:
        payload = create_payload_client(
            payload_name, http_base=http_base, terminal_id=terminal_id,
            is_moving=_is_moving,
            serial_port=payload_cfg.get("serial_port", "") or "",
            serial_baud=int(payload_cfg.get("serial_baud", 115200) or 115200),
            network_host=payload_cfg.get("network_host", "") or "",
            network_port=int(payload_cfg.get("network_port", 0) or 0))
    except (ValueError, RuntimeError) as exc:
        print(f"[切换预检] 上装驱动 {payload_name!r} 拒绝启动：{exc}", flush=True)
        return 1
    peer_chassis = peer_payload = None
    if task.get("operation") == "measurement.dual_align_collect":
        peer_id = navis_cfg.get("peer_terminal_id", "ugv_02")
        peer_chassis = ChassisClient(http_base, peer_id)
        try:
            peer_payload = create_payload_client(
                payload_name, http_base=http_base, terminal_id=peer_id,
                serial_port=payload_cfg.get("serial_port", "") or "",
                serial_baud=int(payload_cfg.get("serial_baud", 115200) or 115200),
                network_host=payload_cfg.get("network_host", "") or "",
                network_port=int(payload_cfg.get("network_port", 0) or 0))
        except (ValueError, RuntimeError) as exc:
            print(f"[切换预检] 对端上装驱动 {payload_name!r} 拒绝启动：{exc}", flush=True)
            return 1

    rf_cfg = task.get("rf", config.get("rf", {}))
    # -- 阶段 3 切换预检 3：射频驱动（配置切换；uhd 占位未接通即拒绝启动）--
    radio_name = args.radio or (config.get("rf", {}) or {}).get("driver", "mock")
    try:
        radio = create_radio_driver(
            radio_name, clock_source=rf_cfg.get("clock_source", "internal"),
            clock_locked=bool(rf_cfg.get("clock_locked", False)))
    except ValueError as exc:
        print(f"[切换预检] 射频驱动 {radio_name!r} 拒绝启动：{exc}", flush=True)
        return 1
    try:
        radio.open(rf_cfg)
    except Exception as exc:
        print(f"[切换预检] 射频驱动 {radio_name!r} 打开失败，拒绝启动：{exc}"
              "（不静默回落 Mock 冒充实采）", flush=True)
        return 1
    # 把本次实际生效的驱动名写进配置，供 build_manifest 记录到 run_manifest.json。
    config["rf"] = dict(config.get("rf") or {})
    config["rf"]["driver"] = radio_name
    config["payload"] = dict(config.get("payload") or {})
    config["payload"]["driver"] = payload_name

    run_root = Path(config.get("writer", {}).get("run_root", "runs"))
    if not run_root.is_absolute():
        run_root = REPO_ROOT / run_root
    resume_from = None
    if args.resume:
        planned_ids = [pt["point_id"] for pt in planned_points(task)]
        resume_from = reconstruct_resume(run_root / args.resume, planned_ids)
        if resume_from is not None:
            run_id = args.resume
            _stats = resume_from.get("statistics") or {}
            print(f"断点恢复（真相=measurements.jsonl）：从 "
                  f"next_point_index={resume_from.get('next_point_index')} 继续"
                  f"（run_id={run_id}，已完成 {resume_from.get('completed_point_ids')}，"
                  f"降级 {resume_from.get('degraded_point_ids')}，"
                  f"跳过 {resume_from.get('skipped_point_ids')}，"
                  f"全程统计 retries_total={_stats.get('retries_total')} "
                  f"停稳样本={_stats.get('settle_sample_count')} "
                  f"统计完整={_stats.get('statistics_complete')}"
                  f"{_stats.get('statistics_incomplete_reasons') or ''}）",
                  flush=True)
        else:
            print(f"未找到 {run_root / args.resume} 的测量日志/检查点，按新任务跑", flush=True)
            run_id = new_run_id()
    else:
        run_id = args.run_id or new_run_id()

    try:
        scene = chassis.get_scene()
    except Exception:
        scene = {"scene_id": task.get("scene_id"), "sha256": None}
    # 误差注入开关状态以替身实测为准（方案 §4.1：不许静默注入）。
    error_injection = None
    try:
        error_injection = chassis.http.request("GET", "/test/error-injection",
                                               timeout_name="odom")
        print(f"替身误差注入状态：enabled={error_injection.get('enabled')} "
              f"profile={error_injection.get('profile')}", flush=True)
    except Exception as exc:
        print(f"查询替身误差注入状态失败（用本地配置兜底）：{exc}", flush=True)
    if error_injection is not None:
        config["error_injection"] = {
            "enabled": bool(error_injection.get("enabled", False)),
            "profile": error_injection.get("profile", "off"),
            "seed": error_injection.get("seed"),
            "clock_offset_ms": error_injection.get("clock_offset_ms"),
        }
    manifest = build_manifest(run_id=run_id, task=task, config=config,
                              scene=scene, resume_from=resume_from,
                              error_injection=error_injection)
    writer = RunWriter(run_root, run_id, manifest,
                       gzip_odom=bool(config.get("writer", {}).get("gzip_odom", True)))

    mqtt = MqttBridge(config.get("mqtt", {}))
    mqtt.start()
    odom.start()
    stop = asyncio.Event()
    fallback = asyncio.create_task(_odom_http_fallback(chassis, odom, stop))
    sm = MeasurementStateMachine(
        chassis=chassis, payload=payload, radio=radio, odom=odom, writer=writer,
        config=config, task=task, peer_chassis=peer_chassis, peer_payload=peer_payload,
        mqtt=mqtt, resume_from=resume_from,
        on_phase=lambda phase, info: print(f"[{info['point_id'] or '-'}] {phase} "
                                           f"(point {info['point_index'] + 1}/{info['point_count']} "
                                           f"attempt {info['attempt']})", flush=True))
    demo_task = None
    if args.charge_demo:
        demo_task = asyncio.create_task(_charge_demo_driver(
            chassis, sm, args.inject_after_points, args.charge_fast_forward_after_s, stop))
    t0 = time.monotonic()
    try:
        metadata = await sm.run()
    finally:
        stop.set()
        if demo_task:
            demo_task.cancel()
        fallback.cancel()
        odom.stop()
        mqtt.stop()
    metadata["wall_time_s"] = round(time.monotonic() - t0, 1)
    writer.write_result(metadata)
    final_odom = writer.finalize_odom()
    metadata["odom_file"] = final_odom
    writer.write_result(metadata)
    mqtt.publish_result(metadata)
    print(json.dumps(metadata, ensure_ascii=False, indent=2))
    print(f"落盘：{writer.run_dir}")
    return 0 if metadata["points_completed"] == metadata["points_total"] else 2


def cmd_estimate(args) -> int:
    print("realistic 档快进测算（占位功率分档，待实测替换；只加速墙钟推进，不改能量积分语义）")
    for n in args.points:
        est = estimate_points(n)
        print(f"  {n} 点：单点 {est['energy_per_point_wh']} Wh/点，总 {est['total_energy_wh']} Wh"
              f"（可用 806.4 Wh），仿真耗时 {est['total_time_sim_min']} min，"
              f"可行：{'是' if est['feasible'] else '否'}")
    scheme = estimate_points(400, point_spacing_m=12.0, speed_mps=0.8, dwell_s=10.0)
    print(f"方案 §2.4 例数（点间距 12 m、采集 10 s）：单点 {scheme['energy_per_point_wh']} Wh，"
          f"上限约 {scheme['max_points']} 点，保守口径 250–500 点")
    print(f"回充 20%→90% 预算：{estimate_points(1)['charge_budget_20_to_90_min'][0]}–"
          f"{estimate_points(1)['charge_budget_20_to_90_min'][1]} min（含恒压段 10–15 min）")
    return 0


def cmd_check(args) -> int:
    run_dir = Path(args.run)
    if not run_dir.is_absolute():
        run_dir = REPO_ROOT / run_dir
    problems: list[str] = []
    manifest_path = run_dir / "run_manifest.json"
    meas_path = run_dir / "measurements.jsonl"
    ckpt_path = run_dir / "checkpoint.json"
    if not manifest_path.exists():
        problems.append("缺少 run_manifest.json")
        manifest = {}
    else:
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        for key in ("run_id", "task_id", "scene_id", "mode", "rf", "battery",
                    "clock_source", "clock_locked", "error_injection"):
            if key not in manifest:
                problems.append(f"manifest 缺少字段 {key}")
    ok_points = skip_points = degraded_points = 0
    final_seen: dict = {}
    max_align_err_ms = 0.0
    measurements = []
    if not meas_path.exists():
        problems.append("缺少 measurements.jsonl")
    else:
        for line in meas_path.read_text(encoding="utf-8").splitlines():
            if not line.strip():
                continue
            rec = json.loads(line)
            measurements.append(rec)
            if rec.get("qc_flag") in ("OK", "DEGRADED", "SKIP"):
                pid = rec.get("point_id")
                if pid in final_seen:
                    problems.append(f"{pid} 有重复最终记录")
                final_seen[pid] = rec.get("qc_flag")
            if rec.get("qc_flag") in ("OK", "DEGRADED"):
                if rec.get("qc_flag") == "DEGRADED":
                    degraded_points += 1
                else:
                    ok_points += 1
                if "sigmf" not in rec:
                    problems.append(f"{rec.get('point_id')} 缺少 SigMF 索引")
                else:
                    for f in (rec["sigmf"].get("meta_file"), rec["sigmf"].get("data_file")):
                        if f and not (run_dir / f).exists():
                            problems.append(f"{rec.get('point_id')} 缺少 SigMF 文件 {f}")
                if "t_start" not in rec or "t_end" not in rec:
                    problems.append(f"{rec.get('point_id')} 缺少窗口时间戳")
            elif rec.get("qc_flag") == "SKIP":
                skip_points += 1
    odom_gz = run_dir / "odom_50hz.csv.gz"
    odom_csv = run_dir / "odom_50hz.csv"
    odom_path = odom_gz if odom_gz.exists() else odom_csv
    odom_rows = 0
    odom_monos: list[int] = []
    if odom_path is None or not odom_path.exists():
        problems.append("缺少 odom_50hz.csv(.gz)")
    else:
        import gzip as _gzip
        opener = _gzip.open if odom_path.suffix == ".gz" else open
        with opener(odom_path, "rt", encoding="utf-8") as fh:
            header = fh.readline().strip()
            if header != ("timestamp_mono_ms,timestamp_utc_ms,clock_offset_ms,x,y,yaw_deg,"
                          "linear_vel_mps,angular_vel_radps,covariance_trace_m2,localization_status"):
                problems.append(f"odom 表头不符：{header}")
            prev_mono = -1
            for line in fh:
                if not line.strip():
                    continue
                odom_rows += 1
                mono = int(line.split(",", 1)[0])
                odom_monos.append(mono)
                if mono < prev_mono:
                    problems.append("odom 时间戳非单调")
                    break
                prev_mono = mono
    # 时间戳对齐误差：每个 OK 点的窗口起止在 odom 轨迹上的最近帧偏差（验收线 <50 ms）。
    import bisect as _bisect
    for rec in measurements:
        if rec.get("qc_flag") not in ("OK", "DEGRADED") or not odom_monos:
            continue
        for key in ("t_start", "t_end"):
            target = rec[key]["timestamp_mono_ms"]
            i = _bisect.bisect_left(odom_monos, target)
            cands = [odom_monos[j] for j in (i - 1, i) if 0 <= j < len(odom_monos)]
            if cands:
                max_align_err_ms = max(max_align_err_ms,
                                       min(abs(c - target) for c in cands))
    if odom_monos and max_align_err_ms >= 50:
        problems.append(f"时间戳对齐误差 {max_align_err_ms} ms ≥ 50 ms")
    ckpt = json.loads(ckpt_path.read_text(encoding="utf-8")) if ckpt_path.exists() else None
    # 全程统计（events.jsonl）：旧 run 无事件日志只标统计不完整，
    # 不把旧数据判 FAIL；事件日志本身撕裂/缺口/冲突则记问题。
    events_path = run_dir / EVENT_LOG_NAME
    events, events_torn = read_events(events_path)
    extra_reasons = []
    if (measurements or ckpt) and not events_path.exists():
        extra_reasons.append("legacy_run_without_event_log")
    statistics = summarize_statistics(
        events, extra_incomplete_reasons=extra_reasons,
        torn_tail=events_torn)
    for reason in statistics["statistics_incomplete_reasons"]:
        if reason != "legacy_run_without_event_log":
            problems.append(f"统计事件日志不完整：{reason}")
    result = {"run_dir": str(run_dir), "manifest_ok": not problems,
              "ok_points": ok_points, "degraded_points": degraded_points,
              "skip_points": skip_points,
              "final_outcomes": final_seen,
              "traceability_present": "traceability" in manifest,
              "planned_points": len(manifest.get("planned_points", [])),
              "odom_rows": odom_rows, "odom_file": odom_path.name if odom_path else None,
              "checkpoint": ckpt, "statistics": statistics,
              "problems": problems,
              "timestamp_align_max_err_ms": max_align_err_ms,
              "verdict": "PASS" if not problems else "FAIL"}
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return 0 if not problems else 1


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(prog="collector.main", description="车载采集程序 CLI")
    sub = parser.add_subparsers(dest="command", required=True)
    p_run = sub.add_parser("run", help="执行一次多点采集任务")
    p_run.add_argument("--config", default=None)
    p_run.add_argument("--task", default=None, help="任务 JSON（契约 v1.0-draft 参数）")
    p_run.add_argument("--scenario", default=None, help="场景 YAML（同任务结构）")
    p_run.add_argument("--run-id", default=None)
    p_run.add_argument("--resume", default=None, help="从 runs/<run_id>/checkpoint.json 断点恢复")
    p_run.add_argument("--radio", default=None, choices=["mock", "uhd"],
                       help="射频驱动（默认取配置 rf.driver；命令行优先于配置）")
    p_run.add_argument("--payload-driver", default=None,
                       choices=["navis_http", "serial", "network"],
                       help="上装驱动（默认取配置 payload.driver；命令行优先于配置）")
    p_run.add_argument("--charge-demo", action="store_true",
                       help="验收演示：中途置低电量触发回充，快进后出桩续作")
    p_run.add_argument("--inject-after-points", type=int, default=6)
    p_run.add_argument("--charge-fast-forward-after-s", type=float, default=5.0)
    p_run.set_defaults(func=lambda a: asyncio.run(cmd_run(a)))
    p_est = sub.add_parser("estimate", help="realistic 档 250–500 点快进测算")
    p_est.add_argument("--points", type=int, nargs="+", default=[250, 500])
    p_est.set_defaults(func=lambda a: cmd_estimate(a))
    p_chk = sub.add_parser("check", help="校验一次落盘")
    p_chk.add_argument("--run", required=True)
    p_chk.set_defaults(func=lambda a: cmd_check(a))
    args = parser.parse_args(argv)
    if args.command == "run" and not (args.task or args.scenario):
        parser.error("run 需要 --task 或 --scenario")
    return args.func(args)


if __name__ == "__main__":
    raise SystemExit(main())
