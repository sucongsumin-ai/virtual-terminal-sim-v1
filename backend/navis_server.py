"""NAVIS 替身独立进程：HTTP :8880 + WS :9090 + 20 Hz 仿真步进。

用法（仓库根目录）：
    .venv/bin/python -m backend.navis_server --scene corridor_lab --speed 5

与主后端（:8000）共用 SimulationEngine 逻辑，但进程独立——替身就是
网络上另一台“车”，采集程序只认 IP 与 NAVIS 方言，不依赖主后端。
20 Hz 仿真步进与 50 Hz odom 推流都在本进程内。

注意：本进程不写 RunHistory（history=None），任务记录走采集程序落盘。
"""

from __future__ import annotations

import argparse
import asyncio
import logging
import signal
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import uvicorn

from backend.adapter.navis_standin import create_navis_app, create_navis_ws_app
from backend.engine.error_injector import PROFILES, ErrorInjector
from backend.engine.simulator import SimulationEngine

log = logging.getLogger("navis_server")


async def _simulation_loop(engine: SimulationEngine) -> None:
    """20 Hz 步进：dt_real 按真实流逝，倍速只缩放 dt_sim（双时钟，方案 §2.4）。"""
    tick = 0.05
    loop = asyncio.get_running_loop()
    last = loop.time()
    while True:
        now = loop.time()
        dt_real = min(0.12, max(0.005, now - last))
        last = now
        try:
            engine.step(dt_real)
        except Exception:
            log.exception("仿真步进失败")
        await asyncio.sleep(max(0.0, tick - (loop.time() - now)))


async def _serve(app, host: str, port: int) -> None:
    config = uvicorn.Config(app, host=host, port=port, log_level="warning")
    server = uvicorn.Server(config)
    await server.serve()


async def main_async(args) -> None:
    engine = SimulationEngine()
    if args.scene != engine.current_scene.scene_id:
        engine.switch_scene(args.scene)
    engine.set_speed(args.speed)
    engine.set_battery_profile(args.battery_profile)
    # 误差注入（方案 §4.1）：只在替身侧，默认关闭；也可在运行中经
    # POST /urlApi/test/error-injection 一键开关/换档（压测用）。
    error_injector = ErrorInjector(enabled=args.error_injection != "off",
                                   profile=args.error_injection,
                                   seed=args.error_injection_seed)
    log.info("NAVIS 替身启动：场景=%s 倍速=%s 电量档=%s 误差注入=%s HTTP=:%d WS=:%d",
             engine.current_scene.scene_id, engine.speed_multiplier,
             engine.battery_profile, error_injector.status(), args.http_port, args.ws_port)
    http_app = create_navis_app(engine, error_injector=error_injector)
    ws_app = create_navis_ws_app(engine, error_injector=error_injector)
    await asyncio.gather(
        _simulation_loop(engine),
        _serve(http_app, args.host, args.http_port),
        _serve(ws_app, args.host, args.ws_port),
    )


def main() -> None:
    parser = argparse.ArgumentParser(description="VTS NAVIS 真车替身（HTTP :8880 + WS :9090）")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--http-port", type=int, default=8880)
    parser.add_argument("--ws-port", type=int, default=9090)
    parser.add_argument("--scene", default="corridor_lab")
    parser.add_argument("--speed", type=float, default=1.0)
    parser.add_argument("--battery-profile", default="demo", choices=["demo", "realistic"])
    parser.add_argument("--error-injection", default="off", choices=list(PROFILES),
                        help="误差注入档位（方案 §4.1）：off|low|medium|high，默认 off（关闭）")
    parser.add_argument("--error-injection-seed", type=int, default=20261210,
                        help="误差注入随机种子（固定种子可复现压测）")
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    try:
        asyncio.run(main_async(args))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
