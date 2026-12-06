"""Workers for the Windows linked-platform launcher."""

import os
import subprocess
import sys
from functools import partial
from pathlib import Path
from threading import Thread
from time import sleep

SIM_ROOT = Path(__file__).resolve().parents[1]
MQTT_PORT = 18883


def watch_stop(path, request_stop):
    def wait_for_request():
        while not path.is_file():
            sleep(0.2)
        request_stop()

    Thread(target=wait_for_request, name="linked-platform-stop", daemon=True).start()


def run_upper(stop_path):
    root = Path.cwd()
    deps = root / "runtime" / "dependencies"
    ready = deps / ".ready"
    if not ready.is_file():
        wheels = root / "wheels"
        pip_wheel = next(wheels.glob("pip-*.whl"))
        subprocess.run(
            [sys.executable, "-B", "-m", "pip", "--isolated", "install", "--no-index",
             "--find-links", str(wheels), "--target", str(deps), "--no-compile", "--upgrade",
             "-r", str(root / "tools" / "windows" / "requirements-runtime.txt")],
            env={**os.environ, "PYTHONPATH": str(pip_wheel)}, check=True,
        )
        ready.touch()
    sys.path[:0] = [str(root), str(deps)]
    from usrp_infra import cli
    from usrp_infra.deployment import Control

    # Use the portable dashboard's existing broker on a fixed port.
    cli.TestBroker = partial(cli.TestBroker, port=MQTT_PORT)
    runtime = root / "runtime" / "state"
    control = Control(runtime)
    watch_stop(stop_path, control.stop.set)
    return cli.dashboard(dict(
        runtime_dir=runtime, _managed=True, api_port=8791, enable_endpoints=True,
        mqtt=dict(host="127.0.0.1", tls=False),
        nodes=[dict(node_id=f"demo-{role}", devices=[f"mock-{role}"], runner="mock")
               for role in ("rx", "tx")],
    ), load_demo=True, control=control)


def run_sim(stop_path):
    sys.path[:0] = [str(SIM_ROOT), str(SIM_ROOT / ".venv" / "Lib" / "site-packages")]
    os.environ["PLATFORM_V2_BROKER"] = f"127.0.0.1:{MQTT_PORT}"
    import uvicorn

    server = uvicorn.Server(uvicorn.Config("backend.main:app", host="0.0.0.0", port=8000))
    watch_stop(stop_path, lambda: setattr(server, "should_exit", True))
    server.run()
    return 0 if server.started else 1


if __name__ == "__main__":
    service, stop = sys.argv[1:]
    runners = {"upper": run_upper, "sim": run_sim}
    raise SystemExit(runners[service](Path(stop)))
