"""Publish data from an existing instrument owner. No tuning, emission or motion commands."""

import argparse
import re
import subprocess
import json
import time
from backend.engine.device_profiles import publish


def read_b210(usrp, role="rx", channel=0):
    if role not in ("tx", "rx", "relay"):
        raise ValueError("未知射频角色")
    direction = "tx" if role == "tx" else "rx"

    def query(name):
        return getattr(usrp, f"get_{direction}_{name}")(channel)

    info = getattr(usrp, f"get_usrp_{direction}_info")(channel)
    model = str(usrp.get_mboard_name())
    if "B210" not in model.upper() and "B210" not in str(info).upper():
        raise ValueError("检测到的设备不是 B210")
    return {
        "model": model,
        "serial": str(info.get("mboard_serial", "")),
        "channel": channel,
        "freq": query("freq") / 1e9,
        "bw": query("bandwidth") / 1e6,
        "rateMsps": query("rate") / 1e6,
        "rfGain": query("gain"),
        "clock": str(usrp.get_clock_source(0)),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("role", choices=["rx", "tx", "relay"])
    parser.add_argument("--serial", default="")
    parser.add_argument("--channel", default=0, choices=[0, 1], type=int)
    parser.add_argument("--once", action="store_true")
    args = parser.parse_args()
    try:
        import uhd
    except ImportError:
        raise SystemExit("UHD Python 未安装或运行库不可用")
    if args.serial and not args.serial.isalnum():
        raise SystemExit("无效序列号")
    address = "type=b200" + (",serial=" + args.serial if args.serial else "")
    if not args.serial:
        if hasattr(uhd, "find"):
            count = len(uhd.find(address))
        else:
            result = subprocess.run(
                ["uhd_find_devices", "--args", address], capture_output=True, timeout=8
            )
            count = len(re.findall(rb"serial:\s*\S+", result.stdout))
        if count != 1:
            raise SystemExit("未检测到唯一设备，请检查 USB 或填写序列号")
    usrp = uhd.usrp.MultiUSRP(address)
    while True:
        data = read_b210(usrp, args.role, args.channel)
        if args.once:
            print("VTS_SAMPLE=" + json.dumps(data))
            break
        publish(args.role, data, "UHD / " + args.role)
        time.sleep(1)


if __name__ == "__main__":
    main()
