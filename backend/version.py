"""代码版本标识（第 7 步批量/回放溯源用）。

优先环境变量 VTS_CODE_VERSION（部署/打包时注入）；否则读本地 git
HEAD 短号，工作树有未提交改动时加 -dirty；读不到明示 unknown，
不伪造版本号。
"""

from __future__ import annotations

import os
import subprocess
from functools import lru_cache
from pathlib import Path


@lru_cache(maxsize=1)
def code_version() -> str:
    env = os.environ.get("VTS_CODE_VERSION")
    if env:
        return env
    root = Path(__file__).resolve().parents[1]
    try:
        head = subprocess.run(
            ["git", "-C", str(root), "rev-parse", "--short", "HEAD"],
            capture_output=True, text=True, timeout=5)
        if head.returncode != 0 or not head.stdout.strip():
            return "unknown"
        version = head.stdout.strip()
        status = subprocess.run(
            ["git", "-C", str(root), "status", "--porcelain"],
            capture_output=True, text=True, timeout=5)
        if status.returncode == 0 and status.stdout.strip():
            version += "-dirty"
        return version
    except (OSError, subprocess.SubprocessError):
        return "unknown"
