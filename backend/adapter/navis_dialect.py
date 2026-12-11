"""Dialect 配置加载与键名映射（方案 §2.2）。

只翻译，不决策。未知键直接报错，不静默猜测。
"""

from __future__ import annotations

from pathlib import Path
from typing import Any, Dict

import yaml

DEFAULT_PATH = Path(__file__).resolve().parent / "navis_dialect.yaml"


class DialectError(ValueError):
    pass


def load_dialect(path: str | Path | None = None) -> Dict[str, Any]:
    target = Path(path) if path is not None else DEFAULT_PATH
    with target.open(encoding="utf-8") as handle:
        data = yaml.safe_load(handle)
    if not isinstance(data, dict) or "transport" not in data:
        raise DialectError(f"Dialect 配置不完整：{target}")
    return data


def http_prefix(dialect: Dict[str, Any]) -> str:
    return str(dialect["transport"]["http_prefix"])


def timeout_ms(dialect: Dict[str, Any], name: str) -> int:
    try:
        return int(dialect["transport"]["timeout_ms"][name])
    except KeyError as exc:
        raise DialectError(f"Dialect 缺少 timeout_ms.{name}") from exc


def map_fields(mapping: Dict[str, str], raw: Dict[str, Any], *, strict: bool = True) -> Dict[str, Any]:
    """按 mapping（内部键 -> 线上键）把 raw 的线上键名翻成内部键名。

    strict=True 时：raw 里出现 mapping 值集合之外的键即报错（未知键不猜测）。
    """
    reverse = {wire: internal for internal, wire in mapping.items()}
    out: Dict[str, Any] = {}
    for key, value in raw.items():
        if key not in reverse:
            if strict:
                raise DialectError(f"未知字段 {key!r}，Dialect 未定义映射，不静默猜测")
            continue
        out[reverse[key]] = value
    return out


def map_pose(raw: Dict[str, Any], dialect: Dict[str, Any]) -> Dict[str, Any]:
    return map_fields(dialect["fields"]["pose"], raw)


def map_battery(raw: Dict[str, Any], dialect: Dict[str, Any]) -> Dict[str, Any]:
    return map_fields(dialect["fields"]["battery"], raw)


def normalize_localization_status(raw_status: str, dialect: Dict[str, Any]) -> str:
    """把线上定位状态值归一化为内部枚举 ok|degraded|lost；未知值报错。"""
    enums = dialect["enums"]["localization_status"]
    for internal, wires in enums.items():
        if raw_status in wires:
            return internal
    raise DialectError(f"未知 localization_status {raw_status!r}，Dialect 未定义映射")


def normalize_task_state(raw_state: str, dialect: Dict[str, Any]) -> str:
    enums = dialect["enums"]["task_state"]
    for internal, wires in enums.items():
        if raw_state in wires:
            return internal
    raise DialectError(f"未知 task_state {raw_state!r}，Dialect 未定义映射")
