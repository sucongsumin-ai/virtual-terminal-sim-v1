"""通信参数来源管理（VTS 第 8 步）：注册表元数据 + 统一参数快照 + 漂移检测。

口径：
- ``backend/link_config.json`` 是唯一有效通信参数源；注册表
  ``backend/link_param_registry.json`` 只登记元数据（单位、默认值说明、
  来源类别、核实状态、适用范围、消歧），不复制生效数值，避免双份维护。
- 快照把注册表元数据与生效源的实际数值在生成时合并（指纹+数值+来源），
  manifest 与后端 run 历史共用同一 schema。
- 三类参数分离：实际链路参数（驱动模型）、采集器 rf 记录元数据
  （不驱动链路模型）、自动恢复策略参数（演示质量门限）。
- 现状除公式常数外全部标「模型假设·未核实」；100 Mbps 仅模型封顶；
  通信质量等级是展示分级，与自动恢复演示质量门限分离。
"""

from __future__ import annotations

import hashlib
import json
import re
from pathlib import Path
from typing import Any, Dict, List, Optional

_BACKEND_DIR = Path(__file__).resolve().parent.parent
_REPO_ROOT = _BACKEND_DIR.parent
CONFIG_PATH = _BACKEND_DIR / "link_config.json"
REGISTRY_PATH = _BACKEND_DIR / "link_param_registry.json"
COLLECTOR_CONFIG_PATH = _REPO_ROOT / "collector" / "config.yaml"

SNAPSHOT_SCHEMA_VERSION = 1


def _sha256(raw: bytes) -> str:
    return hashlib.sha256(raw).hexdigest()


def load_registry(path: Optional[Path] = None) -> Dict[str, Any]:
    target = Path(path) if path is not None else REGISTRY_PATH
    with target.open(encoding="utf-8") as handle:
        return json.load(handle)


def registry_entries(registry: Optional[Dict[str, Any]] = None) -> List[Dict[str, Any]]:
    reg = registry if registry is not None else load_registry()
    return list(reg.get("parameters", []))


def _source_label(entry: Dict[str, Any]) -> str:
    source = entry.get("source_category", "未核实")
    verify = entry.get("verification_status", "未核实")
    if verify and verify != source:
        return f"{source}·{verify}"
    return str(source)


def _param_view(entry: Dict[str, Any], value: Any, value_present: bool) -> Dict[str, Any]:
    return {
        "value": value if value_present else None,
        "value_present": bool(value_present),
        "name_zh": entry.get("name_zh"),
        "unit": entry.get("unit"),
        "category": entry.get("category"),
        "source_category": entry.get("source_category"),
        "verification_status": entry.get("verification_status"),
        "source_label": _source_label(entry),
        "drives_link_model": bool(entry.get("drives_link_model")),
        "effective_source": entry.get("effective_source"),
        "default_description": entry.get("default_description"),
        "scope": entry.get("scope"),
        "replacement_condition": entry.get("replacement_condition"),
        "notes": entry.get("notes"),
        **({"alias_of": entry["alias_of"]} if entry.get("alias_of") else {}),
        **({"deprecated": True} if entry.get("deprecated") else {}),
    }


def read_collector_rf_defaults(path: Optional[Path] = None) -> Dict[str, Any]:
    """只读采集器 config.yaml 的 rf 段数值（记录元数据），不引入 yaml 依赖。

    解析失败返回空 dict（快照里标来源未知），绝不把 rf 当链路参数用。
    """
    target = Path(path) if path is not None else COLLECTOR_CONFIG_PATH
    try:
        lines = target.read_text(encoding="utf-8").splitlines()
    except Exception:
        return {}
    rf: Dict[str, Any] = {}
    in_rf = False
    for line in lines:
        if re.match(r"^rf:\s*(#.*)?$", line):
            in_rf = True
            continue
        if in_rf:
            if line and not line[0].isspace():
                break
            match = re.match(r"^\s+([A-Za-z_][A-Za-z0-9_]*):\s*([^#]+?)\s*(?:#.*)?$", line)
            if not match:
                continue
            key, raw = match.group(1), match.group(2).strip().strip('"').strip("'")
            try:
                value: Any = int(raw)
            except ValueError:
                try:
                    value = float(raw)
                except ValueError:
                    value = {"true": True, "false": False}.get(raw.lower(), raw)
            rf[key] = value
    return rf


def detect_parameter_drift(params: Dict[str, Any],
                           collector_rf: Optional[Dict[str, Any]] = None,
                           auto_mast_config: Optional[Dict[str, Any]] = None,
                           registry: Optional[Dict[str, Any]] = None) -> List[Dict[str, Any]]:
    """同名/别名/未登记参数漂移检测。只标记，不改任何生效数值。"""
    entries = registry_entries(registry)
    by_key = {e["key"]: e for e in entries}
    drift: List[Dict[str, Any]] = []

    def flag(code: str, severity: str, key: str, message: str, **extra: Any) -> None:
        drift.append({"code": code, "severity": severity, "key": key,
                      "message": message, **extra})

    # 注册表覆盖：生效源出现未登记键 / 注册表链路键在生效源缺失。
    for key in sorted(params):
        if key not in by_key:
            flag("unregistered_link_param", "warning", key,
                 f"link_config.json 参数 {key} 未在注册表登记，来源未标注")
    for entry in entries:
        if entry.get("category") in ("link_model", "display_grade") \
                and entry["key"] not in params:
            flag("registered_param_missing", "warning", entry["key"],
                 f"注册表参数 {entry['key']} 在 link_config.json 中缺失")

    # 旧兼容别名与新键不一致：以新键为准，显式标记（R6）。
    if "nlos_extra_loss_db" in params and "nlos_first_wall_db" in params \
            and params["nlos_extra_loss_db"] != params["nlos_first_wall_db"]:
        flag("alias_value_mismatch", "warning", "nlos_extra_loss_db",
             "旧键 nlos_extra_loss_db 与 nlos_first_wall_db 不一致，"
             "生效以 nlos_first_wall_db 为准",
             alias_value=params["nlos_extra_loss_db"],
             effective_value=params["nlos_first_wall_db"])

    # 采集器 rf：同名不同义恒定消歧标记；对应量数值不一致再报漂移（R2）。
    rf = collector_rf or {}
    if rf:
        for rf_key in sorted(rf):
            if f"rf.{rf_key}" not in by_key:
                flag("unregistered_collector_rf", "warning", f"rf.{rf_key}",
                     f"采集器 rf.{rf_key} 未在注册表登记")
        pairs = [
            ("freq_hz", "frequency_ghz", 1e9, "Hz↔GHz"),
            ("bandwidth_hz", "bandwidth_mhz", 1e6, "Hz↔MHz"),
        ]
        for rf_key, link_key, scale, unit_note in pairs:
            if rf.get(rf_key) is not None and params.get(link_key) is not None:
                expected = params[link_key] * scale
                if abs(float(rf[rf_key]) - expected) > max(1.0, expected * 1e-9):
                    flag("collector_rf_value_drift", "warning", f"rf.{rf_key}",
                         f"采集器 rf.{rf_key} 与链路参数 {link_key} 数值不一致"
                         f"（{unit_note}）；rf 仅记录元数据，不驱动链路模型",
                         collector_value=rf[rf_key], link_value=params[link_key])
        for rf_key, link_key, label in [
                ("tx_gain_db", "tx_gain_dbi", "发射"),
                ("rx_gain_db", "rx_gain_dbi", "接收")]:
            if rf.get(rf_key) is not None:
                same = params.get(link_key) is not None \
                    and float(rf[rf_key]) == float(params[link_key])
                flag("same_name_gain_disambiguation",
                     "info" if same else "warning", f"rf.{rf_key}",
                     f"rf.{rf_key} 是采集射频{label}增益（占位，不驱动链路模型），"
                     f"不是{label}天线增益 {link_key}（模型假设）；"
                     + ("当前数值巧合相同，仍是不同参数" if same
                        else "当前数值亦不同，禁止混用"),
                     collector_value=rf[rf_key], link_value=params.get(link_key))

    if auto_mast_config:
        for key in sorted(auto_mast_config):
            if f"auto_mast.{key}" not in by_key:
                flag("unregistered_auto_mast_param", "warning", f"auto_mast.{key}",
                     f"自动恢复参数 {key} 未在注册表登记")
    return drift


def build_parameter_snapshot(*, config: Dict[str, Any],
                             config_sha256: str,
                             file_sha256: Optional[str] = None,
                             loaded_sha256: Optional[str] = None,
                             collector_rf: Optional[Dict[str, Any]] = None,
                             collector_rf_source: Optional[str] = None,
                             auto_mast_config: Optional[Dict[str, Any]] = None,
                             registry_path: Optional[Path] = None) -> Dict[str, Any]:
    """统一参数快照（manifest 与后端 run 历史共用）。

    ``config``/``config_sha256`` 是实际生效（后端已加载）参数与指纹；
    ``file_sha256`` 是当前文件指纹，两者不一致标 ``params_stale=true``
    （改参未重启后端）；未知已加载指纹时 ``params_stale=None`` 并标
    ``params_stale_known=false``，不静默假装未过期。
    旧字段 path/sha256/params 保持兼容。
    """
    params = {k: v for k, v in config.items()
              if not k.startswith("_") and isinstance(v, (int, float, str, bool))}
    reg_path = Path(registry_path) if registry_path is not None else REGISTRY_PATH
    try:
        registry_raw = reg_path.read_bytes()
        registry = json.loads(registry_raw.decode("utf-8"))
        registry_sha = _sha256(registry_raw)
    except Exception:
        registry, registry_sha = {"parameters": []}, "unknown"
    entries = registry_entries(registry)

    parameters: Dict[str, Any] = {}
    collector_parameters: Dict[str, Any] = {}
    auto_parameters: Dict[str, Any] = {}
    code_constants: Dict[str, Any] = {}
    rf = collector_rf or {}
    auto = auto_mast_config or {}
    for entry in entries:
        key, category = entry["key"], entry.get("category")
        if category in ("link_model", "link_model_alias", "display_grade",
                        "display_grade_deprecated"):
            parameters[key] = _param_view(entry, params.get(key), key in params)
        elif category == "collector_metadata":
            short = key.split(".", 1)[1]
            collector_parameters[key] = _param_view(entry, rf.get(short), short in rf)
        elif category == "auto_recovery_policy":
            short = key.split(".", 1)[1]
            auto_parameters[key] = _param_view(entry, auto.get(short), short in auto)
        elif category == "code_constant":
            code_constants[key] = _param_view(entry, None, False)

    drift = detect_parameter_drift(params, collector_rf, auto_mast_config, registry)
    stale_known = loaded_sha256 is not None and file_sha256 is not None
    return {
        "schema_version": SNAPSHOT_SCHEMA_VERSION,
        "path": "backend/link_config.json",
        "sha256": config_sha256,
        "params": params,
        "effective_source": "backend/link_config.json（唯一有效通信参数源）",
        "registry_path": "backend/link_param_registry.json",
        "registry_sha256": registry_sha,
        "file_sha256": file_sha256,
        "loaded_sha256": loaded_sha256,
        "params_stale": (loaded_sha256 != file_sha256) if stale_known else None,
        "params_stale_known": bool(stale_known),
        "parameters": parameters,
        "collector_rf": {
            "role": "采集器记录元数据，不驱动链路模型",
            "source": collector_rf_source,
            "values": dict(rf),
            "parameters": collector_parameters,
        },
        "auto_recovery": {
            "role": "自动恢复策略参数（演示质量门限，相对门限，非真实中断）",
            "values": dict(auto),
            "parameters": auto_parameters,
        },
        "code_constants": code_constants,
        "parameter_drift": drift,
        "has_parameter_drift": any(d["severity"] == "warning" for d in drift),
        "source_summary": "除公式常数外全部为模型假设·未核实；100 Mbps 仅模型封顶",
    }


def compact_parameter_status(snapshot: Dict[str, Any]) -> Dict[str, Any]:
    """遥测下发的紧凑状态（完整快照进 run 历史/manifest，不逐帧下发）。"""
    warnings = [d for d in snapshot.get("parameter_drift", [])
                if d.get("severity") == "warning"]
    return {
        "effective_source": snapshot.get("effective_source"),
        "sha256": snapshot.get("sha256"),
        "file_sha256": snapshot.get("file_sha256"),
        "loaded_sha256": snapshot.get("loaded_sha256"),
        "registry_sha256": snapshot.get("registry_sha256"),
        "params_stale": snapshot.get("params_stale"),
        "params_stale_known": snapshot.get("params_stale_known"),
        "has_parameter_drift": snapshot.get("has_parameter_drift"),
        "drift_warning_count": len(warnings),
        "drift_warnings": warnings,
        "source_summary": snapshot.get("source_summary"),
    }


def backend_parameter_snapshot(auto_mast_config: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    """后端实际生效参数快照：以已加载参数/指纹为准，文件变更标 stale。"""
    from backend.engine.link_model import (current_file_sha256,
                                           effective_link_config,
                                           loaded_link_config_state)
    config = effective_link_config()
    state = loaded_link_config_state() or {}
    loaded_sha = state.get("loaded_sha256")
    return build_parameter_snapshot(
        config=config,
        config_sha256=loaded_sha or "unknown",
        file_sha256=current_file_sha256(),
        loaded_sha256=loaded_sha,
        collector_rf=read_collector_rf_defaults(),
        collector_rf_source="collector/config.yaml rf 段默认值（记录元数据）",
        auto_mast_config=auto_mast_config)


_STATUS_CACHE: Dict[str, Any] = {}


def backend_parameter_status(auto_mast_config: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    """紧凑状态（遥测逐帧）：按文件指纹/时间戳缓存，避免逐帧重读注册表。"""
    from backend.engine.link_model import current_file_sha256, loaded_link_config_state
    from backend.engine.device_profiles import active
    try:
        registry_stamp = REGISTRY_PATH.stat().st_mtime_ns
    except OSError:
        registry_stamp = None
    try:
        collector_stamp = COLLECTOR_CONFIG_PATH.stat().st_mtime_ns
    except OSError:
        collector_stamp = None
    state = loaded_link_config_state() or {}
    key = (state.get("loaded_sha256"), current_file_sha256(), registry_stamp,
           collector_stamp, active(),
           tuple(sorted((auto_mast_config or {}).items())))
    if _STATUS_CACHE.get("key") == key:
        return dict(_STATUS_CACHE["status"])
    status = compact_parameter_status(backend_parameter_snapshot(auto_mast_config))
    _STATUS_CACHE.update(key=key, status=status)
    return dict(status)
