"""Human-readable task results shared by the simulation and platform adapter."""

import re

TASK_NAMES = {
    "WAYPOINT_DWELL": "航点驻留",
    "ROUTE_PATROL": "循环巡检",
    "AVOIDANCE_PATROL": "避障巡检",
    "TERRAIN_REACH": "地形导航",
    "POSTURE_DEMO": "姿态演示",
    "AUTO_CHARGE": "返航充电",
    "ESCORT_TRACK": "定距跟随",
    "RELAY_HANDOFF": "接力协同",
}
DISPLAY_NAMES = {
    **TASK_NAMES,
    "FLAT_ROAD": "平地", "NARROW_PASS": "窄道", "RAMP": "坡道", "STAIRS": "楼梯",
    "GRASS_GRAVEL": "草地或碎石路", "OBSTACLE": "障碍物", "CHARGING_ZONE": "充电区",
    "UGV": "无人车", "QUADRUPED": "机器狗",
}
GENERATED_ID = re.compile(
    r"\b(?:[0-9a-f]{32}|[0-9a-f]{8}(?:-[0-9a-f]{4}){3}-[0-9a-f]{12}"
    r"|(?:COOP|T)_\d+_[0-9a-f]+|V2_[\w-]+)\b", re.IGNORECASE
)


def clean_message(message, task_id=None):
    message = str(message or "")
    if task_id and len(task_id) >= 12:
        message = re.sub(r"(?<![\w-])" + re.escape(task_id) + r"(?![\w-])", "", message)
    message = GENERATED_ID.sub("", message)
    message = re.sub(r"[\[(（【]\s*[\])）】]", "", message)
    message = re.sub(r"\b(?:" + "|".join(DISPLAY_NAMES) + r")\b", lambda m: DISPLAY_NAMES[m[0]], message)
    return " ".join(message.split()).strip()


def waypoint_label(waypoint):
    if re.fullmatch(r"P[0-9]{1,4}(?:_(?:DOG|UGV))?", waypoint.point_id):
        return waypoint.point_id
    if waypoint.name:
        return clean_message(waypoint.name)[:40]
    return clean_message(waypoint.point_id)[:40] if waypoint.point_id not in {"P_CUSTOM", "MEASURE", "NAV"} else ""


def terminal_summary(state, metrics, reason=None, task_id=None):
    pose = metrics["final_pose"]
    position = f"({pose['x']:.1f}, {pose['y']:.1f})"
    elapsed = f"耗时 {metrics['duration_s']:.1f}s"
    battery = f"电量 {metrics['battery_pct']:.0f}%"
    if state != "COMPLETED":
        label = "已取消" if state == "CANCELLED" else "执行失败"
        reason = clean_message(reason, task_id)
        return " · ".join([f"{label}（{reason[:300]}）" if reason else label,
                           elapsed, f"当前位置 {position}", battery])

    point = metrics.get("point_label")
    parts = [f"到达 {point} {position}" if point else f"到达 {position}"]
    if metrics["dwell_s"] > 0:
        parts.append(f"驻留 {metrics['dwell_s']:.1f}s")
    parts += [elapsed, f"行驶 {metrics['distance_m']:.1f}m"]
    if "lift_height" in metrics:
        parts.append(f"杆高 {metrics['lift_height']:.2f}m")
    return " · ".join(parts + [battery])
