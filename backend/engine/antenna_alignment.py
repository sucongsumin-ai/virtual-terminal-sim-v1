"""Geometry for the two UMR antennas, in map coordinates (x, y, z-up)."""

from math import acos, atan2, cos, degrees, dist, hypot, radians, sin


PAIR_IDS = ("ugv_01", "ugv_02")
ALIGN_THRESHOLD_DEG = 2.0
# Matches the mast, deck clearance and front face in robotModels.js.
MAST_X = -0.04
MIN_PANEL_HEIGHT = 0.89
PANEL_FRONT_OFFSET = 0.0195
DYNAMIC_OBSTACLE_HEIGHT = 1.05


def subtract(a, b):
    return tuple(x - y for x, y in zip(a, b))


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def body_axes(pose):
    # Three.js YZX with coordinates (x, z, y) maps to
    # Rz(yaw) Ry(-pitch) Rx(-roll) in the simulation frame.
    roll, pitch, yaw = map(radians, (-pose.roll, -pose.pitch, pose.yaw))
    cr, sr = cos(roll), sin(roll)
    cp, sp = cos(pitch), sin(pitch)
    cy, sy = cos(yaw), sin(yaw)
    return (
        (cy * cp, sy * cp, -sp),
        (cy * sp * sr - sy * cr, sy * sp * sr + cy * cr, cp * sr),
        (cy * sp * cr + sy * sr, sy * sp * cr - cy * sr, cp * cr),
    )


def antenna_geometry(term):
    axes = body_axes(term.pose)
    yaw, pitch = map(radians, (term.gimbal_yaw, term.gimbal_pitch))
    forward = (cos(pitch) * cos(yaw), cos(pitch) * sin(yaw), sin(pitch))
    pivot = tuple(value + MAST_X * x_axis + max(MIN_PANEL_HEIGHT, term.lift_height) * z_axis
                  for value, x_axis, z_axis in zip(
                      (term.pose.x, term.pose.y, term.pose.z), axes[0], axes[2]))
    normal = tuple(dot(row, forward) for row in zip(*axes))
    center = tuple(value + PANEL_FRONT_OFFSET * axis for value, axis in zip(pivot, normal))
    return axes, pivot, normal, center


def pair_targets(terms):
    a, b = [antenna_geometry(term) for term in terms]
    targets = {}
    for term, (axes, pivot, _, _), remote in zip(terms, (a, b), (b, a)):
        # Aiming the rotation pivot at the opposite face also aims this face
        # at it, because the face origin is offset along its own normal.
        direction = subtract(remote[3], pivot)
        if hypot(*direction) <= PANEL_FRONT_OFFSET:
            targets[term.terminal_id] = (term.gimbal_yaw, term.gimbal_pitch)
            continue
        x, y, z = (dot(axis, direction) for axis in axes)
        horizontal = hypot(x, y)
        yaw = degrees(atan2(y, x)) if horizontal > 1e-9 else term.gimbal_yaw
        targets[term.terminal_id] = (yaw, max(-35.0, min(60.0, degrees(atan2(z, horizontal)))))
    return targets


def segment_box_entry(start, end, low, high):
    """射线段与盒相交的入射参数 t（0–1）；不相交返回 None。

    判定语义与原 segment_hits_box 完全一致（exit > 1e-9 且
    entry < 1 - 1e-9，端点贴面不算穿过）；第 4 步只是把已算出的
    entry 暴露出来给遮挡交点标记，不新增几何模型。
    """
    entry, exit = 0.0, 1.0
    for origin, delta, lo, hi in zip(start, subtract(end, start), low, high):
        if abs(delta) < 1e-9:
            if not lo <= origin <= hi:
                return None
            continue
        near, far = sorted(((lo - origin) / delta, (hi - origin) / delta))
        entry, exit = max(entry, near), min(exit, far)
        if entry > exit:
            return None
    if exit > 1e-9 and entry < 1 - 1e-9:
        return entry
    return None


def segment_hits_box(start, end, low, high):
    return segment_box_entry(start, end, low, high) is not None


def _structure_box(item, scene):
    """结构件的遮挡盒 (low, high, height)：高度口径与原 count_blockers 一致。"""
    x, y, z = item["x"], item["y"], item.get("z", 0.0)
    stairwell = scene.scene_id == "stairwell_2f"
    height = item.get("height_z", 3.6 if stairwell else 3.0)
    if item["type"] in ("wall", "pillar"):
        if stairwell and height >= 2.0:
            height = 7.2 if height >= 5.0 else 3.6
        elif not stairwell and 2.5 <= height <= 3.8:
            height = 3.0
    return (x, y, z), (x + item["w"], y + item["h"], z + height), height


_KIND_LABELS = {
    "wall": "墙体", "pillar": "立柱", "high_window": "高窗",
    "glass_partition": "玻璃隔断", "building": "建筑", "bench": "长椅",
    "lab_door": "实验室门", "elevator_door": "电梯门", "open_door": "门洞",
    "fire_cabinet": "消防柜", "electrical_cabinet": "配电柜",
    "end_window": "端窗", "charging_pile": "充电桩", "curb": "路缘",
    "railing": "栏杆", "glass_door": "玻璃门",
    "dynamic_obstacle": "临时障碍物",
}


def blockers_detail(start, end, scene, obstacles):
    """射线穿过的遮挡物明细（第 4 步）：ID / 交点坐标 / 顶高 / 类型。

    去重口径与原 count_blockers 完全一致：同一足迹
    ``(x, y, w, h, floor_idx)`` 的多段构件只计 1 堵（例如观测窗
    墙 + 高窗叠起来的同一面墙）；明细取最早入射点为交点、顶高取
    同足迹各段的最大顶高。动态障碍物每个计 1 堵，顶高 1.05 m。
    ``len(blockers_detail(...))`` 即原穿墙数，计数与明细同源不漂移。
    """
    # 同足迹叠段的完整高度范围（射线只穿其中一段时，顶高仍报整面墙的顶，
    # 如观测窗段 1.0–2.4 m 的墙顶为 3.0 m）；只影响展示字段，不影响计数。
    extents = {}
    for item in scene.structures:
        if not item.get("blocks", True):
            continue
        low, high, _h = _structure_box(item, scene)
        key = (item["x"], item["y"], item["w"], item["h"], item.get("floor_idx", 0))
        prev = extents.get(key)
        if prev is None:
            extents[key] = [low[2], high[2], item.get("label")]
        else:
            prev[0] = min(prev[0], low[2])
            prev[1] = max(prev[1], high[2])
            prev[2] = prev[2] or item.get("label")
    found = {}
    for item in scene.structures:
        if not item.get("blocks", True):
            continue
        low, high, _height = _structure_box(item, scene)
        entry = segment_box_entry(start, end, low, high)
        if entry is None:
            continue
        key = (item["x"], item["y"], item["w"], item["h"], item.get("floor_idx", 0))
        point = tuple(round(a + entry * (b - a), 3) for a, b in zip(start, end))
        prev = found.get(key)
        if prev is None:
            base_z, top_z, ext_label = extents[key]
            found[key] = {
                "blocker_id": "structure:%s,%s,%s,%s,f%s" % key,
                "kind": item["type"],
                "label": ext_label or _KIND_LABELS.get(item["type"], item["type"]),
                "x": point[0], "y": point[1], "z": point[2],
                "base_z": round(base_z, 3),
                "top_z": round(top_z, 3),
                "entry_t": round(entry, 4),
                "floor_idx": item.get("floor_idx", 0),
            }
        else:
            # 同足迹叠段：交点保留最早入射，顶高/底高取并集，标签优先有名字的段。
            if entry < prev["entry_t"]:
                prev.update(x=point[0], y=point[1], z=point[2],
                            entry_t=round(entry, 4))
            if item.get("label") and prev["label"] in _KIND_LABELS.values():
                prev["label"] = item["label"]
    for item in obstacles:
        half_w, half_h = item.w / 2, item.h / 2
        low = (item.x - half_w, item.y - half_h, item.z)
        high = (item.x + half_w, item.y + half_h, item.z + DYNAMIC_OBSTACLE_HEIGHT)
        entry = segment_box_entry(start, end, low, high)
        if entry is None:
            continue
        point = tuple(round(a + entry * (b - a), 3) for a, b in zip(start, end))
        found[("dynamic", item.id, item.x, item.y)] = {
            "blocker_id": item.id,
            "kind": "dynamic_obstacle",
            "label": getattr(item, "name", None) or "临时障碍物",
            "x": point[0], "y": point[1], "z": point[2],
            "base_z": round(item.z, 3),
            "top_z": round(item.z + DYNAMIC_OBSTACLE_HEIGHT, 3),
            "entry_t": round(entry, 4),
            "floor_idx": getattr(item, "floor_idx", 0),
        }
    return sorted(found.values(), key=lambda b: b["entry_t"])


def count_blockers(start, end, scene, obstacles):
    """射线穿过的遮挡物数量（数墙，第二阶段）。

    计数规则（通信专家方案 2.1 节）：按足迹去重。同一 ``(x, y, w, h, floor_idx)``
    的多段构件只计 1 堵——例如 ``corridor_lab`` 里 Lab-101 观测窗是墙（0–1.0 m）
    + 高窗（1.0–2.4 m）两段叠起来的同一面墙，射线穿过它只计 1 堵；玻璃隔断 +
    其 0.05 m 底墙同样计 1 堵。动态障碍物每个计 1 堵。
    不按材质区分损耗（玻璃与墙同价，假设值）。
    第 4 步起计数直接取 blockers_detail 长度，保证计数与交点明细同源。
    """
    return len(blockers_detail(start, end, scene, obstacles))


def blocked(start, end, scene, obstacles):
    return count_blockers(start, end, scene, obstacles) > 0


def pair_metrics(terms, scene, obstacles, threshold_deg=ALIGN_THRESHOLD_DEG):
    (_, pivot_a, normal_a, a), (_, pivot_b, normal_b, b) = [antenna_geometry(term) for term in terms]
    length = dist(a, b)
    errors = [None, None]
    if length > 1e-9:
        for index, (normal, ray) in enumerate(((normal_a, subtract(b, a)), (normal_b, subtract(a, b)))):
            errors[index] = degrees(acos(max(-1.0, min(1.0, dot(normal, ray) / length))))
    blockers = blockers_detail(a, b, scene, obstacles)
    walls = len(blockers)
    return {
        "distance_3d_m": length,
        "ugv_01_angle_error_deg": errors[0],
        "ugv_02_angle_error_deg": errors[1],
        "is_aligned": dist(pivot_a, pivot_b) > 2 * PANEL_FRONT_OFFSET and all(
            error is not None and error < threshold_deg for error in errors),
        "los_status": "NLoS" if walls > 0 else "LoS",
        "blocked_walls": walls,
        # 第 4 步遮挡交点明细（只读暴露已有几何；LoS 时为空列表）。
        "blockers": blockers,
    }
