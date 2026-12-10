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


def segment_hits_box(start, end, low, high):
    entry, exit = 0.0, 1.0
    for origin, delta, lo, hi in zip(start, subtract(end, start), low, high):
        if abs(delta) < 1e-9:
            if not lo <= origin <= hi:
                return False
            continue
        near, far = sorted(((lo - origin) / delta, (hi - origin) / delta))
        entry, exit = max(entry, near), min(exit, far)
        if entry > exit:
            return False
    return exit > 1e-9 and entry < 1 - 1e-9


def count_blockers(start, end, scene, obstacles):
    """射线穿过的遮挡物数量（数墙，第二阶段）。

    计数规则（通信专家方案 2.1 节）：按足迹去重。同一 ``(x, y, w, h, floor_idx)``
    的多段构件只计 1 堵——例如 ``corridor_lab`` 里 Lab-101 观测窗是墙（0–1.0 m）
    + 高窗（1.0–2.4 m）两段叠起来的同一面墙，射线穿过它只计 1 堵；玻璃隔断 +
    其 0.05 m 底墙同样计 1 堵。动态障碍物每个计 1 堵。
    几何判断本身与 ``blocked()`` 一阶段的完全一致，只把“穿到即返回”改成
    “计数后继续扫”。不按材质区分损耗（玻璃与墙同价，假设值）。
    """
    seen = set()
    for item in scene.structures:
        if not item.get("blocks", True):
            continue
        x, y, z = item["x"], item["y"], item.get("z", 0.0)
        stairwell = scene.scene_id == "stairwell_2f"
        height = item.get("height_z", 3.6 if stairwell else 3.0)
        if item["type"] in ("wall", "pillar"):
            if stairwell and height >= 2.0:
                height = 7.2 if height >= 5.0 else 3.6
            elif not stairwell and 2.5 <= height <= 3.8:
                height = 3.0
        if segment_hits_box(start, end, (x, y, z),
                            (x + item["w"], y + item["h"], z + height)):
            seen.add((x, y, item["w"], item["h"], item.get("floor_idx", 0)))
    for item in obstacles:
        half_w, half_h = item.w / 2, item.h / 2
        if segment_hits_box(start, end, (item.x - half_w, item.y - half_h, item.z),
                            (item.x + half_w, item.y + half_h, item.z + DYNAMIC_OBSTACLE_HEIGHT)):
            seen.add(("dynamic", item.id, item.x, item.y))
    return len(seen)


def blocked(start, end, scene, obstacles):
    return count_blockers(start, end, scene, obstacles) > 0


def pair_metrics(terms, scene, obstacles, threshold_deg=ALIGN_THRESHOLD_DEG):
    (_, pivot_a, normal_a, a), (_, pivot_b, normal_b, b) = [antenna_geometry(term) for term in terms]
    length = dist(a, b)
    errors = [None, None]
    if length > 1e-9:
        for index, (normal, ray) in enumerate(((normal_a, subtract(b, a)), (normal_b, subtract(a, b)))):
            errors[index] = degrees(acos(max(-1.0, min(1.0, dot(normal, ray) / length))))
    walls = count_blockers(a, b, scene, obstacles)
    return {
        "distance_3d_m": length,
        "ugv_01_angle_error_deg": errors[0],
        "ugv_02_angle_error_deg": errors[1],
        "is_aligned": dist(pivot_a, pivot_b) > 2 * PANEL_FRONT_OFFSET and all(
            error is not None and error < threshold_deg for error in errors),
        "los_status": "NLoS" if walls > 0 else "LoS",
        "blocked_walls": walls,
    }
