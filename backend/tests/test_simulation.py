from __future__ import annotations

import sys
from itertools import combinations
from math import dist, hypot, isclose
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from backend.adapter.platform_adapter import StandardPlatformAdapter
from backend.engine.antenna_alignment import antenna_geometry, blocked
from backend.engine.dual_collect import preset_points
from backend.engine.pathfinder import TerrainUnreachableError, find_path
from backend.engine.simulator import SimulationEngine
from backend.engine.traffic import PARKING_LIMIT_M, ParkingUnavailable, pose_point, safety_gap, same_level
from backend.models import (
    CommandRequest,
    CommandType,
    CoopCommandRequest,
    CoopTaskRequest,
    CoopType,
    DynamicObstacle,
    ObstacleFaultRequest,
    TaskRequest,
    TaskState,
    TaskType,
    TerrainType,
    WaypointAction,
    WaypointInput,
)


def run_steps(engine: SimulationEngine, seconds: float, dt: float = 0.05) -> None:
    steps = int(seconds / dt)
    for _ in range(steps):
        engine.step(dt)


def test_four_scenes_and_switching() -> None:
    # 场景扩展后共 10 套；本测试仍逐套切换校验出生点/间距/返充停靠，
    # 新增 4 套的遮挡与链路断言见 test_step6_scenes.py。
    engine = SimulationEngine()
    ids = [s["scene_id"] for s in engine.scenes.list_summaries()]
    assert set(ids) == {"corridor_lab", "stairwell_2f", "campus_mixed", "hybrid_building",
                        "l_corridor", "high_wall_partition", "warehouse_racks",
                        "occlusion_compare", "open_range", "fluid_lab"}

    for sid in ids:
        res = engine.switch_scene(sid)
        assert res["scene_id"] == sid
        assert set(engine.terminals) == {"ugv_01", "ugv_02", "dog_01"}
        assert all(term.state == TaskState.IDLE for term in engine.terminals.values())
        second = engine.terminals["ugv_02"]
        spawn = engine.current_scene.spawns["ugv_02"]
        assert (second.pose.x, second.pose.y, second.pose.z) == (spawn["x"], spawn["y"], spawn["z"])
        for dx in (-0.55, 0, 0.55):
            for dy in (-0.45, 0, 0.45):
                assert engine.current_scene.get_terrain(second.floor_idx, second.pose.x + dx, second.pose.y + dy) == TerrainType.FLAT_ROAD
        for first, other in combinations(engine.terminals.values(), 2):
            assert hypot(first.pose.x - other.pose.x, first.pose.y - other.pose.y) >= 2
        for term in engine.terminals.values():
            term.start_return_charge(engine.current_scene, [])
        for first, other in combinations(engine.terminals.values(), 2):
            assert hypot(first.path[-1][0] - other.path[-1][0], first.path[-1][1] - other.path[-1][1]) >= 0.85


def test_pair_antenna_alignment() -> None:
    engine = SimulationEngine()
    engine.switch_scene("corridor_lab")
    first, second = (engine.terminals[tid] for tid in ("ugv_01", "ugv_02"))
    first.pose.yaw = 179
    first.gimbal_yaw = 179
    second.pose.yaw = -45
    first.set_gimbal_target(32, 12)
    engine.set_alignment_mode("ugv_pair_auto")
    engine.step(0.05)
    assert -180 <= first.gimbal_yaw < -177  # Cross the wrap by a few degrees.
    first.pose.roll, first.pose.pitch = 6, -4
    second.pose.roll, second.pose.pitch = -3, 8
    second.target_lift_height = 1.9
    # 杆速 0.2 m/s 时 0.8→1.9 m 需 5.5 s，6 s 才够升到位 + 云台收敛。
    run_steps(engine, 6)
    metrics = engine.pair_alignment
    assert metrics["is_aligned"] and metrics["los_status"] == "LoS"
    assert max(metrics["ugv_01_angle_error_deg"], metrics["ugv_02_angle_error_deg"]) < 0.1
    assert first.gimbal_pitch > 0 > second.gimbal_pitch
    centers = [antenna_geometry(term)[3] for term in (first, second)]
    mast_spacing = dist((first.pose.x, first.pose.y, first.pose.z + first.lift_height),
                        (second.pose.x, second.pose.y, second.pose.z + second.lift_height))
    assert abs(metrics["distance_3d_m"] - mast_spacing) < 0.35
    assert isclose(metrics["distance_3d_m"], dist(*centers))

    # A low obstacle blocks a lowered link but passes below the raised link.
    midpoint = tuple((a + b) / 2 for a, b in zip(pose_point(first)[:2], pose_point(second)[:2]))
    obstacle = DynamicObstacle(id="RF-test", x=midpoint[0], y=midpoint[1], z=0, w=0.3, h=0.5)
    engine.dynamic_obstacles.append(obstacle)
    run_steps(engine, 0.1)
    assert engine.pair_alignment["los_status"] == "LoS"
    second.target_lift_height = 0.8
    # 杆速 0.2 m/s 时 1.9→0.8 m 需 5.5 s，6 s 才够降到障碍物（1.05 m）以下。
    run_steps(engine, 6)
    assert engine.pair_alignment["los_status"] == "NLoS"
    assert engine.pair_alignment["is_aligned"]
    engine.dynamic_obstacles.clear()

    scene = engine.current_scene
    p05, p06 = (next(wp for wp in scene.waypoints if wp["point_id"] == name)
                for name in ("P05", "P06"))
    assert blocked((p05["x"], p05["y"], 1.8), (p06["x"], p06["y"], 1.8), scene, [])
    assert not blocked((p05["x"], p05["y"], 3.2), (p06["x"], p06["y"], 3.2), scene, [])
    first.pose.x, first.pose.y = p05["x"], p05["y"]
    second.pose.x, second.pose.y = p06["x"], p06["y"]
    run_steps(engine, 4)
    assert engine.pair_alignment["los_status"] == "NLoS"

    first.pose.x, first.pose.y = 18, 7.5
    second.pose.x, second.pose.y = 22, 8.5
    run_steps(engine, 2)
    assert engine.pair_alignment["los_status"] == "LoS"
    initial_yaw = first.gimbal_yaw
    engine.assign_task("ugv_02", TaskRequest(
        task_type=TaskType.WAYPOINT_DWELL,
        waypoints=[WaypointInput(point_id="MOVE", x=25, y=6.65, dwell_sec=0.1)],
    ))
    moving_lock = False
    for _ in range(90):
        engine.step(0.05)
        moving_lock |= second.speed_mps > 0 and engine.pair_alignment["is_aligned"]
    assert moving_lock and first.gimbal_yaw != initial_yaw
    # The two face normals point in opposite directions, not back-to-back.
    _, _, normal_a, center_a = antenna_geometry(first)
    _, _, normal_b, center_b = antenna_geometry(second)
    assert sum(n * (b - a) for n, a, b in zip(normal_a, center_a, center_b)) > 0
    assert sum(n * (a - b) for n, a, b in zip(normal_b, center_a, center_b)) > 0

    engine.set_alignment_mode("off")
    run_steps(engine, 4)
    assert engine.pair_alignment is None and (first.gimbal_yaw, first.gimbal_pitch) == (32, 12)


def test_align_duration_gimbal_only() -> None:
    """对准耗时（第二阶段 P2-3）：纯转云台约 1.5–2 s，不含升杆。

    两车出生点待命、杆高不动时开自动对准：ugv_02 云台需转约 110°（60°/s），
    耗时约 1.8 s；快照 last_align_duration_s 记首次对齐的仿真秒，
    last_align_includes_mast 为 False；关闭对准后保留上一次数字。
    """
    engine = SimulationEngine()
    engine.switch_scene("corridor_lab")
    engine.set_alignment_mode("ugv_pair_auto")
    duration = None
    for _ in range(100):
        engine.step(0.05)
        duration = engine.pair_alignment["last_align_duration_s"]
        if duration is not None:
            break
    assert duration is not None, "5 s 内未完成对准"
    assert 1.2 <= duration <= 2.5, duration
    assert engine.pair_alignment["last_align_includes_mast"] is False
    assert engine.pair_alignment["is_aligned"]
    engine.set_alignment_mode("off")
    assert engine.pair_alignment is None
    assert engine._last_align_duration_s == duration  # 关闭后保留上一次数字


def test_align_duration_with_mast() -> None:
    """对准耗时（第二阶段 P2-3）：含升杆 0.8→2.2 m 约 7 s，分档为含升杆。

    杆速 0.2 m/s 时 0.8→2.2 m 需 7.0 s，云台约 1.8 s 先转完，
    耗时由升杆决定，约 7 s（专家验收允差 7–10 s）。
    """
    engine = SimulationEngine()
    engine.switch_scene("corridor_lab")
    for term in engine.terminals.values():
        if term.terminal_id in ("ugv_01", "ugv_02"):
            term.target_lift_height = 2.2
    engine.set_alignment_mode("ugv_pair_auto")
    duration = None
    for _ in range(240):
        engine.step(0.05)
        duration = engine.pair_alignment["last_align_duration_s"]
        if duration is not None:
            break
    assert duration is not None, "12 s 内未完成对准"
    assert 6.5 <= duration <= 9.0, duration
    assert engine.pair_alignment["last_align_includes_mast"] is True
    assert engine.pair_alignment["is_aligned"]


def test_align_duration_mast_pending_at_entry() -> None:
    """对准耗时回归（第二阶段 P2-3）：关对准期间设杆高 2.2 再重开对准，
    杆在升、云台只剩约 0.1 s 重瞄，必须等杆到位才记含升杆耗时约 7 s。

    实测发现的 bug：关对准时云台会往手动目标回摆（terminal.step 的
    pair_gimbal_target=None 分支），重开后云台 0.1 s 就锁，旧逻辑不等杆
    停稳就记 0.09 s（纯转云台），含升杆档永远量不到 7–10 s。
    """
    engine = SimulationEngine()
    engine.switch_scene("corridor_lab")
    engine.set_alignment_mode("ugv_pair_auto")
    first = None
    for _ in range(100):
        engine.step(0.05)
        first = engine.pair_alignment["last_align_duration_s"]
        if first is not None:
            break
    assert first is not None and 1.2 <= first <= 2.5, first
    engine.set_alignment_mode("off")
    for term in engine.terminals.values():
        if term.terminal_id in ("ugv_01", "ugv_02"):
            term.target_lift_height = 2.2
    run_steps(engine, 0.5)  # 关着对准走 0.5 s：云台回摆约 30°，杆升约 0.1 m
    engine.set_alignment_mode("ugv_pair_auto")
    second = None
    for _ in range(240):
        engine.step(0.05)
        second = engine.pair_alignment["last_align_duration_s"]
        if second is not None and second != first:
            break
    assert second is not None and second != first, engine.pair_alignment
    assert 6.0 <= second <= 9.5, second
    assert engine.pair_alignment["last_align_includes_mast"] is True


def test_align_duration_already_aligned_then_mast() -> None:
    """对准耗时回归（第二阶段 P2-3）：进会话时已对齐，不立刻记 0.1 s；
    同一会话里再升杆，等杆到位才记含升杆耗时约 7 s。

    实测发现的 bug：会话开始时两车已经对齐，旧逻辑在 t0 当场记一个 0.1 s，
    之后升杆也不会重记，面板上“含升杆”档永远量不到 7–10 s。
    """
    engine = SimulationEngine()
    engine.switch_scene("corridor_lab")
    engine.set_alignment_mode("ugv_pair_auto")
    first = None
    for _ in range(100):
        engine.step(0.05)
        first = engine.pair_alignment["last_align_duration_s"]
        if first is not None:
            break
    assert first is not None and 1.2 <= first <= 2.5, first
    # 关闭再开，什么都不动：不记新耗时，保留上一次。
    engine.set_alignment_mode("off")
    engine.set_alignment_mode("ugv_pair_auto")
    for _ in range(10):
        engine.step(0.05)
    assert engine._last_align_duration_s == first
    assert engine.pair_alignment["last_align_duration_s"] == first
    # 同一会话里升杆：等杆到位才记，含升杆约 7 s（0.5 s 等待 + 7.0 s 升杆）。
    for term in engine.terminals.values():
        if term.terminal_id in ("ugv_01", "ugv_02"):
            term.target_lift_height = 2.2
    second = None
    for _ in range(240):
        engine.step(0.05)
        second = engine.pair_alignment["last_align_duration_s"]
        if second is not None and second != first:
            break
    assert second is not None and second != first, engine.pair_alignment
    assert 6.5 <= second <= 9.5, second
    assert engine.pair_alignment["last_align_includes_mast"] is True


def test_heterogeneous_terrain_rejection() -> None:
    engine = SimulationEngine()

    # 1. corridor_lab: UGV rejected on NARROW_PASS (P07)
    engine.switch_scene("corridor_lab")
    req_narrow = TaskRequest(
        task_type=TaskType.WAYPOINT_DWELL,
        waypoints=[WaypointInput(point_id="P07", x=20.25, y=12.65, z=0.0, floor_idx=0)],
    )
    try:
        engine.assign_task("ugv_01", req_narrow)
        raise AssertionError("UGV should reject NARROW_PASS")
    except TerrainUnreachableError as exc:
        assert exc.code == "UNREACHABLE_TERRAIN"

    # 2. stairwell_2f: UGV rejected on 2F / STAIRS; Dog succeeds and climbs to z=3.6 with pitch
    engine.switch_scene("stairwell_2f")
    req_2f = TaskRequest(
        task_type=TaskType.WAYPOINT_DWELL,
        waypoints=[WaypointInput(point_id="P06", x=15.0, y=12.0, z=3.6, floor_idx=1)],
    )
    try:
        engine.assign_task("ugv_01", req_2f)
        raise AssertionError("UGV should reject 2F stairwell target")
    except TerrainUnreachableError as exc:
        assert exc.code == "UNREACHABLE_TERRAIN"

    # Dog climbs 1F -> 1.5F -> 2F
    engine.set_speed(5.0)
    engine.assign_task(
        "dog_01",
        TaskRequest(
            task_type=TaskType.TERRAIN_REACH,
            waypoints=[WaypointInput(point_id="P06", x=15.0, y=12.0, z=3.6, floor_idx=1, dwell_sec=1)],
        ),
    )
    saw_climb_pitch = False
    for _ in range(900):
        engine.step(0.05)
        dog = engine.terminals["dog_01"]
        if abs(dog.pose.pitch) > 8.0 and dog.posture == "CLIMB_STAIRS":
            saw_climb_pitch = True
        if dog.state == TaskState.IDLE:
            break
    dog = engine.terminals["dog_01"]
    assert saw_climb_pitch, "Dog should report non-zero pitch and CLIMB_STAIRS while climbing"
    assert abs(dog.pose.z - 3.6) < 0.15 and dog.floor_idx == 1

    # 3. campus_mixed: UGV rejected on GRASS_GRAVEL; Dog crosses grass
    engine.switch_scene("campus_mixed")
    req_grass = TaskRequest(
        task_type=TaskType.WAYPOINT_DWELL,
        waypoints=[WaypointInput(point_id="P06", x=45.0, y=14.0, z=0.0, floor_idx=0)],
    )
    try:
        engine.assign_task("ugv_01", req_grass)
        raise AssertionError("UGV should reject GRASS_GRAVEL")
    except TerrainUnreachableError as exc:
        assert exc.code == "UNREACHABLE_TERRAIN"

    res_dog = engine.assign_task(
        "dog_01",
        TaskRequest(
            task_type=TaskType.TERRAIN_REACH,
            waypoints=[WaypointInput(point_id="P06", x=45.0, y=14.0, z=0.0, floor_idx=0)],
        ),
    )
    assert res_dog["accepted"] is True

    # 4. hybrid_building: UGV takes RAMP to plaza, rejects STAIRS; Dog takes STAIRS
    engine.switch_scene("hybrid_building")
    try:
        engine.assign_task(
            "ugv_01",
            TaskRequest(
                task_type=TaskType.WAYPOINT_DWELL,
                waypoints=[WaypointInput(point_id="P08", x=20.5, y=19.5, z=0.6, floor_idx=0)],
            ),
        )
        raise AssertionError("UGV should reject STAIRS")
    except TerrainUnreachableError as exc:
        assert exc.code == "UNREACHABLE_TERRAIN"

    res_ugv_plaza = engine.assign_task(
        "ugv_01",
        TaskRequest(
            task_type=TaskType.WAYPOINT_DWELL,
            waypoints=[WaypointInput(point_id="P05", x=28.0, y=20.5, z=0.0, floor_idx=0)],
        ),
    )
    assert res_ugv_plaza["accepted"] is True
    # Verify UGV path goes through the north ramp (y < 9) rather than south stairs
    ugv_path = engine.terminals["ugv_01"].path
    assert any(p[1] < 8.5 for p in ugv_path), "UGV must route via the west ramp"


def test_ugv_tasks_and_actuators() -> None:
    engine = SimulationEngine()
    engine.switch_scene("corridor_lab")
    engine.set_speed(5.0)

    # WAYPOINT_DWELL with lift & gimbal
    engine.assign_task(
        "ugv_01",
        TaskRequest(
            task_type=TaskType.WAYPOINT_DWELL,
            waypoints=[
                WaypointInput(
                    point_id="P02",
                    x=14.0,
                    y=6.65,
                    z=0.0,
                    # 杆速 0.2 m/s 时 0.8→2.2 m 需约 7 s，停留须覆盖升杆时间。
                    dwell_sec=8.0,
                    action=WaypointAction(lift_height=2.2, gimbal_yaw=60.0),
                )
            ],
        ),
    )
    saw_lift = False
    for _ in range(400):
        engine.step(0.05)
        u = engine.terminals["ugv_01"]
        if u.state == TaskState.DWELLING and u.lift_height > 1.8:
            saw_lift = True
        if u.state == TaskState.IDLE:
            break
    assert saw_lift, "UGV should raise lift_height during DWELLING"
    assert engine.terminals["ugv_01"].state == TaskState.IDLE

    # ROUTE_PATROL with 2 loops + pause/resume
    engine.assign_task(
        "ugv_01",
        TaskRequest(
            task_type=TaskType.ROUTE_PATROL,
            loop_count=2,
            waypoints=[
                WaypointInput(point_id="P01", x=5.5, y=7.5, dwell_sec=0.5),
                WaypointInput(point_id="P02", x=14.0, y=6.65, dwell_sec=0.5),
            ],
        ),
    )
    engine.execute_command("ugv_01", CommandRequest(command=CommandType.PAUSE))
    assert engine.terminals["ugv_01"].state == TaskState.PAUSED
    engine.execute_command("ugv_01", CommandRequest(command=CommandType.RESUME))
    assert engine.terminals["ugv_01"].state == TaskState.MOVING


def test_dog_posture_demo_and_fault_injections() -> None:
    engine = SimulationEngine()
    engine.switch_scene("corridor_lab")
    engine.set_speed(5.0)

    # POSTURE_DEMO
    engine.assign_task(
        "dog_01",
        TaskRequest(
            task_type=TaskType.POSTURE_DEMO,
            return_to_base=True,
            waypoints=[
                WaypointInput(
                    point_id="P02",
                    x=10.0,
                    y=6.65,
                    dwell_sec=6.0,
                    action=WaypointAction(postures=["STAND", "CROUCH", "TILT_15"], posture_hold_sec=2.0),
                )
            ],
        ),
    )
    seen_postures = set()
    for _ in range(500):
        engine.step(0.05)
        d = engine.terminals["dog_01"]
        seen_postures.add(d.posture)
        if d.state == TaskState.IDLE:
            break
    assert {"STAND", "CROUCH", "TILT_15"}.issubset(seen_postures)

    # Fault 1: Dynamic obstacle avoidance during AVOIDANCE_PATROL
    engine.assign_task(
        "dog_01",
        TaskRequest(
            task_type=TaskType.AVOIDANCE_PATROL,
            waypoints=[WaypointInput(point_id="P05", x=33.75, y=7.5, dwell_sec=1.0)],
        ),
    )
    run_steps(engine, 1.0)
    engine.inject_obstacle(ObstacleFaultRequest(action="add", terminal_id="dog_01"))
    evt_types = [e.event_type for e in engine.events]
    assert "OBSTACLE_DETECTED" in evt_types

    # Fault 2: Low battery 18% triggers AUTO_CHARGE -> CHARGING without UGV/Dog overlap
    engine.inject_low_battery("ugv_01", 18.0)
    engine.inject_low_battery("dog_01", 18.0)
    assert engine.terminals["ugv_01"].state == TaskState.RETURNING
    assert engine.terminals["dog_01"].state == TaskState.RETURNING
    for _ in range(600):
        engine.step(0.05)
        if (
            engine.terminals["ugv_01"].state == TaskState.CHARGING
            and engine.terminals["dog_01"].state == TaskState.CHARGING
        ):
            break
    assert engine.terminals["ugv_01"].state == TaskState.CHARGING
    assert engine.terminals["dog_01"].state == TaskState.CHARGING
    u_pose, d_pose = engine.terminals["ugv_01"].pose, engine.terminals["dog_01"].pose
    assert ((u_pose.x - d_pose.x) ** 2 + (u_pose.y - d_pose.y) ** 2) ** 0.5 >= 1.2, "Charging bays must not overlap"

    # Fault 3: Localization loss -> ERROR -> RECOVER -> IDLE
    engine.inject_loc_loss("dog_01")
    assert engine.terminals["dog_01"].state == TaskState.ERROR
    engine.execute_command("dog_01", CommandRequest(command=CommandType.RECOVER))
    assert engine.terminals["dog_01"].state == TaskState.IDLE


def test_platform_adapter_contract() -> None:
    adapter = StandardPlatformAdapter()
    engine = SimulationEngine()
    parsed = adapter.parse_task_request(
        "ugv_01",
        {
            "task_id": "T_SPEC_001",
            "scene_id": "corridor_lab",
            "task_type": "WAYPOINT_DWELL",
            "loop_count": 1,
            "waypoints": [{"point_id": "P02", "x": 14.0, "y": 6.65, "z": 0.0, "yaw": 0.0, "dwell_sec": 3}],
        },
    )
    assert parsed.task_id == "T_SPEC_001"
    telemetry_dict = adapter.format_telemetry(engine.terminals["dog_01"].to_telemetry())
    for key in ("terminal_id", "terminal_type", "scene_id", "timestamp_ms", "pose", "speed_mps", "battery_pct", "task_state", "progress_pct", "extra"):
        assert key in telemetry_dict


def test_obstacle_on_active_segment_resumes_after_removal() -> None:
    engine = SimulationEngine()
    engine.switch_scene("campus_mixed")
    task = engine.assign_task(
        "ugv_01",
        TaskRequest(task_type=TaskType.ROUTE_PATROL, waypoints=[WaypointInput(x=54, y=6)]),
    )
    # Give the UGV time to pass the second vehicle parked on the main lane.
    run_steps(engine, 5.0)
    ugv = engine.terminals["ugv_01"]
    assert ugv.pose.x > 8

    engine.inject_obstacle(ObstacleFaultRequest(action="add", x=22, y=6, w=2, h=80))
    assert ugv.state == TaskState.ERROR and ugv.alert.code == "PATH_BLOCKED"
    assert ugv.speed_mps == 0

    engine.inject_obstacle(ObstacleFaultRequest(action="remove"))
    assert ugv.state == TaskState.MOVING and ugv.alert is None
    assert ugv.task_id == task["task_id"]


def test_coop_relay_handoff() -> None:
    engine = SimulationEngine()
    engine.switch_scene("stairwell_2f")
    engine.set_speed(5.0)

    res = engine.assign_coop_task(
        CoopTaskRequest(
            scene_id="stairwell_2f",
            coop_type=CoopType.RELAY_HANDOFF,
            dwell_sec=2.0,
            waypoints=[WaypointInput(point_id="P07", x=5.5, y=6.5, z=3.6, floor_idx=1)],
        )
    )
    assert res["accepted"] is True
    assert engine.coordinator.state.active is True

    saw_handoff_ready = False
    saw_dog_2f = False
    gimbal_samples = set()
    for _ in range(1800):
        engine.step(0.05)
        cs = engine.coordinator.state
        dog = engine.terminals["dog_01"]
        ugv = engine.terminals["ugv_01"]
        if cs.phase == "DOG_PENETRATING":
            saw_handoff_ready = saw_handoff_ready or ugv.lift_height >= 2.15
            gimbal_samples.add(round(ugv.gimbal_yaw / 10.0))
        if dog.pose.z > 3.2 and dog.floor_idx == 1:
            saw_dog_2f = True
        if not cs.active and cs.phase == "COMPLETED":
            break

    evt_types = [e.event_type for e in engine.events]
    assert "HANDOFF_READY" in evt_types, "Relay must emit HANDOFF_READY"
    assert "COOP_COMPLETED" in evt_types, "Relay must complete full loop"
    assert saw_handoff_ready, "UGV must lift mast to 2.2m at handoff"
    assert saw_dog_2f, "Dog must climb to 2F blind zone"
    assert len(gimbal_samples) >= 3, "UGV gimbal must actively track moving dog"
    assert engine.terminals["ugv_01"].target_lift_height == 0.8


def test_coop_escort_track() -> None:
    engine = SimulationEngine()
    engine.switch_scene("corridor_lab")
    engine.set_speed(2.0)

    res = engine.assign_coop_task(
        CoopTaskRequest(
            scene_id="corridor_lab",
            coop_type=CoopType.ESCORT_TRACK,
            leader_id="dog_01",
            follower_id="ugv_01",
            target_distance_m=5.0,
            waypoints=[
                WaypointInput(point_id="P02", x=14.0, y=6.65, dwell_sec=0.5),
                WaypointInput(point_id="P04", x=26.5, y=6.65, dwell_sec=0.5),
                WaypointInput(point_id="P06", x=37.0, y=12.25, dwell_sec=0.5),
            ],
        )
    )
    assert res["accepted"] is True

    # Pause & Resume check
    engine.execute_coop_command(CoopCommandRequest(command="PAUSE"))
    assert engine.coordinator.state.phase == "PAUSED"
    engine.execute_coop_command(CoopCommandRequest(command="RESUME"))
    assert engine.coordinator.state.phase == "ESCORTING"

    distances = []
    gimbal_vals = set()
    for _ in range(450):
        engine.step(0.05)
        distances.append(engine.coordinator.state.distance_m)
        gimbal_vals.add(round(engine.terminals["ugv_01"].gimbal_yaw / 5.0))
        if not engine.coordinator.state.active:
            break

    # Check spacing converges near 5.0m during cruising
    mid_distances = distances[len(distances) // 3 :]
    assert any(3.8 <= d <= 6.2 for d in mid_distances), f"Escort distance failed to converge near 5m: {mid_distances[:10]}"
    assert len(gimbal_vals) >= 2, "UGV gimbal must continuously track dog"

    # Low battery degradation check
    if engine.coordinator.state.active:
        engine.inject_low_battery("ugv_01", 18.0)
        engine.step(0.05)
        assert not engine.coordinator.state.active
        assert engine.coordinator.state.phase == "DEGRADED"
        assert "COOP_DEGRADED" in [e.event_type for e in engine.events]


def finish_traffic_tasks(engine):
    terms = list(engine.terminals.values())
    for _ in range(2400):
        before = [pose_point(term) for term in terms]
        engine.step(0.05)
        for i, j in combinations(range(len(terms)), 2):
            a, b = pose_point(terms[i]), pose_point(terms[j])
            if same_level(a, b):
                ax, ay = before[i][0] - before[j][0], before[i][1] - before[j][1]
                # Also check interpolated positions between frames.
                for fraction in (0.0, 0.25, 0.5, 0.75, 1.0):
                    dx = ax + (a[0] - b[0] - ax) * fraction
                    dy = ay + (a[1] - b[1] - ay) * fraction
                    assert hypot(dx, dy) >= safety_gap(terms[i], terms[j]) - 1e-6, (
                        terms[i].terminal_id, terms[j].terminal_id, hypot(dx, dy)
                    )
        assert all(term.state != TaskState.ERROR for term in terms), [
            (term.terminal_id, term.alert) for term in terms if term.alert
        ]
        if all(term.state in (TaskState.IDLE, TaskState.CHARGING) for term in terms):
            return
    raise AssertionError("Traffic tasks did not finish")


def drive_to(engine, terminal_id, task_id, x, y):
    engine.assign_task(terminal_id, TaskRequest(
        task_id=task_id, task_type=TaskType.WAYPOINT_DWELL,
        waypoints=[WaypointInput(point_id="GOAL", x=x, y=y, dwell_sec=0)],
    ))


def test_occupied_p06_parking() -> None:
    engine = SimulationEngine()
    engine.switch_scene("corridor_lab")
    scene = engine.current_scene
    p06 = next(wp for wp in scene.waypoints if wp["point_id"] == "P06")
    target = (p06["x"], p06["y"])
    ugv, dog = engine.terminals["ugv_01"], engine.terminals["dog_01"]
    drive_to(engine, "ugv_01", "before-p06", *target)
    finish_traffic_tasks(engine)
    drive_to(engine, "dog_01", "after-p06", *target)
    parking = dog.path[-1]
    assert 1.20 <= dist(target, parking[:2]) <= PARKING_LIMIT_M + 1e-6
    assert scene.get_terrain(parking[3], *parking[:2]) == TerrainType.FLAT_ROAD
    finish_traffic_tasks(engine)
    assert dist(pose_point(ugv)[:2], target) < 1e-6
    assert dist(pose_point(dog)[:2], parking[:2]) < 1e-6
    completed = {event.payload["task_id"] for event in engine.events if event.event_type == "TASK_COMPLETED"}
    assert {"before-p06", "after-p06"} <= completed


def test_p06_template_and_return_charge():
    engine = SimulationEngine()
    engine.switch_scene("corridor_lab")
    scene = engine.current_scene
    p06 = next(wp for wp in scene.waypoints if wp["point_id"] == "P06")
    target = p06["x"], p06["y"]
    template = next(tpl for tpl in scene.templates if tpl["template_id"] == "corridor_ugv_dwell")
    ugv, dog = engine.terminals["ugv_01"], engine.terminals["dog_01"]
    engine.assign_task("ugv_01", TaskRequest.model_validate({**template, "task_id": "p06-patrol"}))
    drive_to(engine, "dog_01", "p06-first", *target)
    finish_traffic_tasks(engine)
    assert dog.state == ugv.state == TaskState.IDLE
    assert dist(pose_point(dog)[:2], target) < 1e-6
    assert safety_gap(ugv, dog) <= dist(pose_point(ugv)[:2], target) <= PARKING_LIMIT_M + 1e-6
    assert any(event.event_type == "TASK_COMPLETED" and event.payload["task_id"] == "p06-patrol" for event in engine.events)

    # Put the preferred UGV charging bay at the occupied P06 centre.
    scene.charging_points[0].update(x=target[0], y=target[1] - 0.75)
    engine.execute_command("ugv_01", CommandRequest(command=CommandType.RETURN_CHARGE))
    dock = ugv.parking_goal
    assert dock and safety_gap(ugv, dog) <= dist(dock[:2], target) <= PARKING_LIMIT_M + 1e-6
    finish_traffic_tasks(engine)
    assert ugv.state == TaskState.CHARGING and dist(pose_point(ugv)[:2], dock[:2]) < 1e-6
    run_steps(engine, 120.0)
    assert ugv.state == dog.state == TaskState.IDLE
    assert dist(pose_point(ugv)[:2], pose_point(dog)[:2]) >= 0.95
    assert scene.get_terrain(dock[3], *dock[:2]) == TerrainType.FLAT_ROAD


def test_p06_expand_parking_or_refuse():
    engine = SimulationEngine()
    engine.switch_scene("corridor_lab")
    ugv, dog = engine.terminals["ugv_01"], engine.terminals["dog_01"]
    scene = engine.current_scene
    p06 = next(wp for wp in scene.waypoints if wp["point_id"] == "P06")
    target = p06["x"], p06["y"]
    ugv.pose.x, ugv.pose.y = target
    dog.pose.x, dog.pose.y = 30, 7.5
    engine.dynamic_obstacles.append(DynamicObstacle(id="p06-block", x=target[0], y=target[1], w=1.6, h=1.6))
    drive_to(engine, "dog_01", "expanded-p06", *target)
    resolved = dog.parking_goal
    assert 1.35 < dist(resolved[:2], target) <= 1.80 + 1e-6
    assert not scene.is_blocked_by_dynamic(resolved[3], *resolved[:2], engine.dynamic_obstacles)
    finish_traffic_tasks(engine)
    assert dog.state == ugv.state == TaskState.IDLE
    assert dist(pose_point(dog)[:2], resolved[:2]) < 1e-6

    engine.dynamic_obstacles[0].w = engine.dynamic_obstacles[0].h = 5.0
    try:
        drive_to(engine, "dog_01", "no-free-p06", *target)
    except ParkingUnavailable:
        pass
    else:
        raise AssertionError("Occupied P06 centre must never be used as a fallback")
    assert dog.parking_goal is None and dog.state == TaskState.IDLE


def test_p06_idle_overlap_repair():
    for separation in (0.0, 0.00001):
        engine = SimulationEngine()
        engine.switch_scene("corridor_lab")
        scene = engine.current_scene
        p06 = next(wp for wp in scene.waypoints if wp["point_id"] == "P06")
        target = p06["x"], p06["y"]
        ugv, dog = engine.terminals["ugv_01"], engine.terminals["dog_01"]
        ugv.pose.x, ugv.pose.y = target
        dog.pose.x, dog.pose.y = target[0] + separation, target[1]
        engine.traffic.depart(ugv)
        engine.traffic.depart(dog)
        engine.step(0.05)
        assert ugv.state == dog.state == TaskState.IDLE
        assert pose_point(ugv)[:2] == target
        end = pose_point(dog)[:2]
        assert dist(end, target) >= 0.95
        assert dist(end, target) >= safety_gap(ugv, dog)
        for i in range(21):
            fraction = i / 20
            x = target[0] + separation + (end[0] - target[0] - separation) * fraction
            y = target[1] + (end[1] - target[1]) * fraction
            assert scene.get_terrain(dog.floor_idx, x, y) == TerrainType.FLAT_ROAD
        run_steps(engine, 1.0)
        assert pose_point(dog)[:2] == end and dog.state == TaskState.IDLE

    # A scenario reset must also repair bad spawn data before its first snapshot.
    scene.spawns["ugv_01"].update(x=target[0], y=target[1])
    scene.spawns["dog_01"].update(x=target[0], y=target[1])
    engine.reset_all()
    assert ugv.state == dog.state == TaskState.IDLE
    assert dist(pose_point(ugv)[:2], pose_point(dog)[:2]) >= safety_gap(ugv, dog)



def test_head_on_and_reserved_goal() -> None:
    engine = SimulationEngine()
    for goals in [[(22.0, 7.5), (8.0, 7.5)], [(15.0, 7.5), (15.0, 7.5)]]:
        engine.switch_scene("corridor_lab")
        a, b = engine.terminals["ugv_01"], engine.terminals["ugv_02"]
        a.pose.x, a.pose.y = 10.0, 7.5
        b.pose.x, b.pose.y = 20.0, 7.5
        drive_to(engine, "ugv_01", "first", *goals[0])
        drive_to(engine, "ugv_02", "second", *goals[1])
        parked = a.path[-1][:2], b.path[-1][:2]
        assert parked[0] == goals[0] and dist(*parked) >= 1.10
        finish_traffic_tasks(engine)
        assert all(dist(pose_point(term)[:2], point) < 1e-6 for term, point in zip((a, b), parked))
        if goals[0] != goals[1]:
            assert any(abs(pos[1] - 7.5) > 0.8 for pos in b.trail)


def test_single_lane_stops_if_passing_is_impossible() -> None:
    engine = SimulationEngine()
    engine.switch_scene("corridor_lab")
    engine.dynamic_obstacles.extend([
        DynamicObstacle(id="lane-north", x=20.0, y=3.5, w=40.0, h=7.0),
        DynamicObstacle(id="lane-south", x=20.0, y=11.65, w=40.0, h=7.0),
    ])
    a, b, dog = engine.terminals.values()
    a.pose.x, a.pose.y = 10.0, 7.5
    b.pose.x, b.pose.y = 20.0, 7.5
    dog.pose.y = 7.5
    drive_to(engine, "ugv_01", "single-lane-a", 22.0, 7.5)
    drive_to(engine, "ugv_02", "single-lane-b", 8.0, 7.5)
    for _ in range(500):
        engine.step(0.05)
        assert dist(pose_point(a)[:2], pose_point(b)[:2]) >= 1.10 - 1e-6
        if a.state == b.state == TaskState.ERROR:
            break
    assert all(term.alert and term.alert.code == "TRAFFIC_BLOCKED" and term.speed_mps == 0
               for term in (a, b))


def test_scene_parking_and_preset_routes() -> None:
    engine = SimulationEngine()
    for summary in engine.scenes.list_summaries():
        engine.switch_scene(summary["scene_id"])
        scene = engine.current_scene
        terms = engine.terminals
        for a, b in combinations(terms.values(), 2):
            assert dist(pose_point(a)[:2], pose_point(b)[:2]) >= safety_gap(a, b)
        for pair in preset_points(scene):
            a, b = pair.ugv_01, pair.ugv_02
            assert hypot(a.x - b.x, a.y - b.y) >= 1.10
        for template in scene.templates:
            term = terms[template["terminal_id"]]
            start = (term.pose.x, term.pose.y, term.floor_idx)
            for point in template["waypoints"]:
                goal = point["x"], point["y"], point["floor_idx"]
                assert find_path(scene, term.terminal_type, start, goal)
                start = goal
                for other in scene.templates:
                    if other["terminal_id"] == term.terminal_id:
                        continue
                    for wp in other["waypoints"]:
                        if wp["floor_idx"] == point["floor_idx"]:
                            gap = safety_gap(term, terms[other["terminal_id"]])
                            assert hypot(wp["x"] - point["x"], wp["y"] - point["y"]) >= gap
        for term in terms.values():
            term.start_return_charge(scene, [])
        for a, b in combinations(terms.values(), 2):
            assert dist(a.path[-1][:2], b.path[-1][:2]) >= safety_gap(a, b)
        finish_traffic_tasks(engine)


def test_corridor_clearances_and_live_templates() -> None:
    engine = SimulationEngine()
    engine.switch_scene("corridor_lab")
    scene = engine.current_scene
    hall = next(zone for zone in scene.zones if zone["id"] == "main_corridor")
    assert scene.resolution == 0.5
    assert (hall["y"], hall["h"], scene.raw["architecture"]["ceiling_z"]) == (5.75, 3.5, 3)
    columns = [item for item in scene.structures if item["type"] == "pillar"]
    assert len(columns) == 10 and all((item["w"], item["h"]) == (0.45, 0.45) for item in columns)
    for ordinate in (5.3, 9.25):
        line = sorted(item["x"] for item in columns if item["y"] == ordinate)
        assert len(line) == 5 and all(isclose(b - a, 6) for a, b in zip(line, line[1:]))
    narrow = next(zone for zone in scene.zones if zone["terrain"] == "NARROW_PASS")
    assert isclose(narrow["w"], 1.10)
    dock = next(zone for zone in scene.zones if zone["terrain"] == "CHARGING_ZONE")
    assert (dock["w"], dock["h"]) == (2, 1.5) and dock["x"] + dock["w"] < hall["x"]
    for point in scene.waypoints:
        assert scene.get_terrain(point["floor_idx"], point["x"], point["y"]).value == point["terrain"]

    for template in scene.templates:
        engine.reset_all()
        if template["terminal_id"] == "dog_01":
            engine.dynamic_obstacles.append(DynamicObstacle.model_validate(scene.raw["preset_obstacle"]))
        request = TaskRequest.model_validate({**template, "task_id": template["template_id"]})
        engine.assign_task(template["terminal_id"], request)
        finish_traffic_tasks(engine)
        assert any(event.event_type == "TASK_COMPLETED" and event.payload["task_id"] == request.task_id
                   for event in engine.events)


def test_low_battery_recharge_resumes_task() -> None:
    engine = SimulationEngine()
    engine.switch_scene("corridor_lab")
    scene = engine.current_scene
    p06 = next(wp for wp in scene.waypoints if wp["point_id"] == "P06")
    ugv = engine.terminals["ugv_01"]
    drive_to(engine, "ugv_01", "resume-after-charge", p06["x"], p06["y"])
    run_steps(engine, 2.0)

    # Inject low battery mid-task -> should suspend task, dock to charge, then resume at 90%
    engine.inject_low_battery("ugv_01", 18.0)
    assert ugv._suspended_task is not None and ugv._suspended_task["task_id"] == "resume-after-charge"
    for _ in range(1000):
        engine.step(0.05)
        if ugv.state == TaskState.CHARGING:
            break
    assert ugv.state == TaskState.CHARGING

    # Advance battery up to 90% threshold -> must resume original task and arrive at P06
    ugv.battery_pct = 89.98
    resumed = False
    for _ in range(1200):
        engine.step(0.05)
        if ugv.task_id == "resume-after-charge" and ugv.state == TaskState.MOVING:
            resumed = True
        if resumed and ugv.state == TaskState.IDLE:
            break
    assert resumed, "UGV must resume suspended task after reaching 90% SOC"
    assert ugv.state == TaskState.IDLE
    assert dist(pose_point(ugv)[:2], (p06["x"], p06["y"])) < 1e-6
    assert any(e.event_type == "CHARGE_RESUMED_TASK" for e in engine.events)
    assert any(e.event_type == "TASK_COMPLETED" and e.payload["task_id"] == "resume-after-charge" for e in engine.events)


if __name__ == "__main__":
    tests = [
        test_four_scenes_and_switching,
        test_pair_antenna_alignment,
        test_align_duration_gimbal_only,
        test_align_duration_with_mast,
        test_align_duration_mast_pending_at_entry,
        test_align_duration_already_aligned_then_mast,
        test_heterogeneous_terrain_rejection,
        test_ugv_tasks_and_actuators,
        test_dog_posture_demo_and_fault_injections,
        test_platform_adapter_contract,
        test_obstacle_on_active_segment_resumes_after_removal,
        test_coop_relay_handoff,
        test_coop_escort_track,
        test_occupied_p06_parking,
        test_p06_template_and_return_charge,
        test_p06_expand_parking_or_refuse,
        test_p06_idle_overlap_repair,
        test_head_on_and_reserved_goal,
        test_single_lane_stops_if_passing_is_impossible,
        test_scene_parking_and_preset_routes,
        test_corridor_clearances_and_live_templates,
        test_low_battery_recharge_resumes_task,
    ]
    for fn in tests:
        fn()
        print(f"[PASS] {fn.__name__}")
    print(f"All {len(tests)} simulation test suites passed.")
