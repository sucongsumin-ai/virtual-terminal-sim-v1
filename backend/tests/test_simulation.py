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
from backend.engine.pathfinder import TerrainUnreachableError
from backend.engine.simulator import SimulationEngine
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
    engine = SimulationEngine()
    ids = [s["scene_id"] for s in engine.scenes.list_summaries()]
    assert set(ids) == {"corridor_lab", "stairwell_2f", "campus_mixed", "hybrid_building"}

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
    run_steps(engine, 4)
    metrics = engine.pair_alignment
    assert metrics["is_aligned"] and metrics["los_status"] == "LoS"
    assert max(metrics["ugv_01_angle_error_deg"], metrics["ugv_02_angle_error_deg"]) < 0.1
    assert first.gimbal_pitch > 0 > second.gimbal_pitch
    centers = [antenna_geometry(term)[3] for term in (first, second)]
    assert 2.8 < metrics["distance_3d_m"] < 3.4
    assert isclose(metrics["distance_3d_m"], dist(*centers))

    # A low obstacle blocks a lowered link but passes below the raised link.
    obstacle = DynamicObstacle(id="RF-test", x=6, y=7.5, z=0, w=0.3, h=0.5)
    engine.dynamic_obstacles.append(obstacle)
    run_steps(engine, 0.1)
    assert engine.pair_alignment["los_status"] == "LoS"
    second.target_lift_height = 0.8
    run_steps(engine, 2)
    assert engine.pair_alignment["los_status"] == "NLoS"
    assert engine.pair_alignment["is_aligned"]
    engine.dynamic_obstacles.clear()
    assert blocked((9, 12, 1), (19, 12, 1), engine.current_scene, [])
    assert not blocked((9, 12, 3.2), (19, 12, 3.2), engine.current_scene, [])

    second.pose.x, second.pose.y = 19, 6.5
    first.pose.x, first.pose.y = 11, 8.5
    run_steps(engine, 4)
    assert engine.pair_alignment["los_status"] == "NLoS"  # Ray crosses the corridor pillar.
    second.pose.y = 10
    run_steps(engine, 2)
    assert engine.pair_alignment["los_status"] == "LoS"
    initial_yaw = first.gimbal_yaw
    engine.assign_task("ugv_02", TaskRequest(
        task_type=TaskType.WAYPOINT_DWELL,
        waypoints=[WaypointInput(point_id="MOVE", x=20, y=5.5, dwell_sec=0.1)],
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


def test_heterogeneous_terrain_rejection() -> None:
    engine = SimulationEngine()

    # 1. corridor_lab: UGV rejected on NARROW_PASS (P07)
    engine.switch_scene("corridor_lab")
    req_narrow = TaskRequest(
        task_type=TaskType.WAYPOINT_DWELL,
        waypoints=[WaypointInput(point_id="P07", x=21.0, y=12.6, z=0.0, floor_idx=0)],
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
                    y=5.2,
                    z=0.0,
                    dwell_sec=4.0,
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
                WaypointInput(point_id="P02", x=14.0, y=5.2, dwell_sec=0.5),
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
                    y=5.2,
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
            waypoints=[WaypointInput(point_id="P05", x=35.0, y=5.2, dwell_sec=1.0)],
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
            "waypoints": [{"point_id": "P02", "x": 14.0, "y": 5.2, "z": 0.0, "yaw": 0.0, "dwell_sec": 3}],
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
    run_steps(engine, 2.0)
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
                WaypointInput(point_id="P02", x=14.0, y=5.2, dwell_sec=0.5),
                WaypointInput(point_id="P04", x=26.5, y=5.2, dwell_sec=0.5),
                WaypointInput(point_id="P06", x=35.0, y=12.2, dwell_sec=0.5),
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


if __name__ == "__main__":
    tests = [
        test_four_scenes_and_switching,
        test_pair_antenna_alignment,
        test_heterogeneous_terrain_rejection,
        test_ugv_tasks_and_actuators,
        test_dog_posture_demo_and_fault_injections,
        test_platform_adapter_contract,
        test_obstacle_on_active_segment_resumes_after_removal,
        test_coop_relay_handoff,
        test_coop_escort_track,
    ]
    for fn in tests:
        fn()
        print(f"[PASS] {fn.__name__}")
    print(f"All {len(tests)} simulation test suites passed.")
