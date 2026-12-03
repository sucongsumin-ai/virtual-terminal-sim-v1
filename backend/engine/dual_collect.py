"""Local paired navigation and simulated channel measurement sampling."""

import sqlite3
from math import hypot
from typing import Literal

from pydantic import BaseModel, Field

from backend.engine.antenna_alignment import PAIR_IDS
from backend.engine.pathfinder import TerrainUnreachableError, find_path
from backend.engine.terminal import MOVING_LIFT_MAX_M
from backend.models import TaskRequest, TaskState, TaskType, WaypointInput
from backend.run_history import utc_now


class Target(BaseModel):
    x: float = Field(allow_inf_nan=False)
    y: float = Field(allow_inf_nan=False)
    yaw: float = Field(default=0, ge=-180, le=180)
    floor_idx: int = Field(default=0, ge=0)


class PointPair(BaseModel):
    ugv_01: Target | None = None
    ugv_02: Target | None = None


class Heights(BaseModel):
    ugv_01: float = Field(default=0.8, ge=0.8, le=2.5)
    ugv_02: float = Field(default=0.8, ge=0.8, le=2.5)


class CollectRequest(BaseModel):
    scene_id: str
    mode: Literal["stationary", "mobile"] = "stationary"
    points: list[PointPair] | None = Field(default=None, min_length=1, max_length=64)
    heights: Heights = Field(default_factory=Heights)
    alignment_threshold_deg: float = Field(default=2, gt=0, le=15)
    dwell_s: float = Field(default=3, ge=0.1, le=120)
    sample_hz: float = Field(default=5, ge=0.1, le=20)


def preset_points(scene):
    return [PointPair.model_validate({
        tid: {**scene.spawns[tid], "x": scene.spawns[tid]["x"] + shift}
        for tid in PAIR_IDS}) for shift in (0, 2)]


class DualCollect:
    def __init__(self, engine, request):
        self.engine = engine
        self.request = request
        self.terms = {tid: engine.terminals[tid] for tid in PAIR_IDS}
        self.points = request.points or preset_points(engine.current_scene)
        self.previous_alignment = engine.alignment_mode
        self.run_id = engine.history.start("vts_web", "dual_ugv_collect", engine.current_scene.scene_id,
                                           list(PAIR_IDS), status="PLANNING")
        self.phase = "PLANNING"
        self.index = 0
        self.sample_count = 0
        self.elapsed = self.phase_elapsed = 0.0
        self.next_sample = 0.0
        self.legs = {}
        self.message = ""

    @property
    def active(self):
        return self.phase not in ("COMPLETED", "CANCELLED", "FAILED")

    def snapshot(self):
        return dict(run_id=self.run_id, mode=self.request.mode, phase=self.phase,
                    point_index=self.index + 1, point_count=len(self.points),
                    sample_count=self.sample_count, message=self.message)

    def transition(self, phase, message=""):
        self.phase, self.phase_elapsed, self.message = phase, 0.0, message
        self.engine.history.transition(self.run_id, phase, message,
                                       {"config": {**self.request.model_dump(),
                                                   "points": [p.model_dump() for p in self.points]},
                                        "elapsed_sim_s": round(self.elapsed, 3)})

    def plan(self):
        if self.request.mode == "stationary" and self.request.dwell_s * self.request.sample_hz < 1:
            raise ValueError("定点驻留时长至少覆盖一个采样周期")
        scene, obstacles = self.engine.current_scene, self.engine.dynamic_obstacles
        starts = {tid: (t.pose.x, t.pose.y, t.floor_idx) for tid, t in self.terms.items()}
        for index, pair in enumerate(self.points):
            for tid, term in self.terms.items():
                target = getattr(pair, tid)
                if target is None:
                    continue
                if not (target.floor_idx < scene.num_floors and
                        0 <= target.x < scene.width and 0 <= target.y < scene.height):
                    raise ValueError("测量点超出当前场景范围")
                if self.request.mode == "mobile" and index and getattr(self.request.heights, tid) > 0.9:
                    raise ValueError("移动采集的行驶车辆杆高上限为 0.9 m")
                end = (target.x, target.y, target.floor_idx)
                find_path(scene, term.terminal_type, starts[tid], end, obstacles)
                starts[tid] = end
            a, b = starts.values()
            if a[2] == b[2] and hypot(a[0] - b[0], a[1] - b[1]) < 1.0:
                raise ValueError("同层目标点至少相隔 1 m")
        if self.request.mode == "mobile" and (
                len(self.points) < 2 or not any(getattr(pair, tid) for pair in self.points[1:] for tid in PAIR_IDS)):
            raise ValueError("移动采集至少需要两个点位对，且起点对之后至少一台车移动")
        self.engine.set_alignment_mode("ugv_pair_auto", internal=True)
        self.prepare_leg()

    def prepare_leg(self):
        moving = [term for tid, term in self.terms.items() if getattr(self.points[self.index], tid) is not None]
        if any(term.lift_height > MOVING_LIFT_MAX_M for term in moving):
            for term in moving:
                term.target_lift_height = 0.8
            self.transition("LOWERING", "等待行驶车辆杆高降至 0.9 m")
        else:
            self.start_leg()

    def start_leg(self):
        self.legs.clear()
        scene, obstacles = self.engine.current_scene, self.engine.dynamic_obstacles
        for tid, term in self.terms.items():
            target = getattr(self.points[self.index], tid)
            if target is None:
                continue
            task_id = f"{self.run_id}:{self.index}:{tid}"
            self.legs[tid] = task_id
            term.assign_task(TaskRequest(task_id=task_id, task_type=TaskType.WAYPOINT_DWELL,
                                         waypoints=[WaypointInput(point_id="MEASURE",
                                                                  **target.model_dump(), dwell_sec=0)]),
                             scene, obstacles)
            if self.request.mode == "mobile" and self.index:
                term.target_lift_height = getattr(self.request.heights, tid)
        if self.request.mode == "mobile" and self.index:
            if self.index == 1:
                self.next_sample = self.elapsed
            self.transition("COLLECTING", "移动采样")
        else:
            self.transition("MOVING", "前往测量点位对")

    def finish(self, phase, message):
        for tid, term in self.terms.items():
            if self.legs.get(tid) and term.task_id == self.legs[tid]:
                term.cancel()
            term.target_lift_height = 0.8
        try:
            error = self.engine.history.seal_samples(self.run_id)
            if error:
                phase, message = "FAILED", f"采样写入失败：{error}"
            self.transition(phase, message)
            self.sample_count = self.engine.history.detail(self.run_id)["sample_count"]
        except sqlite3.Error as exc:
            self.phase, self.message = "FAILED", f"{message}；运行记录写入失败：{exc}"
            self.engine.history.defer_transition(self.run_id, "FAILED", self.message)
        finally:
            self.engine.set_alignment_mode(self.previous_alignment, internal=True)

    def sample(self, metrics):
        payload = dict(timestamp=utc_now(), elapsed_sim_s=round(self.elapsed, 6), point_index=self.index + 1,
                       distance_3d_m=metrics["distance_3d_m"], los_status=metrics["los_status"],
                       is_aligned=metrics["is_aligned"],
                       angle_error_deg={tid: metrics[f"{tid}_angle_error_deg"] for tid in PAIR_IDS})
        for tid, term in self.terms.items():
            payload[tid] = dict(pose=term.pose.model_dump(), lift_height=term.lift_height,
                                gimbal_yaw=term.gimbal_yaw, gimbal_pitch=term.gimbal_pitch,
                                speed_mps=term.speed_mps)
        self.engine.history.sample(self.run_id, payload)
        self.sample_count += 1
        self.next_sample += 1 / self.request.sample_hz

    def advance(self):
        if self.index + 1 == len(self.points):
            self.finish("COMPLETED", "采集结束")
        else:
            self.index += 1
            self.transition("NEXT_POINT", "切换点位对")
            if self.request.mode == "mobile":
                self.launch_next_leg()

    def launch_next_leg(self):
        try:
            self.prepare_leg()
        except (TerrainUnreachableError, ValueError) as exc:
            self.finish("FAILED", str(exc))

    def step(self, dt):
        error = self.engine.history.sample_error(self.run_id)
        if error:
            self.finish("FAILED", f"采样写入失败：{error}")
            return
        self.elapsed += dt
        self.phase_elapsed += dt
        if self.phase_elapsed > 300:
            self.finish("FAILED", "移动或对齐超时")
            return
        a, b = self.terms.values()
        if a.floor_idx == b.floor_idx and hypot(a.pose.x - b.pose.x, a.pose.y - b.pose.y) < 0.9:
            self.finish("FAILED", "两车距离过近")
            return
        if any(t.state == TaskState.ERROR or (t.task_id is not None and t.task_id != self.legs.get(tid))
               for tid, t in self.terms.items()):
            self.finish("FAILED", "车辆故障或采集导航中断")
            return
        arrived = all(term.task_id is None and term.state == TaskState.IDLE for term in self.terms.values())
        metrics = self.engine.pair_alignment
        if self.phase == "NEXT_POINT":
            self.launch_next_leg()
        elif self.phase == "LOWERING" and all(
                t.lift_height <= MOVING_LIFT_MAX_M for tid, t in self.terms.items()
                if getattr(self.points[self.index], tid) is not None):
            self.launch_next_leg()
        elif self.phase == "MOVING" and arrived:
            for tid, term in self.terms.items():
                term.target_lift_height = getattr(self.request.heights, tid)
            self.transition("ALIGNING", "等待杆高和双侧天线对齐")
        elif self.phase == "ALIGNING" and metrics["is_aligned"] and all(
                abs(t.lift_height - t.target_lift_height) < 0.01 for t in self.terms.values()):
            self.next_sample = self.elapsed + 1 / self.request.sample_hz
            if self.request.mode == "mobile":
                self.advance()
            else:
                self.transition("COLLECTING", "定点驻留采样")
        elif self.phase == "COLLECTING":
            if self.elapsed + 1e-7 >= self.next_sample:
                self.sample(metrics)
            if (self.request.mode == "mobile" and arrived) or (
                    self.request.mode == "stationary" and self.phase_elapsed + 1e-7 >= self.request.dwell_s):
                self.advance()
