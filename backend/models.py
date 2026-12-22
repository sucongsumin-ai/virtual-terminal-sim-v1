from __future__ import annotations

from enum import Enum
from typing import Any, Dict, List, Literal, Optional
from pydantic import BaseModel, Field


class TerrainType(str, Enum):
    FLAT_ROAD = "FLAT_ROAD"
    RAMP = "RAMP"
    STAIRS = "STAIRS"
    GRASS_GRAVEL = "GRASS_GRAVEL"
    NARROW_PASS = "NARROW_PASS"
    OBSTACLE = "OBSTACLE"
    CHARGING_ZONE = "CHARGING_ZONE"


class TerminalType(str, Enum):
    UGV = "UGV"
    QUADRUPED = "QUADRUPED"


class TaskState(str, Enum):
    IDLE = "IDLE"
    MOVING = "MOVING"
    DWELLING = "DWELLING"
    PAUSED = "PAUSED"
    RETURNING = "RETURNING"
    CHARGING = "CHARGING"
    COMPLETED = "COMPLETED"
    ERROR = "ERROR"


class TaskType(str, Enum):
    # UGV tasks
    WAYPOINT_DWELL = "WAYPOINT_DWELL"
    ROUTE_PATROL = "ROUTE_PATROL"
    AUTO_CHARGE = "AUTO_CHARGE"
    # Quadruped tasks
    TERRAIN_REACH = "TERRAIN_REACH"
    AVOIDANCE_PATROL = "AVOIDANCE_PATROL"
    POSTURE_DEMO = "POSTURE_DEMO"


class CommandType(str, Enum):
    PAUSE = "PAUSE"
    RESUME = "RESUME"
    CANCEL = "CANCEL"
    RETURN_CHARGE = "RETURN_CHARGE"
    SWITCH_SCENE = "SWITCH_SCENE"
    RECOVER = "RECOVER"


class CoopType(str, Enum):
    RELAY_HANDOFF = "RELAY_HANDOFF"
    ESCORT_TRACK = "ESCORT_TRACK"


class CoopTaskRequest(BaseModel):
    coop_id: Optional[str] = None
    scene_id: Optional[str] = None
    coop_type: CoopType
    leader_id: str = "dog_01"
    follower_id: str = "ugv_01"
    target_distance_m: float = Field(default=5.0, ge=3.0, le=12.0)
    loop_count: int = Field(default=1, ge=1, le=10)
    dwell_sec: float = Field(default=3.0, ge=0.0, le=60.0)
    waypoints: List[WaypointInput] = Field(default_factory=list)
    handoff_waypoint: Optional[WaypointInput] = None
    speed_limit_mps: Optional[float] = Field(default=None, ge=0.1, le=1.5)


class CoopCommandRequest(BaseModel):
    command: str = Field(pattern="^(PAUSE|RESUME|CANCEL)$")


class CoopState(BaseModel):
    active: bool = False
    coop_id: Optional[str] = None
    coop_type: Optional[str] = None
    phase: str = "IDLE"
    leader_id: str = "dog_01"
    follower_id: str = "ugv_01"
    distance_m: float = 0.0
    target_distance_m: float = 5.0
    gimbal_target_deg: float = 0.0
    link_status: str = "OK"  # OK | WARN
    handoff_point: Optional[List[float]] = None
    final_target: Optional[List[float]] = None


class Pose3D(BaseModel):
    x: float
    y: float
    z: float = 0.0
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0


class WaypointAction(BaseModel):
    lift_height: Optional[float] = Field(default=None, ge=0.8, le=2.5)
    gimbal_yaw: Optional[float] = Field(default=None, ge=-180.0, le=180.0)
    posture: Optional[str] = None
    postures: Optional[List[str]] = None
    posture_hold_sec: Optional[float] = Field(default=2.0, ge=0.5, le=30.0)


class WaypointInput(BaseModel):
    point_id: str = "P_CUSTOM"
    name: Optional[str] = None
    x: float
    y: float
    z: float = 0.0
    yaw: float = 0.0
    floor_idx: Optional[int] = None
    dwell_sec: float = Field(default=0.0, ge=0.0, le=120.0)
    action: Optional[WaypointAction] = None


class TaskRequest(BaseModel):
    speed_limit_mps: Optional[float] = Field(default=None, ge=0.1, le=1.5)
    task_id: Optional[str] = None
    scene_id: Optional[str] = None
    task_type: TaskType
    loop_count: int = Field(default=1, ge=1, le=20)
    return_to_base: bool = False
    waypoints: List[WaypointInput] = Field(default_factory=list)


class CommandRequest(BaseModel):
    command: CommandType
    scene_id: Optional[str] = None


class GimbalControlRequest(BaseModel):
    yaw: Optional[float] = Field(default=None, ge=-180.0, le=180.0)
    pitch: Optional[float] = Field(default=None, ge=-35.0, le=60.0)
    lift_height: Optional[float] = Field(default=None, ge=0.8, le=2.5)
    demo_scan: bool = False
    align_target_id: Optional[str] = None


class AlignmentModeRequest(BaseModel):
    alignment_mode: Literal["off", "ugv_pair_auto"]


class DynamicObstacle(BaseModel):
    id: str
    name: str = "临时障碍物"
    x: float
    y: float
    w: float = 1.6
    h: float = 1.6
    z: float = 0.0
    floor_idx: int = 0


class ObstacleFaultRequest(BaseModel):
    action: str = Field(default="toggle", pattern="^(add|remove|toggle|clear)$")
    x: Optional[float] = None
    y: Optional[float] = None
    w: float = 1.6
    h: float = 1.6
    floor_idx: Optional[int] = None
    terminal_id: Optional[str] = None


class LowBatteryFaultRequest(BaseModel):
    terminal_id: str = "ugv_01"
    battery_pct: float = Field(default=18.0, ge=1.0, le=100.0)


class LocLossFaultRequest(BaseModel):
    terminal_id: str = "dog_01"
    message: str = "定位信号丢失（模拟故障）"


class SpeedRequest(BaseModel):
    speed_multiplier: float = Field(default=1.0)


class AlertInfo(BaseModel):
    code: str
    message: str
    severity: str = "WARNING"


class TerminalTelemetry(BaseModel):
    terminal_id: str
    terminal_type: TerminalType
    scene_id: str
    timestamp_ms: int
    pose: Pose3D
    floor_idx: int = 0
    speed_mps: float = 0.0
    battery_pct: float = 100.0
    task_id: Optional[str] = None
    task_type: Optional[str] = None
    task_state: TaskState = TaskState.IDLE
    progress_pct: int = 0
    current_loop: int = 0
    total_loops: int = 0
    dwell_remaining_sec: float = 0.0
    extra: Dict[str, Any] = Field(default_factory=dict)
    alert: Optional[AlertInfo] = None
    planned_path: List[List[float]] = Field(default_factory=list)
    trail: List[List[float]] = Field(default_factory=list)
    target_waypoints: List[Dict[str, Any]] = Field(default_factory=list)


class SimEvent(BaseModel):
    event_id: str
    timestamp_ms: int
    # 第 4 步：事件仿真时间（秒），与曲线/沙盘/时间轴统一时间轴；
    # timestamp_ms 墙钟保留给调试日志。旧消费者忽略新字段不受影响。
    sim_time_s: float = 0.0
    category: str  # API_IN | API_OUT | STATE_CHANGE | ALERT | SCENE
    event_type: str
    terminal_id: Optional[str] = None
    summary: str
    payload: Dict[str, Any] = Field(default_factory=dict)
