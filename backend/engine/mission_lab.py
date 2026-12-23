"""Terrain-aware car/dog missions for the communication experiment player."""

import math
from bisect import bisect_right
from dataclasses import dataclass
from functools import cache

from backend.engine.pathfinder import TerrainUnreachableError, find_path, path_intersects_obstacles
from backend.models import DynamicObstacle, TerminalType, TerrainType

CAR, DOG = "a", "b"
TYPES = {CAR: TerminalType.UGV, DOG: TerminalType.QUADRUPED}
NAMES = {CAR: "机器车", DOG: "机器狗"}
IDS = {CAR: "ugv_01", DOG: "dog_01"}


class MissionStopped(Exception):
    """A mission condition failed. Preserve the attempted route and telemetry."""


@dataclass
class Message:
    label: str
    created: float
    sender: str
    timed: bool = False
    saved_offline: bool = False
    acknowledged: float | None = None
    attempts: int = 0


class Route:
    def __init__(self, path, speed):
        self.path = path
        self.times = [0.0]
        for a, b in zip(path, path[1:]):
            grade_speed = speed * .55 if abs(b[2] - a[2]) > .05 else speed
            self.times.append(self.times[-1] + math.dist(a[:3], b[:3]) / grade_speed)

    def sample(self, t):
        index = min(bisect_right(self.times, t) - 1, len(self.path) - 1)
        a = self.path[index]
        if index == len(self.path) - 1:
            return a, None, 0.0
        b = self.path[index + 1]
        ratio = (t - self.times[index]) / (self.times[index + 1] - self.times[index])
        point = (*(a[i] + (b[i] - a[i]) * ratio for i in range(3)),
                 b[3] if ratio > .5 else a[3])
        heading = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
        pitch = math.degrees(math.atan2(b[2] - a[2], math.dist(a[:2], b[:2])))
        return point, heading, max(-22, min(22, pitch))


class Mission:
    def __init__(self, scene, config, car, dog, samples, link, emit, metric_keys, plan):
        self.scene = scene
        self.config = config
        self.devices = {CAR: car, DOG: dog}
        self.samples = samples
        self.link = link
        self.emit = emit
        self.metric_keys = metric_keys
        self.plan = plan
        self.named = {p["point_id"]: p for p in scene.waypoints}
        self.positions = {who: self.point(scene.spawns[tid]) for who, tid in IDS.items()}
        self.headings = dict.fromkeys(TYPES, 0.0)
        self.pitch = dict.fromkeys(TYPES, 0.0)
        self.targets = {}
        self.heights = {who: device.get("height", config.height) for who, device in self.devices.items()}
        self.obstacles = ()
        self.radio_shadow = 0
        self.signal = None
        self.time = self.outage = self.longest_outage = 0.0
        self.wait_time = self.recovery_distance = 0.0
        self.travel = dict.fromkeys(TYPES, 0.0)
        self.arrivals = {}
        self.messages = {}
        self.measured = {}
        self.actions = {who: "待命" for who in TYPES}
        self.events = []
        self.ack_delays = []
        self.offline_count = 0
        self.fallbacks = self.duplicates = self.conflicts = 0
        self.overlap_time = 0.0
        self.overlap = False
        self.conflict_zone = None
        self.weak_zones = None
        self.success = False
        self.outcome = None
        self.event = ""
        self.batteries = {}

    def point(self, ref):
        if isinstance(ref, str):
            ref = self.named[ref]
        if isinstance(ref, dict):
            ref = (ref["x"], ref["y"], ref.get("floor_idx", 0))
        x, y, floor = ref
        return x, y, self.scene.get_elevation(floor, x, y), floor

    def deploy(self, car=None, dog=None):
        for who, ref in ((CAR, car), (DOG, dog)):
            if ref is not None:
                self.positions[who] = self.point(ref)

    def path(self, who, ref, obstacles=None, start=None):
        beg = self.positions[who] if start is None else start
        obs = self.obstacles if obstacles is None else obstacles
        path = []
        for goal in ref if isinstance(ref, list) else [ref]:
            end = self.point(goal)
            segment = self.plan(TYPES[who], beg, end, tuple(o.model_dump_json() for o in obs))
            path.extend(segment if not path else segment[1:])
            beg = end
        return path

    def waypoint_distance(self, who, ref, obstacles=None):
        return route_distance(self.path(who, ref, obstacles))

    def report(self, label, sender=DOG, timed=False, offline=False):
        if label in self.messages:
            raise ValueError(f"任务记录编号重复：{label}")
        self.messages[label] = Message(label, self.time, sender, timed, offline)
        self.event = f"{NAMES[sender]}生成记录「{label}」" + ("，已离线保存" if offline else "")
        if offline and not self.usable():
            self.offline_count += 1

    def usable(self):
        if self.signal is None:
            self.update_link()
        return self.signal.snr >= self.config.threshold and self.signal.per <= 10

    def update_link(self):
        points = [self.radio_point(who) for who in TYPES]
        # Delivery and acknowledgements share the simulated reciprocal link.
        self.signal = self.link(*points, extra=self.radio_shadow, obstacles=self.obstacles)

    def radio_point(self, who):
        x, y, z, _ = self.positions[who]
        return [x, y, z, self.heights[who], "车" if who == CAR else "狗"]

    def tick(self, p, velocities, waiting=False):
        self.time += p.dt
        self.update_link()
        self.outage = self.outage + p.dt if not self.usable() else 0.0
        self.longest_outage = max(self.outage, self.longest_outage)
        if waiting:
            self.wait_time += p.dt
        if self.conflict_zone is not None:
            new = all(self.conflict_zone(*position[:2]) for position in self.positions.values())
            self.conflicts += new and not self.overlap
            self.overlap = new
        if self.weak_zones and all(zone(*self.positions[who][:2]) for who, zone in self.weak_zones.items()):
            self.overlap_time += p.dt
        self.emit(
            p, self.radio_point(CAR), self.radio_point(DOG), self.values(),
            quality=self.signal.snr, loss=self.signal.loss,
            actors={who: dict(action=self.actions[who], yaw=round(self.headings[who], 2),
                              pitch=round(self.pitch[who], 2), target=self.targets.get(who),
                              speed=round(velocities.get(who, 0), 3), floor=self.positions[who][3],
                              climbing=self.scene.get_terrain(self.positions[who][3], *self.positions[who][:2], [])
                              == TerrainType.STAIRS, battery=self.batteries.get(who)) for who in TYPES},
            mission_event=self.event, mission_outcome=self.outcome,
            **({"mission_obstacles": [item.model_dump() for item in self.obstacles]} if self.obstacles else {}),
        )

    def move(self, name, car=None, dog=None, *, recovery=False):
        routes = {}
        for who, ref in ((CAR, car), (DOG, dog)):
            self.actions[who] = "原地接应"
            if ref is None:
                continue
            path = self.path(who, ref)
            speed = min(self.config.speed, self.devices[who].get("maxSpeed", self.config.speed))
            routes[who] = Route(path, max(.1, speed))
            self.targets[who] = path[-1][:3]
            destination = ref[-1] if isinstance(ref, list) else ref
            self.actions[who] = f"前往{self.named[destination].get('name', destination) if isinstance(destination, str) else '约定点'}"
        duration = max(.24, *(r.times[-1] for r in routes.values())) if routes else .24
        count = math.ceil(duration * self.config.rate)
        # Keep every path corner so low-rate playback also respects walls and stairs.
        times = sorted(set([duration * i / count for i in range(count + 1)] +
                           [t for route in routes.values() for t in route.times]))
        start = self.time
        self.event = name
        for p in self.samples(name, "沿场景可通行路线行驶，通信质量随位置更新。", duration, times):
            speeds = {}
            for who, route in routes.items():
                previous = self.positions[who]
                point, yaw, pitch = route.sample(p.t)
                self.positions[who] = point
                self.pitch[who] = pitch
                distance = math.dist(previous[:3], point[:3])
                self.travel[who] += distance
                if recovery:
                    self.recovery_distance += distance
                if yaw is not None:
                    self.headings[who] = yaw
                speeds[who] = distance / p.dt if p.dt > 1e-8 else 0
                if p.t >= route.times[-1] - 1e-8:
                    self.targets.pop(who, None)
            self.tick(p, speeds)
        for who, route in routes.items():
            self.arrivals[who] = start + route.times[-1]

    def hold(self, name, duration=.4, *, waiting=False, note="终端保持当前位置。"):
        if duration <= 0:
            return
        self.event = name
        for who in TYPES:
            self.actions[who] = "等待通信确认" if waiting else "原地观察"
        for p in self.samples(name, note, duration):
            self.tick(p, {}, waiting)

    def exchange(self, label, *, seconds=None, duplicate=False):
        message = self.messages[label]
        start = self.time
        seconds = self.config.messageWait if seconds is None else seconds
        duration = max(.25, seconds)
        note = f"{NAMES[message.sender]}发送编号「{label}」，链路达到门限后接收方才回复确认。"
        for who in TYPES:
            self.actions[who] = "发送并等待确认" if who == message.sender else "接收并回复确认"
        next_probe = .25
        delivered = False
        self.event = f"等待「{label}」确认"
        for p in self.samples(f"交付 · {label}", note, duration):
            if p.t + 1e-8 >= next_probe:
                message.attempts += 1
                next_probe += .5
                self.update_link()
                if self.usable():
                    if message.acknowledged is not None:
                        self.duplicates += 1
                        delivered = True
                    else:
                        message.acknowledged = self.time + p.dt
                        self.ack_delays.append(message.acknowledged - start)
                        # An explicit replay tests de-duplication with the same message ID.
                        delivered = not duplicate
                    self.event = f"已确认「{label}」" if delivered else f"核对重复编号「{label}」"
            self.tick(p, {}, waiting=True)
            if delivered:
                break
        if not delivered:
            self.event = f"「{label}」等待超时"
            self.events.append(self.event)
        return delivered

    def require(self, label, **options):
        if not self.exchange(label, **options):
            raise MissionStopped(f"「{label}」未收到确认，保留未交付记录")

    def deliver(self, labels, recovery=None, *, duplicate=False):
        start = self.time
        for label in labels:
            if self.messages[label].acknowledged is not None:
                continue
            if self.exchange(label, duplicate=duplicate):
                continue
            if not recovery:
                raise MissionStopped(f"「{label}」未收到确认，保留未交付记录")
            self.fallbacks += 1
            self.measured.setdefault("switch_time", self.time - start)
            self.move("失联后前往接应点", **recovery, recovery=True)
            self.require(label, duplicate=duplicate)
        self.measured["resend_time"] = self.time - start

    def values(self):
        messages = list(self.messages.values())
        reports = [m for m in messages if m.acknowledged is not None]
        timed = [m for m in messages if m.timed]
        offline = [m for m in messages if m.saved_offline]
        overdue = sum(
            (m.acknowledged if m.acknowledged is not None else self.time) - m.created > self.config.deliveryLimit
            for m in timed
        )
        longest = max((m.acknowledged - m.created for m in reports), default=None)
        values = dict(
            elapsed=self.time, delivery=100 * len(reports) / len(messages) if messages else 0,
            missed=len(messages) - len(reports), retries=sum(max(0, m.attempts - 1) for m in messages),
            outage=self.longest_outage, wait=self.wait_time, conflicts=self.conflicts,
            recovery_distance=self.recovery_distance, fallbacks=self.fallbacks,
            duplicates=self.duplicates, report_delay=longest,
            ack=max(self.ack_delays, default=None), overdue=overdue, overlap=self.overlap_time,
            on_time=100 * sum(m.acknowledged is not None and
                m.acknowledged - m.created <= self.config.deliveryLimit for m in timed) / len(timed) if timed else 0,
            offline=100 * self.offline_count / len(offline) if offline else 0,
            success=100 if self.success else 0, wait_pct=100 * self.wait_time / self.time if self.time else 0,
        )
        values.update(self.measured)
        return [values.get(key) for key in self.metric_keys]

    def finish(self, status, reason):
        self.success = status == "COMPLETED"
        self.outcome = status
        self.hold(reason, .35, note="任务结束，已保留逐阶段记录和通信结果。")
        return {
            "status": status, "reason": reason, "metrics": self.values(),
            "routes_m": {IDS[key]: round(value, 3) for key, value in self.travel.items()},
            "messages": [
                dict(label=m.label, sender=IDS[m.sender], created_s=round(m.created, 3),
                     ack_s=round(m.acknowledged, 3) if m.acknowledged is not None else None,
                     attempts=m.attempts, offline=m.saved_offline)
                for m in self.messages.values()
            ],
            "events": self.events,
        }


# Paths are cached per simulation, including the temporary obstacle geometry.
def route_cache(scene):
    @cache
    def plan(kind, start, end, obstacle_json):
        obstacles = [DynamicObstacle.model_validate_json(item) for item in obstacle_json]
        result = find_path(scene, kind, (start[0], start[1], start[3]), (end[0], end[1], end[3]), obstacles)
        # A* snaps its first node to the cell center. Retain the actual pose for playback.
        return tuple([start, *(point for i, point in enumerate(result) if not i or point != result[i - 1])])
    return plan


def route_distance(path):
    return sum(math.dist(a[:3], b[:3]) for a, b in zip(path, path[1:]))


def corridor_narrow(m):
    m.move("主廊接应与设备过道巡检", car=(19.5, 7.5, 0), dog="P07")
    m.report("设备过道01")
    m.deliver(["设备过道01"], {"dog": (20.5, 8.1, 0)})
    m.move("返回电梯厅和北侧集合点", car="P01", dog="P08")


def corridor_release(m):
    m.conflict_zone = lambda x, y: 18.5 < x < 22.5 and 6.4 < y < 8.5
    m.deploy(car="P01", dog="P05")
    m.move("分头检查实验室门口", car="P02", dog="P04")
    m.report("Lab-101", CAR)
    m.report("Lab-102")
    m.deliver(["Lab-101", "Lab-102"], {"car": (18, 7.5, 0), "dog": (23, 7.5, 0)})
    m.move("车先通过会车段，狗在门外等候", car=(24.4, 7.5, 0))
    m.report("会车段放行", CAR)
    m.require("会车段放行")
    m.measured["ack"] = m.messages["会车段放行"].acknowledged - m.messages["会车段放行"].created
    m.move("狗确认后通过会车段", dog=(17.8, 7.5, 0))
    m.move("双方返回各自集合位", car="P05", dog="P08")
    if m.conflicts:
        raise MissionStopped("会车段出现同时占用")


def corner_report(m):
    m.move("机器车到横臂，狗巡检竖臂中段", car="P06", dog="P04")
    m.report("竖臂中段")
    m.move("狗继续到竖臂北端", dog="P05")
    m.report("竖臂北端")
    m.deliver(["竖臂中段", "竖臂北端"], {"car": "P03", "dog": "P04"})
    m.move("车狗在转角两侧集合", car=(23.9, 4.75, 0), dog=(24.75, 7.5, 0))


def temporary_obstacle(m, **updates):
    raw = {**m.scene.raw["preset_obstacle"], **updates}
    m.obstacles = (DynamicObstacle.model_validate(raw),)
    m.events.append(f"设置场景障碍「{raw['name']}」")


def check_closure(m, planned_path):
    if not path_intersects_obstacles(m.scene, planned_path, m.obstacles):
        raise MissionStopped("未在原计划路线上检测到设置的路障")


def corner_reassign(m):
    m.move("车接近临时箱前的检查位，狗在横臂等待", car=(16.8, 4.6, 0), dog=(12, 5.9, 0))
    car_path = m.path(CAR, ["P03", (15, 4.7, 0)])
    baseline = route_distance(car_path) + m.waypoint_distance(DOG, ["P04", (16.7, 5.4, 0)])
    initial = sum(m.travel.values())
    temporary_obstacle(m, x=18, y=4.7, h=1.2)
    check_closure(m, car_path)
    start = m.time
    m.move("车退出受阻路段", car=(15, 4.7, 0))
    m.report("角点改派", CAR)
    m.require("角点改派")
    m.measured["handover"] = m.time - start
    m.move("狗沿安全通路到达原车目标", dog="P03")
    m.report("角点")
    m.move("狗进入竖臂中段", dog="P04")
    m.report("竖臂中段")
    m.move("狗退回横臂完成交接", dog=(16.7, 5.4, 0))
    m.deliver(["角点", "竖臂中段"])
    m.measured["detour"] = max(0, sum(m.travel.values()) - initial - baseline)


def stair_check(m):
    m.move("车到一楼等待位，狗到楼梯入口", car="P03_UGV", dog="P03")
    previous = "P03"
    for index, wp in enumerate(("P04", "P05", "P07"), start=1):
        m.move(f"狗进入跨层阶段 {index}", dog=wp)
        label = f"跨层报到{index}"
        m.report(label)
        if not m.exchange(label):
            m.fallbacks += 1
            m.move("失联回退到上一阶段确认", dog=previous, recovery=True)
            m.require(label)
            m.move("收到回复后重返阶段点", dog=wp)
        previous = wp
    m.move("狗下楼撤回，车开到一楼集合点", car="P01", dog=(6.8, 6.25, 0))


def stair_cancel(m):
    m.move("车到走廊中段，狗上楼巡检", car="P02", dog="P06")
    m.move("车收到撤回指令并移动到楼梯等待位", car="P03_UGV")
    m.report("取消二楼后续任务", CAR)
    label = "取消二楼后续任务"
    notified = m.exchange(label)
    m.measured["cancel_ack"] = m.messages[label].acknowledged - m.messages[label].created if notified else None
    trigger = "取消确认" if notified else "预案超时"
    m.events.append("撤回触发：" + trigger)
    start = m.time
    m.move("狗按" + trigger + "下楼，车到一楼接应点", car="P01", dog="P03")
    m.move("狗到达一楼集合区", dog=(6.8, 6.25, 0))
    m.measured["withdraw_time"] = m.time - start
    m.measured["wrong_visits"] = 0


def plaza_meeting(m):
    m.move("分别去坡道入口和台阶入口", car="P02", dog="P03")
    m.move("车走西坡，狗走东侧台阶，各自到广场会合位",
           car=["P04", (26.7, 12.3, 0)], dog=["P08", (28.6, 13.2, 0)])
    gap = abs(m.arrivals[CAR] - m.arrivals[DOG])
    m.measured["arrival_gap"] = gap
    m.wait_time += gap
    m.report("入口会合确认", CAR)
    m.require("入口会合确认")
    m.move("确认后共同驶向旗台", car="P06", dog=(39.5, 14.4, 0))
    m.measured["early_departures"] = 0


def ramp_closed(m):
    m.move("车到坡道口检查，狗到台阶入口", car="P02", dog="P03")
    path = m.path(CAR, ["P04", "P05", "P01"])
    baseline = route_distance(path) + m.waypoint_distance(DOG, ["P08", "P07", "P08", (7.1, 16.2, 0)])
    temporary_obstacle(m)
    check_closure(m, path)
    start = m.time
    base = sum(m.travel.values())
    m.move("车发现坡道出口围栏后退回大厅", car="P01")
    m.report("室外巡检改派", CAR)
    m.require("室外巡检改派")
    m.measured["handover"] = m.time - start
    m.move("狗由台阶前往广场南侧", dog=["P08", "P05"])
    m.report("广场")
    m.move("狗进入中央绿化带", dog="P07")
    m.report("绿化带")
    m.move("狗经台阶返回大厅接应位", dog=["P08", (7.1, 16.2, 0)])
    m.deliver(["广场", "绿化带"])
    m.measured["detour"] = max(0, sum(m.travel.values()) - base - baseline)


def campus_joint(m):
    m.move("车走北侧道路，狗去东草坪", car="P02", dog="P06")
    m.report("东北路口", CAR)
    m.report("东草坪")
    m.measured.update(road_pct=50, dog_pct=100/3)
    m.move("车走东侧道路，狗去建筑拐角", car="P03", dog="P08")
    m.report("东南路口", CAR)
    m.report("建筑拐角")
    m.measured.update(road_pct=100, dog_pct=200/3)
    m.move("车到中心广场，狗完成南侧土路点", car="P05", dog="P07")
    m.report("南土路")
    m.measured["dog_pct"] = 100
    m.move("狗到中心广场外沿交接", dog=(31, 21.3, 0))
    m.deliver(["东北路口", "东草坪", "东南路口", "建筑拐角", "南土路"])
    m.move("回到西北集合区", car="P01", dog=(7.6, 8.5, 0))


def campus_battery(m):
    m.move("车巡检西南路口，狗先去草坪", car="P04", dog="P06")
    m.report("西南路口", CAR)
    m.report("东草坪")
    m.batteries[CAR] = 18
    m.events.append("触发仿真低电返航")
    start = m.time
    m.move("低电车辆回到中心广场交接区域", car="P05", dog=(31.5, 21.2, 0))
    m.report("东南路口改派", CAR)
    m.require("东南路口改派")
    m.measured["handover"] = m.measured["gap_time"] = m.time - start
    dock = m.scene.charging_points[0]
    m.move("车前往原场景充电点，狗接棒东南路口", car=dock, dog="P03")
    m.report("东南路口")
    m.move("狗前往充电棚外围交接", dog=(dock["x"] + 1.1, dock["y"] + .65, 0))
    m.deliver(["西南路口", "东草坪", "东南路口"])


def warehouse_inventory(m):
    m.move("狗先由横向间隙前往中巷", dog=(21, 5.4, 0))
    m.move("车到南侧外货位，狗进入中巷西端", car="P02", dog="P06")
    m.report("外侧南货位", CAR)
    m.report("中巷西货位")
    m.measured["coverage"] = 50
    m.move("车巡横向通道，狗走到中巷东端", car="P03", dog="P07")
    m.report("外侧东货位", CAR)
    m.report("中巷东货位")
    m.measured["coverage"] = 100
    m.move("前往东侧集货区的两个泊位", car="P05", dog=(32.25, 12.3, 0))
    m.deliver(list(m.messages), duplicate=True)


def warehouse_priority(m):
    m.move("狗先由横向间隙前往中巷", dog=(21, 5.4, 0))
    m.move("并行执行常规盘点", car="P02", dog="P06")
    m.report("常规货位一", CAR)
    m.move("临时加单，狗进入中巷东端", dog="P07")
    m.report("异常货位加急", timed=True)
    start = m.time
    car_speed = min(m.config.speed, m.devices[CAR].get("maxSpeed", m.config.speed))
    baseline = Route(m.path(CAR, "P05"), car_speed).times[-1]
    m.move("车移到横向通道接应加急回报", car="P03")
    m.require("异常货位加急")
    m.measured["urgent_delay"] = m.time - start
    m.move("恢复原计划并到集货区", car="P05", dog=(32.25, 12.3, 0))
    m.report("常规货位二")
    m.deliver(["常规货位一", "常规货位二"])
    m.measured["ordinary_delay"] = max(0, m.time - start - baseline)
    if m.measured["urgent_delay"] > m.config.deliveryLimit:
        raise MissionStopped("加急报告已交付，但超过截止时限")


def wall_relay(m):
    m.move("车到门洞西候选点，狗穿门洞去东侧", car="P03", dog="P05")
    m.report("东区对测点")
    m.move("狗巡东区北端", dog="P06")
    m.report("东区北端")
    m.deliver(["东区对测点", "东区北端"], {"dog": "P04"})
    m.move("双方返回西区集合", car="P02", dog=(6.5, 10, 0))


def wall_release(m):
    m.deploy(dog="P06")
    m.conflict_zone = lambda x, y: 15.15 < x < 17.25 and 12.05 < y < 16.9
    m.move("门洞两端就位", car="P03", dog=(18.3, 15, 0))
    m.move("机器车先穿过门洞", car="P05")
    m.report("门洞已空", CAR)
    m.deliver(["门洞已空"], {"car": (18.3, 13.4, 0), "dog": (18.9, 15, 0)})
    m.measured["ack"] = m.messages["门洞已空"].acknowledged - m.messages["门洞已空"].created
    m.move("狗收到放行后反向穿越", dog="P02")
    m.move("车驶到东区北端", car="P06")
    if m.conflicts:
        raise MissionStopped("检测到门洞同时占用")


def occlusion_trial(m, variant):
    if variant == 0:
        m.move("短遮挡两侧检查", car="P02", dog="P03")
    else:
        m.deploy(car="P04")
        m.move("长遮挡两侧检查", car="P05", dog="P06")
    m.report("遮挡东侧报告")
    m.report("遮挡对照记录", CAR)
    m.deliver(list(m.messages), {"car": "P07", "dog": (33, 10.15, 0)})
    m.move("完成交付并到达东端", car="P07", dog=(33, 10.15, 0))


def occlusion_cross(m):
    m.weak_zones = {
        CAR: lambda x, y: 18.8 < x < 22.2 and y < 6,
        DOG: lambda x, y: 18.8 < x < 27 and y > 11,
    }
    m.move("车在南侧等候，狗先走遮挡北侧", car="P02", dog="P05")
    m.move("狗离开北侧弱区并接应", dog=(29.6, 11.7, 0))
    m.report("狗已出弱区")
    m.deliver(["狗已出弱区"], {"dog": (29, 6.6, 0)})
    m.move("收到出口确认后车穿越南侧弱区", car="P03")
    m.report("车已出弱区", CAR)
    m.move("在东端完成交接", car="P07", dog=(33, 9.4, 0))
    m.deliver(["车已出弱区"])
    if m.overlap_time > .05:
        raise MissionStopped("出现两端同时处在约定弱区的情况")


def range_pickup(m):
    m.deploy(car="TX", dog="D10")
    for offset, waypoint in ((50,"D20"),(80,"D50"),(130,"D100")):
        m.move(f"狗巡{waypoint}，车行进至接收区", car=(offset - 10, 32, 0), dog=waypoint)
        m.report(waypoint, timed=True)
        m.deliver([waypoint], {"car": (offset - 7, 66, 0)})
    m.move("完成三点报告后返回基站区", car="TX", dog="D10")


def range_deadline(m, variant):
    m.deploy(car="A1", dog="B1")
    m.move("沿 A、B 道到各自巡检路段", car=(54, 25, 0), dog=(54, 125, 0))
    m.report("试验道紧急记录", timed=True)
    m.measured["detour"] = 0.0
    if variant == 1 and not m.usable():
        base = m.waypoint_distance(CAR, "A2") + m.waypoint_distance(DOG, "B2")
        start = sum(m.travel.values())
        m.move("车狗同时移向内侧交接点", car=(71, 66, 0), dog=(71, 84, 0), recovery=True)
        m.measured["detour"] = max(0, sum(m.travel.values()) - start - base +
            m.waypoint_distance(CAR, "A2") + m.waypoint_distance(DOG, "B2"))
        m.exchange("试验道紧急记录")
    else:
        m.exchange("试验道紧急记录")
    m.move("恢复各自线路并完成终点打卡", car="A2", dog="B2")
    item = m.messages["试验道紧急记录"]
    if item.acknowledged is None:
        m.exchange(item.label)
    if item.acknowledged is None:
        raise MissionStopped("双方均已到终点，紧急记录未能确认")
    margin = m.config.deliveryLimit - (item.acknowledged - item.created)
    m.measured["deadline_margin"] = margin
    if margin < 0:
        raise MissionStopped("双方均已到终点，紧急记录迟到")


def lab_passes(m):
    m.deploy(car="TX", dog="RX")
    m.report("通关任务单", CAR)
    m.require("通关任务单")
    m.move("第一站打卡", car="M1", dog="M2")
    m.report("远端站回执")
    m.require("远端站回执")
    m.move("确认后到第二站", car=(5.5, 4.15, 0), dog=(7.0, 5.0, 0))
    m.report("中间站回执")
    m.require("中间站回执")
    m.move("各自到达结束位", car=(4.0, 4.5, 0), dog="RX")
    m.report("通关完成")
    m.require("通关完成")


def lab_offline(m):
    m.deploy(car="TX", dog="RX")
    m.report("屏蔽区预授权任务单", CAR)
    m.require("屏蔽区预授权任务单")
    m.move("车去远端等待，狗进入屏蔽区", car="M2", dog="S1")
    # The shielded bay includes modeled attenuation beyond the surveyed wall footprints.
    m.radio_shadow = 42
    m.hold("屏蔽区链路逐步中断", .45, note="借助已有链路预算施加屏蔽区的等效附加损耗。")
    m.report("屏蔽区一号点", offline=True)
    m.move("只执行已授权的第二个打卡点", dog="S2")
    m.report("屏蔽区二号点", offline=True)
    m.move("狗退出到接收台交接位", dog="RX")
    m.radio_shadow = 0
    m.deliver(["屏蔽区一号点", "屏蔽区二号点"], duplicate=True)
    if m.offline_count < 2:
        raise MissionStopped("屏蔽期间仍可通信，本轮未形成完整离线条件")


RECIPES = {
    "N01": corridor_narrow, "N02": corridor_release, "N03": corner_report, "N04": corner_reassign,
    "N05": stair_check, "N06": stair_cancel, "N07": plaza_meeting, "N08": ramp_closed,
    "N09": campus_joint, "N10": campus_battery, "N11": warehouse_inventory, "N12": warehouse_priority,
    "N13": wall_relay, "N14": wall_release, "N15": occlusion_trial, "N16": occlusion_cross,
    "N17": range_pickup, "N18": range_deadline, "N19": lab_passes, "N20": lab_offline,
}
TRIALS = {"N15": ("短遮挡", "长遮挡"), "N18": ("固定线路", "主动靠拢")}


def mission_trials(task, scene, config, car, dog, samples, link, emit, metric_keys):
    plan = route_cache(scene)
    variants = TRIALS.get(task, ("协同任务",))
    for index, name in enumerate(variants):
        def named_samples(title, note, duration, offsets=None):
            display = f"{name} · {title}" if len(variants) > 1 else title
            return samples(display, note, duration, offsets)

        mission = Mission(scene, config, car, dog, named_samples, link, emit, metric_keys, plan)
        try:
            if len(variants) > 1:
                RECIPES[task](mission, index)
            else:
                RECIPES[task](mission)
            status, reason = "COMPLETED", "任务完成"
        except (MissionStopped, TerrainUnreachableError) as exc:
            status, reason = "FAILED", str(exc)
        yield {"condition": name, **mission.finish(status, reason)}
