"""Communication experiments. Independent trials share the simulator's scene and link budget."""

import cmath
import json
import math
from pathlib import Path
from types import SimpleNamespace

from backend.engine.antenna_alignment import blockers_detail
from backend.engine.device_profiles import profiles, radio_config
from backend.engine.link_model import compute_link, load_link_config, snr_grade
from backend.engine.mission_lab import mission_trials

SCHEMA = json.loads(
    Path(__file__).with_name("lab_schema.json").read_text(encoding="utf8")
)
MISSIONS = json.loads(Path(__file__).with_name("mission_catalog.json").read_text(encoding="utf8"))
SCHEMA["fields"].update(MISSIONS["fields"])
SCHEMA["tasks"].update({
    code: {"scene": spec["scene"], "config": spec["config"],
           "metrics": [metric[0] for metric in spec["metrics"]]}
    for code, spec in MISSIONS["tasks"].items()
})
C = 0.299792458


def points(value):
    return [float(x) for x in value.replace("，", ",").split(",")]


def validate(task, settings):
    spec = SCHEMA["tasks"][task]
    config = {**spec["config"], **settings}
    for key, v in config.items():
        if key not in spec["config"]:
            raise ValueError("不支持的参数 " + key)
        label, default, lo, *args = SCHEMA["fields"][key]
        if isinstance(lo, list):
            valid = v in lo
        elif isinstance(default, str):
            if not isinstance(v, str) or len(v) > 240:
                raise ValueError(label)
            values = points(v)
            valid = (
                2 <= len(values) <= 12
                and len(values) == len(set(values))
                and all(lo <= x <= args[0] for x in values)
            )
        else:
            step = args[1] if len(args) > 1 else 1
            valid = (
                type(v) in (int, float)
                and lo <= v <= args[0]
                and abs(round(v / step) - v / step) < 1e-6
            )
            if valid and step == 1:
                config[key] = int(v)
        if not valid:
            raise ValueError(label + " 无效")
    if config.get("base", 1) > config.get("states", 1) or config.get(
        "lift", 10
    ) < config.get("height", 0):
        raise ValueError("请检查固定状态编号或升杆目标")
    scene = (
        "open_range"
        if "室外试验场" in (config.get("site"), config.get("heightSite"))
        else spec["scene"]
    )
    return SimpleNamespace(**config), scene


def along(path, offset):
    for a, b in zip(path, path[1:]):
        d = math.dist(a, b)
        if d and offset <= d:
            return tuple(x + (y - x) * offset / d for x, y in zip(a, b))
        offset -= d
    return path[-1]


def length(path):
    return sum(math.dist(a, b) for a, b in zip(path, path[1:]))


def tip(p):
    return p[0], p[1], p[2] + p[3]


def channel(k, t):
    return [
        1 + 0.9 * cmath.exp(1j * (k * 0.62 * i + 0.18 * math.sin(t + i)))
        for i in range(1, 9)
    ]


def tracker(params):
    rate = params.get("yawRate", 60)
    lag = params.get("lag", 60) / 1000
    angle = 0.0

    def step(fn, t, dt):
        nonlocal angle
        target = fn(max(0, t - lag))
        angle += max(-rate * dt, min(rate * dt, target - angle))
        return fn(t) - angle

    return step


def simulate(task, settings, scenes, snapshot=None, *, check_deadline=None):
    c, sid = validate(task, settings)
    scene = scenes.get(sid)
    snapshot = snapshot or profiles()
    devices = snapshot["effective"]
    car1, car2, dog1 = [devices[k] for k in ("ugv_01", "ugv_02", "dog_01")]
    ant = devices["ant_rx"]
    env = devices["env"]
    notes = [snapshot["warning"]] if snapshot.get("warning") else []
    base = dict(
        load_link_config(),
        frequency_ghz=getattr(c, "freq", 2.4),
        bandwidth_mhz=getattr(c, "bw", 20),
        tx_power_dbm=getattr(c, "power", 0),
        tx_gain_dbi=getattr(c, "gain", 2),
        rx_gain_dbi=getattr(c, "gain", 2),
    )
    configs = {
        (x, y): radio_config(base, devices, x, y)
        for x, y in (("tx", "rx"), ("tx", "relay"), ("relay", "rx"))
    }
    cfg = configs["tx", "rx"]
    for key, field in (
        ("freq", "frequency_ghz"),
        ("bw", "bandwidth_mhz"),
        ("power", "tx_power_dbm"),
    ):
        if hasattr(c, key) and getattr(c, key) != cfg[field]:
            name = {"power": "功率", "freq": "频率", "bw": "带宽"}[key]
            notes.append(f"{name}使用设备值 {cfg[field]:g}")
    tx, rx = devices["tx"], devices["rx"]
    if "freq" in tx and "freq" in rx and abs(tx["freq"] - rx["freq"]) > 1e-6:
        notes.append("两端调谐频率不同，仿真按发射频率计算，不代表真实连通")
    freq = cfg["frequency_ghz"]
    states = list(range(1, getattr(c, "states", 1) + 1))
    gains = ant.get("gains")
    if gains and hasattr(c, "states") and task != "S01-04":
        states = list(range(1, len(gains) + 1))
        if getattr(c, "base", 1) > len(gains):
            raise ValueError("固定状态超过接收天线的标定状态数")
        notes.append(f"使用接收天线 {len(gains)} 个标定状态")
    if task == "S04-02" and c.rate <= 2 * dog1.get("gait", 1.1):
        notes.append("采样频率过低，可能漏掉步态变化，请提高采样次数。")
    h = getattr(c, "height", 1.2)
    speed = getattr(c, "speed", 1.5)
    if hasattr(c, "speed"):
        movers = (
            [car1, car2]
            if task == "S03-01"
            else [dog1]
            if task.startswith("S04")
            else [car1]
        )
        speed = min(speed, *(m.get("maxSpeed", speed) for m in movers))
        if speed != c.speed:
            notes.append(f"设备限速 {speed:g} m/s")
    frames, stages = [], []
    mission_results = []
    elapsed = 0.0
    link_samples = {}

    def fixed(x, y, z=0, height=h):
        return [x, y, z, height, "架"]

    def car(x, y, z=0, height=None, device=car1):
        return [x, y, z, device.get("height", h) if height is None else height, "车"]

    def dog(x, y, z=0, height=None):
        return [x, y, z, dog1.get("height", h) if height is None else height, "狗"]

    def state_gain(k, x):
        if gains and k <= len(gains):
            return gains[k - 1] + (1.5 * math.sin(k + x) if x else 0)
        return 3.5 * math.sin(1.7 * k + x) - 2 * math.cos(0.8 * k - x)

    def link(
        a, b, angle=0, extra=0, gain=0, jam=None, pair=("tx", "rx"), receive=False, obstacles=()
    ):
        d = math.dist(tip(a), tip(b))
        blockers = blockers_detail(tip(a), tip(b), scene, obstacles)
        walls = len(blockers)
        budget = compute_link(
            d,
            0 if receive else angle,
            angle if receive else 0,
            "NLoS" if walls else "LoS",
            configs[pair],
            wall_count=walls,
        )
        loss = budget["nlos_loss_db"] + extra
        power = budget["rx_power_dbm"] + gain - extra
        noise = budget["noise_dbm"]
        if jam is not None:
            noise = 10 * math.log10(10 ** (noise / 10) + 10 ** (jam / 10))
        snr = power - noise
        per = 100 / (1 + math.exp((snr - 9) / 2.4))
        rate = min(
            configs[pair]["rate_cap_mbps"],
            configs[pair]["bandwidth_mhz"] * math.log2(1 + 10 ** (snr / 10)),
        ) * (1 - per / 100)
        r = min(1, 0.08 + loss / 40)
        grade = snr_grade(snr, budget["grade_snr_good_db"], budget["grade_snr_fair_db"])
        link_samples[pair] = dict(
            snr_db=round(snr, 2), distance_3d_m=round(d, 3),
            los_status="NLoS" if walls or extra > 0 else "LoS",
            link_grade=grade, is_aligned=abs(angle) <= 5, blockers=blockers[:2],
        )
        return SimpleNamespace(
            power=power,
            snr=snr,
            per=per,
            rate=rate,
            loss=loss,
            d=d,
            rms=(6 + loss * 1.4 + d * 0.1) * math.sqrt(r) / (1 + r),
            path=budget["path_loss_fs_db"] + loss,
            pointing=budget["align_loss_total_db"],
        )

    def samples(name, note, duration, offsets=None):
        nonlocal elapsed
        index = len(stages)
        stages.append(dict(name=name, note=note, run=run, start=len(frames)))
        n = max(1, math.ceil(duration * c.rate))
        times = (
            offsets if offsets is not None else (duration * i / n for i in range(n + 1))
        )
        prev = 0.0
        start = elapsed
        for i, t in enumerate(times):
            elapsed = start + t
            wobble = 0.36 * math.sin(7 * t + run) + 0.21 * math.sin(3 * t + 2 * run)
            yield SimpleNamespace(
                i=i, t=t, u=t / duration, dt=t - prev, w=wobble, index=index
            )
            prev = t

    def emit(p, a, b, values, **kw):
        if check_deadline is not None:
            check_deadline()
        if len(frames) >= 25000:
            raise ValueError("样本量过大，请降低采样率或重复轮数")
        route = ((("tx", "relay"), "a", "r"), (("relay", "rx"), "r", "b")) if kw.get("r") else (
            (("tx", "rx"), "a", "b"),)
        visual_links = [dict(link_samples[pair], tx=tx_key, rx=rx_key) for pair, tx_key, rx_key in route]
        link_samples.clear()
        frames.append(
            dict(
                stage=p.index,
                time=round(elapsed, 6),
                a=a,
                b=b,
                values=[None if x is None else round(x, 6) for x in values],
                links=visual_links,
                **kw,
            )
        )

    for run in range(1, c.repeats + 1):
        if task in MISSIONS["tasks"]:
            keys = MISSIONS["tasks"][task]["metric_keys"]
            for result in mission_trials(task, scene, c, car1, dog1, samples, link, emit, keys):
                mission_results.append(dict(run=run, **result))
            if run == 1:
                notes.append("消息确认、临时故障及低电触发均由软件仿真产生。")
            continue
        a, b = (
            (fixed(30, 75), fixed(60, 75))
            if sid == "open_range"
            else (fixed(3, 5), fixed(12, 5))
        )
        if task in ("S01-01", "S01-02", "S01-05"):

            def jam(k):
                return c.interference + 9 * math.sin(2 * k)

            choices = [(f"状态 {k}", k) for k in states]
            if task != "S01-01":
                choices = [
                    ("固定", c.base),
                    ("按功率选态", max(states, key=lambda k: state_gain(k, 0))),
                ]
            if task == "S01-05":
                a, b = fixed(12.3, 8.5), fixed(14, 8.5)
                choices.append(
                    (
                        "按信干噪比选态",
                        max(
                            states,
                            key=lambda k: (
                                link(a, b, gain=state_gain(k, 0), jam=jam(k)).snr
                            ),
                        ),
                    )
                )
            for name, k in choices:
                for p in samples(name, "固定距离，比较接收状态与链路质量。", 6):
                    g = state_gain(k, 0)
                    l = link(
                        a, b, gain=g + p.w, jam=jam(k) if task == "S01-05" else None
                    )
                    values = (
                        [l.power, l.snr, l.per]
                        if task == "S01-01"
                        else [g - state_gain(c.base, 0), l.rate, l.per]
                        if task == "S01-02"
                        else [l.snr, l.per, l.rate]
                    )
                    emit(p, a, b, values, state=k)
        elif task == "S01-03":
            ok = total = 0
            timings = json.loads(ant.get("timings", "[]"))
            if timings and run == 1:
                notes.append("循环使用标定耗时样本，非现场切换")
            for k in (2, 1):
                for p in samples(
                    f"切至状态 {k}", "按切换和稳定时间估计成功率，非硬件计时。", 4
                ):
                    sw = ant.get("switchMs", c.switchMs) * (1 + 0.25 * p.w)
                    stable = ant.get("settle", c.settle) * (
                        1 + 0.2 * math.cos(p.t * 4 + k)
                    )
                    if timings:
                        sw, stable = timings[total % len(timings)]
                    ok += sw + stable <= c.deadline
                    total += 1
                    link(a, b, gain=state_gain(k, 0) + p.w)
                    emit(p, a, b, [sw, stable, 100 * ok / total], state=k)
        elif task == "S01-04":
            table = json.loads(ant.get("responses", "[]"))
            if table:
                states = list(range(1, len(table) + 1))
                if run == 1:
                    notes.append("采用接收端复信道标定表，按状态两两比较")
            for j in states:
                for k in states[j:]:
                    for p in samples(
                        f"状态 {j} ↔ {k}",
                        "比较标定复信道响应。"
                        if table
                        else "比较八个模拟频点的复信道响应。",
                        2,
                    ):
                        x, y = (
                            ([complex(*z) for z in table[q - 1]] for q in (j, k))
                            if table
                            else (channel(j, p.t), channel(k, p.t))
                        )
                        norm = lambda s: math.sqrt(sum(abs(z) ** 2 for z in s))
                        corr = abs(sum(r * s.conjugate() for r, s in zip(x, y))) / (
                            norm(x) * norm(y)
                        )
                        link(a, b, gain=state_gain(k, 0) + p.w)
                        emit(
                            p,
                            a,
                            b,
                            [norm(y) / math.sqrt(len(y)), corr],
                            state=k,
                            response=[[[z.real, z.imag] for z in q] for q in (x, y)],
                        )
        elif task == "S02-01":
            x, y = (30, 75) if sid == "open_range" else (17, 4)
            for height in points(c.heights):
                a, b = fixed(x, y), fixed(x + 4.5, y, 0, height)
                for p in samples(f"{height:g} m", "观察直达路径与矮墙的相对高度。", 5):
                    l = link(a, b, gain=p.w)
                    emit(p, a, b, [l.power, l.snr, l.rms], loss=l.loss)
        elif task == "S02-02":
            for d in points(c.distances):
                b = {"机器车": car, "机器狗": dog, "支架": fixed}[c.carrier](30 + d, 75)
                for p in samples(f"{d:g} m", "比较不同距离下的损耗。", 5):
                    l = link(a, b, gain=p.w)
                    emit(p, a, b, [l.path, l.power, l.snr])
        elif task == "S02-03":
            for angle in (0, -c.angle / 2, -c.angle, c.angle / 2, c.angle):
                for p in samples(f"{angle:g}°", "转动发射端，比较偏离后的损耗。", 4):
                    l = link(a, b, angle, gain=p.w)
                    emit(p, a, b, [angle, l.power, l.pointing], angle=angle)
        elif task == "S02-04":
            for j, loss in enumerate(
                [
                    0,
                    env.get("glass", c.glass),
                    env.get("concrete", c.concrete),
                    env.get("rack", c.rack),
                ]
            ):
                for p in samples(
                    ["无遮挡", "玻璃", "墙体", "货架"][j], "比较等效遮挡损耗。", 5
                ):
                    l = link(a, b, extra=loss, gain=p.w)
                    emit(p, a, b, [loss, l.snr, l.rms], loss=loss, panel=j)
        elif task == "S03-01":
            omega = 2 * math.pi * speed / 50
            drift = car2.get("drift", car1.get("drift", c.drift))
            yaw = lambda t: c.angle * math.sin(omega * t)
            start = next(point for point in scene.waypoints if point["point_id"] == "A1")
            finish = next(point for point in scene.waypoints if point["point_id"] == "A2")
            travel = finish["x"] - start["x"]
            for mode in ("固定", "自动"):
                if c.tracking not in ("对比", mode):
                    continue
                control = tracker(car1)
                for p in samples(
                    mode + "对准",
                    "平行行驶，云台按速度上限跟随延迟的偏航角。",
                    travel / speed,
                ):
                    delta = drift * math.sin(p.t * omega)
                    a = car(start["x"] + travel * p.u, start["y"])
                    b = car(a[0], a[1] + c.gap + delta, device=car2)
                    angle = yaw(p.t) if mode == "固定" else control(yaw, p.t, p.dt)
                    l = link(a, b, angle, gain=p.w)
                    radial = (
                        -drift * omega * math.cos(p.t * omega) * (b[1] - a[1]) / l.d
                    )
                    emit(
                        p,
                        a,
                        b,
                        [abs(delta), abs(angle), l.snr, l.d / C, radial * freq / C],
                        yaw=yaw(p.t),
                        angle=angle,
                    )
        elif task == "S03-02":
            for v in (0, speed / 2, -speed / 2, speed, -speed):
                name = (
                    "静止基准"
                    if not v
                    else ("靠近" if v > 0 else "远离") + f" {abs(v):g} m/s"
                )
                for p in samples(
                    name,
                    "靠近为正，扩展为频移幅度的 12% 假设值。",
                    30 / abs(v) if v else 4,
                ):
                    fd = v * freq / C
                    b = car((80 if v >= 0 else 50) - v * p.t, 75)
                    link(a, b, gain=p.w)
                    emit(
                        p,
                        a,
                        b,
                        [v, fd, abs(fd) * 0.12],
                    )
        elif task == "S03-03":
            for mode in ("固定状态", "全扫描", "部分扫描"):
                last, n, ready = c.base, 0, 0
                for p in samples(
                    mode, "比较扫描范围、切换次数和选态收益。", 48 / speed
                ):
                    a, b = fixed(6, 9), car(6 + 48 * p.u, 6)
                    x = p.u * 13
                    choices = states if mode == "全扫描" else states[::2]
                    scanned = None
                    if mode != "固定状态" and p.t >= ready:
                        scanned = choices
                        k = max(choices, key=lambda k: state_gain(k, x))
                        n += k != last
                        last = k
                        ready = (
                            p.t
                            + len(choices)
                            * (ant.get("switchMs", 30) + ant.get("settle", 15))
                            / 1000
                        )
                    g = state_gain(last, x)
                    l = link(a, b, gain=g + p.w)
                    emit(
                        p,
                        a,
                        b,
                        [l.snr, g - state_gain(c.base, x), n, l.per],
                        state=last,
                        **({"scan_states": scanned} if scanned else {}),
                    )
        elif task in ("S03-04", "S04-04"):
            stairs = task == "S04-04"
            pts = (
                [
                    (22, 5.8, 0),
                    (32, 9, 1.8),
                    (22, 12.2, 3.6),
                    (15, 12, 3.6),
                    (5.5, 6.5, 3.6),
                ]
                if stairs
                else [(18, 4.75, 0), (24.75, 4.75, 0), (24.75, 7.5, 0), (24.75, 18, 0)]
            )
            names = (
                ["上半层平台", "到达二楼", "进入连廊", "连廊远端"]
                if stairs
                else ["直道", "转角", "转角后"]
            )
            a = car(20.6, 5.8) if stairs else fixed(16, 4.75)
            low = 0
            for start, end, name in zip(pts, pts[1:], names):
                d = math.dist(start, end)
                for p in samples(name, "观察遮挡和高度变化。", d / speed):
                    b = (dog if stairs else car)(*along([start, end], d * p.u))
                    floor = (
                        env.get("floor", 18)
                        if stairs and b[2] >= 3.6 and b[0] < 22
                        else 0
                    )
                    l = link(a, b, extra=floor, gain=p.w)
                    if not stairs and l.snr < c.threshold:
                        low += p.dt
                    emit(
                        p,
                        a,
                        b,
                        [l.power, l.path, l.snr, l.per]
                        if stairs
                        else [l.path, l.snr, l.rms, low],
                        loss=l.loss,
                    )
        elif task == "S04-01":
            for j, name in enumerate(("站立", "匍匐", "前倾")):
                for p in samples(name, "固定位置，比较机身高度和俯仰角的影响。", 6):
                    angle = dog1.get("tilt", c.tilt) if j == 2 else 0
                    a, b = fixed(28, 13), dog(40.5, 13)
                    if j == 1:
                        b[3] = max(0.1, b[3] - dog1.get("drop", 0.3))
                    l = link(
                        a,
                        b,
                        angle,
                        dog1.get("bodyLoss", 4) if j == 1 else 0,
                        p.w,
                        receive=True,
                    )
                    emit(
                        p,
                        a,
                        b,
                        [angle, l.power, l.snr, l.per],
                        tilt=angle,
                        crouch=j == 1,
                    )
        elif task == "S04-02":
            tilt = lambda t: (
                dog1.get("tilt", c.tilt)
                * math.sin(2 * math.pi * dog1.get("gait", 1.1) * t)
            )
            for j, name in enumerate(("无补偿", "云台补偿", "云台与选态")):
                mean = m2 = 0
                control = tracker(dog1)
                for p in samples(
                    name, "比较俯仰补偿后的对准误差与累计信噪比波动。", 26 / speed
                ):
                    a, b = fixed(5.5, 7.5), dog(7.5 + 26 * p.u, 7.5)
                    err = control(tilt, p.t, p.dt) if j else tilt(p.t)
                    x = tilt(p.t) / 10
                    k = max(states, key=lambda k: state_gain(k, x)) if j == 2 else 1
                    l = link(a, b, err, gain=state_gain(k, x) + p.w, receive=True)
                    delta = l.snr - mean
                    mean += delta / (p.i + 1)
                    m2 += delta * (l.snr - mean)
                    emit(
                        p,
                        a,
                        b,
                        [abs(err), math.sqrt(max(0, m2) / (p.i + 1)), l.per],
                        state=k,
                        tilt=tilt(p.t),
                        rx_pitch_error=err,
                    )
        elif task == "S04-03":
            a, b = fixed(7.5, 8.5), dog(19.5, 8.5)
            for relay in (False, True):
                r = car(16, c.relay) if relay else None
                for p in samples(
                    "车辆中继" if relay else "直接传输", "比较直连和半双工两跳转发。", 8
                ):
                    links = (
                        [
                            link(a, r, gain=p.w, pair=("tx", "relay")),
                            link(r, b, gain=p.w, pair=("relay", "rx")),
                        ]
                        if relay
                        else [link(a, b, gain=p.w)]
                    )
                    delay = sum(1 + l.d / 299792.458 for l in links) + (
                        devices["relay"].get("delay", c.delay) if relay else 0
                    )
                    delivery = 100 * math.prod(1 - l.per / 100 for l in links)
                    emit(
                        p,
                        a,
                        b,
                        [delay, delivery, min(l.rate for l in links) / len(links)],
                        r=r,
                        loss=max(l.loss for l in links),
                    )
        elif task == "S05-01":
            a = fixed(7.5, 8.5)
            k = max(states, key=lambda k: state_gain(k, 0))
            initial = link(
                a, car(19.5, 8.5), c.angle, gain=state_gain(1, 0), receive=True
            ).snr
            start_h = car1.get("height", h)
            lift = max(start_h, min(c.lift, car1.get("maxHeight", 3)))
            turn = c.angle / car1.get("yawRate", 60)
            raise_time = (lift - start_h) / car1.get("liftRate", 0.2)
            secs = stable = 0
            done = False
            for j, name in enumerate(
                ("遮挡基准", "切换状态", "云台对准", "停车升杆", "移到通道")
            ):
                duration = [
                    1,
                    max(0.1, (ant.get("switchMs", 30) + ant.get("settle", 15)) / 1000),
                    turn + c.hold,
                    raise_time + c.hold,
                    8 / speed + c.hold,
                ][j]
                for p in samples(
                    name,
                    f"信噪比达到 {c.threshold} dB 并保持 {c.hold} 秒后停止尝试。",
                    duration,
                ):
                    move = min(8, p.t * speed) if j == 4 else 0
                    z = (
                        start_h
                        if j < 3
                        else min(lift, start_h + p.t * car1.get("liftRate", 0.2))
                        if j == 3
                        else lift
                    )
                    b = car(19.5, 8.5 + move, 0, z)
                    angle = (
                        c.angle
                        if j < 2
                        else max(0, c.angle - p.t * car1.get("yawRate", 60))
                        if j == 2
                        else 0
                    )
                    state = k if j else 1
                    l = link(a, b, angle, gain=state_gain(state, 0), receive=True)
                    secs += p.dt
                    stable = stable + p.dt if l.snr >= c.threshold else 0
                    ok = stable + 1e-8 >= c.hold and secs <= c.timeout + 1e-8
                    emit(
                        p,
                        a,
                        b,
                        [secs if ok else None, 100 if ok else 0, l.snr - initial, move],
                        angle=angle,
                        state=state,
                        quality=l.snr,
                        loss=l.loss,
                    )
                    if ok or secs >= c.timeout - 1e-8:
                        done = True
                        break
                if done:
                    break
        elif task == "S05-02":
            a = fixed(3, 3)
            good = total = checks = err = 0
            train = []
            prev = None
            for j, y in enumerate([4, 8.5, 12.5, 17]):
                xs = list(range(4, 33, c.spacing))
                if j % 2:
                    xs.reverse()
                path = [(x, y, 0) for x in xs]
                if prev:
                    lane = 32 if j % 2 else 4
                    path = [prev, (lane, prev[1], 0), (lane, y, 0)] + path
                prev = path[-1]
                d = length(path)
                n = math.ceil(d * c.rate / speed)
                marks = {d - abs(x - xs[-1]) for x in xs}
                offsets = sorted({round(i * d / n, 7) for i in range(n + 1)} | marks)
                for p in samples(
                    f"第 {j + 1} 排",
                    "每第五个测点留出验证，按最近三个点预测。",
                    d / speed,
                    [s / speed for s in offsets],
                ):
                    b = car(*along(path, offsets[p.i]))
                    l = link(a, b, gain=p.w)
                    mark = offsets[p.i] in marks
                    if mark:
                        total += 1
                        good += l.snr >= c.threshold
                        if total % 5:
                            train.append((b[:3], l.snr))
                        else:
                            nearest = sorted(
                                train, key=lambda s: math.dist(s[0], b[:3])
                            )[:3]
                            err += abs(l.snr - sum(x[1] for x in nearest) / 3)
                            checks += 1
                    emit(
                        p,
                        a,
                        b,
                        [
                            l.power,
                            l.snr,
                            100 * good / total,
                            err / checks if checks else None,
                        ],
                        mark=mark,
                        loss=l.loss,
                    )
        elif task == "S05-03":
            a = fixed(30, 4)
            start, end = (6, 6, 0), (54, 20, 0)
            routes = [[start, (6, 20, 0), end]] + [
                [start, (6, y, 0), (54, y, 0), end] for y in (5, 34)
            ]

            def score(path):
                d = length(path)
                weak = sum(
                    link(a, car(*along(path, i))).snr < c.threshold
                    for i in range(math.ceil(d))
                )
                return d + c.penalty * weak

            for name, path in (
                ("最短路线", routes[0]),
                ("信号优先", min(routes, key=score)),
            ):
                low = 0
                d = length(path)
                for p in samples(
                    name, "在三条通路中按里程和弱信号代价选路。", d / speed
                ):
                    b = car(*along(path, d * p.u))
                    l = link(a, b, gain=p.w)
                    if l.snr < c.threshold:
                        low += p.dt
                    emit(p, a, b, [d * p.u, p.t, low, l.per], loss=l.loss)
    return dict(
        id=task,
        config=vars(c),
        scene=sid,
        stages=stages,
        frames=frames,
        **({"mission_runs": mission_results} if mission_results else {}),
        notes=notes,
        antenna_timing=dict(switch_ms=ant.get("switchMs", getattr(c, "switchMs", 30)),
                            settle_ms=ant.get("settle", getattr(c, "settle", 15))),
        profile={
            k: snapshot[k] for k in ("effective", "manual", "devices", "revision")
        },
        link={
            k: cfg[k]
            for k in (
                "frequency_ghz",
                "bandwidth_mhz",
                "tx_power_dbm",
                "tx_gain_dbi",
                "rx_gain_dbi",
                "noise_figure_db",
            )
        },
    )
