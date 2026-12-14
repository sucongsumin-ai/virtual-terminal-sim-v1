"""Independent point-to-point predictions. Layout edits never mutate navigation grids."""
from math import dist, log10, sqrt
from types import SimpleNamespace

from pydantic import BaseModel, ConfigDict, Field

from backend.engine.antenna_alignment import blockers_detail
from backend.engine.link_model import compute_link, effective_link_config as load_link_config


class SurveyRequest(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)
    tx: str
    rx: str
    tx_height: float = Field(1.2, ge=0.2, le=3.5)
    rx_height: float = Field(1.2, ge=0.2, le=3.5)
    angle: float = Field(0, ge=-180, le=180)
    loss: float = Field(15, ge=0, le=80)
    panel: bool = False
    height: float = Field(1.5, ge=0.1, le=6)
    width: float = Field(1.2, ge=0.2, le=20)
    position: float = Field(50, ge=10, le=90)
    rows: int = Field(3, ge=0, le=3)
    spacing: float = Field(4, ge=2, le=4.5)
    diffraction: bool = True


def survey_layout(scene, req, start, end):
    kind = scene.raw["survey"]["kind"]
    layout = []
    for st in scene.structures:
        if not st.get("blocks", True):
            continue
        item = st.copy()
        if kind == "wall" and st["label"].startswith("高墙隔断"):
            item.update(type="partition", height_z=req.height, label="试验隔墙")
        if kind == "rack" and st.get("label", "").startswith("货架排"):
            row = round((st["y"] - 6) / 4)
            if row >= req.rows:
                continue
            item.update(y=6 + row * req.spacing, height_z=req.height,
                        type="rack", label=f"第 {row + 1} 排货架")
        if kind == "box" and st.get("label", "").startswith(("短遮挡箱", "长遮挡墙")):
            if st["label"].startswith("短遮挡箱"):
                if req.rx not in ("P05", "P06"):
                    item.update(x=17 + 4.5 * req.position / 100 - 0.3, w=0.6,
                                h=req.width, y=4 - req.width / 2, height_z=req.height,
                                type="partition", label="短遮挡箱")
            elif req.rx in ("P05", "P06"):
                item.update(x=20 - req.width / 2, w=req.width, y=7.5 + 5 * req.position / 100 - .25,
                            height_z=req.height, type="partition", label="长遮挡墙")
        layout.append(item)
    if kind == "panel" and req.panel:
        x, y = [a + (b - a) * req.position / 100 for a, b in zip(start, end)]
        w, h = (.1, req.width) if abs(start[0]-end[0]) >= abs(start[1]-end[1]) else (req.width, .1)
        layout.append(dict(x=x-w/2, y=y-h/2, w=w, h=h, z=0, height_z=req.height,
                           type="partition", label="可换遮挡板"))
    return layout


def predict(engine, scene_id, req):
    scene = engine.current_scene
    if scene_id != scene.scene_id:
        raise ValueError("场景已切换，请刷新后重试")
    spec = scene.raw["survey"]
    points = {p["point_id"]: p for p in scene.waypoints + spec.get("samples", [])}
    for tid, t in engine.terminals.items():
        points[tid] = dict(x=t.pose.x, y=t.pose.y, z=t.pose.z, floor_idx=t.floor_idx)
    if req.tx not in points or req.rx not in points or req.tx == req.rx:
        raise ValueError("请选择两个不同的有效端点")
    a, b = points[req.tx], points[req.rx]
    start = (a["x"], a["y"], a.get("z", 0) + req.tx_height)
    end = (b["x"], b["y"], b.get("z", 0) + req.rx_height)
    distance = dist(start, end)
    if distance < .1:
        raise ValueError("收发端过近，请更换测点")
    layout = survey_layout(scene, req, start[:2], end[:2])
    geometry = SimpleNamespace(scene_id=scene_id, structures=layout)
    hits = blockers_detail(start, end, geometry, engine.dynamic_obstacles)
    kind = spec["kind"]
    extra = 0
    if kind == "floor" and min(a.get("z", 0), b.get("z", 0)) < 3.6 <= max(a.get("z", 0), b.get("z", 0)):
        extra = req.loss
    if kind == "corner" and req.diffraction and any("内侧建筑" in h["label"] for h in hits):
        # Single knife-edge approximation in plan view, using the inner wall corner.
        corner = (22.7, 6.5)
        d1, d2 = dist(start[:2], corner), dist(end[:2], corner)
        wavelength = .299792458 / load_link_config()["frequency_ghz"]
        v = sqrt(4 * max(0, d1 + d2 - dist(start[:2], end[:2])) / wavelength)
        extra = 6.9 + 20 * log10(sqrt((v - .1)**2 + 1) + v - .1)
        hits = [h for h in hits if "内侧建筑" not in h["label"]]
    wall_loss = load_link_config()["nlos_first_wall_db"] if kind == "floor" else req.loss
    loss = extra + len(hits) * wall_loss
    config = dict(load_link_config(), nlos_first_wall_db=loss, nlos_per_extra_wall_db=0,
                  nlos_max_extra_db=loss)
    result = compute_link(distance, req.angle, 0, "NLoS" if hits or extra else "LoS", config)
    return dict(start=start, end=end, distance=round(distance, 2), link=result,
                objects=layout, blockers=[h["label"] for h in hits], extra_db=round(extra, 2),
                sim_time_s=round(engine.sim_time_s, 2))
