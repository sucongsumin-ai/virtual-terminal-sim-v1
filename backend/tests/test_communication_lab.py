import json
import math
import time
from pathlib import Path

import pytest
from fastapi import HTTPException
from types import SimpleNamespace

from backend.engine import device_profiles as dp
from backend.engine.communication_lab import simulate, SCHEMA, MISSIONS
from backend.engine.scene_loader import SceneLibrary
from backend.engine.link_model import compute_link, load_link_config
from backend.lab_api import lab_router, publish_sample, Change
from collector.lab_bridge import read_b210


@pytest.fixture(scope="module")
def scenes():
    return SceneLibrary()


@pytest.fixture(autouse=True)
def isolated(tmp_path, monkeypatch):
    monkeypatch.setattr(dp, "ROOT", tmp_path)
    monkeypatch.setattr(dp, "_next", 0)
    monkeypatch.setattr(dp, "_status", {})


@pytest.fixture
def client(scenes):
    router = lab_router(SimpleNamespace(scenes=scenes))
    return SimpleNamespace(**{r.name: r.endpoint for r in router.routes})


def test_all_tasks(scenes):
    path = Path(__file__).resolve().parents[2] / "frontend/src/experiments/tasks.json"
    tasks = json.loads(path.read_text(encoding="utf8"))
    assert len(tasks) == 20
    assert len(SCHEMA["tasks"]) == len(tasks) + len(MISSIONS["tasks"]) == 40
    assert sum(len(t["metrics"]) for t in tasks) == 68
    for t in tasks:
        task = t["id"]
        assert [m[0] for m in t["metrics"]] == SCHEMA["tasks"][task]["metrics"]
        result = simulate(task, {"repeats": 2}, scenes)
        assert result["stages"][-1]["run"] == 2
        last = 0
        for i, f in enumerate(result["frames"]):
            assert result["stages"][f["stage"]]["start"] <= i
            assert f["time"] >= last
            last = f["time"]
            assert len(f["values"]) == len(t["metrics"])
            assert all(v is None or math.isfinite(v) for v in f["values"])
            assert [(link["tx"], link["rx"]) for link in f["links"]] == (
                [("a", "r"), ("r", "b")] if f.get("r") else [("a", "b")]
            )
            for link in f["links"]:
                assert math.isfinite(link["snr_db"])
                assert link["link_grade"] in ("优", "中", "差")
                assert link["distance_3d_m"] == pytest.approx(
                    math.dist(f[link["tx"]][:2] + [sum(f[link["tx"]][2:4])],
                              f[link["rx"]][:2] + [sum(f[link["rx"]][2:4])]), abs=.001
                )
        assert all(
            any(f["values"][i] is not None for f in result["frames"])
            for i in range(len(t["metrics"]))
        )
        json.dumps(result, allow_nan=False)


def test_cooperative_missions_use_scene_routes_and_confirmations(scenes):
    assert {spec["scene"] for spec in MISSIONS["tasks"].values()} == {
        "corridor_lab", "l_corridor", "stairwell_2f", "hybrid_building", "campus_mixed",
        "warehouse_racks", "high_wall_partition", "occlusion_compare", "open_range", "fluid_lab",
    }
    for code, spec in MISSIONS["tasks"].items():
        result = simulate(code, {}, scenes)
        assert result["scene"] == spec["scene"]
        assert result["mission_runs"][-1]["status"] == "COMPLETED", (code, result["mission_runs"])
        assert all(run["routes_m"]["ugv_01"] > 0 and run["routes_m"]["dog_01"] > 0
                   for run in result["mission_runs"])
        frames = result["frames"]
        assert frames[-1]["mission_outcome"] == "COMPLETED"
        assert all(frame["a"][4] == "车" and frame["b"][4] == "狗" for frame in frames)
        assert all(frame["links"][0]["snr_db"] is not None for frame in frames)
        assert all(len(frame["values"]) == len(spec["metrics"]) for frame in frames)
        assert all(a["time"] <= b["time"] for a, b in zip(frames, frames[1:]))
        if code in {"N04", "N08"}:
            assert any(frame.get("mission_obstacles") for frame in frames)
        json.dumps(result, allow_nan=False)


def test_mission_failure_remains_observable(scenes):
    report = simulate("N18", {}, scenes)["mission_runs"]
    assert [(r["condition"], r["status"]) for r in report] == [
        ("固定线路", "FAILED"), ("主动靠拢", "COMPLETED"),
    ]
    assert report[0]["metrics"][0] == 0 and report[1]["metrics"][0] == 100
    assert report[1]["metrics"][1] > 0 and report[1]["metrics"][2] > 0
    timed_out = simulate("N02", {"threshold": 50, "messageWait": 1}, scenes)
    assert timed_out["mission_runs"][0]["status"] == "FAILED"
    assert not any(frame["mission_event"] == "狗确认后通过会车段" for frame in timed_out["frames"])
    offline = simulate("N20", {}, scenes)["mission_runs"][0]
    assert sum(record["offline"] for record in offline["messages"]) == 2
    assert offline["metrics"][0] == 100 and offline["metrics"][2] == 0


def test_control_and_environment(scenes):
    def run(task, **settings):
        return simulate(task, settings, scenes)["frames"]

    height = run("S02-01")
    assert height[0]["loss"] > height[-1]["loss"]
    assert max(f["values"][1] for f in run("S03-01", tracking="自动", drift=0)) < 3
    dp.update("ugv_01", {"yawRate": 1, "maxSpeed": 1}, 0)
    slow = run("S03-01", tracking="自动", drift=0)
    assert max(f["values"][1] for f in slow) > 20 and slow[-1]["time"] == 100
    assert all(f["values"][4] == 0 for f in slow)
    assert run("S05-01", timeout=2)[-1]["values"][1] == 0
    assert run("S05-01", threshold=0, power=30)[-1]["values"][1] == 100
    assert run("S03-02")[-1]["values"][1] < 0
    assert len(simulate("S01-04", {"states": 5}, scenes)["stages"]) == 10


def test_routes(scenes):
    for spacing in (1, 3, 5, 6):
        data = simulate("S05-02", dict(spacing=spacing, speed=5, rate=1), scenes)
        assert sum(f["mark"] for f in data["frames"]) == 4 * (1 + 28 // spacing)
    data = simulate("S05-03", {}, scenes)
    first = data["frames"][data["stages"][1]["start"] - 1]["values"]
    last = data["frames"][-1]["values"]
    assert first[0] < last[0] and first[2] > last[2]


def test_source_precedence_and_shared_model(client, scenes):
    def power():
        return simulate("S01-01", {}, scenes)["frames"][0]["values"][0]

    original = power()
    dp.publish("tx", {"power": 4}, "fixture")
    dp.profiles(True)
    assert power() == pytest.approx(original + 4)
    client.save(
        "tx", Change(values={"power": 8}, revision=0), SimpleNamespace(headers={})
    )
    assert power() == pytest.approx(original + 8)
    assert compute_link(10, 0, 0, "LoS")["tx_power_dbm"] == 8
    assert load_link_config()["tx_power_dbm"] != 8
    with pytest.raises(HTTPException):
        client.save("tx", Change(values={}, revision=0), SimpleNamespace(headers={}))
    dp.update("tx", {}, 1)
    assert power() == pytest.approx(original + 4)
    path = dp.ROOT / "tx.json"
    dp.write(path, {**dp.read(path), "time": time.time() - 30})
    assert not dp.profiles(True)["devices"]["tx"]["fresh"]
    assert power() == original
    dp.update("ant_rx", {"gains": "0,4,5"}, 2)
    assert len(simulate("S01-01", {}, scenes)["stages"]) == 3
    dp.update("ant_tx", {"pattern": [0] + [3] * 18}, 3)
    assert run_angle(scenes) == 3


def run_angle(scenes):
    return simulate("S02-03", {}, scenes)["frames"][-1]["values"][2]


def test_live_metrics_and_validation(client):
    task = "S01-01"
    assert client.latest(task)["status"] == "waiting"
    publish_sample("S01-01", [-68, None, 2], "test")
    assert client.latest(task)["values"] == [-68, None, 2]
    publish_sample("S01-01", [-68, None, 2], "test", time.time() - 5)
    assert client.latest(task)["status"] == "stale"
    with pytest.raises(ValueError):
        publish_sample("S01-01", [1], "test")
    with pytest.raises(HTTPException):
        client.run(task, {"rate": 0})
    assert client.run(task, {"site": "室外试验场"})["scene"] == "open_range"
    with pytest.raises(ValueError):
        dp.update("ant_tx", {"pattern": "1,2"}, 0)


def test_antenna_tables(scenes):
    dp.update(
        "ant_rx",
        {"timings": [[11, 22]], "responses": [[[1, 0], [0, 1]], [[1, 0], [0, -1]]]},
        0,
    )
    assert simulate("S01-03", {}, scenes)["frames"][0]["values"] == [11, 22, 100]
    assert simulate("S01-04", {}, scenes)["frames"][0]["values"] == [1, 0]
    with pytest.raises(ValueError):
        dp.checked("ant_rx", {"responses": [[[0, 0], [0, 0]], [[1, 1], [0, 0]]]})


def test_uhd_query_only():
    radio = SimpleNamespace(
        get_usrp_rx_info=lambda ch: {"mboard_serial": "unit"},
        get_mboard_name=lambda: "B210",
        get_rx_freq=lambda ch: 2.4e9,
        get_rx_rate=lambda ch: 5e6,
        get_rx_gain=lambda ch: 24,
        get_rx_bandwidth=lambda ch: 10e6,
        get_clock_source=lambda i: "internal",
    )
    values = dp.checked("rx", read_b210(radio))
    assert values["freq"] == 2.4 and values["rateMsps"] == 5 and values["rfGain"] == 24
    assert "power" not in values
