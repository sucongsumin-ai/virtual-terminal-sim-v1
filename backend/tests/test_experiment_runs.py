from types import SimpleNamespace

import pytest
from fastapi import FastAPI
from fastapi.testclient import TestClient

from backend.engine import device_profiles
from backend.engine.communication_lab import SCHEMA
from backend.engine.scene_loader import SceneLibrary
from backend.experiment_runs import CONTRACT, experiment_runs_router


@pytest.fixture
def client(tmp_path, monkeypatch):
    monkeypatch.setattr(device_profiles, "ROOT", tmp_path)
    monkeypatch.setattr(device_profiles, "_next", 0)
    monkeypatch.setattr(device_profiles, "_status", {})
    app = FastAPI()
    router = experiment_runs_router(SimpleNamespace(scenes=SceneLibrary()))
    app.include_router(router)
    app.include_router(router, prefix="/api/v1", include_in_schema=False)
    return TestClient(app)


def command(task="S03-01", **parameters):
    return {
        "operation": "experiment.run",
        "task_id": "case-" + task,
        "parameters": {"task_code": task, "execution_mode": "software", **parameters},
    }


def test_workbook_task_catalog_and_default_results(client):
    assert set(CONTRACT["metrics"]) == set(SCHEMA["tasks"])
    assert len(SCHEMA["tasks"]) == 40
    for task, metrics in CONTRACT["metrics"].items():
        assert len(metrics) == len(SCHEMA["tasks"][task]["metrics"])
        accepted = client.post("/experiment-runs", json=command(task))
        assert accepted.status_code == 202, accepted.text
        assert accepted.json()["state"] == "QUEUED"
        task_id = accepted.json()["task_id"]
        result = client.get(f"/api/v1/experiment-runs/{task_id}").json()
        assert result["state"] == "COMPLETED", result
        assert result["task_code"] == task
        assert {x["metric"] for x in result["metric_results"]} == set(metrics)
        assert {x["source"] for x in result["metric_results"]} == {"simulated"}
        assert result["progress_pct"] == 100
        replay = client.get(f"/experiment-runs/{task_id}/replay").json()
        assert replay["id"] == task and replay["frames"]
        if task.startswith("N"):
            assert result["mission_runs"] == replay["mission_runs"]
            assert replay["mission_runs"][-1]["status"] == "COMPLETED"


def test_workbook_parameters_idempotency_and_sample_pagination(client):
    request = command(
        settings={"target_gap_m": 55, "alignment_mode": "auto"},
        repeats=2,
        capture={"rate_hz": 2, "metric_ids": ["snr_db"]},
    )
    url = "/experiment-runs/case-S03-01"
    assert client.post("/experiment-runs", json=request).status_code == 202
    assert (
        client.post("/api/v1/experiment-runs", json=request).json()["state"]
        == "COMPLETED"
    )
    request["parameters"]["settings"]["target_gap_m"] = 65
    assert client.post("/experiment-runs", json=request).status_code == 409
    result = client.get(url).json()
    params = result["effective_parameters"]
    assert params["settings"]["target_gap_m"] == 55
    assert params["capture"] == {"rate_hz": 2, "metric_ids": ["snr_db"]}
    assert {
        (m["condition_id"], m["repeat_index"]) for m in result["metric_results"]
    } == {("condition-01", 1), ("condition-01", 2)}
    path = url + "/measurements"
    first = client.get(path, params={"limit": 2}).json()
    next_page = client.get(
        path, params={"limit": 2, "cursor": first["next_cursor"]}
    ).json()
    samples = first["samples"] + next_page["samples"]
    assert [s["sequence"] for s in samples] == list(range(4))
    assert all(s["metric"] == "snr_db" and s["unit"] == "dB" for s in samples)
    assert all(
        s["captured_at"] is None and s["clock_source"] == "unknown" for s in samples
    )
    assert client.get(path, params={"cursor": "a-different-run:2"}).status_code == 422


def test_scene_validation_and_inactive_hardware(client):
    requests = [
        (command(execution_mode="hardware"), 503),
        (command(execution={"motion": {"trajectory": "circle"}}), 422),
        (command(settings={"motion_mode": "one_fixed"}), 422),
        (command(scene={"scene_id": "warehouse_racks"}), 422),
        (command(capture={"metric_ids": ["not_a_metric"]}), 422),
        (command(settings={"target_gap_m": 0}), 422),
    ]
    for payload, status in requests:
        assert client.post("/experiment-runs", json=payload).status_code == status
        assert client.get("/experiment-runs/case-S03-01").status_code == 404
    assert (
        client.post(
            "/experiment-runs",
            json=command(
                "S01-02",
                scene={"scene_id": "open_range"},
                settings={"fixed_state_id": "2"},
            ),
        ).status_code
        == 202
    )
    sample = client.get("/experiment-runs/case-S01-02/replay").json()
    assert sample["scene"] == "open_range" and sample["config"]["base"] == 2


def test_timeout_produces_failed_result(client):
    payload = command()
    payload["timeout_s"] = 1e-9
    assert client.post("/experiment-runs", json=payload).status_code == 202
    url = "/experiment-runs/case-S03-01"
    run = client.get(url).json()
    assert run["state"] == "FAILED" and run["stopped"] is True
    assert run["error_code"] == "RUN_TIMEOUT" and run["finished_at"]
    assert client.get(url + "/replay").status_code == 409
