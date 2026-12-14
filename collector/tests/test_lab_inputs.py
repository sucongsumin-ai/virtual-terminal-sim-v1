import time

import pytest

from backend.engine import device_profiles as dp
from backend.lab_api import lab_router
from collector import lab_inputs as inputs


@pytest.fixture(autouse=True)
def isolate(tmp_path, monkeypatch):
    monkeypatch.setattr(dp, "ROOT", tmp_path)
    monkeypatch.setattr(dp, "_next", 0)
    monkeypatch.setattr(dp, "_status", {})


def test_mapping_and_fallback():
    inputs.ingest(
        {
            "type": "http",
            "target": "dog_01",
            "fields": {"height": "mount.mm", "maxSpeed": "max"},
            "scale": {"height": 0.001},
        },
        {"mount": {"mm": 780}, "max": 1.1},
    )
    assert dp.profiles(True)["effective"]["dog_01"] == {"height": 0.78, "maxSpeed": 1.1}
    dp.update("dog_01", {"height": 1.3}, 0)
    assert dp.active()["dog_01"] == {"height": 1.3, "maxSpeed": 1.1}
    inputs.ingest(
        {"type": "http", "target": "dog_01"},
        {"time": time.time() - 11, "values": {"height": 0.6, "maxSpeed": 0.8}},
    )
    assert dp.profiles(True)["effective"]["dog_01"] == {"height": 1.3}


def test_serial_json(monkeypatch):
    import serial

    class Line:
        def __init__(self, *args, **kwargs):
            self.items = iter([b"invalid\n", b'{"gain":[1,-2,0],"ms":40}\n'])

        def __enter__(self):
            return self

        def __exit__(self, *args):
            pass

        def read_until(self, *args, **kwargs):
            return next(self.items)

    monkeypatch.setattr(serial, "Serial", Line)
    spec = {
        "type": "serial",
        "port": "COM3",
        "target": "ant_rx",
        "fields": {"gains": "gain", "switchMs": "ms"},
    }
    row = next(inputs.serial_records(spec, inputs.threading.Event()))
    inputs.ingest(spec, row)
    assert dp.active()["ant_rx"] == {"gains": [1, -2, 0], "switchMs": 40}


def test_measurement_validity():
    spec = {
        "type": "http",
        "target": "S01-01",
        "time_field": "ms",
        "time_scale": 0.001,
        "fields": ["signal.power", "signal.snr", None],
    }
    row = {"ms": time.time() * 1000, "signal": {"power": -75, "snr": 13}}
    inputs.ingest(spec, row)
    latest = next(r.endpoint for r in lab_router(None).routes if r.name == "latest")
    assert latest("S01-01")["values"] == [-75, 13, None]
    row["ms"] -= 5000
    inputs.ingest(spec, row)
    assert latest("S01-01") == {"status": "stale", "time": row["ms"] * 0.001}
    with pytest.raises(KeyError):
        inputs.ingest(spec, {"ms": 0})
    assert dp.read(dp.ROOT / "S01-01.json")["time"] == row["ms"] * 0.001
