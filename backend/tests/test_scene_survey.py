from copy import deepcopy

from backend.engine.simulator import SimulationEngine
from backend.engine.survey import SurveyRequest, predict


def test_fixed_survey_and_layout_isolation():
    engine = SimulationEngine()
    for scene in engine.scenes.list_summaries():
        sid = scene["scene_id"]
        engine.switch_scene(sid)
        spec = engine.current_scene.raw["survey"]
        before = deepcopy(engine.current_scene.structures)
        request = SurveyRequest(tx=spec["tx"], rx=spec["rx"])
        result = predict(engine, sid, request)
        assert result["distance"] > 0
        if sid == "open_range":
            assert result["distance"] == 100
        if sid == "fluid_lab":
            request.panel = True
            request.loss = 8
            blocked = predict(engine, sid, request)
            assert blocked["link"]["nlos_loss_db"] == 8
            request.tx_height = request.rx_height = 2.2
            assert predict(engine, sid, request)["link"]["nlos_loss_db"] == 0
        if sid == "warehouse_racks":
            assert len(result["blockers"]) == 3
            request.rows = 0
            assert predict(engine, sid, request)["blockers"] == []
        if sid == "stairwell_2f":
            assert result["extra_db"] == 15
        if sid == "l_corridor":
            assert result["extra_db"] > 0
        assert engine.current_scene.structures == before
        request.rx = "dog_01"
        assert predict(engine, sid, request)["end"][0] == engine.terminals["dog_01"].pose.x
