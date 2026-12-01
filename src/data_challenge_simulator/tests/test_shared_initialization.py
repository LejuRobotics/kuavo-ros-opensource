"""Task 3 preparation retains the task publisher, including failure cleanup."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace

import pytest


@pytest.mark.parametrize("retain", [False, True])
@pytest.mark.parametrize("fail", [False, True])
def test_task3_preparation_publisher_lifecycle(monkeypatch, retain, fail):
    package = Path(__file__).resolve().parents[1]
    monkeypatch.syspath_prepend(str(package / "examples"))
    spec = importlib.util.spec_from_file_location(
        "shared_task3_init_test", package / "examples/task3_initialize.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    events = []
    publisher = SimpleNamespace(stop=lambda: events.append("stop"))
    monkeypatch.setattr(module, "wait_for_arm_state", lambda state: [0.0] * 14)
    monkeypatch.setattr(module, "TrajectoryController", lambda *a, **kw: publisher)
    chassis = object()

    def prepare(state, actual_chassis, config, trajectory):
        assert actual_chassis is chassis
        assert trajectory is publisher
        events.append("prepare")
        if fail:
            raise RuntimeError("placement failed")
        return (1, 2, 0), [0.0] * 14

    monkeypatch.setattr(module, "place_and_prepare", prepare)
    def run():
        return module.run_initialization(
            object(), object(), chassis, {}, None,
            retain_owned_trajectory=retain,
            on_trajectory_started=lambda value: events.append("owned"))
    if fail:
        with pytest.raises(RuntimeError, match="placement failed"):
            run()
    else:
        assert run()[0] == (1, 2, 0)
    assert events == ["owned", "prepare"] + ([] if retain else ["stop"])
