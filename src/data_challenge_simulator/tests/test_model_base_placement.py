"""Model placement preserves controller handoff without sending wheel motion."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace

import pytest

PACKAGE = Path(__file__).resolve().parents[1]


@pytest.fixture
def placement(monkeypatch):
    monkeypatch.syspath_prepend(str(PACKAGE / 'examples'))
    spec = importlib.util.spec_from_file_location(
        'model_base_placement_test', PACKAGE / 'utils/model_base_placement.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    chassis = module.ModelInitializationChassis.__new__(module.ModelInitializationChassis)
    state = {'pose': (0.0, 0.0, 0.0), 'enabled': True, 'events': []}
    chassis.pose = lambda: state['pose']
    chassis.velocity = lambda: (0.0,) * 6
    chassis.wait_until_ready = lambda: None
    chassis.stop = lambda: state['events'].append('stop')
    chassis.publish = lambda *args: pytest.fail('placement must not drive wheels')

    def enable(value):
        state['enabled'] = value
        state['events'].append(('enable', value))
        return SimpleNamespace(success=True)

    def place(name, position, orientation):
        assert not state['enabled']
        assert name == 'base_link'
        assert position['z'] == .195
        assert orientation == {'w': 1.0, 'x': 0.0, 'y': 0.0, 'z': 0.0}
        state['pose'] = (position['x'], position['y'], 0.0)
        state['events'].append('place')
        return {'success': True}

    monkeypatch.setattr(module.rospy, 'ServiceProxy', lambda *args: enable)
    monkeypatch.setattr(module.rospy, 'wait_for_service', lambda *args, **kw: None)
    monkeypatch.setattr(module.rospy, 'sleep', lambda *args: None)
    monkeypatch.setattr(module.rospy, 'loginfo', lambda *args: None)
    monkeypatch.setattr(module.rospy, 'is_shutdown', lambda: False)
    monkeypatch.setattr(module.rospy, 'wait_for_message', lambda topic, *args, **kw:
        SimpleNamespace(data=state['enabled']) if topic == '/enable_control_state'
        else SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(z=.195))))
    monkeypatch.setattr(module, 'ObjectRandomizer', lambda: SimpleNamespace(set_object_position=place))
    return module, chassis, state


def test_placement_pauses_sets_and_resumes_controller(placement):
    _, chassis, state = placement
    result = chassis.move_open_loop(-.47, .02)
    assert result['cut_pose'] == (-.47, .02, 0.0)
    assert result['duration'] == 0.0
    assert result['command'] == (0.0, 0.0)
    assert state['events'] == ['stop', ('enable', False), 'place', ('enable', True), 'stop']


def test_service_failure_resumes_controller_and_propagates(placement, monkeypatch):
    module, chassis, state = placement
    monkeypatch.setattr(module, 'ObjectRandomizer', lambda: SimpleNamespace(
        set_object_position=lambda *args, **kw: {'success': False, 'message': 'rejected'}))
    with pytest.raises(RuntimeError, match='rejected'):
        chassis.move_open_loop(-.47, 0.0)
    assert state['enabled']


def test_unsettled_placement_is_not_accepted(placement, monkeypatch):
    module, chassis, _ = placement
    ticks = iter([0.0, 6.0])
    monkeypatch.setattr(module.time, 'monotonic', lambda: next(ticks))
    with pytest.raises(RuntimeError, match='did not settle'):
        chassis._wait_for_placement(.1, 0.0)
