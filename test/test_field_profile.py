"""The field course file (config/tasks/profiles/field.yaml): role lists, stand-ins, the role map."""
import importlib.util

from mhseals_nav.tasks import tracks as track_memory
from mhseals_nav.tasks.params import config_path, load_params, read, role_map, role_text
from mhseals_nav.tasks.tracks import Track
import pytest

pytestmark = pytest.mark.skipif(importlib.util.find_spec('py_trees') is None,
                                reason='needs py_trees')


def test_field_profile_loads_for_one_task_and_lists_both_gate_kinds():
    params = load_params('nav_channel', None, 'field')
    assert params['profile'] == 'field'
    assert params['red'] == ['red_pole_buoy', 'red_light_buoy']
    assert params['green'] == ['green_pole_buoy', 'green_light_buoy']
    assert params['gates'] == 2
    assert load_params('circle_test', None, 'field')['mark'] == 'yellow_buoy'


def test_without_a_profile_the_competition_settings_stay():
    params = load_params('nav_channel')
    assert params['red'] == 'red_pole_buoy' and 'profile' not in params


def test_a_profile_key_the_task_does_not_have_is_refused(tmp_path, monkeypatch):
    from mhseals_nav.tasks import params as module
    profile = tmp_path / 'profiles' / 'typo.yaml'
    profile.parent.mkdir()
    profile.write_text('nav_channel: {redd: red_buoy}\n')
    monkeypatch.setattr(module, 'config_path', lambda name: str(
        tmp_path / name if name.startswith('profiles/') else config_path(name)))
    with pytest.raises(KeyError, match='redd'):
        module.load_params('nav_channel', None, 'typo')


def test_a_stand_in_must_name_classes(tmp_path, monkeypatch):
    from mhseals_nav.tasks import params as module
    profile = tmp_path / 'profiles' / 'bad.yaml'
    profile.parent.mkdir()
    profile.write_text('substitute: {yelow_buoy: black_buoy}\n')
    monkeypatch.setattr(module, 'config_path', lambda name: str(
        tmp_path / name if name.startswith('profiles/') else config_path(name)))
    with pytest.raises(ValueError, match='yelow_buoy'):
        module.load_params('return_home', None, 'bad')


def test_role_map_names_each_role_and_the_stand_ins():
    params = {**load_params('nav_channel', None, 'field'),
              'substitute': {'yellow_buoy': 'black_buoy'}}
    roles = role_map('nav_channel', params)
    assert roles['tasks']['nav_channel']['red'] == ['red_pole_buoy', 'red_light_buoy']
    assert roles['substitute'] == {'yellow_buoy': 'black_buoy'}
    text = role_text(roles)
    assert 'red=red_pole_buoy|red_light_buoy' in text and 'yellow_buoy->black_buoy' in text


def test_the_field_file_only_names_known_classes():
    from mhseals_nav import classes
    known = set(classes.names())
    doc = read(config_path('profiles/field.yaml'))
    for task, block in doc.items():
        if task == 'substitute':
            assert set(block) | set(block.values()) <= known
            continue
        for value in role_map(task, load_params(task, None, 'field'))['tasks'][task].values():
            assert set(track_memory.group(value)) <= known


def test_substitute_renames_only_the_mapped_labels():
    seen = [Track('yellow_buoy', 1, 2, 1.0, None, True, False, 'a'),
            Track('red_buoy', 3, 4, 1.0, None, True, False, 'b')]
    out = track_memory.substitute(seen, {'yellow_buoy': 'black_buoy'})
    assert [t.label for t in out] == ['black_buoy', 'red_buoy']
    assert out[0].id == 'a' and track_memory.substitute(seen, {}) == seen


def test_a_pole_gate_then_a_light_gate_make_the_two_gate_channel():
    from test_tasks import gate, World
    world = World('nav_channel', load_params('nav_channel', None, 'field'))
    world.state['objects'] = gate(7, 0, 3) + gate(22, 0, 3, 'red_light_buoy', 'green_light_buoy')
    assert world.run() == 'SUCCESS'
    assert world.names() == ['gate_cleared', 'gate_cleared']


def test_competition_labels_alone_never_take_a_light_gate():
    from test_tasks import gate, World
    world = World('nav_channel', load_params('nav_channel'))
    world.state['objects'] = gate(7, 0, 3) + gate(22, 0, 3, 'red_light_buoy', 'green_light_buoy')
    assert world.run(ticks=600) != 'SUCCESS'
    assert world.names().count('gate_cleared') == 1


def test_search_needs_one_label_of_each_role():
    from mhseals_nav.tasks.search import found, load_config
    cfg = load_config({})
    roles = (('red_pole_buoy', 'red_light_buoy'), ('green_pole_buoy', 'green_light_buoy'))
    red = Track('red_light_buoy', 5, 1, 1.0, None, True, False, '1')
    green = Track('green_pole_buoy', 5, -1, 1.0, None, True, False, '2')
    assert found([red, green], roles, cfg)
    assert not found([red], roles, cfg)


def test_the_host_reports_the_role_map_before_the_task_starts():
    from mhseals_nav.tasks.host import MissionHost
    from test_tasks import World

    events = []
    nav = World('nav_channel', load_params('nav_channel'))  # a fake navigator
    nav.ready = lambda: True
    nav.keep_still = lambda: None
    host = MissionHost('nav_channel', load_params('nav_channel', None, 'field'), nav,
                       events.append, lambda: 0.0)
    host.tick((0.0, 0.0, 0.0))
    names = [e['event'] for e in events]
    assert names[:2] == ['roles', 'task_started']
    assert events[0]['tasks']['nav_channel']['green'] == ['green_pole_buoy', 'green_light_buoy']


def test_safe_passage_circles_entry_then_the_field_then_exit():
    from test_tasks import World
    world = World('safe_passage', load_params('safe_passage'))
    # Green to port (+y), red to starboard; the entry before the field, the exit past it.
    field = [('green_buoy', x, 1.5) for x in (10, 15, 20)] + [('red_buoy', x, -1.5) for x in (10, 15, 20)]
    world.state['objects'] = [('blue_buoy', 5, 4), ('blue_buoy', 26, -4)] + field
    assert world.run(ticks=1500) == 'SUCCESS'
    names = world.names()
    assert names.index('entry_circled') < names.index('gate_cleared') < names.index('exit_circled')
    assert names.count('gate_cleared') == 3
    assert world.event('exit_circled')['exit_circle_at'] == (26, -4)
