"""help.yaml (astro's help browser): bringup.launch.py is the one launch entry, and every choice is real."""
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
COMMANDS = {c['name']: c for c in yaml.safe_load((ROOT / 'help.yaml').read_text())['commands']}


def params(name):
    return {p['name']: p for p in COMMANDS[name].get('params', [])}


def test_bringup_is_the_only_launch_and_its_layers_are_the_files():
    launches = [c for c in COMMANDS.values() if c['run'].startswith('ros2 launch')]
    assert [c['run'] for c in launches] == ['ros2 launch mhseals_nav bringup.launch.py']
    assert 'choices' not in params('bringup')['layers']   # the layers are layers.yaml's alone


def test_bringup_lists_every_layer_of_layers_yaml_described(capsys):
    from mhseals_nav.bringup import main
    layers = params('bringup')['layers']
    assert layers['choices_from'] == 'python3 -m mhseals_nav.bringup --list'
    assert layers['list'] is True
    assert main(['--list']) == 0
    listed = dict(line.split('\t') for line in capsys.readouterr().out.splitlines())
    stacks = yaml.safe_load((ROOT / 'config/layers.yaml').read_text())['stacks']
    assert list(listed) == list(stacks)
    for name, spec in stacks.items():
        assert listed[name].startswith(spec['about'] + ' · on '), name
        assert ('off by default' in listed[name]) == (spec.get('default') is False), name


def test_every_entry_has_a_level_and_a_host():
    for name, command in COMMANDS.items():
        assert command['level'] in ('core', 'setup'), name
        assert command.get('host', 'here') in ('boat_computer', 'camera_host', 'operator', 'here'), name   # none: runs where you are


def test_task_profiles_match_the_files():
    assert set(params('task')['--profile']['choices']) == {
        p.stem for p in (ROOT / 'config/tasks/profiles').glob('*.yaml')}


@pytest.mark.parametrize('name, param, expected', [
    ('task', '--task', lambda: __import__('mhseals_nav.tasks.trees', fromlist=['TREES']).TREES),
    ('trial', 'course', lambda: [p.stem for p in (ROOT / 'config/trials').glob('*.yaml')] + ['home']),
])
def test_choices_from_prints_the_real_choices(name, param, expected, capsys):
    command = params(name)[param]['choices_from'].split()
    assert command[:3] == ['ros2', 'run', 'mhseals_nav'] and command[-1] == '--list'
    if command[3] == 'run_task':
        from mhseals_nav.tasks.interface import main
        main(['run_task', '--list'])
    else:
        from mhseals_nav.trial import main
        assert main(['--list']) == 0
    assert capsys.readouterr().out.split() == sorted(expected())
