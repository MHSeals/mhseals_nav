"""bringup.launch.py and config/layers.yaml: which layers start on a computer, with which arguments."""
from pathlib import Path

from launch_harness import harness, included  # noqa: F401
from mhseals_nav.bringup import device, load, plan
import pytest

ROOT = Path(__file__).parents[1]
BOAT = {'fcu': 'boat'}
CAMERA = {'camera': 'boat', 'lidar': 'boat', 'diagnostic': 'true'}
SIM = {'fcu': 'sim', 'camera': 'sim', 'lidar': 'sim', 'diagnostic': 'false'}
EVERY = 'boat_computer camera_host operator'   # the sim's one host


@pytest.mark.parametrize('layers,roles,robot,deps,expected', [
    ('drive', 'boat_computer', '', True,
     [('sensors', BOAT), ('localization', BOAT), ('drive', BOAT)]),
    ('drive', 'boat_computer', '', False, [('drive', BOAT)]),
    ('', 'boat_computer time_server', '', True,
     [('sensors', BOAT), ('localization', BOAT), ('drive', BOAT)]),
    # perception's localization runs on the boat computer: astro up's to start, not this computer's
    ('perception', 'camera_host', '', True, [('sensors', CAMERA), ('perception', CAMERA)]),
    ('', 'camera_host', '', True, [('sensors', CAMERA), ('perception', CAMERA)]),
    ('navigation', 'boat_computer', '', True,
     [('sensors', BOAT), ('localization', BOAT), ('drive', BOAT), ('navigation', BOAT)]),
    ('navigation', EVERY, 'sim', True,
     [(name, SIM) for name in ('sensors', 'localization', 'perception', 'drive', 'navigation')]),
    ('mapping', 'boat_computer', 'blastoise', True,
     [('sensors', BOAT), ('localization', BOAT), ('mapping', BOAT)]),
])
def test_a_layer_brings_what_it_needs_on_this_computer(layers, roles, robot, deps, expected):
    assert [(name, arguments) for name, _, _, arguments in plan(layers, roles, robot, deps)] == expected


@pytest.mark.parametrize('layers,roles,message', [
    ('slam', 'boat_computer', "no layer 'slam'"),
    ('perception', 'boat_computer', 'perception runs on camera_host, not on boat_computer'),
    ('', 'operator', 'no layer runs on operator'),
    ('drive', '', 'role: which computer this is'),
])
def test_a_layer_this_computer_cannot_run_is_refused(layers, roles, message):
    with pytest.raises(ValueError, match=message):
        plan(layers, roles)


def test_every_device_argument_is_a_layers_argument(harness):  # noqa: F811
    """A device file's arguments go to each of its layers; at least one of them must declare each."""
    declared = set()
    for spec in load().values():
        package, file = spec['launch']
        if package == 'mhseals_nav':   # drive is mhseals_hardware's
            declared |= set(harness.declared(file))
    for path in (ROOT / 'config/devices').glob('*.yaml'):
        assert set(device(path.stem)) <= declared, path.name



def test_cranes_sim_stack_launches_layers_bringup_plans(harness):  # noqa: F811
    """config/crane/mhseals.yaml (crane_ml's sim stack): each launch line plans on its roles, and every other
    argument it passes is declared by one of the layers it starts (a layer in another package, drive in
    mhseals_hardware, declares the arguments of its `with` options in config/layers.yaml)."""
    import yaml
    stack = yaml.safe_load((ROOT / 'config/crane/mhseals.yaml').read_text())
    registry = yaml.safe_load((ROOT / 'config/layers.yaml').read_text())['stacks']
    ros = stack['T2']['ros']
    for line in [ros['launch'], *ros['restart']['nav']['start'], *stack['T1']['ros']['launch'].values()]:
        words = dict(w.split(':=', 1) for w in line.replace('{args}', '').split() if ':=' in w)
        planned = plan(words.pop('layers'), words.pop('role'), words.pop('robot'), words.pop('deps') == 'true')
        declared = {name for _, package, file, _ in planned if package == 'mhseals_nav'
                    for name in harness.declared(file)}
        declared |= {option.split(':=', 1)[0] for layer, _, _, _ in planned
                     for option in (registry.get(layer, {}).get('with') or {}).values()}
        assert set(words) <= declared, line


def test_cranes_sim_stack_starts_drive_with_its_controller():
    """run_task needs drive's command mux, Nav2's layer needs drive, and crane's window keys go through the
    speed controller: every launch line of crane's sim stack that starts navigation starts drive with it."""
    import yaml
    stack = yaml.safe_load((ROOT / 'config/crane/mhseals.yaml').read_text())
    lines = [stack['T2']['ros']['launch'], *stack['T1']['ros']['launch'].values()]
    for line in lines:
        words = dict(w.split(':=', 1) for w in line.split() if ':=' in w)
        assert 'drive' in words['layers'].split(','), line
        assert words.get('controller') == 'true', line

def test_bringup_includes_each_layer_once_and_an_argument_given_wins(harness):  # noqa: F811
    found = [included(r) for r in harness.run('bringup.launch.py', layers='localization',
                                              role='boat_computer', robot='', fcu='none')]
    assert found == [('sensors.launch.py', {}), ('localization.launch.py', {})]
    drive = [included(r) for r in harness.run('bringup.launch.py', layers='drive', deps='false',
                                              role='boat_computer', robot='')]
    assert drive == [('drive.launch.py', BOAT)]


def test_role_and_robot_default_to_astros_variables(harness, monkeypatch):  # noqa: F811
    monkeypatch.setenv('ASTRO_ROLES', EVERY)
    monkeypatch.setenv('ASTRO_ROBOT', 'sim')
    assert [included(r) for r in harness.run('bringup.launch.py', layers='perception', deps='false')] == [
        ('perception.launch.py', SIM)]


@pytest.mark.parametrize('arguments,expected', [
    ({}, [('sensors.launch.py', SIM), ('localization.launch.py', SIM), ('perception.launch.py', SIM),
          ('navigation.launch.py', SIM)]),   # mapping is off by default, as its layer is
    # crane_ml's endpoint port and its nav restart
    ({'only': 'sim_bridge', 'overrides': '{"parts": {"sim_bridge": {"args": {"ros_port": 10042}}}}'},
     [('sensors.launch.py', {**SIM, 'ros_port': '10042'})]),
    ({'only': 'navigation', 'overrides': '{"parts": {"navigation": {"args": {"preset": "pool"}}}}'},
     [('navigation.launch.py', {**SIM, 'preset': 'pool'})]),
    # its twin: the plant publishes the sensors (and, for truth, the pose)
    ({'overrides': '{"parts": {"perception": {"enabled": false}, "sim_bridge": {"enabled": false}}}'},
     [('localization.launch.py', SIM), ('navigation.launch.py', SIM)]),
    ({'overrides': '{"parts": {"perception": {"enabled": false}, "sim_bridge": {"enabled": false}, '
                   '"localization": {"enabled": false}, "mapping": {"enabled": true}}}'},
     [('navigation.launch.py', SIM), ('mapping.launch.py', SIM)]),
])
def test_the_deprecated_device_entry_starts_what_device_sim_did(harness, arguments, expected):  # noqa: F811
    assert [included(r) for r in harness.run('device.launch.py', device='sim', **arguments)] == expected
