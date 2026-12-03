"""localization.launch.py (the robot TF and the EKFs) and mapping.launch.py, in the launch harness."""
from pathlib import Path
import shutil

from launch_harness import executables, harness, named  # noqa: F401
from mhseals_nav import odometry_configuration
import pytest
import yaml

ROOT = Path(__file__).parents[1]
CORE = ['robot_state_publisher', 'navsat_transform_node', 'ekf_node', 'ekf_node']


@pytest.fixture
def run(harness, tmp_path):  # noqa: F811
    """Start localization.launch.py with a plain URDF (no xacro needed)."""
    urdf = tmp_path / 'robot.urdf'
    urdf.write_text('<robot name="test"/>')

    def start(**arguments):
        return harness.run('localization.launch.py', **{'urdf_file': str(urdf), **arguments})
    start.harness = harness
    return start


def layer(tmp_path, text, name='operator.yaml'):
    path = tmp_path / name
    path.write_text(text)
    return str(path)


def test_the_ekfs_and_navsat_use_the_dual_ekf_topics(run):
    nodes = run()
    navsat = dict(named(nodes, 'navsat_transform')['remappings'])
    assert navsat['odometry/filtered'] == '/odom/global'   # the global EKF feeds navsat
    assert navsat['imu'] == navsat['imu/data'] == '/imu/raw'
    assert (navsat['gps/fix'], navsat['odometry/gps']) == ('/gps/fix', '/odom/gps')
    assert named(nodes, 'ekf_local')['remappings'] == [('odometry/filtered', '/odom/local')]
    assert named(nodes, 'ekf_global')['remappings'] == [('odometry/filtered', '/odom/global')]


@pytest.mark.parametrize('sim', ['true', 'false'])
def test_sim_reaches_every_clock_as_a_boolean(run, sim):
    nodes = run(sim=sim) + run.harness.run('mapping.launch.py', sim=sim)
    clocks = [named(nodes, 'robot_state_publisher')['parameters'][0]['use_sim_time'],
              named(nodes, 'rtabmap')['parameters'][1]['use_sim_time']]
    clocks += [named(nodes, name)['parameters'][0]['use_sim_time']
               for name in ('ekf_local', 'ekf_global', 'navsat_transform')]
    assert clocks == [sim == 'true'] * len(clocks)


def test_mapping_is_rtabmap_on_the_lidar_alone(harness):  # noqa: F811
    (rtabmap,) = harness.run('mapping.launch.py')
    assert rtabmap['package'] == 'rtabmap_slam'
    assert rtabmap['parameters'][0] == str(ROOT / 'config/rtabmap.yaml')
    assert rtabmap['remappings'] == [('/scan_cloud', '/points')]   # config/rtabmap.yaml reads nothing else


@pytest.mark.parametrize('fcu,delay', [('boat', 7.8), ('sim', 1.2), ('none', 1.2)])
def test_ekf_delay_follows_the_fcu(run, tmp_path, fcu, delay):
    """MAVROS needs time to connect: with fcu boat the EKFs wait ekf_delay_included."""
    operator = layer(tmp_path, 'ekf_delay_standalone: 1.2\nekf_delay_included: 7.8\n')
    nodes = run(fcu=fcu, odometry_startup_file=operator)
    assert [n.timer for n in nodes if n['executable'] == 'ekf_node'] == [delay, delay]
    assert named(nodes, 'navsat_transform').timer is None
    assert [n.timer for n in run(fcu=fcu, odometry_startup_file=operator,
                                 ekf_delay='3.5') if n['executable'] == 'ekf_node'] == [3.5, 3.5]


def test_packaged_delay_is_six_seconds_after_mavros_and_none_without(run):
    assert {n.timer for n in run(fcu='boat') if n['executable'] == 'ekf_node'} == {6.0}
    assert {n.timer for n in run()} == {None}


@pytest.mark.parametrize('alias', [False, True])
def test_integer_spelled_values_reach_the_nodes_as_doubles(run, tmp_path, alias):
    operator = layer(tmp_path, 'robot_state_publish_frequency: 50\n')
    aliases = {'robot_state_publish_frequency': '60'}
    nodes = run(odometry_startup_file=operator, **(aliases if alias else {}))
    frequency = named(nodes, 'robot_state_publisher')['parameters'][0]['publish_frequency']
    assert type(frequency) is float and frequency == (60. if alias else 50.)


@pytest.mark.parametrize('arguments', [
    {'fcu': 'sitl'}, {'sim': 'yes'}, {'sim': ''}, {'sim': 'garbage'},
    {'mavros_velocity_stddev': 'false'}, {'ekf_delay': 'nan'}])
def test_invalid_arguments_fail_before_any_node(run, arguments):
    with pytest.raises(ValueError):
        run(**arguments)
    assert run.harness.built == []


def test_an_invalid_odometry_layer_fails_before_any_node(run, tmp_path):
    with pytest.raises(ValueError):
        run(odometry_startup_file=layer(tmp_path, 'mavros_velocity_stddev: false\n'))
    with pytest.raises(OSError):
        run(odometry_startup_file=str(tmp_path / 'missing.yaml'))
    assert run.harness.built == []


@pytest.mark.parametrize('name', ['ekf_global', 'navsat_transform'])
@pytest.mark.parametrize('bad', ['invalid_double', 'graph', 'duplicate', 'missing'])
def test_an_invalid_ekf_base_fails_before_any_ekf(run, tmp_path, name, bad):
    """An overlay cannot conceal an invalid base."""
    raw = (ROOT / 'config' / (name + '.yaml')).read_text()
    raw = {'invalid_double': raw.replace('frequency: 20.0', 'frequency: .nan'),
           'graph': raw.replace('map_frame: map', 'map_frame: other'),
           'duplicate': raw.replace('frequency: 20.0', 'frequency: 20.0\n    frequency: 30.0'),
           'missing': None}[bad]
    base = tmp_path / (name + '.yaml')
    if raw is not None:
        base.write_text(raw)
    overlay = layer(tmp_path, name + ': {map_frame: map}', 'overlay.yaml')
    with pytest.raises((ValueError, OSError)):
        run(ekf_overlay_file=overlay, **{name + '_config_file': str(base)})
    assert not [n for n in run.harness.built if n['package'] == 'robot_localization']


@pytest.mark.parametrize('field', ['odom0_queue_size', 'imu0_queue_size'])
@pytest.mark.parametrize('value', [2**63, 2**100, 0, True, 1.0])
def test_an_invalid_queue_size_fails(run, tmp_path, field, value):
    overlay = layer(tmp_path, yaml.safe_dump({'ekf_local': {field: value}}), 'overlay.yaml')
    with pytest.raises(ValueError, match='positive signed int64'):
        run(ekf_overlay_file=overlay)


def test_ekf_parameters_are_validated_copies_and_later_edits_reach_the_next_launch(run, tmp_path):
    overlay = tmp_path / 'overlay.yaml'
    overlay.write_text('ekf_global: {frequency: 37, transform_time_offset: -0.2}')
    old = named(run(ekf_overlay_file=str(overlay)),
                'ekf_global')['parameters'][0]
    assert old['frequency'] == 37. and type(old['frequency']) is float
    assert old['use_sim_time'] is False   # sim defaults to false: the boat never waits for /clock
    overlay.write_text('ekf_global: {frequency: 43}')
    assert old['frequency'] == 37.   # a node is never handed a path that re-reads new bytes
    fresh = named(run(ekf_overlay_file=str(overlay)), 'ekf_global')
    assert fresh['parameters'][0]['frequency'] == 43.


def test_installed_share_defaults_outside_the_source_tree(run, installed, tmp_path, monkeypatch):
    shutil.copytree(ROOT / 'config', installed / 'config', dirs_exist_ok=True)
    monkeypatch.chdir(tmp_path)
    monkeypatch.setenv('HOME', str(tmp_path))
    declared = run.harness.declared('localization.launch.py')
    assert declared['ekf_overlay_file'] == ''
    assert declared['ekf_local_config_file'] == str(installed / 'config/ekf_local.yaml')
    nodes = run()
    ekfs = [n for n in nodes if n['package'] == 'robot_localization']
    assert len(ekfs) == 3
    assert all(n['parameters'][0]['use_sim_time'] is False for n in ekfs)


def test_robot_description_follows_the_urdf_file(run, tmp_path):
    operator = layer(tmp_path, 'robot_state_publish_frequency: 42.0\n')
    robot = named(run(odometry_startup_file=operator), 'robot_state_publisher')
    assert robot['parameters'][0]['robot_description'] == '<robot name="test"/>'
    assert robot['parameters'][0]['publish_frequency'] == 42.
    with pytest.raises(ValueError, match='.xacro or .urdf'):
        run(urdf_file=str(tmp_path / 'robot.sdf'))


def test_the_packaged_xacro_gives_the_lidar_link(harness):  # noqa: F811
    """Needs xacro (skips without ROS)."""
    nodes = harness.run('localization.launch.py')
    description = named(nodes, 'robot_state_publisher')['parameters'][0]['robot_description']
    assert 'lidar_link' in description


def test_every_alias_argument_defaults_empty_so_the_yaml_decides(run):
    declared = run.harness.declared('localization.launch.py')
    for name in (*odometry_configuration.ALIASES, *odometry_configuration.LAYER_ARGUMENTS):
        assert declared[name] == '', name
    assert (declared['fcu'], declared['sim']) == ('none', 'false')
