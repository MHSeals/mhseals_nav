"""perception.launch.py: the backend, the tracker and the perception costmap, in the launch harness."""
from pathlib import Path

from launch_harness import executables, harness, named  # noqa: F401
from mhseals_nav.layers import config_path
import pytest
import yaml

ROOT = Path(__file__).parents[1]
CONFIG = str(config_path())   # layers' lookup: the source tree here, the share when installed
OBJECTS = ['object_tracker', 'nav2_costmap_2d', 'lifecycle_manager', 'nearest_obstacle']
BACKEND = {'boat': ['zed_backend'], 'sim': ['sim_backend'], 'none': []}


@pytest.fixture
def run(harness):  # noqa: F811
    def start(**arguments):
        return harness.run('perception.launch.py', **arguments)
    start.harness, start.module = harness, harness.load('perception.launch.py')
    return start


def fusion(module, monkeypatch, **values):
    """Overlay config/lidar_fusion.yaml with ``values`` for this launch."""
    read = module.params_file
    monkeypatch.setattr(module, 'params_file', lambda name: {
        **read(name), **(values if name == 'lidar_fusion.yaml' else {})})


@pytest.mark.parametrize('camera', ['boat', 'sim', 'none'])
@pytest.mark.parametrize('lidar', ['boat', 'sim', 'none'])
@pytest.mark.parametrize('sim', ['true', 'false'])
def test_the_camera_picks_the_backend_and_any_lidar_adds_nearby_and_no_driver(run, camera, lidar, sim):
    records = run(camera=camera, lidar=lidar, sim=sim)
    nearby = [] if lidar == 'none' else ['nearby']
    assert executables(records) == nearby + BACKEND[camera] + OBJECTS
    assert {r['package'] for r in records} <= {'mhseals_nav', 'nav2_costmap_2d', 'nav2_lifecycle_manager'}
    if nearby:
        assert named(records, 'nearby')['parameters'] == [{'use_sim_time': sim == 'true'}]


@pytest.mark.parametrize('arguments', [
    {'camera': 'zed'}, {'camera': 'ZED'}, {'lidar': 'velodyne'}, {'sim': 'yes'}])
def test_an_invalid_choice_fails_before_any_node(run, arguments):
    with pytest.raises(ValueError):
        run(**arguments)
    assert run.harness.built == []


def test_the_choices_default_to_none(run):
    declared = run.harness.declared('perception.launch.py')
    assert (declared['camera'], declared['lidar'], declared['sim']) == ('none', 'none', 'false')


@pytest.mark.parametrize('camera,sim', [('boat', 'false'), ('sim', 'true'), ('none', 'false')])
def test_the_backend_tracker_and_perception_costmap(run, camera, sim):
    nodes = run(camera=camera, sim=sim)
    clock = {'use_sim_time': sim == 'true'}
    if camera != 'none':
        backend = nodes.pop(0)
        own = [CONFIG + '/sim_backend.yaml'] if camera == 'sim' else []  # zed: camera.yaml
        assert (backend['executable'], backend['parameters']) == (BACKEND[camera][0],
                                                                  [*own, clock])
    tracker, costmap, manager, nearest = nodes
    assert tracker['parameters'] == [CONFIG + '/tracker.yaml', clock]
    assert nearest['parameters'] == [CONFIG + '/nearest_obstacle.yaml', clock]
    assert (costmap['namespace'], costmap['name']) == ('perception', 'costmap')
    hull = yaml.safe_load((ROOT / 'config/hull.yaml').read_text())
    bow, stern, y = hull['bow'], -hull['stern'], hull['half_width']
    assert costmap['parameters'] == [CONFIG + '/perception_costmap.yaml', {
        'footprint': str([[bow, y], [bow, -y], [stern, -y], [stern, y]]),
        'footprint_padding': hull['padding']}, clock]
    assert (manager['namespace'], manager['name']) == ('perception',
                                                       'lifecycle_manager_perception')
    assert manager['parameters'] == [{'autostart': True, 'node_names': ['costmap'],
                                      'bond_timeout': 0.0, **clock}]


@pytest.mark.parametrize('camera,sim', [('sim', 'true'), ('boat', 'false')])
def test_enabled_fusion_feeds_the_tracker_and_moves_the_depth_term(run, monkeypatch, camera, sim):
    fusion(run.module, monkeypatch, enabled=True)
    nodes = run(camera=camera, lidar='none', sim=sim)
    assert executables(nodes)[-5:-3] == ['lidar_fusion', 'object_tracker']
    fused, tracker = named(nodes, 'lidar_fusion'), named(nodes, 'object_tracker')
    assert fused['respawn'] is True and fused['respawn_delay'] == 1.0
    assert tracker['parameters'][-1] == {
        'observations_topic': '/perception/observations_fused', 'meas.depth_term': False}
    extra = fused['parameters'][2:]
    assert [p['points_transport'] for p in extra] == (['direct'] if sim == 'true' else [])


def test_fusion_is_off_by_default(run):
    assert 'lidar_fusion' not in executables(run(camera='sim', lidar='sim', sim='true'))


def test_the_zed_backend_reads_no_file_of_its_own(run):
    """zed_backend reads camera.yaml backend:, so it gets only the clock."""
    assert named(run(camera='boat'), 'zed_backend')['parameters'] == [{'use_sim_time': False}]
