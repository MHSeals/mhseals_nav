"""sensors.launch.py: the FCU, the camera, the lidar and the simulator's link, in the launch harness."""
from pathlib import Path
import re
import tempfile
import xml.etree.ElementTree as ET

from launch_harness import executables, harness, included, named, packages  # noqa: F401
from mhseals_nav import endpoint_configuration as endpoint
from mhseals_nav import mavros_configuration, odometry_configuration
from mhseals_nav.camera_configuration import resolve_camera
from mhseals_nav.layers import config_path, load_strict
from mhseals_nav.lidar_configuration import resolve_lidar
import pytest
import test_lidar_configuration as calibration
from test_lidar_configuration import overlay
from test_mavros_configuration import selected
import yaml

ROOT = Path(__file__).parents[1]
CONFIG = str(config_path())   # layers' lookup: the source tree here, the share when installed
FCU = ['mavros_node', 'mavros_odometry', 'heading_guard', 'mavros_setup']
CAMERA = ['relay', 'throttle', 'perception_overlay', 'image_capture']   # the wrapper include is not a Node
VIEWERS = ['perception_overlay', 'image_capture']
LIDAR = ['velodyne_driver_node', 'velodyne_transform_node', 'lidar_relay']
BRIDGE = ['default_server_endpoint', 'sim_pins_relay']


@pytest.fixture
def share(tmp_path):
    """Give the calibrated installed-share fixture (velodyne_pointcloud's VLP16 table)."""
    return calibration.share.__wrapped__(tmp_path)


@pytest.fixture
def run(harness, share, tmp_path, monkeypatch):  # noqa: F811
    """Start sensors.launch.py: the lidar resolved against the test share, no DDS address, FCU discovery
    under run.dev (empty, never this machine's /dev) and the smear off (the packaged default)."""
    monkeypatch.delenv('ASTRO_DDS_ADDRESS', raising=False)
    dev = tmp_path / 'dev'
    dev.mkdir()
    real = endpoint.discover_device
    monkeypatch.setattr(endpoint, 'discover_device', lambda strategy, _=None: real(strategy, dev))
    module = harness.load('sensors.launch.py')
    monkeypatch.setattr(module, 'resolve_lidar',
                        lambda *args, **kwargs: resolve_lidar(*args, share=share, **kwargs))
    module.smear_enabled = lambda: False

    def start(**arguments):
        return harness.run('sensors.launch.py', **arguments)
    start.harness, start.module, start.dev = harness, module, dev
    return start


def chosen(run, **fixed):
    """run with FIXED choices under the given arguments."""
    def start(**arguments):
        return run(**{**fixed, **arguments})
    start.harness, start.module, start.dev = run.harness, run.module, run.dev
    return start


@pytest.fixture
def fcu(run):
    return chosen(run, fcu='boat')


@pytest.fixture
def camera(run):
    return chosen(run, camera='boat')


@pytest.fixture
def lidar(run):
    return chosen(run, lidar='boat')


@pytest.fixture
def bridge(run):
    return chosen(run, fcu='sim', camera='sim', lidar='sim')


def layer(tmp_path, text, name='operator.yaml'):
    path = tmp_path / name
    path.write_text(text)
    return str(path)


@pytest.mark.parametrize('fcu', ['boat', 'sim', 'none'])
@pytest.mark.parametrize('camera', ['boat', 'sim', 'none'])
@pytest.mark.parametrize('lidar', ['boat', 'sim', 'none'])
def test_each_choice_starts_its_driver_and_any_sim_one_bridge(run, fcu, camera, lidar):
    records = run(fcu=fcu, camera=camera, lidar=lidar)
    sim = 'sim' in (fcu, camera, lidar)
    assert executables(records) == ((FCU if fcu == 'boat' else []) + (CAMERA if camera == 'boat' else [])
                                    + (LIDAR if lidar == 'boat' else []) + (BRIDGE if sim else [])
                                    + (VIEWERS if camera == 'sim' else []))
    assert ('zed_wrapper' in packages(records)) is (camera == 'boat')


def test_the_simulator_never_constructs_a_physical_driver(bridge):
    bridge.module.resolve_lidar = lambda *args, **kwargs: pytest.fail('resolved the physical lidar')
    bridge.module.resolve_camera = lambda *args, **kwargs: pytest.fail('resolved the ZED')
    assert executables(bridge(sim='true')) == BRIDGE + VIEWERS


def test_diagnostic_adds_host_diagnostic(run):
    assert executables(run(diagnostic='true')) == ['host_diagnostic']
    assert run() == []


@pytest.mark.parametrize('arguments', [
    {'fcu': 'sitl'}, {'camera': 'zed'}, {'lidar': 'velodyne'}, {'sim': 'yes'}, {'diagnostic': 'maybe'}])
def test_an_invalid_choice_fails_before_any_node(run, arguments):
    with pytest.raises(ValueError):
        run(**arguments)
    assert run.harness.built == []


def test_every_choice_defaults_to_none_and_every_layer_argument_to_empty(run):
    declared = run.harness.declared('sensors.launch.py')
    assert {key: declared[key] for key in ('fcu', 'camera', 'lidar', 'diagnostic', 'sim')} == {
        'fcu': 'none', 'camera': 'none', 'lidar': 'none', 'diagnostic': 'false', 'sim': 'false'}
    for name in (*mavros_configuration.ALIASES, *odometry_configuration.ALIASES,
                 *odometry_configuration.LAYER_ARGUMENTS, *endpoint.LAYER_ARGUMENTS, 'fcu_url', 'ros_ip',
                 'ros_port', 'lidar_params_file', 'lidar_deployment_file', 'lidar_required_frame',
                 'velodyne_ip', 'velodyne_port', 'camera_deployment_file', 'camera_startup_file',
                 'preview_rate'):
        assert declared[name] == '', name
    assert declared['gcs_url'] == endpoint.UNSET_GCS


# FCU (MAVROS)

def test_fcu_boat_is_mavros_its_relays_and_setup(fcu):
    nodes = fcu()
    assert executables(nodes) == FCU
    mavros = named(nodes, 'mavros_node')
    # An FCU reboot drops the USB device and MAVROS exits; it must come back.
    assert mavros['respawn'] is True and mavros['respawn_delay'] == 2.0
    assert mavros['parameters'][0] == str(ROOT / 'config/mavros.yaml')
    assert named(nodes, 'heading_guard')['respawn'] is True     # /imu/raw must come back if it dies
    assert named(nodes, 'mavros_odom_adapter')['executable'] == 'mavros_odometry'


@pytest.mark.parametrize('key,value,target', [
    ('mavros_velocity_source', 'fcu', 'velocity_source'),
    ('mavros_velocity_stddev', .8, 'velocity_stddev'),
    ('mavros_velocity_max_age', 2.3, 'gps_velocity_max_age'),
    ('mavros_velocity_min_stddev', .2, 'gps_velocity_min_stddev'),
    ('mavros_velocity_no_fix_stddev', 3., 'velocity_stddev_nofix'),
    ('mavros_velocity_min_fix_type', 5, 'gps_velocity_min_fix_type'),
    ('mavros_velocity_max_acc', .5, 'gps_velocity_max_acc'),
])
def test_each_odometry_yaml_field_reaches_the_adapter(fcu, tmp_path, key, value, target):
    nodes = fcu(odometry_startup_file=layer(tmp_path, f'{key}: {value}\n'))
    assert named(nodes, 'mavros_odom_adapter')['parameters'][0][target] == value


# MAVROS message rates (mavros_setup)

@pytest.mark.parametrize('selection', ['', '/missing/rates.yaml', 'invalid'])
def test_a_bad_rate_selection_fails_before_mavros_setup(fcu, tmp_path, selection):
    if selection == 'invalid':
        selection = layer(tmp_path, 'mavros_setup: []', 'invalid.yaml')
    with pytest.raises((ValueError, OSError)):
        fcu(mavros_setup_params_file=selection)
    assert 'mavros_setup' not in executables(fcu.harness.built)


def test_an_invalid_rate_alias_fails_before_mavros_setup(fcu, tmp_path):
    with pytest.raises(ValueError):
        fcu(mavros_setup_params_file=selected(tmp_path, ['31:7']), mavros_imu_rate='nan')
    assert 'mavros_setup' not in executables(fcu.harness.built)


@pytest.mark.parametrize('alias,ids', list(mavros_configuration.ALIASES.items()))
def test_every_rate_alias_overrides_its_messages_and_unset_keeps_them(fcu, tmp_path, alias, ids):
    rates = selected(tmp_path, ['33:7', '30:8', '31:9', '24:4', '65:6'])

    def requested(**arguments):
        setup = named(fcu(mavros_setup_params_file=rates, **arguments), 'mavros_setup')
        assert setup['parameters'][0] == rates
        return dict(entry.split(':') for entry in setup['parameters'][1]['message_rates'])
    before = requested()
    assert requested(**{alias: '13.5'}) == dict(before, **{str(i): '13.5' for i in ids})


# FCU endpoint (MAVROS)

@pytest.mark.parametrize('data,sim,context,expected', [
    ({'fcu_url': 'tcp://explicit:9000'}, False, 'standalone', 'tcp://explicit:9000'),
    ({'simulation_fcu_url': 'tcp://simulation:9001'}, True, 'standalone',
     'tcp://simulation:9001'),
    ({'serial_fallback': '/dev/selected'}, False, 'standalone',
     'serial:///dev/selected:115200'),
    ({'contexts': {'standalone': {'baud': 70000}}}, False, 'standalone',
     'serial:///dev/ttyACM0:70000'),
    ({'contexts': {'full_robot': {'baud': 70001}}}, False, 'full_robot',
     'serial:///dev/ttyACM0:70001'),
    ({'contexts': {'tui': {'baud': 70002}}}, False, 'tui', 'serial:///dev/ttyACM0:70002'),
])
def test_each_fcu_yaml_field_reaches_mavros(fcu, tmp_path, data, sim, context, expected):
    """Endpoint selection owns the FCU URL without opening the chosen transport."""
    nodes = fcu(endpoint_startup_file=layer(tmp_path, yaml.safe_dump(data)),
                endpoint_context=context, sim=str(sim).lower())
    parameters = named(nodes, 'mavros_node')['parameters'][1]
    assert parameters['fcu_url'] == expected
    assert parameters['use_sim_time'] is sim


def test_the_fcu_and_gcs_arguments_win_over_the_yaml(fcu):
    parameters = named(fcu(fcu_url='udp://:14540@', gcs_url=''), 'mavros_node')['parameters'][1]
    assert (parameters['fcu_url'], parameters['gcs_url']) == ('udp://:14540@', '')


@pytest.mark.parametrize('context', endpoint.CONTEXTS)
def test_each_context_can_disable_the_gcs(fcu, tmp_path, context):
    operator = layer(tmp_path, yaml.safe_dump({'contexts': {context: {'gcs_url': ''}}}))
    nodes = fcu(endpoint_startup_file=operator, endpoint_context=context, sim='true')
    assert named(nodes, 'mavros_node')['parameters'][1]['gcs_url'] == ''


@pytest.mark.parametrize('context', endpoint.CONTEXTS)
def test_each_context_discovery_strategy_finds_its_device(fcu, tmp_path, context):
    operator = layer(tmp_path, yaml.safe_dump({'contexts': {context: {
        'discovery': 'tui_stable_hints'}}}))
    (fcu.dev / 'ttyUSB0').touch()
    nodes = fcu(endpoint_startup_file=operator, endpoint_context=context)
    assert named(nodes, 'mavros_node')['parameters'][1]['fcu_url'] == (
        f'serial://{fcu.dev}/ttyUSB0:' + str(endpoint.resolve_endpoints(
            operator_file=operator, context=context).values['contexts'][context]['baud']))


@pytest.mark.parametrize('text', [
    'unity: {port: false}\n',   # an unrelated late field still blocks the endpoint
    "fcu_url: 'tcp://host:１２３４'\n", "fcu_url: 'serial:///dev/ttyACM0:５７６００'\n",
    "fcu_url: 'udp://@host:14550/?ids=１,２'\n"])
def test_an_invalid_endpoint_layer_fails_before_mavros(fcu, tmp_path, text):
    with pytest.raises(ValueError):
        fcu(endpoint_startup_file=layer(tmp_path, text), sim='true')
    assert fcu.harness.built == []


# Camera

def test_the_wrapper_include_loads_our_files_and_publishes_no_pose_tf(camera):
    (include,) = [r for r in camera() if r.kind == 'IncludeLaunchDescription']
    assert packages([include]) == {'zed_wrapper'}
    name, passed = included(include)
    assert name == 'zed_camera.launch.py'
    for key in ('publish_tf', 'publish_map_tf', 'publish_imu_tf'):
        assert passed[key] == 'false'
    assert passed['publish_urdf'] == 'true'
    assert (passed['camera_name'], passed['camera_model']) == ('front', 'zed2i')
    assert passed['ros_params_override_path'] == CONFIG + '/zed_boat.yaml'
    assert passed['custom_object_detection_config_path'] == (
        CONFIG + '/custom_object_detection.yaml')
    # The model from this package's share, never a home path.
    assert passed['param_overrides'] == (
        'object_detection.custom_onnx_file:=' + CONFIG + '/epoch60.onnx')


def wrapper_arguments():
    try:
        from ament_index_python.packages import get_package_share_directory
        source = Path(get_package_share_directory('zed_wrapper'),
                      'launch/zed_camera.launch.py').read_text()
    except Exception:
        pytest.skip('zed_wrapper is not installed')
    return set(re.findall(r"DeclareLaunchArgument\(\s*'(\w+)'", source))


def test_the_wrapper_include_passes_only_arguments_the_wrapper_declares(camera):
    (include,) = [r for r in camera() if r.kind == 'IncludeLaunchDescription']
    assert set(included(include)[1]) <= wrapper_arguments()


def test_the_camera_scope_uses_the_large_frame_profile_as_is_without_an_address(camera):
    records = camera()
    camera = [r for r in records if r.kind == 'IncludeLaunchDescription'
              or r.get('package') == 'topic_tools' or r.get('executable') in VIEWERS]
    assert len(camera) == 5
    profile = CONFIG + '/camera_dds.xml'
    assert all(r.env == {'FASTRTPS_DEFAULT_PROFILES_FILE': profile,
                         'FASTDDS_DEFAULT_PROFILES_FILE': profile} for r in camera)
    assert all(r.env == {} for r in records if r not in camera)   # the scope ends with the camera


def test_the_camera_profile_whitelists_the_boat_address_and_loopback(camera, monkeypatch):
    monkeypatch.setenv('ASTRO_DDS_ADDRESS', '192.168.8.20')
    env = named(camera(), 'front_info_relay').env
    pinned = env['FASTRTPS_DEFAULT_PROFILES_FILE']
    assert env['FASTDDS_DEFAULT_PROFILES_FILE'] == pinned != CONFIG + '/camera_dds.xml'
    ns = '{%s}' % camera.module.FASTDDS_NS
    udp = [d for d in ET.parse(pinned).iter(ns + 'transport_descriptor')
           if d.findtext(ns + 'type') == 'UDPv4']
    assert udp
    for descriptor in udp:
        assert [a.text for a in descriptor.iter(ns + 'address')] == ['192.168.8.20', '127.0.0.1']
        assert descriptor.findtext(ns + 'maxMessageSize') == '1400'
    Path(pinned).unlink()


def test_the_boat_relays_are_named_lazy_and_carry_no_raw_images(camera):
    rate = resolve_camera().preview_rate
    relays = {r['name']: (r['executable'], r['arguments'], r['parameters'])
              for r in camera() if r.get('package') == 'topic_tools'}
    assert relays == {
        'front_info_relay': ('relay', [
            '/front/zed_node/rgb/color/rect/camera_info', '/front_camera/camera_info'],
            [{'lazy': True}]),
        'front_preview_throttle': ('throttle', [
            'messages', '/front/zed_node/rgb/color/rect/image/compressed', str(rate),
            '/front_camera/preview/compressed'], [{'lazy': True}]),
    }


@pytest.mark.parametrize('stage,hz', [('package', None), ('deployment', 4), ('operator', 5),
                                      ('alias', 6)])
def test_each_camera_layer_reaches_the_throttle(camera, tmp_path, stage, hz):
    arguments = {}
    for key, value in (('deployment', 4), ('operator', 5)):
        path = tmp_path / f'{key}.yaml'
        path.write_text(f'tune: {{preview_rate: {value}}}\n')
        if ['package', 'deployment', 'operator', 'alias'].index(stage) >= (
                1 if key == 'deployment' else 2):
            arguments[f'camera_{"startup" if key == "operator" else key}_file'] = str(path)
    if stage == 'alias':
        arguments['preview_rate'] = '6'
    throttle = named(camera(**arguments), 'front_preview_throttle')
    expected = resolve_camera().preview_rate if hz is None else float(hz)
    assert throttle['arguments'][2] == str(expected)


@pytest.mark.parametrize('raw', [
    'preview_rate: false', 'preview_rate: .nan', 'preview_rate: 2\npreview_rate: 3',
    'unknown: 2', 'missing'])
def test_an_invalid_camera_layer_builds_nothing_and_writes_no_dds_profile(
        camera, tmp_path, monkeypatch, raw):
    monkeypatch.setenv('ASTRO_DDS_ADDRESS', '192.168.8.20')
    path = tmp_path / 'bad.yaml'
    if raw != 'missing':
        path.write_text(raw)
    written = []
    monkeypatch.setattr(tempfile, 'mkstemp', lambda *a, **kw: written.append(1) or pytest.fail(
        'wrote a DDS profile'))
    with pytest.raises((ValueError, OSError)):
        camera(camera_startup_file=str(path), preview_rate='9')
    assert camera.harness.built == [] and written == []


# Lidar

def physical(records):
    return [r for r in records if r.get('package') in ('velodyne_driver', 'velodyne_pointcloud')]


def test_the_velodyne_pair_shares_the_resolved_model_frame_and_address(lidar, share):
    resolved = resolve_lidar(share=share, overrides={'velodyne_ip': '10.2.3.4'})
    records = lidar(velodyne_ip='10.2.3.4')
    driver, transform = physical(records)
    assert driver['parameters'] == [resolved['driver']]
    assert transform['parameters'] == [resolved['transform']]
    assert driver['parameters'][0]['device_ip'] == '10.2.3.4'
    assert driver['parameters'][0]['model'] == transform['parameters'][0]['model'] == 'VLP16'
    assert driver['parameters'][0]['frame_id'] == transform['parameters'][0]['frame_id'] == (
        'lidar_link')
    large = CONFIG + '/fastdds_large_data.xml'
    for node in (driver, transform):   # TF and odometry keep the default transport
        assert node['additional_env'] == {'FASTRTPS_DEFAULT_PROFILES_FILE': large,
                                          'FASTDDS_DEFAULT_PROFILES_FILE': large}
    assert transform['remappings'] == [('velodyne_points', '/points')]
    assert 'additional_env' not in named(records, 'lidar_relay')


def test_the_lidar_frame_is_sensor_local_but_a_required_frame_refuses(lidar, tmp_path):
    """The robot's URDF cannot silently diverge from the cloud's frame."""
    selected = overlay(tmp_path, {'frame': 'custom_lidar'})
    own = physical(lidar(lidar_params_file=selected))
    assert all(n['parameters'][0]['frame_id'] == 'custom_lidar' for n in own)
    lidar.harness.built.clear()
    with pytest.raises(ValueError, match='URDF'):
        lidar(lidar_params_file=selected, lidar_required_frame='lidar_link')
    assert lidar.harness.built == []
    assert '<child link="lidar_link"/>' in (
        ROOT / 'description/blastoise/blastoise.xacro').read_text()


@pytest.mark.parametrize('selection', ['missing', 'invalid', 'duplicate'])
def test_an_invalid_lidar_selection_fails_before_any_node(lidar, tmp_path, selection):
    path = tmp_path / selection
    if selection != 'missing':
        path.write_text('driver: []' if selection == 'invalid' else 'driver: {rpm: 1, rpm: 2}')
    with pytest.raises((OSError, ValueError)):
        lidar(lidar_params_file=str(path))
    assert lidar.harness.built == []


@pytest.mark.parametrize('patch', [
    {'endpoint': {'port': 0}}, {'endpoint': {'ip': 'invalid'}}, {'model': 'HDL64'},
    {'frame': ''}, {'calibration': {'file': 17}}])
def test_a_masked_invalid_deployment_layer_fails_before_any_node(lidar, tmp_path, patch):
    with pytest.raises(ValueError):
        lidar(lidar_deployment_file=overlay(tmp_path, patch),
              lidar_params_file=str(ROOT / 'config/lidar.yaml'))
    assert lidar.harness.built == []


def test_a_corrupt_calibration_fails_before_any_node(lidar, share):
    (share('velodyne_pointcloud') / 'params/VLP16db.yaml').write_text('lasers: []')
    with pytest.raises(ValueError):
        lidar()
    assert lidar.harness.built == []


@pytest.mark.parametrize('choice', ['sim', 'none'])
def test_an_unused_lidar_selection_is_never_read(run, choice):
    run.module.resolve_lidar = lambda *args, **kwargs: pytest.fail('resolved the unused lidar')
    run(lidar=choice, lidar_params_file='/missing')


# The simulator's link

@pytest.mark.parametrize('data,expected', [
    ({'unity': {'ip': '0.0.0.0'}}, {'ROS_IP': '0.0.0.0', 'ROS_TCP_PORT': 6767}),
    ({'unity': {'port': 7999}}, {'ROS_IP': '127.0.0.1', 'ROS_TCP_PORT': 7999}),
])
def test_unity_yaml_reaches_the_endpoint_typed(bridge, tmp_path, data, expected):
    operator = tmp_path / 'endpoint.yaml'
    operator.write_text(yaml.safe_dump(data))
    endpoint = named(bridge(endpoint_startup_file=str(operator)), 'default_server_endpoint')
    assert endpoint['executable'] == 'default_server_endpoint'
    assert endpoint['parameters'] == [expected]
    assert type(endpoint['parameters'][0]['ROS_TCP_PORT']) is int


def test_the_port_argument_wins_over_the_yaml(bridge):
    """crane_ml passes each instance's endpoint port as ros_port."""
    endpoint = named(bridge(ros_port='10001'), 'default_server_endpoint')
    assert endpoint['parameters'][0]['ROS_TCP_PORT'] == 10001


@pytest.mark.parametrize('enabled', [True, False])
def test_the_smear_moves_the_simulated_cloud_and_spreads_it(bridge, enabled):
    bridge.module.smear_enabled = lambda: enabled
    nodes = bridge()
    endpoint = named(nodes, 'default_server_endpoint')
    if enabled:
        assert endpoint['remappings'] == [('/points', '/points/instant')]
        assert executables(nodes) == ['default_server_endpoint', 'sim_pins_relay', 'lidar_smear'] + VIEWERS
    else:
        assert endpoint['remappings'] == []
        assert executables(nodes) == ['default_server_endpoint', 'sim_pins_relay'] + VIEWERS


def test_the_smear_switch_is_config_lidar_yaml(harness):  # noqa: F811
    path = ROOT / 'config/lidar.yaml'
    packaged = bool(load_strict(path.read_text(), path)['tune']['smear'])
    assert harness.load('sensors.launch.py').smear_enabled() is packaged


def test_the_overlay_and_capture_read_the_zed_jpeg_on_the_boat_and_the_raw_image_in_sim(camera, run):
    boat = {r['executable']: r['parameters'][0] for r in camera() if r.get('executable') in VIEWERS}
    image = {'image_topic': '/front/zed_node/rgb/color/rect/image/compressed', 'image_compressed': True,
             'use_sim_time': False}
    assert boat == {'image_capture': image, 'perception_overlay': {
        **image, 'camera_info_topic': '/front/zed_node/rgb/color/rect/camera_info'}}
    sim = {r['executable']: r['parameters'][0] for r in run(camera='sim', sim='true')
           if r.get('executable') in VIEWERS}
    image = {'image_topic': '/front_camera/rgb/image', 'image_compressed': False, 'use_sim_time': True}
    assert sim == {'image_capture': image,
                   'perception_overlay': {**image, 'camera_info_topic': '/front_camera/camera_info'}}
