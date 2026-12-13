"""Sensors: the drivers, and the simulator's link where it stands in for them.

ros2 launch mhseals_nav sensors.launch.py [fcu:=boat|sim|none] [camera:=boat|sim|none] [lidar:=boat|sim|none]

fcu     boat  MAVROS, its relays (/odom/mavros, /imu/raw, /gps/fix) and the message-rate setup;
              with sim:=true, ArduPilot SITL
camera  boat  the ZED wrapper (its own detector) with named lazy relays, on the large-frame DDS profile;
              boat and sim: perception_overlay and image_capture (both idle until used)
lidar   boat  the Velodyne driver pair on the large-data transport, and lidar_relay onto /points
sim (any of them): the Unity ROS-TCP endpoint publishes the sensors instead (once); with config/lidar.yaml
tune.smear, lidar_smear spreads each instantaneous scan over a VLP16 sweep (/points/instant -> /points).
diagnostic:=true adds host_diagnostic (this computer's temperature, power mode and disk on /diagnostics).
Every choice defaults to none: a computer's own choices are bringup's (config/devices/<role>.yaml).
"""
import os
import tempfile
import xml.etree.ElementTree as ET

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction, SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from mhseals_nav import endpoint_configuration, mavros_configuration, odometry_configuration
from mhseals_nav.camera_configuration import resolve_camera
from mhseals_nav.layers import SIM_ENV, boolean, config_path, load_strict
from mhseals_nav.lidar_configuration import resolve_lidar

CHOICES = ('boat', 'sim', 'none')
SIM_IMAGE, SIM_INFO = '/front_camera/rgb/image', '/front_camera/camera_info'
FASTDDS_NS = 'http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles'


def arguments():
    """(name, default, description) of every argument; empty strings inherit the YAML layers."""
    config = str(config_path())
    found = [
        ('fcu', 'none', 'Flight controller: boat (MAVROS), sim or none'),
        ('camera', 'none', 'Camera: boat (the ZED), sim or none'),
        ('lidar', 'none', 'Lidar: boat (the Velodyne), sim or none'),
        ('diagnostic', 'false', "Also publish this computer's health (host_diagnostic)"),
        ('sim', EnvironmentVariable(SIM_ENV, default_value='false'),
         f'Use the simulator clock; default ${SIM_ENV}, else false'),
        # FCU
        ('mavros_params_file', f'{config}/mavros.yaml', 'MAVROS parameters'),
        ('mavros_setup_params_file', f'{config}/mavros_setup.yaml', 'FCU message rates requested on connect'),
        ('fcu_url', '', 'FCU connection URL; empty finds the Cube (config/endpoint_startup.yaml)'),
        ('gcs_url', endpoint_configuration.UNSET_GCS, 'Ground control URL; empty disables it'),
        ('endpoint_context', 'standalone', 'Endpoint discovery context in config/endpoint_startup.yaml'),
        # Camera
        ('camera_name', 'front', 'ZED namespace; topics are /<camera_name>/zed_node/*'),
        ('camera_model', 'zed2i', 'ZED model'),
        ('preview_rate', '', 'Preview throttle rate; empty inherits config/camera.yaml'),
        ('camera_deployment_file', '', 'Camera YAML deployment layer'),
        ('camera_startup_file', '', 'Camera YAML operator layer'),
        # Lidar
        ('lidar_params_file', '', 'Lidar YAML over the package and deployment layers'),
        ('lidar_deployment_file', '', 'Lidar YAML deployment layer'),
        ('lidar_required_frame', '', 'Frame the lidar must publish in; empty: no check'),
        ('velodyne_ip', '', 'Lidar address; empty inherits the YAML layers, then the vessel profile'),
        ('velodyne_port', '', 'Lidar UDP port; empty inherits the YAML layers'),
        # Simulator endpoint
        ('ros_ip', '', 'Endpoint address; empty inherits config/endpoint_startup.yaml'),
        ('ros_port', '', 'Endpoint port; empty inherits config/endpoint_startup.yaml'),
    ]
    found += [(name, '', 'Override of config/mavros_setup.yaml; empty inherits it')
              for name in mavros_configuration.ALIASES]
    found += [(name, '', 'Override of config/odometry_startup.yaml; empty inherits it')
              for name in (*odometry_configuration.ALIASES, *odometry_configuration.LAYER_ARGUMENTS)]
    found += [(name, '', 'Endpoint YAML layer') for name in endpoint_configuration.LAYER_ARGUMENTS]
    return found


def value(context, name):
    return LaunchConfiguration(name).perform(context)


def choice(context, name):
    found = value(context, name)
    if found not in CHOICES:
        raise ValueError(f'{name} must be one of {", ".join(CHOICES)}, not {found!r}')
    return found


# FCU

def fcu_nodes(context, sim):
    """MAVROS, the topic relays and the message-rate setup."""
    settings = odometry_configuration.resolve_odometry(
        deployment_file=value(context, 'odometry_deployment_file'),
        operator_file=value(context, 'odometry_startup_file'),
        aliases={key: value(context, key) for key in odometry_configuration.ALIASES})
    parameters, _ = endpoint_configuration.from_launch(context).mavros_parameters(sim)
    setup_file = value(context, 'mavros_setup_params_file')
    rates = mavros_configuration.resolve_setup(
        setup_file, {name: value(context, name) for name in mavros_configuration.ALIASES})
    return [
        # An FCU reboot drops the USB device and MAVROS exits; mavros_setup re-requests the rates when
        # the respawned node reconnects.
        Node(package='mavros', executable='mavros_node', output='screen', respawn=True,
             respawn_delay=2.0, parameters=[value(context, 'mavros_params_file'), parameters]),
        # MAVROS plugins are nodes of their own and ignore remappings, so the relays give the stack its
        # stable topics. The adapter reads global_position (ArduPilot's local_position odometry stays
        # silent), rotates by the FCU attitude, fills the covariance and republishes the fix as /gps/fix.
        Node(package='mhseals_nav', executable='mavros_odometry', name='mavros_odom_adapter',
             output='screen', parameters=[settings.adapter_parameters]),
        # /mavros/imu/data -> /imu/raw, the heading held on the gyro while thrust current bends
        # the compass (heading_guard.py). Respawned: every EKF needs /imu/raw.
        Node(package='mhseals_nav', executable='heading_guard', name='heading_guard',
             output='screen', respawn=True, respawn_delay=1.0,
             parameters=[settings.guard_parameters]),
        Node(package='mhseals_nav', executable='mavros_setup', name='mavros_setup', output='screen',
             parameters=[setup_file, rates]),
    ]


# Camera

def pinned_profile(profile, address):
    """The profile itself, or a temp copy whose UDPv4 transport uses only `address` and loopback.

    Same pin as ros_net in astro_dock's dev.bashrc: without it Fast DDS advertises docker0 and other
    interfaces, and discovery works while data goes nowhere.
    """
    if not address:
        return profile
    ET.register_namespace('', FASTDDS_NS)
    tree = ET.parse(profile)
    for udp in tree.iter(f'{{{FASTDDS_NS}}}transport_descriptor'):
        if udp.findtext(f'{{{FASTDDS_NS}}}type') == 'UDPv4':
            allowed = ET.SubElement(udp, f'{{{FASTDDS_NS}}}interfaceWhiteList')
            # Loopback too, as ros_net does: same-host peers on the default profile announce
            # 127.0.0.1 and are unreachable without it.
            for allow in (address, '127.0.0.1'):
                ET.SubElement(allowed, f'{{{FASTDDS_NS}}}address').text = allow
    descriptor, path = tempfile.mkstemp(prefix='camera_dds_', suffix='.xml')
    os.close(descriptor)
    tree.write(path, xml_declaration=True, encoding='UTF-8')
    return path


def relay(name, executable, arguments):
    """A topic_tools relay that idles until someone subscribes."""
    return Node(package='topic_tools', executable=executable, name=name, arguments=arguments,
                parameters=[{'lazy': True}], output='screen')


def camera_relays(camera_name, preview_rate):
    """The canonical /<camera_name>_camera/* topics; consumers never bind to the wrapper's names."""
    zed, out = f'/{camera_name}/zed_node', f'/{camera_name}_camera'
    return [relay(f'{camera_name}_info_relay', 'relay',
                  [f'{zed}/rgb/color/rect/camera_info', f'{out}/camera_info']),
            relay(f'{camera_name}_preview_throttle', 'throttle',
                  ['messages', f'{zed}/rgb/color/rect/image/compressed', str(preview_rate),
                   f'{out}/preview/compressed'])]


def camera_viewers(image_topic, compressed, info_topic, sim=False):
    """The detection overlay (/perception/overlay/compressed) and the dataset image capture.

    Both idle until used: the overlay subscribes to the camera only while someone watches its output,
    image_capture only while `astro images start` has it capturing. Detections come from whatever backend
    publishes /perception/observations (the ZED's model on the boat, ground truth in sim).
    """
    common = {'image_topic': image_topic, 'image_compressed': compressed, 'use_sim_time': sim}
    return [Node(package='mhseals_nav', executable='perception_overlay', output='screen',
                 parameters=[{**common, 'camera_info_topic': info_topic}]),
            Node(package='mhseals_nav', executable='image_capture', output='screen',
                 parameters=[common])]


def zed_camera(context):
    """The ZED wrapper and its relays, in a scope with the large-frame DDS profile (camera only)."""
    settings = resolve_camera(deployment_file=value(context, 'camera_deployment_file'),
                              operator_file=value(context, 'camera_startup_file'),
                              preview_rate=value(context, 'preview_rate'))
    profile = pinned_profile(str(config_path('camera_dds.xml')), os.environ.get('ASTRO_DDS_ADDRESS'))
    camera_name = value(context, 'camera_name')
    wrapper = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([FindPackageShare('zed_wrapper'), '/launch/zed_camera.launch.py']),
        launch_arguments={
            'camera_model': value(context, 'camera_model'), 'camera_name': camera_name,
            # The EKFs and the robot description own every TF edge but the wrapper's static camera subtree.
            'publish_tf': 'false', 'publish_map_tf': 'false', 'publish_imu_tf': 'false',
            'publish_urdf': 'true',
            'custom_object_detection_config_path': str(config_path('custom_object_detection.yaml')),
            'ros_params_override_path': str(config_path('zed_boat.yaml')),
            # The model ships in this package's share, wherever it is installed.
            'param_overrides': f'object_detection.custom_onnx_file:={config_path("epoch60.onnx")}',
        }.items())
    return [GroupAction(scoped=True, actions=[
        SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', profile),
        SetEnvironmentVariable('FASTDDS_DEFAULT_PROFILES_FILE', profile),
        wrapper, *camera_relays(camera_name, settings.preview_rate),
        *camera_viewers(f'/{camera_name}/zed_node/rgb/color/rect/image/compressed', True,
                        f'/{camera_name}/zed_node/rgb/color/rect/camera_info')])]


# Lidar

def large_data_env():
    """The Velodyne pair's transport (config/fastdds_large_data.xml); TF and odometry keep the default."""
    profile = str(config_path('fastdds_large_data.xml'))
    return {'FASTRTPS_DEFAULT_PROFILES_FILE': profile, 'FASTDDS_DEFAULT_PROFILES_FILE': profile}


def velodyne(context):
    """The driver and pointcloud pair (address, model and rpm from the vessel profile) and lidar_relay."""
    lidar = resolve_lidar(value(context, 'lidar_params_file'), value(context, 'lidar_deployment_file'),
                          {name: value(context, name) for name in ('velodyne_ip', 'velodyne_port')},
                          required_frame=value(context, 'lidar_required_frame'))
    return [Node(package='velodyne_driver', executable='velodyne_driver_node', name='velodyne_driver',
                 output='screen', additional_env=large_data_env(), parameters=[lidar['driver']]),
            Node(package='velodyne_pointcloud', executable='velodyne_transform_node',
                 name='velodyne_transform', output='screen', additional_env=large_data_env(),
                 parameters=[lidar['transform']], remappings=[('velodyne_points', '/points')]),
            # One reliable /points writer on the default transport, downsampled, for Nav2 and RViz.
            Node(package='mhseals_nav', executable='lidar_relay', output='screen')]


# Simulator

def smear_enabled():
    """config/lidar.yaml tune.smear (default off)."""
    path = config_path('lidar.yaml')
    return bool(load_strict(path.read_text(), path)['tune']['smear'])


def sim_bridge(context):
    """The Unity ROS-TCP endpoint, the thruster pin relay, and lidar_smear when config/lidar.yaml asks for it."""
    smear = smear_enabled()
    endpoint = Node(package='ros_tcp_endpoint', executable='default_server_endpoint', output='screen',
                    parameters=[endpoint_configuration.from_launch(context).unity_parameters],
                    remappings=[('/points', '/points/instant')] if smear else [])
    # The thrusters' virtual pins as the sim's pulses while drive is down (astro tether test thrusters ...).
    relay = Node(package='mhseals_hardware', executable='sim_pins_relay', output='screen',
                 parameters=[{'use_sim_time': boolean(value(context, 'sim'))}])
    return [endpoint, relay, *([Node(package='mhseals_nav', executable='lidar_smear', output='screen')]
                               if smear else [])]


def nodes(context):
    chosen = {name: choice(context, name) for name in ('fcu', 'camera', 'lidar')}
    sim = boolean(value(context, 'sim'))
    diagnostic = boolean(value(context, 'diagnostic'))
    found = fcu_nodes(context, sim) if chosen['fcu'] == 'boat' else []
    found += zed_camera(context) if chosen['camera'] == 'boat' else []
    found += velodyne(context) if chosen['lidar'] == 'boat' else []
    found += sim_bridge(context) if 'sim' in chosen.values() else []
    # The sim camera's raw image (crane's /front_camera/rgb/image) under the overlay and the capture.
    found += camera_viewers(SIM_IMAGE, False, SIM_INFO, sim) if chosen['camera'] == 'sim' else []
    if diagnostic:
        found.append(Node(package='mhseals_nav', executable='host_diagnostic', output='screen'))
    return found


def generate_launch_description():
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=default, description=text)
          for name, default, text in arguments()],
        OpaqueFunction(function=nodes),
    ])
