"""Localization: where the boat is. The robot TF, the two EKFs and navsat_transform.

ros2 launch mhseals_nav localization.launch.py [fcu:=boat|sim|none] [sim:=true]

The EKFs read /odom/mavros, /imu/raw and /gps/fix (sensors.launch.py's MAVROS, or the simulator). With
fcu:=boat they wait ekf_delay_included (config/odometry_startup.yaml) for MAVROS to connect; else
ekf_delay_standalone. ~/.config/mhseals/ekf.yaml (ekf_overlay_file) overrides the EKF configs per node.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node

from mhseals_nav import odometry_configuration
from mhseals_nav.layers import SIM_ENV, boolean, config_path, package_path
from mhseals_nav.localization_configuration import compile_localization
from mhseals_nav.robot_geometry import description_xml

FCUS = ('boat', 'sim', 'none')


def arguments():
    """(name, default, description) of every argument; empty strings inherit the YAML layers."""
    config = str(config_path())
    found = [
        ('fcu', 'none', 'Flight controller (sensors.launch.py): boat waits for MAVROS to connect'),
        ('sim', EnvironmentVariable(SIM_ENV, default_value='false'),
         f'Use the simulator clock; default ${SIM_ENV}, else false'),
        ('urdf_file', str(package_path('description', 'blastoise', 'blastoise.xacro')),
         'Robot description (.xacro or .urdf)'),
        ('ekf_local_config_file', f'{config}/ekf_local.yaml', 'Local EKF (odom -> base_link)'),
        ('ekf_global_config_file', f'{config}/ekf_global.yaml', 'Global EKF (map -> odom)'),
        ('navsat_transform_config_file', f'{config}/navsat_transform.yaml', 'navsat_transform'),
        ('ekf_overlay_file', '', 'Per-node EKF overrides; empty uses ~/.config/mhseals/ekf.yaml if present'),
    ]
    found += [(name, '', 'Override of config/odometry_startup.yaml; empty inherits it')
              for name in (*odometry_configuration.ALIASES, *odometry_configuration.LAYER_ARGUMENTS)]
    return found


def value(context, name):
    return LaunchConfiguration(name).perform(context)


def odometry(context):
    """The odometry layers; the EKF delay context follows the FCU (MAVROS needs time to connect)."""
    fcu = value(context, 'fcu')
    if fcu not in FCUS:
        raise ValueError(f'fcu must be one of {", ".join(FCUS)}, not {fcu!r}')
    return odometry_configuration.resolve_odometry(
        deployment_file=value(context, 'odometry_deployment_file'),
        operator_file=value(context, 'odometry_startup_file'),
        aliases={key: value(context, key) for key in odometry_configuration.ALIASES},
        context='included' if fcu == 'boat' else 'standalone')


def description_node(context, settings, sim):
    """robot_state_publisher: base_link -> every sensor frame, from the xacro (the vessel's lidar mount wins)."""
    path = value(context, 'urdf_file')
    extension = os.path.splitext(path.lower())[1]
    if extension == '.xacro':
        description = description_xml(path)
    elif extension == '.urdf':
        with open(path) as handle:
            description = handle.read()
    else:
        raise ValueError(f'urdf_file: a .xacro or .urdf, not {path}')
    return Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
                parameters=[{'robot_description': description, 'use_sim_time': sim,
                             'publish_frequency': settings.values['robot_state_publish_frequency']}])


def ekf_nodes(context, settings, sim):
    """navsat_transform, then the local (odom -> base_link) and global (map -> odom) EKFs."""
    bases = {name: value(context, argument) for name, argument in (
        ('ekf_local', 'ekf_local_config_file'), ('ekf_global', 'ekf_global_config_file'),
        ('navsat_transform', 'navsat_transform_config_file'))}
    compiled = compile_localization(bases, value(context, 'ekf_overlay_file'), sim)

    def node(name, executable, remappings):
        return Node(package='robot_localization', executable=executable, name=name, output='screen',
                    parameters=[compiled.parameters(name)], remappings=remappings)

    navsat = node('navsat_transform', 'navsat_transform_node', [
        ('imu', '/imu/raw'), ('imu/data', '/imu/raw'),   # the ROS 2 subscription name, and the ROS 1 one
        ('gps/fix', '/gps/fix'),
        ('odometry/filtered', '/odom/global'),   # the standard dual-EKF flow: global feeds navsat
        ('odometry/gps', '/odom/gps')])
    filters = [node('ekf_local', 'ekf_node', [('odometry/filtered', '/odom/local')]),
               node('ekf_global', 'ekf_node', [('odometry/filtered', '/odom/global')])]
    if settings.delay <= 0:
        return [navsat, *filters]
    return [navsat, TimerAction(period=settings.delay, actions=filters)]


def nodes(context):
    settings = odometry(context)   # every layer is checked before any node is built
    sim = boolean(value(context, 'sim'))
    return [description_node(context, settings, sim), *ekf_nodes(context, settings, sim)]


def generate_launch_description():
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=default, description=text)
          for name, default, text in arguments()],
        OpaqueFunction(function=nodes),
    ])
