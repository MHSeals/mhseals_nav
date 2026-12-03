"""Perception: what is around the boat. The object tracker and the perception costmap; no drivers.

ros2 launch mhseals_nav perception.launch.py [camera:=boat|sim|none] [lidar:=boat|sim|none] [sim:=true]

The sensors (sensors.launch.py) publish the camera's detections and /points; camera picks the backend that
turns detections into observations (boat: zed_backend, sim: sim_backend, none: no backend), and any lidar
adds /perception/nearby (/points by sector). The tracker, lidar_fusion (config/lidar_fusion.yaml), the
costmap (/perception/costmap, the only way the lidar reaches Nav2) and nearest_obstacle always run.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node

from mhseals_nav.layers import SIM_ENV, boolean, config_path
from mhseals_nav.yaml_params import footprint, hull, params_file

CHOICES = ('boat', 'sim', 'none')
BACKENDS = {'boat': ('zed_backend', None), 'sim': ('sim_backend', 'sim_backend.yaml')}   # (node, params)
# Sim: /points on the default graph, the camera's body-axes link and its camera_info; crane's IMU runs at
# 19-20 Hz, healthy next to the 4 Hz FCU stream the attitude gate is for.
SIM_FUSION = {'points_transport': 'direct', 'camera_axes': 'body',
              'camera_info_topic': '/front_camera/camera_info', 'attitude_min_hz': 15.0}

ARGUMENTS = [
    ('camera', 'none', 'Camera: boat (the ZED), sim or none'),
    ('lidar', 'none', 'Lidar: boat (the Velodyne), sim or none'),
    ('sim', EnvironmentVariable(SIM_ENV, default_value='false'),
     f'Use the simulator clock; default ${SIM_ENV}, else false'),
]


def value(context, name):
    return LaunchConfiguration(name).perform(context)


def choice(context, name):
    found = value(context, name)
    if found not in CHOICES:
        raise ValueError(f'{name} must be one of {", ".join(CHOICES)}, not {found!r}')
    return found


def objects(camera, sim):
    """The camera's backend, lidar_fusion when enabled, the tracker, the costmap and nearest_obstacle."""
    clock = {'use_sim_time': sim}
    rectangle = hull()
    found = []
    if camera in BACKENDS:
        executable, backend_file = BACKENDS[camera]
        found.append(Node(package='mhseals_nav', executable=executable, output='screen',
                          parameters=[*([str(config_path(backend_file))] if backend_file else []), clock]))
    tracker = [str(config_path('tracker.yaml')), clock]
    if params_file('lidar_fusion.yaml')['enabled']:
        # The tracker's only input then: respawn, and the depth term moves into the covariance.
        tracker.append({'observations_topic': params_file('lidar_fusion.yaml')['output_topic'],
                        'meas.depth_term': False})
        found.append(Node(package='mhseals_nav', executable='lidar_fusion', output='screen',
                          respawn=True, respawn_delay=1.0,
                          parameters=[str(config_path('lidar_fusion.yaml')), clock,
                                      *([SIM_FUSION] if sim else [])]))
    return [
        *found,
        Node(package='mhseals_nav', executable='object_tracker', output='screen', parameters=tracker),
        # /perception/costmap(_updates). A standalone Jazzy Costmap2DROS never creates a bond, so the
        # manager must not wait for one.
        Node(package='nav2_costmap_2d', executable='nav2_costmap_2d', name='costmap',
             namespace='perception', output='screen',
             parameters=[str(config_path('perception_costmap.yaml')),
                         {'footprint': footprint(rectangle), 'footprint_padding': rectangle['padding']},
                         clock]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_perception', namespace='perception', output='screen',
             parameters=[{'autostart': True, 'node_names': ['costmap'], 'bond_timeout': 0.0, **clock}]),
        # /perception/nearest_obstacle for the velocity controller's drift observer.
        Node(package='mhseals_nav', executable='nearest_obstacle', output='screen',
             parameters=[str(config_path('nearest_obstacle.yaml')), clock]),
    ]


def nodes(context):
    camera = choice(context, 'camera')
    lidar = choice(context, 'lidar')
    sim = boolean(value(context, 'sim'))
    found = []
    if lidar != 'none':   # /perception/nearby: /points summarized by sector (config/lidar.yaml costmap)
        found.append(Node(package='mhseals_nav', executable='nearby', output='screen',
                          parameters=[{'use_sim_time': sim}]))
    return found + objects(camera, sim)


def generate_launch_description():
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=default, description=text)
          for name, default, text in ARGUMENTS],
        OpaqueFunction(function=nodes),
    ])
