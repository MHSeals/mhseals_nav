"""Mapping: a map of the course, RTAB-Map on the lidar alone. An observer: it publishes /map and /mapData,
never TF (the EKFs own map -> odom), and nothing navigates by it (Nav2 reads /perception/costmap).

ros2 launch mhseals_nav mapping.launch.py [sim:=true]
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node

from mhseals_nav.layers import SIM_ENV, boolean, config_path


def nodes(context):
    sim = boolean(LaunchConfiguration('sim').perform(context))
    # config/rtabmap.yaml subscribes to the scan cloud only
    return [Node(package='rtabmap_slam', executable='rtabmap', name='rtabmap', output='screen',
                 parameters=[LaunchConfiguration('rtabmap_params_file').perform(context),
                             {'use_sim_time': sim}],
                 remappings=[('/scan_cloud', '/points')])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value=EnvironmentVariable(SIM_ENV, default_value='false'),
                              description=f'Use the simulator clock; default ${SIM_ENV}, else false'),
        DeclareLaunchArgument('rtabmap_params_file', default_value=str(config_path('rtabmap.yaml')),
                              description='RTAB-Map parameters'),
        OpaqueFunction(function=nodes),
    ])
