"""Mission: what to do. One task tree, or the whole mission, with the task runner.

ros2 launch mhseals_nav mission.launch.py task:=nav_channel   (no task:= starts nothing)
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node

from mhseals_nav.layers import SIM_ENV


def task_node(context):
    task = LaunchConfiguration('task').perform(context)
    if not task:   # a whole-profile bring-up (device.launch.py device:=sim) runs no task
        return [LogInfo(msg='mission.launch: no task:=, run_task not started')]
    arguments = ['--task', task]
    params_file = LaunchConfiguration('params_file').perform(context)
    if params_file:
        arguments += ['--params', params_file]
    from mhseals_nav.layers import boolean
    sim = boolean(LaunchConfiguration('sim').perform(context))
    return [Node(package='mhseals_nav', executable='run_task', output='screen',
                 arguments=arguments, parameters=[{'use_sim_time': sim}])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('task', default_value='',
                              description='task tree name in config/tasks/; empty runs none'),
        DeclareLaunchArgument('params_file', default_value='',
                              description='task YAML; default config/tasks/<task>.yaml'),
        DeclareLaunchArgument('sim',
                              default_value=EnvironmentVariable(SIM_ENV, default_value='false'),
                              description=f'use simulation time; default ${SIM_ENV}, else false'),
        OpaqueFunction(function=task_node),
    ])
