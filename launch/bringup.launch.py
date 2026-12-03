"""Start layers of the robot on this computer, with the layers they need here (config/layers.yaml).

ros2 launch mhseals_nav bringup.launch.py [layers:=drive,navigation] [deps:=false] [role:=ROLE] [robot:=sim]

No layers starts this computer's default ones. deps:=false starts only the named layers. role defaults to
$ASTRO_ROLES (this computer's roles; astro exports them) and robot to $ASTRO_ROBOT: each layer gets the
arguments of config/devices/<role>.yaml and then <robot>.yaml (the sim's), and any NAME:=VALUE given here
wins over both. A layer another computer runs (perception on the camera computer) is astro up's to start.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import EnvironmentVariable, LaunchConfiguration

from mhseals_nav.bringup import actions, plan
from mhseals_nav.layers import boolean


def layers(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)
    return actions(context, plan(value('layers'), value('role'), value('robot'), boolean(value('deps'))))


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('layers', default_value='',
                              description="Comma-separated layers to start; empty: this computer's defaults"),
        DeclareLaunchArgument('deps', default_value='true',
                              description='Also start the layers they need that run on this computer'),
        DeclareLaunchArgument('role', default_value=EnvironmentVariable('ASTRO_ROLES', default_value=''),
                              description="This computer's registry role(s); default $ASTRO_ROLES"),
        DeclareLaunchArgument('robot', default_value=EnvironmentVariable('ASTRO_ROBOT', default_value=''),
                              description='Robot whose config/devices/<robot>.yaml applies; '
                                          'default $ASTRO_ROBOT'),
        OpaqueFunction(function=layers),
    ])
