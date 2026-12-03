"""Deprecated: the simulator's old entry, kept until crane_ml starts bringup.launch.py; then remove it.

ros2 launch mhseals_nav device.launch.py device:=sim [only:=navigation] [overrides:='{"parts": {...}}']

It starts what device:=sim did, as layers: the parts localization, perception, navigation and sim_bridge
(sensors), each off with overrides' "enabled": false and given its "args". mapping is off by default, as its
layer is (config/layers.yaml): on with only:=mapping or "enabled": true.
"""
import json

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

from mhseals_nav.bringup import actions, plan

PARTS = {'localization': 'localization', 'mapping': 'mapping', 'navigation': 'navigation',
         'perception': 'perception', 'sim_bridge': 'sensors', 'mission': None}   # part -> layer
DEFAULT = set(PARTS) - {'mapping'}


def text(value):
    return str(value).lower() if isinstance(value, bool) else str(value)


def layers(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)
    if value('device') != 'sim':
        raise ValueError('device.launch.py starts only device:=sim; use bringup.launch.py')
    overrides = json.loads(value('overrides') or '{}')
    parts = overrides.get('parts', {})
    named = value('only').replace(',', ' ').split()
    chosen = [part for part in (named or PARTS)
              if parts.get(part, {}).get('enabled', part in named or part in DEFAULT) is not False]
    extra = {}
    for part in chosen:
        if PARTS.get(part):
            extra.setdefault(PARTS[part], dict(overrides.get('args', {})))
            extra[PARTS[part]].update(parts.get(part, {}).get('args', {}))
    planned = plan(list(extra), 'boat_computer camera_host', 'sim', deps=False)
    return actions(context, [
        (name, package, file, {**arguments, **{key: text(v) for key, v in extra[name].items()}})
        for name, package, file, arguments in planned])


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('device', description='sim'),
        DeclareLaunchArgument('only', default_value='', description='Comma-separated parts; empty: all'),
        DeclareLaunchArgument('overrides', default_value='',
                              description='JSON: {"parts": {PART: {"enabled": BOOL, "args": {...}}}}'),
        OpaqueFunction(function=layers),
    ])
