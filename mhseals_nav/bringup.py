"""Which layers start on this computer, and with which arguments (bringup.launch.py).

config/layers.yaml declares the layers (``stacks:``, as astro reads it): each one's launch file, host
role(s), needs and default. ``plan`` picks the named layers (none: this computer's default ones) and, with
deps, every layer they need, keeping those whose host is one of this computer's roles, in file order. A
layer's arguments are config/devices/<role>.yaml of each of its roles here, then <robot>.yaml (the sim's).
``python3 -m mhseals_nav.bringup --list`` prints the layers for astro help (``describe``).
"""
from pathlib import Path
import sys

from .layers import config_path, load_strict

KEYS = {'about', 'launch', 'host', 'needs', 'ready', 'default', 'with'}


def load(path=None):
    """{name: {'about', 'launch': (package, file), 'hosts', 'needs': [names], 'default': bool}}."""
    path = Path(path or config_path('layers.yaml'))
    raw = (load_strict(path.read_text(), path) or {}).get('stacks') or {}
    found = {}
    for name, spec in raw.items():
        where = f'{path.name}: {name}'
        if not isinstance(spec, dict) or not set(spec) <= KEYS:
            raise ValueError(f'{where}: mapping with keys from {sorted(KEYS)}')
        package, _, file = str(spec.get('launch', '')).partition('/')
        if not package or not file.endswith('.launch.py') or '/' in file:
            raise ValueError(f'{where}.launch: PACKAGE/NAME.launch.py')
        hosts = spec.get('host')
        hosts = hosts if isinstance(hosts, list) else [hosts]
        if not hosts or not all(isinstance(h, str) and h for h in hosts):
            raise ValueError(f'{where}.host: a role or a list of roles')
        found[name] = {'about': str(spec.get('about') or ''), 'launch': (package, file), 'hosts': hosts,
                       'needs': list(spec.get('needs') or []),
                       'default': spec.get('default', True) is not False}
    for name, spec in found.items():
        for need in spec['needs']:
            if need not in found:
                raise ValueError(f'{path.name}: {name} needs {need!r}, which is not a layer')
    return found


def describe(table=None):
    """['NAME<TAB>what it starts · on ROLES · needs LAYERS · off by default'] per layer, in file order."""
    table = load() if table is None else table
    lines = []
    for name, spec in table.items():
        parts = [spec['about'], 'on ' + ', '.join(spec['hosts'])]
        parts += [f'needs {", ".join(spec["needs"])}'] if spec['needs'] else []
        parts += [] if spec['default'] else ['off by default']
        lines.append(f'{name}\t' + ' · '.join(p for p in parts if p))
    return lines


def main(argv=None):
    """--list: the layers, one per line (describe)."""
    if list(sys.argv[1:] if argv is None else argv) != ['--list']:
        print('usage: python3 -m mhseals_nav.bringup --list', file=sys.stderr)
        return 2
    print('\n'.join(describe()))
    return 0


def device(name, directory=None):
    """config/devices/<name>.yaml as {argument: text}; {} when there is none."""
    path = Path(directory or config_path('devices')) / f'{name}.yaml'
    if not name or not path.is_file():
        return {}
    data = load_strict(path.read_text(), path) or {}
    if not isinstance(data, dict) or not all(isinstance(v, (str, int, float, bool)) for v in data.values()):
        raise ValueError(f'{path}: a mapping of launch argument to a string, number or boolean')
    return {str(k): str(v).lower() if isinstance(v, bool) else str(v) for k, v in data.items()}


def words(text):
    """'a,b c' (or a list) -> ['a', 'b', 'c']."""
    text = ' '.join(text) if isinstance(text, (list, tuple)) else str(text or '')
    return text.replace(',', ' ').split()


def plan(names, roles, robot='', deps=True, table=None, devices=None):
    """[(layer, package, launch file, {argument: text})] to start here, lowest layer first."""
    table = load() if table is None else table
    roles = words(roles)
    if not roles:
        raise ValueError('role: which computer this is (a registry role such as boat_computer); '
                         'astro exports ASTRO_ROLES')
    names = words(names)
    for name in names:
        if name not in table:
            raise ValueError(f'layers: no layer {name!r} (layers: {", ".join(table)})')
    here = {name for name, spec in table.items() if set(spec['hosts']) & set(roles)}
    for name in names:
        if name not in here:
            raise ValueError(f'layers: {name} runs on {", ".join(table[name]["hosts"])}, '
                             f'not on {", ".join(roles)}')
    chosen = set(names) or {name for name in here if table[name]['default']}
    if not chosen:
        raise ValueError(f'no layer runs on {", ".join(roles)}')
    if deps:
        pending = list(chosen)
        while pending:
            for need in table[pending.pop()]['needs']:
                if need not in chosen:
                    chosen.add(need)
                    pending.append(need)
    overlay = device(robot, devices)
    found = []
    for name, spec in table.items():
        if name in chosen and name in here:
            arguments = {}
            for role in roles:
                if role in spec['hosts']:
                    arguments.update(device(role, devices))
            found.append((name, *spec['launch'], {**arguments, **overlay}))
    return found


def actions(context, planned):
    """Each planned layer's launch file in its own scope; a launch configuration already set (an argument
    given on the command line) wins over the devices' arguments."""
    from launch.actions import GroupAction, IncludeLaunchDescription
    from launch.launch_description_sources import PythonLaunchDescriptionSource
    from launch_ros.substitutions import FindPackageShare
    given = getattr(context, 'launch_configurations', context)
    return [GroupAction(scoped=True, actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource([FindPackageShare(package), f'/launch/{file}']),
        launch_arguments=[(key, value) for key, value in arguments.items() if key not in given])])
        for _, package, file, arguments in planned]


if __name__ == '__main__':
    sys.exit(main())
