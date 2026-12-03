"""Every ROS package a launch file starts or the code imports is in package.xml, or gated: only the
computer (registry role) that installs it starts it."""
import ast
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

from launch_harness import harness, packages  # noqa: F401
from mhseals_nav import bringup
import pytest

ROOT = Path(__file__).parents[1]
# The role whose computer installs them (the camera computer's image) -> the gated packages.
GATED = {'camera_host': {'zed_wrapper'}}
USES = re.compile(r"""(?:package=|FindPackageShare\()['"](\w+)['"]""")
# Imported with a gated package's install (zed_wrapper's), so gated with it.
WITH_GATED = {'zed_msgs', 'zed_interfaces'}
# The RTK base's USB and MAVLink libraries: pip packages of the dev image (astro_dock's
# .devcontainer/requirements.txt), imported lazily by rtk/base.py only on the operator station.
PIP = {'serial', 'pyubx2', 'pyrtcm', 'pymavlink'}
# Python module -> its package.xml key, where they differ.
PACKAGES = {'numpy': 'python3-numpy', 'yaml': 'python3-yaml', 'cv2': 'python3-opencv'}
INCLUDES = re.compile(r"""'launch',\s*'(\w+\.launch\.py)'""")


def launched():
    """{package: {launch files that start it}}; navigation.launch.py starts SERVERS by variable."""
    used = {}
    for path in (ROOT / 'launch').glob('*.launch.py'):
        for package in set(USES.findall(path.read_text())) - {'mhseals_nav'}:
            used.setdefault(package, set()).add(path.name)
    source = (ROOT / 'mhseals_nav' / 'startup_projection.py').read_text()
    servers = next(node.value for node in ast.parse(source).body if isinstance(node, ast.Assign)
                   and node.targets[0].id == 'SERVERS')
    for package, _ in ast.literal_eval(servers):
        used.setdefault(package, set()).add('navigation.launch.py')
    return used


def imported():
    """{package: {files}} of every top-level module the package and its launch files import."""
    used = {}
    for path in [*(ROOT / 'mhseals_nav').rglob('*.py'), *(ROOT / 'launch').glob('*.py')]:
        for node in ast.walk(ast.parse(path.read_text())):
            if isinstance(node, ast.Import):
                names = [alias.name for alias in node.names]
            elif isinstance(node, ast.ImportFrom) and not node.level:
                names = [node.module]
            else:
                continue
            for name in {name.split('.')[0] for name in names} - set(sys.stdlib_module_names):
                used.setdefault(PACKAGES.get(name, name), set()).add(path.name)
    used.pop('mhseals_nav')
    return used


def declared():
    tags = ('depend', 'exec_depend')
    return {item.text for tag in tags for item in ET.parse(ROOT / 'package.xml').iter(tag)}


def test_every_launched_package_is_declared_or_gated():
    gated = set().union(*GATED.values())
    missing = sorted(set(launched()) - declared() - gated)
    assert not missing, f'add to package.xml or gate it to the role that installs it: {missing}'


def test_every_imported_package_is_declared_or_gated():
    used = imported()
    assert {'sensor_msgs', 'tf2_msgs', 'xacro', 'rosbag2_py'} <= set(used)   # the walk sees them
    gated = set().union(*GATED.values(), WITH_GATED, PIP)
    missing = {package: sorted(used[package]) for package in sorted(set(used) - declared() - gated)}
    assert not missing, f'add to package.xml or gate it to the role that installs it: {missing}'


@pytest.mark.parametrize('role,package', [
    (role, package) for role, packages in GATED.items() for package in packages])
def test_gated_package_starts_only_on_its_role(harness, monkeypatch, role, package):  # noqa: F811
    """Each role's layers run in the launch harness with that role's arguments (bringup.plan), so it is
    the arguments that select the package (sensors camera:=boat, not camera:=sim)."""
    assert package not in declared()
    files = launched()[package]
    included = {name for path in (ROOT / 'launch').glob('*.launch.py')
                for name in INCLUDES.findall(path.read_text())}
    assert not files & included, f'{package}: a launch file includes {files & included}'
    for name in files:   # only these files name the package; a stub lidar (no calibration here)
        if hasattr(harness.load(name), 'resolve_lidar'):
            monkeypatch.setattr(harness.load(name), 'resolve_lidar',
                                lambda *args, **kwargs: {'driver': {}, 'transform': {}})
    table = bringup.load()
    starts = set()
    for here in {host for spec in table.values() for host in spec['hosts']}:
        every = [name for name, spec in table.items() if here in spec['hosts']]
        for _, _, file, arguments in bringup.plan(every, here):
            if file in files and package in packages(harness.run(file, **arguments)):
                starts.add(here)
    assert starts == {role}
