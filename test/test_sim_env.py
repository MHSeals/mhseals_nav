"""$MHSEALS_SIM (a sim robot profile's astro.env) sets the sim defaults; explicit arguments win."""

from launch_harness import harness  # noqa: F401
from mhseals_nav.layers import SIM_ENV, sim_time_args
import pytest


def test_sim_time_comes_first_so_a_later_parameter_wins():
    argv = ['run_task', '--task', 'x', '--ros-args', '-p', 'use_sim_time:=false']
    assert sim_time_args(argv, {}) == argv
    assert sim_time_args(argv, {SIM_ENV: 'true'}) == [
        'run_task', '--ros-args', '-p', 'use_sim_time:=true', '--', *argv[1:]]


@pytest.mark.parametrize('filename', ['sensors.launch.py', 'localization.launch.py',
                                      'perception.launch.py', 'navigation.launch.py',
                                      'mapping.launch.py'])
def test_the_sim_argument_defaults_to_the_variable(harness, monkeypatch, filename):  # noqa: F811
    assert harness.declared(filename)['sim'] == 'false'
    monkeypatch.setenv(SIM_ENV, 'true')
    assert harness.declared(filename)['sim'] == 'true'
