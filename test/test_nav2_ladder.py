"""Speed ladder presets (config/nav2_presets/ladder_*.yaml): lake underneath, the rung's caps on top."""
from pathlib import Path

from mhseals_nav.navigation_config import load_ceilings
from mhseals_nav.startup_projection import ceilings_path, compile_navigation, preset_doc
import pytest

ROOT = Path(__file__).parents[1]
PARAMS = ROOT / 'config/nav2_params.yaml'
LAG_RULE_CARD = """characterization:
  motion_limits:
    velocity: {surge: 0.8587, sway: 0.46, yaw: 1.264}
    acceleration: {surge: 0.6881, sway: 0.6667, yaw: 1.655}
  nav2_limits:
    velocity: [0.2861, 0.46, 0.1368]
    acceleration: [0.0682, 0.189, 0.0499]
"""


def follow(preset, state):
    nav = compile_navigation(PARAMS, state, sim='true', preset=preset)
    return nav['controller_server']['ros__parameters']['FollowPath']


@pytest.fixture
def card(tmp_path):
    path = tmp_path / 'hardware.yaml'
    path.write_text(LAG_RULE_CARD)
    return path


@pytest.mark.parametrize('rung, vx', [('ladder_04', 0.4), ('ladder_06', 0.6), ('ladder_08', 0.8)])
def test_the_lag_rule_card_never_lowers_a_rung(card, rung, vx):
    assert follow(rung, card)['vx_max'] == pytest.approx(vx)


def test_lake_keeps_the_card_bound_as_before(card):
    assert follow('lake', card)['vx_max'] == pytest.approx(0.2861)


def test_a_slow_card_still_lowers_a_rung(tmp_path):
    slow = tmp_path / 'slow.yaml'
    slow.write_text(LAG_RULE_CARD.replace('surge: 0.8587', 'surge: 0.5'))
    assert follow('ladder_08', slow)['vx_max'] == pytest.approx(0.5)
    assert follow('ladder_04', slow)['vx_max'] == pytest.approx(0.4)


def test_rungs_inherit_lake_and_stay_under_the_ceilings(card):
    ceilings = load_ceilings(ceilings_path())
    lake = follow('lake', card)
    for rung in ('ladder_04', 'ladder_06', 'ladder_08'):
        mine = follow(rung, card)
        for key in ('ax_max', 'az_max', 'vy_max', 'xy_goal_tolerance' if 'xy_goal_tolerance' in lake else 'vx_min'):
            assert mine[key] == lake[key], (rung, key)
        for key in ('vx_max', 'wz_max', 'ax_max', 'az_max'):
            assert abs(mine[key]) <= ceilings[key], (rung, key)
        assert preset_doc(rung)['velocity_bound'] == 'motion_limits'


def test_the_launch_says_where_each_limit_came_from(card, capsys):
    follow('ladder_06', card)
    line = [x for x in capsys.readouterr().err.splitlines() if x.startswith('nav2 limits')]
    assert line and 'vx_max 0.6 [ladder_06' in line[0] and 'velocity bound motion_limits' in line[0]
