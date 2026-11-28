"""magcal: the true heading of a straight RTK leg, and the land checks (orientation, a full turn)."""
import math

import numpy as np
import pytest

from mhseals_nav.magcal import (FIXED_MAG_CAL_YAW, Leg, command_text, matrix, orientation_fit,
                                read_snapshot, refusals, rotation, turn_check, write_snapshot)

LAT, LON = 32.69, -97.21


def drive(leg, true_enu, fcu_error, speed=0.9, seconds=12.0, reverse=False, crab=None,
          turn_after=0.0, surge=None, gap_at=None):
    """A leg at ``true_enu`` (rad), gyro 100 Hz, fixes 5 Hz, commanded surge 20 Hz; then a stop.

    ``surge`` is the commanded body x (default +-0.75 with the leg's direction); after the leg
    the boat turns ``turn_after`` rad in 5 s, with a gyro gap at ``gap_at`` s after it if given.
    """
    t, east, north, gyro_yaw = 0.0, 0.0, 0.0, 0.0
    sign = -1.0 if reverse else 1.0
    surge = (lambda t: sign * 0.75) if surge is None else surge
    while t < seconds:
        if round(t * 100) % 20 == 0:
            course = true_enu + (crab(t) if crab else 0.0)
            east += sign * speed * 0.2 * math.cos(course)
            north += sign * speed * 0.2 * math.sin(course)
            leg.fix(t, LAT + math.degrees(north / 6371000.0),
                    LON + math.degrees(east / (6371000.0 * math.cos(math.radians(LAT)))), 6)
        if round(t * 100) % 5 == 0:
            leg.surge(t, surge(t))
        leg.rate(t, 0.0)
        leg.heading(t, true_enu + fcu_error)
        t = round(t + 0.01, 6)
    rate = turn_after / 5.0
    for i in range(500):
        gyro_yaw += rate * 0.01
        if gap_at is not None and i == int(gap_at * 100):
            t = round(t + 0.4, 6)       # a 0.4 s gyro gap (the turn in it is lost)
        leg.rate(t, rate)
        leg.heading(t, true_enu + gyro_yaw + fcu_error)
        t = round(t + 0.01, 6)
    return true_enu + gyro_yaw


@pytest.mark.parametrize('reverse', [False, True])
def test_a_straight_leg_gives_the_true_heading_carried_by_the_gyro_to_the_stop(reverse):
    leg = Leg('reverse' if reverse else 'forward')
    truth = drive(leg, math.radians(47.0), math.radians(36.0), reverse=reverse,
                  turn_after=math.radians(30))
    r = leg.result()
    assert r['spread_deg'] < 0.5 and r['seconds'] > 8 and r['agree'] == 1.0
    assert r['true_deg'] == pytest.approx((90 - math.degrees(truth)) % 360, abs=0.3)
    assert r['fcu_error_deg'] == pytest.approx(36.0, abs=0.3)
    assert refusals(r) == []


@pytest.mark.parametrize('error_deg', [36.3, 100.0, 144.0, -170.0])
def test_ahead_or_astern_never_comes_from_the_compass_however_far_off_it_is(error_deg):
    leg = Leg('forward')
    drive(leg, math.radians(90 - 78.2), math.radians(-error_deg))
    r = leg.result()
    assert r['true_deg'] == pytest.approx(78.2, abs=0.3)
    assert r['fcu_error_deg'] == pytest.approx(-error_deg, abs=0.3)
    flagged = [p for p in refusals(r) if 'not hard iron' in p]
    assert bool(flagged) == (abs(error_deg) > 90)       # sent only for a hard-iron-sized error


def test_todays_leg_2_forward_on_78_2_true_with_the_fcu_at_114_5():
    """11-28 16:29: the tool called this forward leg astern and sent 258.24; it is 78.2."""
    leg = Leg('forward')
    drive(leg, math.radians(90 - 78.2), math.radians((90 - 114.5) - (90 - 78.2)), seconds=23.0)
    r = leg.result()
    assert r['true_deg'] == pytest.approx(78.2, abs=0.3)
    assert r['fcu_error_deg'] == pytest.approx(-36.3, abs=0.3) and refusals(r) == []


def test_a_wrong_direction_or_a_mixed_leg_is_refused():
    wrong = Leg('reverse')
    drive(wrong, 0.5, 0.2)                                           # driven forward
    assert any('disagrees' in p for p in refusals(wrong.result()))
    mixed = Leg('forward')
    drive(mixed, 0.5, 0.2, surge=lambda t: 0.75 if t < 7 else -0.75)
    assert any('disagrees' in p for p in refusals(mixed.result()))
    silent = Leg('forward')
    drive(silent, 0.5, 0.2, surge=lambda t: 0.0)                     # no commanded surge
    assert any('confirms' in p for p in refusals(silent.result()))
    assert refusals(silent.result(), need_surge=False) == []


def test_a_crabbing_or_weaving_leg_spreads():
    leg = Leg()
    drive(leg, 0.5, 0.0, crab=lambda t: math.radians(8) * math.sin(t))
    assert leg.result()['spread_deg'] > 3.0
    assert any('spread' in p for p in refusals(leg.result()))


def test_a_slow_leg_has_no_steady_samples():
    leg = Leg()
    drive(leg, 0.5, 0.0, speed=0.3)
    assert leg.result() is None


def test_the_carry_survives_turning_after_the_leg_but_not_a_gyro_gap_or_a_long_wait():
    leg = Leg()
    truth = drive(leg, 0.5, 0.2, turn_after=math.radians(120))
    r = leg.result()
    assert r['true_enu'] == pytest.approx(math.atan2(math.sin(truth), math.cos(truth)), abs=0.005)
    assert refusals(r) == []
    gap = Leg()
    drive(gap, 0.5, 0.2, turn_after=math.radians(120), gap_at=2.0)
    assert any('gyro gap' in p for p in refusals(gap.result()))
    late = Leg()
    drive(late, 0.5, 0.2)
    assert any('budget' in p for p in refusals(late.result(), drift=1.0, budget=3.0))


def test_a_known_heading_anchors_the_truth_and_later_fixes_change_nothing():
    leg = Leg()
    leg.rate(0.0, 0.0)
    leg.heading(0.0, math.radians(90 - 200 + 10))     # FCU 10 deg left of 200 deg true
    leg.anchor(math.radians(90 - 200))
    drive(leg, 0.3, 0.0)                              # the boat then moves off at 0.9 m/s
    r = leg.result()
    assert r['true_deg'] == pytest.approx(200.0) and r['samples'] == 1


def test_the_command_is_42006_with_yaw_and_mask_and_the_fcus_own_position():
    text = command_text(FIXED_MAG_CAL_YAW, 123.45, 1, 0, 0)
    assert 'command: 42006' in text and 'param1: 123.45' in text and 'param2: 1.0' in text
    assert 'param3: 0.0' in text and 'param4: 0.0' in text


def test_a_snapshot_reads_back(tmp_path):
    path = tmp_path / 'snap.param'
    write_snapshot(path, {'COMPASS_OFS_X': 13.4, 'COMPASS_OFS_Y': -119.0, 'COMPASS_OFS_Z': 41.7})
    assert read_snapshot(path) == {'COMPASS_OFS_X': 13.4, 'COMPASS_OFS_Y': -119.0,
                                   'COMPASS_OFS_Z': 41.7}


EARTH = np.array([0.0, 0.24, -0.40])     # ENU: north and down, like the lake (gauss)


def sensed(orient=0, offset=(0.0, 0.0, 0.0), tilt=True, seconds=60.0):
    """A compass mounted ``orient`` off (its field reported as rotation(orient).T b) while turning."""
    mag, att = [], []
    for i in range(int(seconds * 20)):
        t = i / 20.0
        roll = math.radians(25) * math.sin(t * 0.7) if tilt else 0.0
        pitch = math.radians(20) * math.sin(t * 0.45 + 1) if tilt else 0.0
        yaw = 2 * math.pi * t / seconds
        body = matrix(roll, pitch, yaw).T @ EARTH + np.array(offset)
        reported = rotation(orient).T @ body
        mag.append((t, *reported))
        att.append((t, roll, pitch, math.atan2(math.sin(yaw), math.cos(yaw)), yaw))
    return mag, att


@pytest.mark.parametrize('orient', [0, 8, 2, 12])
def test_orientation_fit_finds_the_mount_with_tilt(orient):
    ranked, tilt = orientation_fit(*sensed(orient, offset=(0.1, -0.05, 0.02)))
    assert tilt > 40 and ranked[0][1] == orient and ranked[0][0] < 1e-6


def test_turn_check_flags_left_over_hard_iron_and_passes_a_clean_compass():
    clean = turn_check(*sensed(tilt=False), true_start_deg=90.0)
    assert clean['centre_ratio'] < 0.01 and clean['turned_deg'] > 350
    assert clean['heading_error_deg'] < 0.1 and clean['absolute_error_deg'] < 0.1
    bad = turn_check(*sensed(offset=(0.15, 0.0, 0.0), tilt=False))
    assert bad['centre_ratio'] == pytest.approx(0.15 / 0.24, abs=0.01)
