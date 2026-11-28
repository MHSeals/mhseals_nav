"""The heading guard: a healthy compass passes, a field swing or a jump is held on the gyro.

A new FCU heading is taken only after it has stood, and only at a bounded slew.
"""
import math
from types import SimpleNamespace as S

import pytest

from mhseals_nav.heading_guard import HeadingGuard, guarded, quaternion, wrap, yaw_of
from mhseals_nav.odometry_configuration import resolve_odometry

DT = 0.01   # 100 Hz, as MAVROS sends ATTITUDE_QUATERNION and RAW_IMU


def params(**override):
    return {**resolve_odometry().guard_parameters, **override}


def run(guard, start, seconds, heading, rate=0.0, field=1.0):
    """Feed ``seconds`` of samples from ``start``; ``heading`` and ``field`` may be callables.

    Return [(t, output heading, extra variance)].
    """
    out, t = [], start
    while t < start + seconds - 1e-9:
        f = field(t) if callable(field) else field
        guard.mag(t, 0.25 * f, 0.0, 0.4 * f)
        h = heading(t) if callable(heading) else heading
        out.append((t, *guard.imu(t, h, rate)))
        t = round(t + DT, 6)
    return out


def seeded(p=None, heading=0.3):
    guard = HeadingGuard(p or params())
    run(guard, 0.0, 6.0, heading)      # past the seed: the usual field is known
    return guard


def test_a_healthy_compass_passes_straight_through_even_while_turning():
    guard = seeded()
    rate = math.radians(20)
    rows = run(guard, 6.0, 20.0, lambda t: wrap(0.3 + rate * (t - 6.0)), rate=rate)
    assert guard.trusted and guard.reason == 'ok'
    assert all(abs(wrap(h - wrap(0.3 + rate * (t - 6.0)))) < 1e-6 for t, h, _ in rows)
    assert all(extra is None for *_, extra in rows)


def test_a_heading_jump_without_rotation_is_held_then_taken_slowly_once_it_has_lasted():
    p = params()
    guard = seeded(p)
    jumped = 0.3 + math.radians(140)                                # the 11-27 jump
    rows = run(guard, 6.0, 0.5, 0.3) + run(guard, 6.5, 45.0, jumped)
    jump = [r for r in rows if r[0] >= 6.5]
    held = [r for r in jump if r[0] < 6.5 + p['window'] + p['recover'] + p['accept']]
    assert all(abs(wrap(h - 0.3)) < 1e-6 for _, h, _ in held)       # the gyro's heading, held
    assert not guard.trusted or guard.reason == 'ok'
    steps = [abs(wrap(b[1] - a[1])) for a, b in zip(jump, jump[1:])]
    assert max(steps) <= p['slew'] * DT + 1e-9                      # never a step, only a slew
    assert abs(wrap(rows[-1][1] - jumped)) < math.radians(1)        # finally taken


def test_a_field_swing_distrusts_at_once_and_trust_returns_only_after_recover():
    p = params()
    guard = seeded(p)
    burst = (8.0, 10.0)
    def swing(t):                       # the 80 % burst of 11-27
        return 1.9 if burst[0] <= t < burst[1] else 1.0

    def wander(t):                      # small: under the jump check
        return 0.3 + (0.05 if burst[0] <= t < burst[1] else 0.0)
    rows = run(guard, 6.0, 10.0, wander, field=swing)
    during = [r for r in rows if burst[0] + DT <= r[0] < burst[1]]
    assert during and all(abs(wrap(h - 0.3)) < 1e-6 for _, h, _ in during)
    assert all(extra is not None for *_, extra in during)
    extras = [extra for *_, extra in during]
    assert extras == sorted(extras) and extras[-1] > extras[0]      # the yaw sigma grows
    after = [r for r in rows if r[0] >= burst[1]]
    first_trusted = next(t for t, _, extra in after if extra is None)
    assert first_trusted == pytest.approx(burst[1] + p['recover'], abs=2 * DT)


def test_without_a_magnetometer_only_the_jump_check_guards():
    guard = HeadingGuard(params())
    rows = [(t, *guard.imu(t, 0.3, 0.0)) for t in (i * DT for i in range(300))]
    assert guard.trusted and 'no magnetometer' in guard.reason
    assert all(abs(wrap(h - 0.3)) < 1e-6 for _, h, _ in rows)
    held = [guard.imu(3.0 + i * DT, 0.3 + math.radians(90), 0.0)[0] for i in range(10)]
    assert all(abs(wrap(h - 0.3)) < 1e-6 for h in held) and not guard.trusted


def test_the_heading_wraps_across_plus_minus_pi():
    start = math.pi - 0.2
    guard = seeded(heading=start)
    rate = math.radians(30)
    rows = run(guard, 6.0, 2.0, lambda t: wrap(start + rate * (t - 6.0)), rate=rate)
    assert guard.trusted and rows[-1][1] < 0                        # crossed to the -pi side
    assert all(abs(wrap(h - wrap(start + rate * (t - 6.0)))) < 1e-6 for t, h, _ in rows)


def test_the_imu_message_keeps_roll_pitch_and_rates_and_takes_the_guarded_yaw():
    guard = seeded()
    x, y, z, w = quaternion(0.05, -0.03, 0.3)
    message = S(orientation=S(x=x, y=y, z=z, w=w), orientation_covariance=[0.04] * 9,
                angular_velocity=S(x=0.1, y=0.2, z=0.0), linear_acceleration=S(x=0., y=0., z=9.8))
    out = guarded(message, guard, 6.0)
    roll, pitch, yaw = yaw_of(out.orientation)
    assert (roll, pitch, yaw) == pytest.approx((0.05, -0.03, 0.3), abs=1e-9)
    assert out.angular_velocity == message.angular_velocity and out is not message
    x, y, z, w = quaternion(0.05, -0.03, 0.3 + math.radians(140))
    message.orientation = S(x=x, y=y, z=z, w=w)
    out = guarded(message, guard, 6.01)
    assert yaw_of(out.orientation)[2] == pytest.approx(0.3, abs=1e-9)          # held
    assert out.orientation_covariance[8] >= 0.04 and message.orientation_covariance[8] == 0.04


def test_a_long_bent_field_holds_at_most_hold_then_follows_slowly_and_refuses_jumps():
    p = params(hold=5.0)
    guard = seeded(p)
    drift = math.radians(2)             # the FCU heading creeps 2 deg/s in a bent field
    rows = run(guard, 6.0, 40.0, lambda t: 0.3 + drift * (t - 6.0), field=3.0)
    held = [r for r in rows if r[0] < 6.0 + p['hold']]
    assert all(abs(wrap(h - 0.3)) < 1e-6 for _, h, _ in held)                   # held for ``hold``
    assert guard.following and not guard.trusted
    assert abs(wrap(rows[-1][1] - (0.3 + drift * 40.0))) < math.radians(1)      # caught up, slowly
    steps = [abs(wrap(b[1] - a[1])) for a, b in zip(rows, rows[1:])]
    assert max(steps) <= p['slew'] * DT + drift * DT + 1e-9
    late = 6.0 + p['hold'] + DT
    extras = {round(e, 12) for t, _, e in rows if e is not None and t > late}
    assert len(extras) == 1                                         # the variance stops growing
    before = rows[-1][1]
    jump = run(guard, 46.0, 0.5, lambda t: 0.3 + drift * (t - 6.0) + math.radians(90), field=3.0)
    assert all(abs(wrap(h - before)) < math.radians(2) for _, h, _ in jump)   # still refused


def test_a_jump_while_following_never_passes_through_as_a_step():
    p = params(hold=2.0)
    guard = seeded(p)
    rows = run(guard, 6.0, 20.0, 0.3, field=3.0)        # bent field: held, then following
    assert guard.following
    rows += run(guard, 26.0, 30.0, 0.3 + math.radians(120), field=3.0)   # jumps while following
    steps = [abs(wrap(b[1] - a[1])) for a, b in zip(rows, rows[1:])]
    assert max(steps) <= p['slew'] * DT + 1e-9                    # slewed, never stepped


# ---- course aid -----------------------------------------------------------------------------

LAT, LON = 32.69, -97.21


def leg(guard, start, seconds, course, error, speed=0.9, sigma=0.013, astern=False, rate=0.0,
        surge=None, field=1.0):
    """A straight run on ``course`` (ENU rad) with the FCU ``error`` off; fixes 5 Hz, IMU 100 Hz.

    ``surge`` is the commanded body x (default +-0.75 with the run's direction).
    """
    rows, t, east, north = [], start, 0.0, 0.0
    sign = -1.0 if astern else 1.0
    surge = (lambda t: sign * 0.75) if surge is None else surge
    while t < start + seconds - 1e-9:
        guard.mag(t, 0.25 * field, 0.0, 0.4 * field)
        if round(t * 100) % 5 == 0:
            guard.surge(t, surge(t))
        if round(t * 100) % 20 == 0:
            east += sign * speed * 0.2 * math.cos(course)
            north += sign * speed * 0.2 * math.sin(course)
            guard.fix(t, LAT + math.degrees(north / 6371000.0),
                      LON + math.degrees(east / (6371000.0 * math.cos(math.radians(LAT)))), sigma)
        rows.append((t, *guard.imu(t, wrap(course + error), rate)))
        t = round(t + DT, 6)
    return rows


@pytest.mark.parametrize('astern', [False, True])
@pytest.mark.parametrize('error_deg', [36.0, -36.0])
def test_the_course_aid_corrects_a_steady_compass_error_on_a_straight_rtk_run(astern, error_deg):
    p = params()
    guard = seeded(p, heading=wrap(0.8 + math.radians(error_deg)))
    rows = leg(guard, 6.0, 40.0, 0.8, math.radians(error_deg), astern=astern)
    assert abs(wrap(rows[-1][1] - 0.8)) < math.radians(1)                # the true heading
    steps = [abs(wrap(b[1] - a[1])) for a, b in zip(rows, rows[1:])]
    assert max(steps) <= 0.5 * p['slew'] * 0.2 + 1e-9                   # never a step
    assert guard.trusted and guard.state()['aid_bins'] == 1


@pytest.mark.parametrize('astern', [False, True])
def test_the_course_aid_never_flips_however_far_off_the_compass_is(astern):
    """Ahead or astern from the commanded surge: a 144 deg compass error is learned, not flipped."""
    p = params()
    error = math.radians(144)
    guard = seeded(p, heading=wrap(0.2 + error))
    rows = leg(guard, 6.0, 120.0, 0.2, error, astern=astern)
    assert abs(wrap(rows[-1][1] - 0.2)) < math.radians(2)            # the truth, not truth + 180


@pytest.mark.parametrize('surge', ['none', 'mixed', 'small'])
def test_the_course_aid_learns_nothing_without_a_clear_commanded_surge(surge):
    guard = seeded(heading=0.8)
    command = {'none': lambda t: 0.0, 'mixed': lambda t: 0.75 if round(t * 20) % 2 else -0.75,
               'small': lambda t: 0.02}[surge]
    leg(guard, 6.0, 20.0, 0.8, 0.3, surge=command)
    assert guard.aid == {}


def test_the_course_aid_on_todays_forward_leg_learns_the_36_deg_not_its_flip():
    """11-28 leg 2: forward on 78.2 deg true with the FCU at 114.5 (ENU 11.8 and -24.5 deg)."""
    p = params()
    true, fcu = math.radians(11.8), math.radians(-24.5)
    guard = seeded(p, heading=fcu)
    rows = leg(guard, 6.0, 30.0, true, fcu - true)
    assert abs(wrap(rows[-1][1] - true)) < math.radians(1)


@pytest.mark.parametrize('why', ['poor fix', 'turning', 'slow'])
def test_the_course_aid_learns_nothing_from_a_poor_fix_a_turn_or_a_slow_run(why):
    guard = seeded(heading=0.8)
    leg(guard, 6.0, 20.0, 0.8, 0.3, sigma=1.0 if why == 'poor fix' else 0.013,
        rate=0.2 if why == 'turning' else 0.0, speed=0.2 if why == 'slow' else 0.9)
    assert guard.aid == {} and guard.correction(0.8) == 0.0


def test_the_course_aid_is_by_heading_and_interpolates_between_learned_headings():
    guard = seeded(heading=0.0)
    guard.aid = {0: math.radians(10), 3: math.radians(40)}               # bins of 30 deg
    assert guard.correction(math.radians(15)) == pytest.approx(math.radians(10))
    assert guard.correction(math.radians(105)) == pytest.approx(math.radians(40))
    assert guard.correction(math.radians(60)) == pytest.approx(math.radians(25))
    assert guard.correction(math.radians(-90)) == pytest.approx(math.radians(40 - 30 * 5.5 / 9))  # via 360


def test_the_output_starts_once_the_compass_has_been_trusted_start_or_after_hold():
    p = params(start=3.0, hold=30.0)
    guard = HeadingGuard(p)
    run(guard, 0.0, 8.0, 0.3)            # seed 5 s, then trusted: good since the first sample
    assert guard.ready(8.0)
    bent = HeadingGuard(p)
    run(bent, 0.0, 10.0, 0.3, field=lambda t: 1.0 if t < 5.5 else 3.0)
    assert not bent.ready(10.0)
    run(bent, 10.0, 21.0, 0.3, field=3.0)
    assert bent.ready(31.0)


def test_a_hold_under_long_thrust_is_corrected_by_the_course_and_never_follows_the_bent_compass():
    """11-28 160646: at rest the FCU is 10 deg off; under thrust the field bends and it reads
    150 deg off. The held heading is brought to the course and kept past ``hold``."""
    p = params(hold=30.0)
    true = 0.6
    guard = seeded(p, heading=true + math.radians(10))
    rows = leg(guard, 6.0, 90.0, true, math.radians(150), field=1.8)
    assert not guard.trusted and not guard.following
    assert guard.aid == {}                                   # the hold's error, not the compass's
    late = [h for t, h, _ in rows if t > 6.0 + 20.0]
    assert all(abs(wrap(h - true)) < math.radians(1.5) for h in late)


def test_without_course_samples_a_long_hold_still_follows_the_fcu_slowly():
    p = params(hold=5.0)
    guard = seeded(p, heading=0.3)
    leg(guard, 6.0, 20.0, 0.3, 0.0, speed=0.1, field=3.0)     # too slow for the aid
    assert guard.following
