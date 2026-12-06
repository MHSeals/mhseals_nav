"""Pure CV track filter: convergence, association, hysteresis, decay, lifetime."""

import copy
import math

import numpy as np
import pytest

from tracker_fixtures import CFG, fixed_pose, frame, ob, yawing_pose
from mhseals_nav.track_filter import (
    LIDAR_SUPPORTED, LIDAR_UNCOVERED, MOTION_MOVING, MOTION_STATIC, MOTION_UNKNOWN, SOURCE_LIVE,
    SOURCE_PRIOR, TrackFilter)

RATE = 15.0


def run(f, scene, seconds, start=0.0, pose_at=fixed_pose, noise=0.0, seed=7):
    """scene(t) -> list of observations; returns the last time stepped."""
    rng = np.random.default_rng(seed)
    t = start
    for k in range(int(seconds * RATE)):
        t = start + (k + 1) / RATE
        obs = scene(t)
        for o in obs:
            o.position.x += rng.normal(0, noise)
            o.position.y += rng.normal(0, noise)
        f.step(frame(t, obs), t, pose_at)
    return t


def test_cv_filter_converges_on_a_moving_boat():
    f = TrackFilter(CFG)
    run(f, lambda t: [ob('yellow_target_boat', 5 + 0.8 * t, 2.0)], 10.0, noise=0.05)
    (track,) = f.tracks
    assert track.x[2] == pytest.approx(0.8, abs=0.1)
    assert abs(track.x[3]) < 0.1
    assert track.motion == MOTION_MOVING
    assert track.x[0] == pytest.approx(5 + 0.8 * 10.0, abs=0.2)


def test_candidate_confirms_after_hits_and_dies_unconfirmed():
    f = TrackFilter(CFG)
    f.step(frame(1.0, [ob('red_buoy', 5, 0)]), 1.0, fixed_pose)
    assert f.tracks == [] and len(f.all) == 1
    f.step(frame(2.5, []), 2.5, fixed_pose)
    assert f.all == []                                 # candidate.timeout
    for k in range(CFG['candidate']['hits']):
        f.step(frame(3 + k / RATE, [ob('red_buoy', 5, 0)]), 3 + k / RATE, fixed_pose)
    assert len(f.tracks) == 1 and f.tracks[0].motion == MOTION_STATIC


def test_a_detection_nearer_than_min_range_updates_a_track_but_seeds_none():
    f = TrackFilter(CFG)
    near = CFG['candidate']['min_range_m'] * 0.6
    run(f, lambda t: [ob('red_buoy', near, 0.3)], 2.0)
    assert f.all == []                                 # a false box beside the hull
    # The boat runs at 1 m/s toward a buoy at x 8 m until it is 1 m off the camera.

    def towards(t, frame_id):
        return np.eye(3), np.array([t - 2.0, 0.0, 0.0])
    run(f, lambda t: [ob('green_buoy', 8.0 - (t - 2.0), 0.5)], 7.0, start=2.0,
        pose_at=towards)
    (track,) = f.tracks                                # seen from afar, followed in close
    assert track.x[0] == pytest.approx(8.0, abs=0.2) and track.hits >= 7 * RATE - 1


def test_id_pass_beats_a_nearer_track_without_the_id():
    f = TrackFilter(CFG)
    run(f, lambda t: [ob('red_buoy', 5.0, 0.0, 'a'), ob('red_buoy', 5.0, 1.2, 'b')], 1.0)
    by_id = {t.backend_id: t.id for t in f.tracks}
    # 'b' now reported next to track 'a': the id still decides, within gate_chi2_id.
    t = 1.0 + 1 / RATE
    f.step(frame(t, [ob('red_buoy', 5.0, 0.55, 'b'), ob('red_buoy', 5.0, 1.0, 'a')]),
           t, fixed_pose)
    assert {tr.backend_id: tr.id for tr in f.tracks} == {'a': by_id['b'], 'b': by_id['a']} or \
        {tr.id: tr.backend_id for tr in f.tracks} == {by_id['a']: 'a', by_id['b']: 'b'}
    assert f.assoc['id'] > 0
    track_b = next(tr for tr in f.tracks if tr.id == by_id['b'])
    assert track_b.backend_id == 'b'


def test_id_pass_tries_every_track_with_the_id():
    f = TrackFilter(CFG)
    run(f, lambda t: [ob('red_buoy', 5.0, 0.0, 'a')], 1.0)
    (first,) = f.tracks
    # Far away, the same backend id starts another track (ids are a hint, not authority).
    t = run(f, lambda t: [ob('red_buoy', 5.0, 6.0, 'a')], 0.5, start=1.0)
    second = next(tr for tr in f.tracks if tr.id != first.id)
    hits = second.hits
    # Listed first, the old track out of gate must not stop the id pass from the new one.
    assert f.all.index(first) < f.all.index(second)
    t += 1 / RATE
    by_id = f.assoc['id']
    f.step(frame(t, [ob('red_buoy', 5.0, 6.0, 'a')]), t, fixed_pose)
    assert second.hits == hits + 1 and f.assoc['id'] == by_id + 1


def test_gate_pass_prefers_the_nearest_pairs_globally():
    f = TrackFilter(CFG)
    run(f, lambda t: [ob('red_buoy', 5.0, 0.0), ob('red_buoy', 5.0, 2.0)], 1.0)
    ids = sorted((tr.x[1], tr.id) for tr in f.tracks)
    t = 1.0 + 1 / RATE
    f.step(frame(t, [ob('red_buoy', 5.0, 1.9), ob('red_buoy', 5.0, 0.1)]), t, fixed_pose)
    assert sorted((round(tr.x[1]), tr.id) for tr in f.tracks) == [(0, ids[0][1]), (2, ids[1][1])]


@pytest.mark.parametrize('rng, gap', [(10.0, 2.0), (15.0, 3.0), (20.0, 4.0), (20.0, 2.0)])
def test_second_same_class_buoy_beside_a_tracked_one_gets_its_own_track(rng, gap):
    f = TrackFilter(CFG)
    t = run(f, lambda t: [ob('red_buoy', rng, 0.0)], 2.0, noise=0.05)
    # The neighbour comes into view: the first track takes its own observation, so it
    # must not count against the neighbour's exclusion gate.
    run(f, lambda t: [ob('red_buoy', rng, 0.0), ob('red_buoy', rng, gap)], 2.0, start=t,
        noise=0.05)
    assert sorted(round(tr.x[1] / gap) for tr in f.tracks) == [0, 1]


def test_class_mismatch_does_not_associate():
    f = TrackFilter(CFG)
    run(f, lambda t: [ob('red_buoy', 5.0, 0.0)], 1.0)
    run(f, lambda t: [ob('green_buoy', 5.0, 0.0)], 1.0, start=1.0)
    assert sorted(t.class_id for t in f.tracks) == ['green_buoy', 'red_buoy']


def test_hysteresis_static_to_moving_and_back():
    cfg = copy.deepcopy(CFG)
    f = TrackFilter(cfg)
    run(f, lambda t: [ob('red_buoy', 5.0, 0.0)], 3.0)
    (track,) = f.tracks
    assert track.motion == MOTION_STATIC
    move_s = cfg['class_groups']['buoy']['move_s']
    # A buoy that starts drifting at 1 m/s: moving only after move_s of evidence.
    flips = []
    t = run(f, lambda t: [ob('red_buoy', 5.0 + 1.0 * (t - 3.0), 0.0)], 8.0, start=3.0)
    assert track.motion == MOTION_MOVING
    run(f, lambda t: [ob('red_buoy', 5.0 + 1.0 * 8.0, 0.0)], 20.0, start=t)
    assert track.motion == MOTION_STATIC
    assert move_s > 1 / RATE and not flips


def test_unknown_class_needs_n_unknown_min_hits():
    cfg = copy.deepcopy(CFG)
    cfg['motion']['n_unknown_min'] = 50
    f = TrackFilter(cfg)
    run(f, lambda t: [ob('mystery', 5.0, 0.0)], 1.0)
    (track,) = f.tracks
    assert track.hits < 50 and track.motion == MOTION_UNKNOWN
    run(f, lambda t: [ob('mystery', 5.0, 0.0)], 4.0, start=1.0)
    assert track.motion == MOTION_STATIC


def test_a_marker_seen_from_afar_stays_unknown_and_goes_soon():
    """Pin the hold-over the task host gets (tasks/host.py, ``tracks``).

    A class of no group (a dock banner, a light beacon) seen from 10 m never turns
    STATIC, so it is gone timeout.unknown (10 s) after it leaves the view; a buoy
    stays 900 s.
    """
    f = TrackFilter(CFG)
    t = run(f, lambda t: [ob('banner_1', 10.0, 0.0), ob('red_buoy', 10.0, 1.0)], 10.0)
    assert {tr.class_id: tr.motion for tr in f.tracks} == {
        'banner_1': MOTION_UNKNOWN, 'red_buoy': MOTION_STATIC}
    f.expire(t + CFG['timeout']['unknown'] + 0.1)  # looked away: no fov misses
    assert [tr.class_id for tr in f.tracks] == ['red_buoy']
    f.expire(t + CFG['timeout']['static'] + 0.1)
    assert f.tracks == []


def test_static_wobble_within_floor_stays_static():
    f = TrackFilter(CFG)
    run(f, lambda t: [ob('red_buoy', 5.0 + 0.1 * math.sin(t), 0.0)], 30.0, noise=0.05)
    (track,) = f.tracks
    assert track.motion == MOTION_STATIC
    assert track.speed_bound >= CFG['motion']['floor_mps']


def test_confidence_decays_with_tau_and_timeout_drops():
    f = TrackFilter(CFG)
    t = run(f, lambda t: [ob('yellow_target_boat', 5 + t, 0.0)], 3.0)
    (track,) = f.tracks
    tau = CFG['tau']['moving']
    assert f.confidence(track, t + tau) == pytest.approx(track.score * math.exp(-1), rel=1e-6)
    f.expire(t + CFG['timeout']['moving'] + 0.01)
    assert f.tracks == []


def test_static_track_unseen_in_fov_drops_and_out_of_fov_survives():
    f = TrackFilter(CFG)
    t = run(f, lambda t: [ob('red_buoy', 5.0, 0.0), ob('red_buoy', -5.0, 0.0)], 2.0)
    # Only the one ahead (inside the FOV) is now missing.
    t = run(f, lambda t: [], CFG['miss_in_fov_s'] + 0.5, start=t)
    assert [round(tr.x[0]) for tr in f.tracks] == [-5]
    assert t > 0


def test_prior_adopted_on_first_hit_keeps_id():
    f = TrackFilter(CFG)
    prior = f.add_prior('red_buoy', (5.0, 0.0), 0.3, 0.0)
    assert prior.source == SOURCE_PRIOR and prior.motion == MOTION_STATIC and prior.hits == 0
    assert f.confidence(prior, 0.0) <= CFG['course_map']['prior_confidence']
    f.step(frame(0.1, [ob('red_buoy', 5.2, 0.1)]), 0.1, fixed_pose)
    assert [(t.id, t.source) for t in f.tracks] == [(prior.id, SOURCE_LIVE)]


def test_reordered_stamp_and_missing_tf_are_dropped():
    f = TrackFilter(CFG)
    assert f.step(frame(2.0, [ob('red_buoy', 5, 0)]), 2.0, fixed_pose)
    assert not f.step(frame(1.0, [ob('red_buoy', 5, 0)]), 2.0, fixed_pose)

    def no_tf(t, frame_id):
        raise LookupError(frame_id)
    assert not f.step(frame(3.0, [ob('red_buoy', 5, 0)]), 3.0, no_tf)


def test_backend_velocity_is_used_when_enabled():
    cfg = copy.deepcopy(CFG)
    cfg['use_backend_velocity'] = True
    f = TrackFilter(cfg)
    run(f, lambda t: [ob('yellow_target_boat', 5 + t, 0.0, velocity=(1.0, 0.0))], 0.5)
    (track,) = f.tracks
    assert track.x[2] == pytest.approx(1.0, abs=0.1)


def test_coasting_static_track_holds_its_last_measured_position():
    f = TrackFilter(CFG)
    # Behind the camera, so the in-FOV miss rule does not drop it while it coasts.
    t = run(f, lambda t: [ob('red_buoy', -8.0, 2.0)], 3.0)
    (track,) = f.tracks
    assert track.motion == MOTION_STATIC
    track.x[2:] = (0.4, -0.3)          # a lag- or noise-induced velocity estimate
    seen, P0 = track.seen_xy.copy(), track.P[0, 0]
    assert seen == pytest.approx([-8.0, 2.0], abs=0.05)
    t = run(f, lambda t: [], 10.0, start=t)
    assert track.x[:2] == pytest.approx(seen, abs=1e-9)
    assert track.seen_xy == pytest.approx(seen, abs=1e-9)
    assert track.P[0, 0] > P0                       # uncertainty still grows
    run(f, lambda t: [ob('red_buoy', -8.0, 2.0)], 1.0, start=t)
    assert [tr.id for tr in f.tracks] == [track.id]


def test_coasting_moving_track_still_predicts():
    f = TrackFilter(CFG)
    t = run(f, lambda t: [ob('yellow_target_boat', -8.0 - 0.8 * t, 2.0)], 3.0)
    (track,) = f.tracks
    x0 = track.x[0]
    run(f, lambda t: [], 1.0, start=t)
    assert track.x[0] == pytest.approx(x0 - 0.8, abs=0.15)


def pause_then_cross(speed, pause=4.0, rng=10.0):
    """Cross, pause long enough to turn STATIC, then cross again at ``speed``."""
    def y(t):
        return 0.8 * min(t, 2.0) + speed * max(t - 2.0 - pause, 0.0)
    return lambda t: [ob('yellow_target_boat', rng, -3.0 + y(t))]


@pytest.mark.parametrize('speed', [0.5, 0.65, 0.8])
@pytest.mark.parametrize('rate', [10.0, 15.0, 30.0])
def test_boat_that_pauses_then_crosses_turns_moving(speed, rate, monkeypatch):
    monkeypatch.setitem(globals(), 'RATE', rate)
    f = TrackFilter(CFG)
    t = run(f, pause_then_cross(speed), 6.0, noise=0.05)
    (track,) = f.tracks
    assert track.motion == MOTION_STATIC          # the pause was long enough
    moving_at = None
    while t < 30.0 and moving_at is None:
        t = run(f, pause_then_cross(speed), 0.5, start=t, noise=0.05)
        if track.motion == MOTION_MOVING:
            moving_at = t
    assert moving_at is not None and moving_at - 6.0 <= 6.0, moving_at


@pytest.mark.parametrize('rate', [10.0, 15.0, 30.0])
def test_hysteresis_is_counted_in_seconds(rate, monkeypatch):
    monkeypatch.setitem(globals(), 'RATE', rate)
    f = TrackFilter(CFG)
    t = run(f, lambda t: [ob('yellow_target_boat', 10.0, 0.0)], 1.0)
    (track,) = f.tracks
    static_s = CFG['class_groups']['boat']['static_s']
    while track.motion != MOTION_STATIC:
        t = run(f, lambda t: [ob('yellow_target_boat', 10.0, 0.0)], 1 / rate, start=t)
    # Static evidence starts once the young bound is narrow enough; from then on the
    # flip takes static_s of updates whatever the frame rate.
    assert track.static_s == pytest.approx(static_s, abs=1.01 / rate)


def reversal_yaw(rate=0.4, start=3.0, ramp=3.0):
    """Yaw of a turn that reverses: +rate, a linear ramp to -rate, then -rate."""
    ts = np.arange(0.0, 30.0, 1e-3)
    r = rate * (1 - 2 * np.clip((ts - start) / ramp, 0, 1))
    yaw = np.concatenate([[0.0], np.cumsum(r[:-1]) * 1e-3])
    return lambda t: float(np.interp(t, ts, yaw))


@pytest.mark.parametrize('lag', [0.2, 0.3])
def test_young_boat_stays_moving_through_a_lagged_yaw_reversal(lag):
    """A lag fakes rho*lag*dr/dt, largest where the yaw rate crosses zero (R3 in §8)."""
    yaw = reversal_yaw()
    pose_at = yawing_pose(yaw)
    rng = np.random.default_rng(7)
    f = TrackFilter(CFG)
    motions = []
    for k in range(int(10.0 * RATE)):
        t = 1.5 + (k + 1) / RATE
        world = np.array([8.0, -4.0 + 0.8 * (t - 1.5)])
        c, s = math.cos(yaw(t - lag)), math.sin(yaw(t - lag))   # heading lags truth
        local = np.array([[c, s], [-s, c]]) @ world + rng.normal(0, 0.05, 2)
        f.step(frame(t, [ob('yellow_target_boat', *local)]), t, pose_at)
        motions += [(t, tr.motion) for tr in f.tracks]
    assert motions and all(m == MOTION_MOVING for t, m in motions if t > motions[0][0] + 2.0)


def test_young_boat_track_does_not_turn_static():
    f = TrackFilter(CFG)
    run(f, lambda t: [ob('yellow_target_boat', 8 + 0.8 * t, 3.0)], 6.0, noise=0.05)
    (track,) = f.tracks
    assert track.motion == MOTION_MOVING and track.static_s == 0


def test_a_buoy_returning_deeper_than_the_zed_covariance_keeps_its_id():
    """2026-10-25: the same pole came back 0.6-2.5 m deeper at 6-10 m, ZED sd 0.15 m."""
    f = TrackFilter(CFG)

    def zed(x):
        o = ob('green_pole_buoy', x, 0.5, backend_id='1326')
        o.position_covariance = [0.0225, 0, 0, 0, 0.0225, 0, 0, 0, 0.0225]
        return o
    t = run(f, lambda t: [zed(10.0)], 3.0)
    (track,) = f.tracks
    run(f, lambda t: [zed(12.0)], 2.0, start=t)
    assert [tr.id for tr in f.tracks] == [track.id]
    assert track.motion == MOTION_STATIC


def test_the_depth_term_does_not_merge_two_poles_side_by_side():
    """The radial sigma is along the bearing only: a pole 1.5 m beside one at 10 m is new."""
    f = TrackFilter(CFG)
    t = run(f, lambda t: [ob('green_pole_buoy', 10.0, 0.0)], 3.0)
    run(f, lambda t: [ob('green_pole_buoy', 10.0, 0.0), ob('green_pole_buoy', 10.0, 1.5)],
        2.0, start=t)
    assert len(f.tracks) == 2


def test_depth_term_false_leaves_out_only_the_radial_depth_k_term():
    """lidar_fusion's input carries the depth term itself; heading and lag terms stay."""
    rows = {}
    for flag in (True, False):
        cfg = copy.deepcopy(CFG)
        cfg['meas']['depth_term'] = flag
        _, Rz, _ = TrackFilter(cfg)._measurement(
            ob('red_buoy', 10.0, 0.0), np.eye(3), np.zeros(3), np.zeros(3), np.zeros(3), 0.2)
        rows[flag] = Rz
    depth = (CFG['meas']['depth_k'] * 100.0) ** 2
    assert rows[True][0, 0] - rows[False][0, 0] == pytest.approx(depth)
    assert rows[True][1, 1] == pytest.approx(rows[False][1, 1])
    assert CFG['meas']['depth_term'] is True


def test_yaw_rate_falls_back_to_a_backward_difference_when_tf_ends_at_the_stamp():
    """A fresh frame: TF stops just past its stamp, so t + yaw_dt is not there yet."""
    base = yawing_pose(lambda t: 0.4 * t)

    def pose_at(t, frame_id):
        if t > now[0] + 0.02:
            raise LookupError(t)
        return base(t, frame_id)
    now = [0.0]
    for backward, expect in ((False, None), (True, 0.4)):
        cfg = copy.deepcopy(CFG)
        cfg['meas']['yaw_rate_backward'] = backward
        f = TrackFilter(cfg)
        for k in range(20):
            now[0] = 1.0 + k / RATE
            f.step(frame(now[0], [ob('red_buoy', 8.0, 0.0)]), now[0], pose_at)
        rates = [r for _, r, _, _ in f.yaw_rates]
        if expect is None:
            assert rates == [] and f.yaw_rate_from['none'] == 20
        else:
            assert rates and all(r == pytest.approx(expect) for r in rates)
            assert f.yaw_rate_from['backward'] == 20


def zed_buoy(x, y):
    """Report a buoy as the ZED does close in: millimetre covariance (2026-10-31 bags)."""
    o = ob('green_buoy', x, y, backend_id='2', score=0.4)
    o.position_covariance = [4.3e-5, 0, 0, 0, 1.1e-5, 0, 0, 0, 1.1e-5]
    return o


def odom_steps(steps, lateral=0.0):
    """Odom that steps along x by (time, metres) while the boat sits still (no GPS, 10-31)."""
    def pose_at(t, frame_id):
        return np.eye(3), np.array([sum(d for at, d in steps if t >= at), lateral, 0.0])
    return pose_at


# 10-31 calib1031_0440, the 0.4 s before id 4 started: odom stepped 0.082, 0.086 and
# 0.104 m, each before the track had taken up the last.
BAG_STEPS = ((5.0, 0.08), (5.17, 0.09), (5.4, 0.10))


@pytest.mark.parametrize('layer', ['pose_sigma', 'merge'])
def test_a_10cm_odom_step_does_not_track_a_static_buoy_twice(layer):
    """10-31: a 10 cm odom step at 1.2 m started id 4 beside id 1 for 9-18 s.

    Each layer alone keeps one id: the localization term keeps the step in gate, and the
    merge folds the duplicate the step started back into the older id.
    """
    cfg = copy.deepcopy(CFG)
    cfg['candidate']['min_range_m'] = 0.0      # the bench buoy sat 1.2 m off the camera
    if layer == 'merge':
        cfg['meas']['pose_sigma_m'] = 0.0
        cfg['meas']['depth_k'] = 0.01          # the 10-31 term: a wider one keeps the step in gate
    else:
        cfg['merge']['groups'] = []
    f = TrackFilter(cfg)
    pose_at = odom_steps(BAG_STEPS)
    t = run(f, lambda t: [zed_buoy(1.2, 0.0)], 5.0, pose_at=pose_at, noise=0.002)
    (track,) = f.tracks
    most = 1
    for _ in range(10):
        t = run(f, lambda t: [zed_buoy(1.2, 0.0)], 1.0, start=t, pose_at=pose_at,
                noise=0.002)
        most = max(most, len(f.tracks))
    assert [tr.id for tr in f.tracks] == [track.id] and most == 1
    assert track.x[0] == pytest.approx(1.47, abs=0.03)       # follows the stepped odom
    assert (f.merged > 0) == (layer == 'merge')


@pytest.mark.parametrize('rng', [3.0, 10.0, 20.0])
def test_gate_buoys_1_5m_apart_stay_two_tracks_through_odom_steps(rng):
    """The narrowest gate (1.5 m) seen together, odom jumping 10 cm: never merged."""
    f = TrackFilter(CFG)
    pose_at = odom_steps([(2.0 + k, (-1) ** k * 0.10) for k in range(6)], lateral=0.05)
    run(f, lambda t: [zed_buoy(rng, -0.75), zed_buoy(rng, 0.75)], 8.0, pose_at=pose_at,
        noise=0.02)
    assert len(f.tracks) == 2 and f.merged == 0
    assert sorted(round(tr.x[1] / 0.75) for tr in f.tracks) == [-1, 1]


def test_merge_never_folds_buoys_seen_in_one_frame_or_1_5m_apart():
    """Seen alternately 1.5 m apart (outside radius_m), or together 0.4 m apart: both kept."""
    f = TrackFilter(CFG)
    run(f, lambda t: [zed_buoy(3.0, 0.0) if int(t * 2) % 2 else zed_buoy(3.0, 1.5)], 6.0)
    assert len(f.tracks) == 2 and f.merged == 0
    f = TrackFilter(CFG)
    run(f, lambda t: [ob('red_buoy', 3.0, 0.0), ob('red_buoy', 3.0, 0.4)], 3.0)
    assert len(f.tracks) == 2 and f.merged == 0
    # One of the pair drops out of the backend for a while: still not folded.
    run(f, lambda t: [ob('red_buoy', 3.0, 0.0)], 3.0, start=3.0)
    assert len(f.tracks) == 2 and f.merged == 0


def test_a_merged_away_id_stays_co_seen_under_the_survivor():
    """C was seen with B, B folds into A: C and A (now close) must not merge either."""
    f = TrackFilter(CFG)
    t = run(f, lambda t: [ob('red_buoy', 3.0, 0.0), ob('red_buoy', 3.0, 3.0),
                          ob('red_buoy', 3.0, 6.0)], 2.0)
    a, b, c = sorted(f.tracks, key=lambda tr: tr.id)
    for tr in (a, b, c):
        tr.co_seen.clear()
    b.co_seen[c.id], c.co_seen[b.id] = t, t
    b.x[:2] = a.x[:2] + 0.1
    f._merge(t + 1.0)
    assert f.merged == 1 and [tr.id for tr in f.tracks] == [a.id, c.id]
    assert c.co_seen == {a.id: t}
    c.x[:2] = a.x[:2] + 0.1
    f._merge(t + 2.0)
    assert f.merged == 1 and len(f.tracks) == 2


def test_close_confirmed_boats_of_one_class_never_merge():
    """Boats really pass close, so only the buoy group merges."""
    f = TrackFilter(CFG)
    t = run(f, lambda t: [ob('yellow_target_boat', 5.0, 0.0),
                          ob('yellow_target_boat', 5.0, 4.0)], 2.0)
    first, second = sorted(f.tracks, key=lambda tr: tr.id)
    second.x[:2] = first.x[:2] + 0.1
    second.co_seen.clear()
    first.co_seen.clear()
    f._merge(t + 60.0)
    assert f.merged == 0 and len(f.tracks) == 2
    # The same pair as buoys does fold, so the check above is not vacuous.
    g = TrackFilter(CFG)
    t = run(g, lambda t: [ob('red_buoy', 5.0, 0.0), ob('red_buoy', 5.0, 4.0)], 2.0)
    first, second = sorted(g.tracks, key=lambda tr: tr.id)
    second.x[:2] = first.x[:2] + 0.1
    second.co_seen.clear()
    first.co_seen.clear()
    g._merge(t + 60.0)
    assert g.merged == 1


def test_a_filter_from_raw_tracker_yaml_takes_the_camera_fov():
    """tracker.yaml has no fov: TrackFilter reads camera.yaml's (replay builds it this way)."""
    from pathlib import Path

    import yaml

    from mhseals_nav.yaml_params import camera_fov
    raw = yaml.safe_load((Path(__file__).parents[1] / 'config/tracker.yaml').read_text())
    f = TrackFilter(raw['/**']['ros__parameters'])
    fov, R, p = camera_fov(), np.eye(3), np.zeros(3)
    assert f.cfg['fov'] == fov
    assert f.in_fov(R, p, 'base_link', (fov['range'] - 0.1, 0.0))
    assert not f.in_fov(R, p, 'base_link', (fov['range'] + 0.1, 0.0))
    side = fov['hfov'] / 2 + 0.05
    assert not f.in_fov(R, p, 'base_link', (math.cos(side), math.sin(side)))


def polar(rng, bearing_deg, z=0.05):
    b = math.radians(bearing_deg)
    return [rng * math.cos(b), rng * math.sin(b), z]


def lake_cloud(t):
    """The 11-28 scene: a ball and a thin pole as compact returns, a shore wall at 12 m."""
    ball = [polar(8.0 + d, a) for d, a in ((0, -0.4), (0.05, 0), (0, 0.4), (0.1, 0.2))]
    pole = [polar(8.0, -20.0, z) for z in (0.3, 0.6)]               # two returns: thin
    shore = [polar(12.0, a) for a in np.arange(20.0, 45.0, 0.5)]
    return np.array(ball + pole + shore)


def test_lidar_support_confirms_buoys_with_returns_and_holds_camera_ghosts():
    """11-28: sunset yellows had no lidar return; the ball and the poles did.

    The camera reads each buoy short (6 of 8 m, as the ZED did). A ghost over open water
    and a ghost in front of the shore (returns in its range window, but filling the flanks
    too) stay candidates; the pole confirms on two returns (its class allowance), the ball
    on four.
    """
    f = TrackFilter(CFG)
    scene = [ob('green_buoy', *polar(6.0, 0.0)[:2]), ob('red_pole_buoy', *polar(6.0, -20)[:2]),
             ob('yellow_buoy', *polar(6.0, 10.0)[:2]), ob('blue_buoy', *polar(8.0, 32)[:2])]
    t = 0.0
    for k in range(int(4.0 * RATE)):
        t = (k + 1) / RATE
        f.support.add(t - 0.05, (0.0, 0.0, 0.0), lake_cloud(t))
        f.step(frame(t, list(scene)), t, fixed_pose)
    confirmed = {tr.class_id: tr.lidar for tr in f.tracks}
    assert confirmed == {'green_buoy': LIDAR_SUPPORTED, 'red_pole_buoy': LIDAR_SUPPORTED}
    held = {tr.class_id for tr in f.all if not tr.confirmed}
    assert held == {'yellow_buoy', 'blue_buoy'}
    assert f.lidar_counts['supported'] == 2 and f.lidar_counts['uncovered'] == 0


def test_without_lidar_coverage_a_candidate_confirms_as_before_and_is_flagged():
    """No cloud (or out of range): the camera alone confirms, counted as uncovered."""
    f = TrackFilter(CFG)
    run(f, lambda t: [ob('yellow_buoy', 6.0, 0.0)], 1.0)
    far = TrackFilter(CFG)
    beyond = CFG['lidar_support']['max_range_m'] + 2.0
    for k in range(int(1.0 * RATE)):
        t = (k + 1) / RATE
        far.support.add(t, (0.0, 0.0, 0.0), lake_cloud(t))
        far.step(frame(t, [ob('yellow_buoy', beyond, 0.0)]), t, fixed_pose)
    for g in (f, far):
        (track,) = g.tracks
        assert track.lidar == LIDAR_UNCOVERED and g.lidar_counts['uncovered'] == 1


def test_lidar_refinement_puts_the_track_on_the_returns_and_collapses_depth_scatter():
    """11-28: the ZED put the ball 1.5 m short with metres of scatter; the lidar had it.

    With refine the supported observations take the returns' range, so one track sits on
    the lidar ball; without it the track keeps the camera's short depth.
    """
    rng = np.random.default_rng(3)

    def track_ball(refine):
        cfg = copy.deepcopy(CFG)
        cfg['lidar_support']['refine'] = refine
        f = TrackFilter(cfg)
        for k in range(int(6.0 * RATE)):
            t = (k + 1) / RATE
            f.support.add(t - 0.05, (0.0, 0.0, 0.0), lake_cloud(t))
            depth = 8.0 * rng.uniform(0.55, 0.95)          # the ZED's short, scattered range
            f.step(frame(t, [ob('green_buoy', *polar(depth, 0.0)[:2])]), t, fixed_pose)
        return f

    refined, raw = track_ball(True), track_ball(False)
    (track,) = refined.tracks
    centre = 8.0 + CFG['radius']['green_buoy']           # the returns are its near surface
    assert abs(math.hypot(*track.x[:2]) - centre) < 0.1 and refined.lidar_counts['refined'] > 0
    assert all(math.hypot(*tr.x[:2]) < 7.6 for tr in raw.tracks)


def test_water_specks_and_an_owned_object_do_not_support_a_camera_ghost():
    """11-28: a camera green_pole ghost sat over water specks (z -0.08, intensity ~2, one
    scan in many) and on the bearing of the ball, which a track already stood on.

    The ball (intensity 12, every scan) confirms; the ghost over the specks stays a candidate,
    and a second class on the ball's returns folds into the ball (its votes do not win).
    """
    f = TrackFilter(CFG)
    rng = np.random.default_rng(5)
    t = 0.0
    for k in range(int(5.0 * RATE)):
        t = (k + 1) / RATE
        ball = [polar(8.0 + d, a) for d, a in ((0, -0.4), (0.05, 0), (0, 0.4), (0.1, 0.2))]
        specks = [polar(6.0 + rng.normal(0, 0.3), 30 + rng.normal(0, 3), -0.08)
                  for _ in range(4 if k % 7 == 0 else 0)]      # loud, but rare and wet
        points = np.array(ball + specks)
        intensity = np.array([12.0] * len(ball) + [2.0] * len(specks))
        f.support.add(t - 0.05, (0.0, 0.0, 0.0), points, intensity)
        scene = [ob('green_buoy', *polar(6.0, 0.0)[:2]),
                 ob('green_pole_buoy', *polar(4.5, 30)[:2])]
        if t > 2.0:                     # the ball is tracked: a flip onto its returns
            scene.append(ob('yellow_buoy', *polar(5.5, 0.5)[:2]))
        f.step(frame(t, scene), t, fixed_pose)
    assert {tr.class_id for tr in f.tracks} == {'green_buoy'}
    assert {tr.class_id for tr in f.all if not tr.confirmed} == {'green_pole_buoy'}
    (ball,) = f.tracks
    assert f.lidar_counts['folded'] > 0 and ball.votes['yellow_buoy'] > 0


def test_a_class_that_confirmed_first_yields_to_the_majority_on_the_same_object():
    """11-28: the red pole confirmed first as red_buoy and owned its returns.

    The pole's own detections (the majority, scored higher) land on the same lidar object;
    they fold into the track, whose reported class turns red_pole_buoy. One track remains.
    """
    f = TrackFilter(CFG)
    t = 0.0
    for k in range(int(8.0 * RATE)):
        t = (k + 1) / RATE
        f.support.add(t - 0.05, (0.0, 0.0, 0.0), lake_cloud(t), None)
        early = t < 1.5
        scene = [ob('red_buoy' if early else 'red_pole_buoy', *polar(6.0, 0.0)[:2],
                    score=0.5 if early else 0.7)]
        f.step(frame(t, scene), t, fixed_pose)
    (track,) = f.tracks
    assert track.class_id == 'red_pole_buoy' and f.reclassed == 1
    assert len(f.all) == 1 or all(not tr.confirmed for tr in f.all if tr is not track)


def test_a_coasting_static_buoy_does_not_take_a_detection_metres_away():
    """11-28: a green pole out of view for 15 s took a ghost's detection 8 m away (its
    predicted P had grown); it gates at its measured covariance and stays put."""
    away = (4.0, 19.0)                  # the camera looks back while the pole coasts
    pose_at = yawing_pose(lambda t: math.pi if away[0] <= t < away[1] else 0.0)
    f = TrackFilter(CFG)
    t = run(f, lambda t: [ob('green_pole_buoy', 8.0, -3.0)], 4.0, pose_at=pose_at)
    (pole,) = f.tracks
    assert pole.motion == MOTION_STATIC
    # Back in view, nothing seen for 4 s: the yaw-rate lag window (3 s) forgets the turn.
    t = run(f, lambda t: [], 19.0, start=t, pose_at=pose_at)
    run(f, lambda t: [ob('green_pole_buoy', 4.0, 3.0)], 0.5, start=t, pose_at=pose_at)
    assert any(tr is pole for tr in f.all)
    assert pole.x[:2] == pytest.approx([8.0, -3.0], abs=0.2)


def test_a_far_observation_does_not_drag_a_passed_track_behind_the_camera():
    # crane sim 12-06, nav channel: gate 1's red pole (3.3, 1.1) is confirmed, then the boat passes
    # it and looks on along +x; gate 2's red pole at (30.9, 1.0) is seen at ~27 m, on a bearing a
    # few degrees from the passed pole's. Its radial sigma (depth_k rho^2) is ~15 m there, so the
    # pole behind would gate; it must keep its place and the far pole get its own track.
    f = TrackFilter(CFG)
    t = run(f, lambda t: [ob('red_pole_buoy', 3.3, 1.1)], 2.0)
    (gate1,) = f.tracks

    def past(t, frame_id):
        return np.eye(3), np.array([4.4, 0.0, 0.0])
    run(f, lambda t: [ob('red_pole_buoy', 30.9 - 4.4, 1.0)], 3.0, start=t, pose_at=past)
    assert f.tracks[0] is gate1 and gate1.x[0] == pytest.approx(3.3, abs=0.05)
    far = [tr for tr in f.tracks if tr is not gate1]
    assert len(far) == 1 and far[0].x[0] == pytest.approx(30.9, abs=0.1)


def test_a_track_in_view_still_takes_its_observation_at_the_image_edge():
    f = TrackFilter(CFG)
    edge = f.cfg['fov']['hfov'] / 2 + math.radians(5)   # just outside hfov/2
    xy = (4.0 * math.cos(edge), 4.0 * math.sin(edge))
    run(f, lambda t: [ob('red_buoy', *xy)], 2.0)
    assert len(f.tracks) == 1 and f.tracks[0].hits >= 2.0 * RATE - 1
