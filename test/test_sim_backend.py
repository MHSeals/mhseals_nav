"""sim_backend pure parts: injection geometry, schedules, truth ids, phantoms, ZED packet."""
import math
from pathlib import Path
import re

from mhseals_nav import sim_backend as sb
from mhseals_nav.yaml_params import camera_fov
import numpy as np
import pytest
import yaml

CONFIG = Path(__file__).resolve().parents[1] / 'config' / 'sim_backend.yaml'
UNITY_AXES = np.array([[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])  # x right, y fwd


def cfg():
    """As the node reads it: the camera's FOV under sim_backend.yaml."""
    return dict(yaml.safe_load(CONFIG.read_text())['/**']['ros__parameters'], fov=camera_fov())


def obj(p, v=(0.0, 0.0, 0.0), label='red_buoy', truth_id=None):
    return {'label': label, 'score': 0.8, 'p': np.array(p, float),
            'size': np.array([.4, .4, .6]), 'v': None if v is None else np.array(v, float),
            'id': truth_id}


def test_injection_uses_live_params_without_a_case_and_rows_with_one():
    c = cfg()
    c['inject']['heading_bias_deg'] = 2.0
    assert sb.injection(c, 'none', 1e6)['heading_bias_deg'] == 2.0
    rows = [sb.injection(c, 'metamorphic', t) for t in (0, 59.9, 60, 150, 200, 299)]
    assert [r['heading_bias_deg'] for r in rows] == [0, 0, 5, 0, 0, 0]
    assert [r['heading_lag_s'] for r in rows] == [0, 0, 0, 0.1, 0, 0.3]
    assert rows[4]['extrinsic_yaw_deg'] == 3 and rows[4]['stamp_offset_s'] == 0.1


def test_metamorphic_case_matches_the_spec_schedule():
    rows = cfg()['cases']['metamorphic']
    assert rows['at_s'] == [0, 60, 120, 180, 240]
    assert len({len(v) for v in rows.values()}) == 1


def test_heading_error_is_bias_minus_lag_times_yaw_rate():
    inj = {'heading_bias_deg': 5.0, 'heading_lag_s': 0.2}
    assert sb.heading_error(inj, 0.5) == pytest.approx(math.radians(5) - 0.1)


def test_heading_error_turns_points_about_base_link_and_velocities_with_them():
    t_bc = np.array([1.0, 0.0, 0.0])
    [out] = sb.inject([obj([1.0, 0.0, 0.0], v=[1.0, 0.0, 0.0])], np.eye(3), t_bc,
                      math.pi / 2, 0.0)
    assert out['p'] == pytest.approx([-1.0, 2.0, 0.0])
    assert out['v'] == pytest.approx([0.0, 1.0, 0.0])


def test_extrinsic_error_turns_points_about_the_camera():
    [out] = sb.inject([obj([1.0, 0.0, 0.0], v=None)], np.eye(3), np.array([1.0, 0, 0]),
                      0.0, math.pi / 2)
    assert out['p'] == pytest.approx([0.0, 1.0, 0.0]) and out['v'] is None


@pytest.mark.parametrize('heading, extrinsic', [(0.1, 0.0), (0.0, -0.05), (0.07, 0.03)])
def test_errors_are_yaw_rotations_in_the_world_whatever_the_camera_axes(heading, extrinsic):
    """Lift injected points as turns about base_link (heading) or the camera (extrinsic).

    Holds with Unity's camera axes (x right, y forward) as with any other.
    """
    t_bc = np.array([0.6, 0.1, 0.4])
    p = np.array([0.5, 8.0, -0.3])  # 8 m ahead
    [out] = sb.inject([obj(p)], UNITY_AXES, t_bc, heading, extrinsic)
    base = UNITY_AXES @ p + t_bc
    expected = sb.rz(heading) @ (sb.rz(extrinsic) @ (base - t_bc) + t_bc)
    assert UNITY_AXES @ out['p'] + t_bc == pytest.approx(expected)


def test_camera_and_world_lifts_round_trip():
    pose = (sb.rz(0.7), np.array([3.0, -2.0, 0.1]))
    p = np.array([1.0, 5.0, 0.2])
    p_w = sb.to_world(p, pose, UNITY_AXES, np.array([.5, 0, .3]))
    assert sb.to_camera(p_w, pose, UNITY_AXES, np.array([.5, 0, .3])) == pytest.approx(p)


def test_the_camera_fov_is_stated_once():
    """camera.yaml backend.fov (radians) is the FOV; no other config carries one."""
    config = CONFIG.parent
    assert camera_fov() == {'hfov': pytest.approx(math.radians(110.0)), 'range': 20.0}
    for name in ('sim_backend.yaml', 'tracker.yaml', 'tasks/search.yaml'):
        assert not re.search(r'\b(hfov_deg|range_m)\b', (config / name).read_text()), name
    raw = yaml.safe_load(CONFIG.read_text())['/**']['ros__parameters']
    assert 'fov' not in raw


def test_fov_follows_base_forward_and_range():
    fov = {'hfov': math.radians(110.0), 'range': 20.0}
    assert sb.in_fov(np.array([0.0, 10.0, 0.0]), UNITY_AXES, fov)
    assert not sb.in_fov(np.array([0.0, -10.0, 0.0]), UNITY_AXES, fov)   # behind
    assert not sb.in_fov(np.array([10.0, 5.0, 0.0]), UNITY_AXES, fov)    # 63 deg off axis
    assert not sb.in_fov(np.array([0.0, 21.0, 0.0]), UNITY_AXES, fov)


def test_truth_match_takes_the_nearest_same_label_within_reach():
    elements = [{'label': 'red_buoy', 'x': 0.0, 'y': 0.0},
                {'label': 'green_buoy', 'x': 0.1, 'y': 0.0},
                {'label': 'red_buoy', 'x': 0.5, 'y': 0.0}]
    assert sb.match_truth('red_buoy', (0.4, 0.0), elements, 1.0) == 2
    assert sb.match_truth('green_buoy', (0.4, 0.0), elements, 1.0) == 1
    assert sb.match_truth('red_buoy', (3.0, 0.0), elements, 1.0) is None


def test_phantoms_are_off_by_default_so_nav_sims_see_only_the_course():
    c = cfg()
    assert c['phantoms']['enabled'] is False
    assert sb.phantoms(c['phantoms'], 5.0) == []
    det = [('red_buoy', 0.9, np.array([0.0, 5.0, 0.0]), np.ones(3))]
    centre = np.array([*c['phantoms']['boat']['centre'], 0.0])
    looking_at = (np.eye(3), centre - [8.0, 0.0, 0.0])
    assert len(sb.scene(det, 1.0, looking_at, UNITY_AXES, np.zeros(3), c, [])) == 1


def phantom_cfg():
    c = cfg()
    c['phantoms']['enabled'] = True
    return c


def test_phantoms_circle_at_their_speed():
    ph = phantom_cfg()['phantoms']
    for t in (0.0, 3.3, 17.0):
        [(label, p, v, size)] = sb.phantoms(ph, t)
        assert np.linalg.norm(v) == pytest.approx(0.8)
        assert np.linalg.norm(p[:2] - ph['boat']['centre']) == pytest.approx(3.0)
        assert float(np.dot(v, p - [*ph['boat']['centre'], 0])) == pytest.approx(0, abs=1e-9)


def test_scene_adds_truth_ids_and_only_phantoms_in_view():
    c = phantom_cfg()
    centre = np.array([*c['phantoms']['boat']['centre'], 0.0])
    elements = [{'label': 'red_buoy', 'x': 5.0, 'y': 0.0}]
    looking_at = (np.eye(3), centre - [8.0, 0.0, 0.0])            # phantom ahead
    looking_away = (sb.rz(math.pi), centre - [8.0, 0.0, 0.0])
    det = [('red_buoy', 0.9, np.array([5.0, 8.0, 0.0]), np.ones(3))]
    pose = (np.eye(3), np.array([0.0, 0.0, 0.0]))
    buoy, *_ = sb.scene([('red_buoy', 0.9, np.array([0.0, 5.0, 0.0]), np.ones(3))], 0.0,
                        pose, UNITY_AXES, np.zeros(3), c, elements)
    assert buoy['id'] == 0 and buoy['v'] == pytest.approx([0, 0, 0])
    seen = sb.scene(det, 1.0, looking_at, UNITY_AXES, np.zeros(3), c, [])
    assert [o['id'] for o in seen] == [None, sb.PHANTOM_ID]
    assert np.linalg.norm(seen[1]['v']) == pytest.approx(0.8)
    assert len(sb.scene(det, 1.0, looking_away, UNITY_AXES, np.zeros(3), c, [])) == 1
    assert len(sb.scene(det, 1.0, None, UNITY_AXES, np.zeros(3), c, elements)) == 1


def test_a_truth_element_with_detect_as_is_reported_as_that_label():
    elements = [{'label': 'red_pole_buoy', 'x': 5.0, 'y': 0.0, 'detect_as': 'red_light_buoy'},
                {'label': 'red_pole_buoy', 'x': 5.0, 'y': 9.0}]
    pose = (np.eye(3), np.array([0.0, 0.0, 0.0]))
    det = [('red_pole_buoy', 0.9, np.array([0.0, 5.0, 0.0]), np.ones(3)),
           ('red_pole_buoy', 0.9, np.array([9.0, 5.0, 0.0]), np.ones(3))]
    seen = sb.scene(det, 0.0, pose, UNITY_AXES, np.zeros(3), cfg(), elements)
    assert [o['label'] for o in seen] == ['red_light_buoy', 'red_pole_buoy']


def test_zed_packet_carries_ids_tracking_ok_and_a_box_around_the_centre():
    K = sb.pinhole((1280, 720), math.radians(110.0))
    packet = sb.zed_packet(1_500_000_000, 'front_camera_link',
                           [obj([0.5, 6.0, 0.0], truth_id=3), obj([0.0, 6.0, 0.0])], UNITY_AXES, K,
                           (1280, 720))
    assert packet['header'] == {'stamp': {'sec': 1, 'nanosec': 500_000_000},
                                'frame_id': 'front_camera_link'}
    first, second = packet['objects']
    assert (first['label_id'], second['label_id']) == (3, -1)
    assert first['tracking_state'] == 1 and first['confidence'] == pytest.approx(80)
    (u0, v0), _, (u1, v1), _ = [c['kp'] for c in first['bounding_box_2d']['corners']]
    u, v = sb.project(np.array(first['position']), UNITY_AXES, K)
    assert u0 < u < u1 and v0 < v < v1 and u > 640  # right of the optical axis


def test_zed_mode_runs_the_boat_conversion():
    pytest.importorskip('rclpy')
    from mhseals_nav.msg import Observation
    objects = [obj([0.5, 6.0, 0.1], v=[0.2, 0.0, 0.0], truth_id=3), obj([0.0, 9.0, 0.0])]
    K = sb.pinhole((1280, 720), math.radians(110.0))
    zed = sb.observations(objects, 2_000_000_000, 'cam', 'zed', UNITY_AXES, K, (1280, 720))
    plain = sb.observations(objects, 2_000_000_000, 'cam', 'plain', UNITY_AXES, K, (1280, 720))
    assert zed.backend == plain.backend == 'sim'
    assert [o.backend_id for o in zed.observations] == ['3', '']
    assert zed.observations[0].velocity_kind == Observation.VELOCITY_WORLD
    assert zed.observations[0].velocity.x == pytest.approx(0.2)
    assert all(o.has_box2d for o in zed.observations)
    assert not any(o.has_box2d or o.backend_id or o.velocity_kind for o in plain.observations)
    for z, p in zip(zed.observations, plain.observations):
        assert (z.position.x, z.position.y) == pytest.approx((p.position.x, p.position.y))


def test_roll_pitch_and_offset_are_about_the_camera_and_cases_default_them_to_zero():
    p = np.array([0.0, 8.0, 0.0])            # Unity axes: 8 m ahead
    [out] = sb.inject([obj(p)], UNITY_AXES, np.array([0.5, 0, 0.4]), 0.0, 0.0,
                      tilt=(0.0, math.radians(1.0)), offset=(0.0, 0.05, 0.0))
    base = UNITY_AXES @ out['p']
    assert base[0] == pytest.approx(8.0, abs=2e-3)
    assert base[2] == pytest.approx(-8.0 * math.sin(math.radians(1.0)), abs=1e-6)
    assert base[1] == pytest.approx(0.05)
    assert sb.injection(cfg(), 'metamorphic', 0)['extrinsic_roll_deg'] == 0.0


def noise(**kw):
    return {'merge_gap_px': 0.0, 'box_px': 0.0, 'depth_k': 0.0, 'depth_tau_s': 1.0, **kw}


def test_noisy_merges_near_same_label_boxes_into_the_union_keeping_the_nearer_id():
    K = sb.pinhole((1280, 720), math.radians(110.0))
    near, far = obj([-0.35, 8.0, 0.0], truth_id=1), obj([0.35, 8.3, 0.0], truth_id=2)
    other = obj([2.0, 8.0, 0.0], label='green_buoy', truth_id=3)
    out = sb.noisy([near, far, other], UNITY_AXES, K, noise(merge_gap_px=20.0), {},
                   np.random.default_rng(0), 0.0)
    assert sorted(o['id'] for o in out) == [1, 3]
    merged = next(o for o in out if o['id'] == 1)
    b1, b2 = sb.pixel_box(near, UNITY_AXES, K), sb.pixel_box(far, UNITY_AXES, K)
    assert merged['box'][0] == pytest.approx(min(b1[0], b2[0]))
    assert merged['box'][2] == pytest.approx(max(b1[2], b2[2]))
    assert np.linalg.norm(merged['p']) == pytest.approx(
        (np.linalg.norm(near['p']) + np.linalg.norm(far['p'])) / 2)
    apart = sb.noisy([near, far], UNITY_AXES, K, noise(merge_gap_px=1.0), {},
                     np.random.default_rng(0), 0.0)
    assert len(apart) == 2


def test_depth_error_is_along_the_ray_correlated_per_id_and_leaves_the_box_on_truth():
    K = sb.pinhole((1280, 720), math.radians(110.0))
    o = obj([1.0, 10.0, 0.0], truth_id=4)
    state, rng, errs = {}, np.random.default_rng(1), []
    for k in range(400):
        [out] = sb.noisy([o], UNITY_AXES, K, noise(depth_k=0.01), state, rng, k * 0.05)
        assert np.cross(out['p'], o['p']) == pytest.approx(np.zeros(3), abs=1e-9)
        assert out['box'] == pytest.approx(sb.pixel_box(o, UNITY_AXES, K))
        errs.append(np.linalg.norm(out['p']) - np.linalg.norm(o['p']))
    errs = np.array(errs)
    rho2 = np.linalg.norm(o['p']) ** 2
    assert np.std(errs) == pytest.approx(0.01 * rho2, rel=0.35)
    lag1 = np.corrcoef(errs[:-1], errs[1:])[0, 1]
    assert lag1 == pytest.approx(math.exp(-0.05), abs=0.05)


def test_box_jitter_moves_each_edge_independently():
    K = sb.pinhole((1280, 720), math.radians(110.0))
    o = obj([0.0, 6.0, 0.0])
    rng = np.random.default_rng(2)
    truth = sb.pixel_box(o, UNITY_AXES, K)
    boxes = [sb.noisy([o], UNITY_AXES, K, noise(box_px=1.5), {}, rng, 0)[0]['box']
             for _ in range(500)]
    d = np.subtract(boxes, truth)
    assert d.std(axis=0) == pytest.approx([1.5] * 4, rel=0.15)


def test_course_truth_relative_to_the_data_root(tmp_path, monkeypatch):
    # crane_full_stack writes the truth under the data root; the YAML names it relatively.
    assert sb.truth_path('/bags/t.json', tmp_path) == Path('/bags/t.json')
    assert sb.truth_path('course_truth.json', tmp_path) == tmp_path / 'course_truth.json'
    monkeypatch.setenv('MHSEALS_DATA', str(tmp_path))
    assert sb.truth_path('course_truth.json') == tmp_path / 'course_truth.json'
    config = yaml.safe_load(CONFIG.read_text())['/**']['ros__parameters']
    assert not Path(config['course_truth']).is_absolute()
    assert sb.truth_elements('{"elements": [{"label": "red_buoy"}, {"label": ""}]}') == [
        {'label': 'red_buoy'}]


def test_detections_past_the_zed_range_are_dropped():
    fov = cfg()['fov']
    near = ('red_pole_buoy', 1.0, np.array([19.0, 3.0, 0.2]), np.ones(3))
    far = ('red_pole_buoy', 1.0, np.array([30.5, 1.0, 0.0]), np.ones(3))
    assert sb.in_range([near, far], fov['range']) == [near]
