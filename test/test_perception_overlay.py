"""perception_overlay: boxes, labels and track ticks drawn on a synthetic frame; track matching."""

import cv2
import numpy as np
import pytest

from mhseals_nav import perception_overlay as po
from mhseals_nav.msg import Observation, ObservationArray, Track


def observation(class_id, box, position=(5.0, 0.0, 0.0), backend_id='', score=0.8):
    ob = Observation(class_id=class_id, score=score, backend_id=backend_id)
    ob.position.x, ob.position.y, ob.position.z = position
    ob.has_box2d = box is not None
    if box is not None:
        ob.box2d = list(box)
    return ob


def track(track_id, backend_id=''):
    return Track(id=track_id, class_id='red_buoy', backend_id=backend_id)


def test_draw_puts_each_box_in_its_class_colour_where_the_normalized_box_says():
    frame = np.zeros((360, 640, 3), np.uint8)
    rows = [{'box': (0.25, 0.5, 0.375, 0.75), 'class_id': 'red_buoy', 'score': 0.91, 'track': 7},
            {'box': (0.6, 0.3, 0.7, 0.5), 'class_id': 'green_pole_buoy', 'score': 0.4, 'track': None}]
    out = po.draw(frame, rows, 'zed_native 2 det')
    red = (40, 40, 230)
    # the red box's left edge at u0 = 0.25 * 639, between its top and bottom
    assert tuple(out[230, 160]) == red
    assert tuple(out[260, 160]) == red
    # the green candidate is drawn too (thin), its inside untouched
    assert tuple(out[150, 383]) == (60, 200, 60)
    assert not out[200, 420].any()
    # the label strip sits above the red box; the banner along the bottom edge
    assert (out[170:179, 162:200] == red).all(axis=-1).any()
    assert out[355, 2:40].any()


def test_a_confirmed_box_is_drawn_thicker_and_gets_a_track_label():
    bare = np.zeros((360, 640, 3), np.uint8)
    rows = [{'box': (0.25, 0.5, 0.375, 0.75), 'class_id': 'red_buoy', 'score': 0.9, 'track': None}]
    thin = po.draw(bare.copy(), rows)
    rows[0]['track'] = 12
    thick = po.draw(bare.copy(), rows)
    assert (thick != 0).sum() > (thin != 0).sum()


def test_the_overlay_round_trips_as_a_jpeg_of_the_requested_width():
    frame = np.full((720, 1280, 3), 90, np.uint8)
    data = po.encode(po.draw(po.resize_to(frame, 640), []), 70)
    assert data[:2] == b'\xff\xd8'
    decoded = po.decode_compressed(data, 640)
    assert decoded.shape == (360, 640, 3)
    big = po.encode(frame, 95)
    assert po.decode_compressed(big, 640, last_width=1280).shape == (360, 640, 3)


def test_raw_images_decode_from_rgb_with_row_padding():
    from sensor_msgs.msg import Image
    rgb = np.zeros((4, 6, 3), np.uint8)
    rgb[..., 0] = 200                                  # red in RGB
    padded = np.zeros((4, 20), np.uint8)
    padded[:, :18] = rgb.reshape(4, 18)
    msg = Image(height=4, width=6, encoding='rgb8', step=20, data=padded.tobytes())
    bgr = po.decode_raw(msg)
    assert bgr.shape == (4, 6, 3) and (bgr[..., 2] == 200).all() and not bgr[..., 0].any()
    assert po.decode_raw(Image(encoding='32FC1')) is None


def test_tracks_match_by_backend_id_then_by_bearing_once_each():
    obs = [observation('red_buoy', (0, 0, 0.1, 0.1), (10.0, 0.0, 0.0), backend_id='4'),
           observation('green_buoy', (0, 0, 0.1, 0.1), (8.0, 2.0, 0.0)),
           observation('green_buoy', (0, 0, 0.1, 0.1), (8.0, -4.0, 0.0))]
    tracks = [track(1, backend_id='4'), track(2), track(3)]
    # track 2 lies on observation 1's bearing (ZED depth short: 6 m vs 8 m), track 3 nowhere near
    positions = [(10.0, 0.0, 0.0), (12.0, 3.0, 0.0), (0.0, 9.0, 0.0)]
    assert po.match_tracks(obs, tracks, positions, 4.0) == [1, 2, None]
    assert po.match_tracks(obs, tracks, None) == [1, None, None]


def test_detections_pick_the_image_stamp_else_the_newest_recent_frame():
    def array(t):
        a = ObservationArray()
        a.header.stamp.sec, a.header.stamp.nanosec = int(t), int(round((t % 1) * 1e9))
        return a
    history = [array(10.0), array(10.5), array(11.0)]
    assert po.stamp_s(po.pick_detections(history, 10.45, 0.3, 1.0).header.stamp) == pytest.approx(10.5)
    assert po.stamp_s(po.pick_detections(history, 11.8, 0.3, 1.0).header.stamp) == pytest.approx(11.0)
    assert po.pick_detections(history, 13.0, 0.3, 1.0) is None
    assert po.pick_detections([], 1.0, 0.3, 1.0) is None


def test_rows_keep_only_observations_with_a_box():
    obs = [observation('red_buoy', (0.1, 0.1, 0.2, 0.2)), observation('red_buoy', None)]
    rows = po.rows_for(obs, [5, None])
    assert len(rows) == 1 and rows[0]['track'] == 5 and rows[0]['box'] == pytest.approx((0.1, 0.1, 0.2, 0.2))


def test_unknown_classes_get_a_visible_colour():
    assert po.colour('Red_Light_Buoy') == (40, 40, 230)
    assert po.colour('banner_1') == po.OTHER
    assert cv2.IMWRITE_JPEG_QUALITY


def test_a_detection_without_a_box_is_boxed_by_projecting_its_3d_box():
    intrinsics = (320.0, 320.0, 320.0, 180.0, 640, 360)
    box = po.project_box((10.0, 0.0, 0.0), (1.0, 1.0, 1.0), intrinsics)   # 10 m dead ahead, body axes
    assert box[0] < 0.5 < box[2] and box[1] < 0.5 < box[3]
    assert (box[2] - box[0]) * 640 == pytest.approx(2 * 320 * 0.5 / 9.5, rel=0.01)
    left = po.project_box((10.0, 3.0, 0.0), (1.0, 1.0, 1.0), intrinsics)    # y left -> smaller u
    assert left[2] < box[0]
    assert po.project_box((-5.0, 0.0, 0.0), (1.0, 1.0, 1.0), intrinsics) is None   # behind
    optical = po.project_box((0.0, 0.0, 10.0), (1.0, 1.0, 1.0), intrinsics, optical=True)
    assert optical == pytest.approx(box)
    rows = po.rows_for([observation('green_buoy', None, (10.0, 0.0, 0.0))], [None], intrinsics)
    assert len(rows) == 1 and rows[0]['box'][0] < 0.5 < rows[0]['box'][2]
