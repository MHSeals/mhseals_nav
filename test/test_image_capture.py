"""image_capture: dedup rules, file layout, and a node round trip (start, save JPEG + sidecar, stop);
perception_overlay's node publishes only while subscribed."""
import datetime
import json
import time

import cv2
import numpy as np
import pytest

from mhseals_nav import image_capture as ic
from mhseals_nav import images

rclpy = pytest.importorskip('rclpy')

CFG = {'dedup.diff': 3.0, 'dedup.max_gap_s': 10.0}


def test_decide_keeps_the_rate_and_drops_still_unchanged_frames_but_not_forever():
    assert ic.decide(0.0, None, 1.0, True, None, CFG) == 'save'
    assert ic.decide(0.5, 0.0, 1.0, False, 50.0, CFG) == 'rate'
    assert ic.decide(1.0, 0.0, 1.0, False, 0.1, CFG) == 'save'          # moving: always
    assert ic.decide(1.0, 0.0, 1.0, True, 0.5, CFG) == 'duplicate'      # still and unchanged
    assert ic.decide(1.0, 0.0, 1.0, True, 9.0, CFG) == 'save'           # still but changed
    assert ic.decide(10.5, 0.0, 1.0, True, 0.5, CFG) == 'save'          # max gap reached


def test_layout_names_and_tags():
    day = datetime.date(2026, 12, 13)
    assert ic.images_dir('/d', day).as_posix() == '/d/2026-12-13/images'
    assert ic.safe_tag('night light/on') == 'night_light_on'
    assert ic.safe_tag('..') == 'default'
    assert ic.stamp_name(1765650000.25) == '20251213T182000.250Z'
    assert ic.data_root('', {'ASTRO_DATA': '/x'}).as_posix() == '/x'
    assert ic.light_mark('17:31:02  mark     light on') == 'light on'
    assert ic.light_mark('17:31:02  apply    card') is None


def test_status_describes_the_summary(tmp_path, monkeypatch):
    monkeypatch.setenv('ASTRO_DATA', str(tmp_path))
    assert images.latest_summary() == (None, None)
    (tmp_path / '2026-12-13/images').mkdir(parents=True)
    (tmp_path / '2026-12-13/images/summary.json').write_text(json.dumps(
        {'active': True, 'tag': 'sunset', 'rate': 1.0, 'total': 3, 'by_tag': {'sunset': 3},
         'session': {'saved': 3}, 'updated': time.time()}))
    path, data = images.latest_summary()
    assert data['total'] == 3
    assert images.describe(data).startswith('CAPTURING  tag sunset')


def jpeg(value, width=1280, height=720):
    frame = np.full((height, width, 3), value, np.uint8)
    cv2.putText(frame, str(value), (100, 300), cv2.FONT_HERSHEY_SIMPLEX, 8, (255, 255, 255), 12)
    return cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 95])[1].tobytes()


@pytest.fixture
def ros():
    rclpy.init()
    yield
    rclpy.try_shutdown()


def spin(executor, seconds, until=lambda: False):
    end = time.monotonic() + seconds
    while time.monotonic() < end and not until():
        executor.spin_once(timeout_sec=0.05)


def test_the_node_saves_the_camera_jpeg_and_a_sidecar_only_while_active(ros, tmp_path):
    from rclpy.parameter import Parameter
    from sensor_msgs.msg import CompressedImage
    from std_msgs.msg import String
    node, peer = ic.ImageCapture(), rclpy.create_node('capture_peer')
    node.set_parameters([Parameter('root', value=str(tmp_path))])
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(peer)
    pub = peer.create_publisher(CompressedImage, ic.DEFAULTS['image_topic'], 5)
    events = peer.create_publisher(String, '/events', 10)
    try:
        def send(value):
            msg = CompressedImage(format='bgr8; jpeg compressed bgr8', data=jpeg(value))
            msg.header.stamp = peer.get_clock().now().to_msg()
            pub.publish(msg)
        assert pub.get_subscription_count() == 0               # idle: no image subscription
        spin(executor, 0.3)
        events.publish(String(data='21:40:00  mark     light on'))
        spin(executor, 0.5, lambda: node.light is not None)
        node.set_parameters([Parameter('rate', value=5.0), Parameter('tag', value='test set'),
                             Parameter('active', value=True)])
        spin(executor, 1.0, lambda: pub.get_subscription_count() > 0)
        for value in (40, 120, 200):
            send(value)
            spin(executor, 0.3)
        node.set_parameters([Parameter('active', value=False)])
        spin(executor, 0.5, lambda: pub.get_subscription_count() == 0)
        assert pub.get_subscription_count() == 0
        day = datetime.datetime.now(datetime.timezone.utc).date().isoformat()
        folder = tmp_path / day / 'images' / 'test_set'
        jpgs = sorted(folder.glob('*.jpg'))
        assert len(jpgs) == 3
        assert cv2.imread(str(jpgs[0])).shape == (720, 1280, 3)
        assert jpgs[0].read_bytes() == jpeg(40)                  # the camera's bytes, not re-encoded
        side = json.loads(jpgs[0].with_suffix('.json').read_text())
        assert side['size'] == [1280, 720] and side['tag'] == 'test_set'
        assert side['light']['state'] == 'on' and side['gps'] is None
        summary = json.loads((tmp_path / day / 'images' / 'summary.json').read_text())
        assert summary['by_tag'] == {'test_set': 3} and summary['active'] is False
    finally:
        node.destroy_node()
        peer.destroy_node()


def test_the_overlay_subscribes_only_while_watched_and_draws_sim_raw_images(ros):
    from mhseals_nav import perception_overlay as po
    from mhseals_nav.msg import ObservationArray, Observation
    from rclpy.parameter import Parameter
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CompressedImage, Image
    node, peer = po.PerceptionOverlay(), rclpy.create_node('overlay_peer')
    node.set_parameters([Parameter('image_topic', value='/front_camera/rgb/image'),
                         Parameter('image_compressed', value=False)])
    node.cfg.update(image_topic='/front_camera/rgb/image', image_compressed=False)
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(peer)
    image_pub = peer.create_publisher(Image, '/front_camera/rgb/image', 5)
    obs_pub = peer.create_publisher(ObservationArray, '/perception/observations',
                                    QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
    got = []
    try:
        spin(executor, 1.3)
        assert image_pub.get_subscription_count() == 0
        peer.create_subscription(CompressedImage, po.OUTPUT, got.append, 1)
        spin(executor, 2.5, lambda: image_pub.get_subscription_count() > 0)
        assert image_pub.get_subscription_count() == 1
        stamp = peer.get_clock().now().to_msg()
        ob = Observation(class_id='red_buoy', score=0.9, has_box2d=True, box2d=[0.4, 0.4, 0.6, 0.7])
        arr = ObservationArray(backend='sim', observations=[ob])
        arr.header.stamp = stamp
        img = Image(height=360, width=640, encoding='rgb8', step=640 * 3, data=bytes(640 * 360 * 3))
        img.header.stamp = stamp
        def red(msg):
            frame = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
            assert frame.shape == (360, 640, 3) and msg.format == 'jpeg'
            return frame[245:256, 300:330, 2].max() > 80              # the red box's bottom edge
        for _ in range(12):
            obs_pub.publish(arr)
            image_pub.publish(img)
            spin(executor, 0.25)
            if got and red(got[-1]):
                break
        assert got and red(got[-1])
    finally:
        node.destroy_node()
        peer.destroy_node()
