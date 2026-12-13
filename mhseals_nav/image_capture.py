"""image_capture: full-size camera stills for the dataset, each with a sidecar JSON for labelling.

Idle (no image subscription) until `active` is set; `astro images start|stop|status` sets it
(mhseals_nav/images.py). While active it saves the camera's left image at most `rate` per second, as
the camera's own JPEG bytes when it publishes compressed (no re-encode), else encoded at `quality`.
A frame is skipped as a duplicate when the boat is still (speed under dedup.still_mps and yaw rate under
dedup.still_rad_s) and the picture has not changed (mean grey difference under dedup.diff), but one is
saved at least every dedup.max_gap_s.

Files: <root>/<day>/images/<tag>/<UTC stamp>.jpg and .json, where root is $ASTRO_DATA (else
~/.local/state/astro) and day is the UTC date when the capture started (a session past midnight UTC stays
in one folder). <root>/<day>/images/summary.json holds the counts (S2's status reads it) and
/images/status publishes the same JSON (latched).

Sidecar: image stamp, file, size, tag, GPS fix (/gps/fix), heading and speed (/odom/global), the camera's
exposure/gain settings (ZED parameters; configured values, auto when auto_exposure_gain), the last
`astro mark light ...` and last mark from /events, and the frame's detections and live tracks.
"""

from collections import deque
import datetime
import json
import math
import os
from pathlib import Path
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import parameter_value_to_python
from rclpy.qos import (QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy, qos_profile_sensor_data)
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import CompressedImage, Image, NavSatFix
from nav_msgs.msg import Odometry
from std_msgs.msg import String

from mhseals_nav.msg import ObservationArray, TrackArray

DEFAULTS = {
    'image_topic': '/front/zed_node/rgb/color/rect/image/compressed',
    'image_compressed': True,
    'observations_topic': '/perception/observations',
    'tracks_topic': '/perception/tracks',
    'fix_topic': '/gps/fix',
    'odom_topic': '/odom/global',
    'events_topic': '/events',
    'camera_node': '/front/zed_node',
    'root': '',
    'active': False,
    'rate': 1.0,
    'tag': 'default',
    'quality': 95,
    'dedup.still_mps': 0.15,
    'dedup.still_rad_s': 0.05,
    'dedup.diff': 3.0,
    'dedup.max_gap_s': 10.0,
}
CAMERA_PARAMS = ['video.auto_exposure_gain', 'video.exposure', 'video.gain', 'video.exposure_time',
                 'video.auto_whitebalance', 'video.whitebalance_temperature']
STATUS_TOPIC = '/images/status'


def data_root(root='', env=None):
    env = os.environ if env is None else env
    return Path(root or env.get('ASTRO_DATA') or Path.home() / '.local/state/astro').expanduser()


def images_dir(root, day):
    return Path(root) / day.isoformat() / 'images'


def safe_tag(tag):
    out = ''.join(c if c.isalnum() or c in '-_.' else '_' for c in str(tag).strip())
    return out.strip('.') or 'default'


def stamp_name(t):
    when = datetime.datetime.fromtimestamp(t, datetime.timezone.utc)
    return when.strftime('%Y%m%dT%H%M%S.') + f'{when.microsecond // 1000:03d}Z'


def thumbnail(frame):
    grey = frame if frame.ndim == 2 else cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    return cv2.resize(grey, (64, 36), interpolation=cv2.INTER_AREA).astype(np.float32)


def decide(now, last_saved, rate, still, diff, cfg):
    """'save', 'rate' (too soon) or 'duplicate' for a frame at time now (s)."""
    if last_saved is not None and now - last_saved < 1.0 / max(rate, 1e-3) - 1e-3:
        return 'rate'
    if last_saved is None or not still or diff is None:
        return 'save'
    if diff < cfg['dedup.diff'] and now - last_saved < cfg['dedup.max_gap_s']:
        return 'duplicate'
    return 'save'


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def light_mark(line):
    """(kind, message) of an /events day-log line when it is a mark ('HH:MM:SS  mark     light on')."""
    parts = line.split(None, 2)
    if len(parts) >= 2 and parts[1] == 'mark':
        return parts[2] if len(parts) > 2 else ''
    return None


def observations_json(array):
    if array is None:
        return None
    return {'stamp': array.header.stamp.sec + array.header.stamp.nanosec * 1e-9,
            'frame': array.header.frame_id, 'backend': array.backend,
            'objects': [{'class': o.class_id, 'score': round(float(o.score), 3), 'backend_id': o.backend_id,
                         'xyz': [round(o.position.x, 3), round(o.position.y, 3), round(o.position.z, 3)],
                         'box2d': [round(float(v), 4) for v in o.box2d] if o.has_box2d else None}
                        for o in array.observations]}


def tracks_json(array):
    if array is None:
        return None
    return {'stamp': array.header.stamp.sec + array.header.stamp.nanosec * 1e-9, 'frame': array.header.frame_id,
            'tracks': [{'id': int(t.id), 'class': t.class_id, 'score': round(float(t.class_score), 3),
                        'confidence': round(float(t.confidence), 3), 'source': int(t.source),
                        'xy': [round(t.pose.pose.position.x, 3), round(t.pose.pose.position.y, 3)]}
                       for t in array.tracks]}


def write_json(path, data):
    tmp = path.with_suffix(path.suffix + '.tmp')
    tmp.write_text(json.dumps(data, indent=1, default=str) + '\n')
    os.replace(tmp, path)


class ImageCapture(Node):
    def __init__(self):
        super().__init__('image_capture')
        self.cfg = {key: self.declare_parameter(key, value).value for key, value in DEFAULTS.items()}
        self.status_pub = self.create_publisher(
            String, STATUS_TOPIC, QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))
        self.add_on_set_parameters_callback(self.on_params)
        self.subs = []
        self.fix = self.odom = self.tracks = None
        self.history = deque(maxlen=40)
        self.light = self.mark = None
        self.camera = {}
        self.camera_client = None
        self.last_saved = self.last_thumb = self.last_checked = None
        self.day = None
        self.counts = {}            # tag -> saved this day (loaded from the summary)
        self.session = {'saved': 0, 'duplicate': 0, 'errors': 0, 'started': None}
        self.last_file = None
        self.summary_at = 0.0
        # /events is tiny and a light mark may come before the capture starts: always subscribed.
        self.create_subscription(String, self.cfg['events_topic'], self.on_event, 10)
        self.create_timer(30.0, self.poll_camera)
        self.create_timer(2.0, self.write_summary)
        if self.cfg['active']:
            self.start()
        self.write_summary(force=True)

    # Control
    def on_params(self, params):
        changes = {p.name: p.value for p in params}
        if 'tag' in changes:
            changes['tag'] = safe_tag(changes['tag'])
        if 'rate' in changes and not (0 < float(changes['rate']) <= 15):
            return SetParametersResult(successful=False, reason='rate must be in (0, 15] per second')
        was = self.cfg['active']
        retag = 'tag' in changes and changes['tag'] != self.cfg['tag']
        self.cfg.update(changes)
        if 'active' in changes:
            if changes['active'] and (not was or retag):
                self.start()
            elif not changes['active'] and was:
                self.stop()
        elif retag and was:
            self.start()
        self.write_summary(force=True)
        return SetParametersResult(successful=True)

    def start(self):
        self.stop(quiet=True)
        cfg = self.cfg
        self.cfg['tag'] = safe_tag(cfg['tag'])
        self.day = datetime.datetime.now(datetime.timezone.utc).date()
        self.load_counts()
        image_type = CompressedImage if cfg['image_compressed'] else Image
        lossy = QoSProfile(depth=5, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.subs = [
            self.create_subscription(image_type, cfg['image_topic'], self.on_image, qos_profile_sensor_data),
            self.create_subscription(ObservationArray, cfg['observations_topic'], self.on_observations, lossy),
            self.create_subscription(TrackArray, cfg['tracks_topic'], self.on_tracks, lossy),
            self.create_subscription(NavSatFix, cfg['fix_topic'], self.on_fix, qos_profile_sensor_data),
            self.create_subscription(Odometry, cfg['odom_topic'], self.on_odom, lossy),
        ]
        self.session = {'saved': 0, 'duplicate': 0, 'errors': 0, 'started': time.time()}
        self.last_saved = self.last_thumb = self.last_checked = None
        self.poll_camera()
        self.get_logger().info(f'capturing {cfg["image_topic"]} at {cfg["rate"]}/s into {self.tag_dir()}')

    def stop(self, quiet=False):
        for sub in self.subs:
            self.destroy_subscription(sub)
        if self.subs and not quiet:
            self.get_logger().info(f'capture stopped: {self.session["saved"]} saved this session')
        self.subs = []
        self.history.clear()
        self.fix = self.odom = self.tracks = None

    # Inputs
    def on_event(self, msg):
        mark = light_mark(msg.data)
        if mark is None:
            return
        self.mark = {'line': msg.data, 'received': time.time()}
        if mark.split()[:1] == ['light']:
            self.light = {'state': ' '.join(mark.split()[1:]), 'line': msg.data, 'received': time.time()}

    def on_fix(self, msg):
        self.fix = msg

    def on_odom(self, msg):
        self.odom = msg

    def on_observations(self, msg):
        self.history.append(msg)

    def on_tracks(self, msg):
        self.tracks = msg

    def poll_camera(self):
        if not self.subs:
            return
        try:
            from rclpy.parameter_client import AsyncParameterClient
        except ImportError:
            return
        if self.camera_client is None:
            self.camera_client = AsyncParameterClient(self, self.cfg['camera_node'])
        if not self.camera_client.services_are_ready():
            return
        future = self.camera_client.get_parameters(CAMERA_PARAMS)

        def done(f):
            try:
                values = f.result().values
                self.camera = {name: parameter_value_to_python(v)
                               for name, v in zip(CAMERA_PARAMS, values) if v.type}
                self.camera['polled'] = time.time()
            except Exception as error:   # best effort: the sidecar says unknown
                self.get_logger().warning(f'camera parameters: {error}', throttle_duration_sec=60.0)
        future.add_done_callback(done)

    # Saving
    def tag_dir(self):
        return images_dir(data_root(self.cfg['root']), self.day) / self.cfg['tag']

    def motion(self):
        """(still, speed m/s, yaw rate rad/s, heading deg) from the odometry, (False, None, ...) without it."""
        if self.odom is None:
            return False, None, None, None
        twist = self.odom.twist.twist
        speed = math.hypot(twist.linear.x, twist.linear.y)
        yaw_rate = abs(twist.angular.z)
        heading = (90.0 - math.degrees(yaw_of(self.odom.pose.pose.orientation))) % 360.0   # ENU -> compass
        still = speed < self.cfg['dedup.still_mps'] and yaw_rate < self.cfg['dedup.still_rad_s']
        return still, speed, yaw_rate, heading

    def on_image(self, msg):
        now = time.monotonic()
        if self.last_checked is not None and now - self.last_checked < 1.0 / self.cfg['rate'] - 1e-3:
            return                                          # the common case: no decode at all
        self.last_checked = now
        try:
            if self.cfg['image_compressed']:
                data = bytes(msg.data)
                thumb_src = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_REDUCED_GRAYSCALE_8)
                if thumb_src is None:
                    raise ValueError('undecodable image')
                is_jpeg = 'jpeg' in msg.format.lower() or 'jpg' in msg.format.lower() or data[:2] == b'\xff\xd8'
                frame = None if is_jpeg else cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
                size = None
            else:
                from mhseals_nav.perception_overlay import decode_raw
                frame = decode_raw(msg)
                if frame is None:
                    raise ValueError(f'unsupported encoding {msg.encoding}')
                thumb_src, data, is_jpeg, size = frame, None, False, [frame.shape[1], frame.shape[0]]
            thumb = thumbnail(thumb_src)
            still, speed, yaw_rate, heading = self.motion()
            diff = None if self.last_thumb is None else float(np.abs(thumb - self.last_thumb).mean())
            verdict = decide(now, self.last_saved, self.cfg['rate'], still, diff, self.cfg)
            if verdict == 'duplicate':
                self.session['duplicate'] += 1
                return
            if verdict != 'save':
                return
            if not is_jpeg:
                frame = frame if frame is not None else cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
                ok, encoded = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, int(self.cfg['quality'])])
                data, size = encoded.tobytes(), [frame.shape[1], frame.shape[0]]
            if size is None:
                size = [int(thumb_src.shape[1] * 8), int(thumb_src.shape[0] * 8)]   # reduced-8 decode
            self.save(msg, data, size, still, speed, yaw_rate, heading, diff)
            self.last_saved, self.last_thumb = now, thumb
        except Exception as error:
            self.session['errors'] += 1
            self.get_logger().error(f'capture: {error}', throttle_duration_sec=10.0)

    def save(self, msg, data, size, still, speed, yaw_rate, heading, diff):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        directory = self.tag_dir()
        directory.mkdir(parents=True, exist_ok=True)
        name = stamp_name(t if t > 1e9 else time.time())
        image_path = directory / f'{name}.jpg'
        image_path.write_bytes(data)
        from mhseals_nav.perception_overlay import pick_detections
        detections = pick_detections(self.history, t, 0.3, 1.0)
        fix = self.fix
        sidecar = {
            'file': image_path.name, 'tag': self.cfg['tag'], 'stamp': t, 'wall': time.time(),
            'frame_id': msg.header.frame_id, 'size': size, 'topic': self.cfg['image_topic'],
            'gps': None if fix is None else {
                'lat': fix.latitude, 'lon': fix.longitude, 'alt': fix.altitude, 'status': int(fix.status.status),
                'stamp': fix.header.stamp.sec + fix.header.stamp.nanosec * 1e-9,
                'cov_xx': fix.position_covariance[0]},
            'heading_deg': None if heading is None else round(heading, 2),
            'speed_mps': None if speed is None else round(speed, 3),
            'yaw_rate_rad_s': None if yaw_rate is None else round(yaw_rate, 4),
            'still': still, 'diff': None if diff is None else round(diff, 2),
            'camera': self.camera or None,
            'light': self.light, 'last_mark': self.mark,
            'detections': observations_json(detections),
            'tracks': tracks_json(self.tracks),
        }
        write_json(directory / f'{name}.json', sidecar)
        self.session['saved'] += 1
        tag = self.cfg['tag']
        self.counts[tag] = self.counts.get(tag, 0) + 1
        self.last_file = str(image_path)

    # Summary
    def summary_path(self):
        day = self.day or datetime.datetime.now(datetime.timezone.utc).date()
        return images_dir(data_root(self.cfg['root']), day) / 'summary.json'

    def load_counts(self):
        """Counts per tag from the files on disk (a restarted node keeps counting)."""
        base = images_dir(data_root(self.cfg['root']), self.day)
        self.counts = {p.name: sum(1 for _ in p.glob('*.jpg')) for p in base.glob('*') if p.is_dir()} \
            if base.is_dir() else {}

    def write_summary(self, force=False):
        if not force and not self.subs:
            return
        summary = {
            'active': bool(self.subs), 'tag': self.cfg['tag'], 'rate': self.cfg['rate'],
            'day': (self.day or datetime.datetime.now(datetime.timezone.utc).date()).isoformat(),
            'dir': str(self.summary_path().parent), 'total': sum(self.counts.values()),
            'by_tag': self.counts, 'session': self.session, 'last_file': self.last_file,
            'light': self.light, 'updated': time.time(),
        }
        try:
            path = self.summary_path()
            path.parent.mkdir(parents=True, exist_ok=True)
            write_json(path, summary)
        except OSError as error:
            self.get_logger().error(f'summary: {error}', throttle_duration_sec=30.0)
        self.status_pub.publish(String(data=json.dumps(summary, default=str)))


def main(args=None):
    rclpy.init(args=args)
    node = ImageCapture()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop()
        node.write_summary(force=True)
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
