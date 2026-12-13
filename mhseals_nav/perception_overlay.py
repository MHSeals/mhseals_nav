"""perception_overlay: the camera image with what the detector sees drawn on it, for people.

Publishes /perception/overlay/compressed (JPEG, `width` px wide, `rate_hz`) from the camera image and
/perception/observations (the backend's detections, whatever the backend: the ZED's model on the boat,
ground truth in sim) and /perception/tracks. A detection without a 2D box (the sim's plain backend) is
boxed by projecting its 3D box through camera_info. Each box shows its class and score; a box the tracker holds
as a confirmed track also shows the track id and a tick (confirmed: it passed the tracker's lidar-support
gate, or the lidar did not cover it). Lazy: with nobody subscribed to the output it holds no input
subscription and does no work beyond a 1 Hz subscriber count.

Track ids are matched to boxes by the backend's object id (ZED tracking ids), else by bearing: the track's
position, through TF into the detection's frame, within `match_deg` of the box's direction.
"""

from collections import deque
import math
import sys

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

from mhseals_nav.msg import ObservationArray, Track, TrackArray

OUTPUT = '/perception/overlay/compressed'
DEFAULTS = {
    'image_topic': '/front/zed_node/rgb/color/rect/image/compressed',
    'image_compressed': True,          # CompressedImage (the ZED) or a raw Image (the sim's camera)
    'observations_topic': '/perception/observations',
    'tracks_topic': '/perception/tracks',
    'camera_info_topic': '/front/zed_node/rgb/color/rect/camera_info',   # boxes for detections without one
    'rate_hz': 5.0,
    'width': 640,
    'quality': 70,
    'match_stamp_s': 0.3,              # detections within this of the image's stamp are its own
    'max_detection_age_s': 1.0,        # else the newest, when no older than this; else none are drawn
    'match_deg': 4.0,
}
# BGR by the first colour word in the class name.
COLOURS = [('red', (40, 40, 230)), ('green', (60, 200, 60)), ('yellow', (0, 220, 240)),
           ('blue', (230, 120, 30)), ('black', (160, 160, 160)), ('orange', (0, 140, 255)),
           ('white', (245, 245, 245))]
OTHER = (230, 80, 230)


def colour(class_id):
    name = class_id.lower()
    return next((bgr for word, bgr in COLOURS if word in name), OTHER)


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def pick_detections(history, image_stamp, match_s, max_age_s):
    """The ObservationArray of this image: nearest stamp within match_s, else the newest within max_age_s."""
    if not history:
        return None
    best = min(history, key=lambda a: abs(stamp_s(a.header.stamp) - image_stamp))
    if abs(stamp_s(best.header.stamp) - image_stamp) <= match_s:
        return best
    newest = max(history, key=lambda a: stamp_s(a.header.stamp))
    return newest if abs(image_stamp - stamp_s(newest.header.stamp)) <= max_age_s else None


def angle_deg(a, b):
    na, nb = np.linalg.norm(a), np.linalg.norm(b)
    if na < 1e-6 or nb < 1e-6:
        return 180.0
    return math.degrees(math.acos(max(-1.0, min(1.0, float(np.dot(a, b) / (na * nb))))))


def match_tracks(observations, tracks, positions=None, match_deg=4.0):
    """Track id per observation (None: no confirmed track), by backend id, else nearest bearing.

    ``tracks``: live Track msgs; ``positions``: each track's position in the observations' frame, or None
    when TF has none. A track matches at most one observation.
    """
    out = [None] * len(observations)
    used = set()
    by_backend = {t.backend_id: t for t in tracks if t.backend_id}
    for i, ob in enumerate(observations):
        track = by_backend.get(ob.backend_id) if ob.backend_id else None
        if track is not None and track.id not in used:
            out[i] = track.id
            used.add(track.id)
    if positions is None:
        return out
    pairs = []
    for i, ob in enumerate(observations):
        if out[i] is not None:
            continue
        direction = np.array([ob.position.x, ob.position.y, ob.position.z])
        for track, position in zip(tracks, positions):
            if track.id in used or position is None:
                continue
            angle = angle_deg(direction, np.asarray(position, dtype=float))
            if angle <= match_deg:
                pairs.append((angle, i, track.id))
    for _, i, track_id in sorted(pairs):
        if out[i] is None and track_id not in used:
            out[i] = track_id
            used.add(track_id)
    return out


def project_box(position, size, intrinsics, optical=False):
    """Normalized (u0, v0, u1, v1) around a 3D box (centre, size) in the camera frame, or None.

    intrinsics: (fx, fy, cx, cy, width, height). Body axes (x forward, y left, z up: the ZED's and the
    sim camera's frames) unless optical (z forward, x right, y down).
    """
    fx, fy, cx, cy, width, height = intrinsics
    half = np.asarray(size, float) / 2
    us, vs = [], []
    for sx in (-1, 1):
        for sy in (-1, 1):
            for sz in (-1, 1):
                x, y, z = np.asarray(position, float) + half * (sx, sy, sz)
                depth, right, down = (z, x, y) if optical else (x, -y, -z)
                if depth <= 0.05:
                    return None
                us.append(cx + fx * right / depth)
                vs.append(cy + fy * down / depth)
    box = [min(us) / width, min(vs) / height, max(us) / width, max(vs) / height]
    if box[2] < 0 or box[0] > 1 or box[3] < 0 or box[1] > 1:
        return None
    return tuple(max(0.0, min(1.0, v)) for v in box)


MIN_SIZE = (0.3, 0.3, 0.5)     # a box for a detection that reports no size (m)


def rows_for(observations, track_ids, intrinsics=None, optical=False):
    """Drawable rows: each observation's 2D box (its own, else projected), class, score and track id."""
    rows = []
    for ob, track_id in zip(observations, track_ids):
        if ob.has_box2d:
            box = tuple(float(v) for v in ob.box2d)
        elif intrinsics is not None:
            size = [max(a, b) for a, b in zip((ob.size.x, ob.size.y, ob.size.z), MIN_SIZE)]
            box = project_box((ob.position.x, ob.position.y, ob.position.z), size, intrinsics, optical)
        else:
            box = None
        if box is not None:
            rows.append({'box': box, 'class_id': ob.class_id, 'score': float(ob.score), 'track': track_id})
    return rows


def tick(frame, x, y, size, bgr):
    pts = np.array([[x, y + size // 2], [x + size // 3, y + size], [x + size, y]], np.int32)
    cv2.polylines(frame, [pts], False, bgr, 2, cv2.LINE_AA)


def draw(frame, rows, banner=''):
    """Draw the rows on ``frame`` (BGR, in place) and return it."""
    height, width = frame.shape[:2]
    scale = max(0.9, 0.9 * width / 640.0)
    placed = []
    for row in rows:
        u0, v0, u1, v1 = row['box']
        p0 = (int(round(u0 * (width - 1))), int(round(v0 * (height - 1))))
        p1 = (int(round(u1 * (width - 1))), int(round(v1 * (height - 1))))
        bgr = colour(row['class_id'])
        confirmed = row['track'] is not None
        cv2.rectangle(frame, p0, p1, bgr, 2 if confirmed else 1, cv2.LINE_8)
        label = f'{row["class_id"]} {row["score"]:.2f}' + (f' #{row["track"]}' if confirmed else '')
        (tw, th), base = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.5 * scale, 1)
        extra = th + 4 if confirmed else 0
        top = p0[1] - th - base - 4
        top = top if top >= 0 else min(height - th - base - 4, p1[1] + 2)
        left = max(0, min(p0[0], width - tw - extra - 4))     # keep the label inside the frame
        step = th + base + 4
        for _ in range(6):                                     # stack labels that would overlap
            if not any(left < r[2] and r[0] < left + tw + extra + 4 and top < r[3] and r[1] < top + step
                       for r in placed):
                break
            top = top - step if top - step >= 0 else top + step
        placed.append((left, top, left + tw + extra + 4, top + step))
        cv2.rectangle(frame, (left, top), (left + tw + extra + 4, top + th + base + 4), bgr, -1)
        text_bgr = (0, 0, 0) if sum(bgr) > 380 else (255, 255, 255)
        cv2.putText(frame, label, (left + 2, top + th + 2), cv2.FONT_HERSHEY_SIMPLEX, 0.5 * scale,
                    text_bgr, 1, cv2.LINE_AA)
        if confirmed:
            tick(frame, left + tw + 4, top + 2, th, text_bgr)
    if banner:
        (tw, th), base = cv2.getTextSize(banner, cv2.FONT_HERSHEY_SIMPLEX, 0.45 * scale, 1)
        cv2.rectangle(frame, (0, height - th - base - 6), (tw + 8, height), (0, 0, 0), -1)
        cv2.putText(frame, banner, (4, height - base - 3), cv2.FONT_HERSHEY_SIMPLEX, 0.45 * scale,
                    (255, 255, 255), 1, cv2.LINE_AA)
    return frame


def resize_to(frame, width):
    height, have = frame.shape[:2]
    if have == width or width <= 0:
        return frame
    return cv2.resize(frame, (width, max(1, int(round(height * width / have)))),
                      interpolation=cv2.INTER_AREA)


def decode_compressed(data, want_width, last_width=None):
    """JPEG/PNG bytes -> BGR; decodes at half size when the source is known to be >= 2x want_width."""
    flag = cv2.IMREAD_REDUCED_COLOR_2 if last_width and last_width >= 2 * want_width else cv2.IMREAD_COLOR
    return cv2.imdecode(np.frombuffer(bytes(data), np.uint8), flag)


ENCODINGS = {'rgb8': (3, cv2.COLOR_RGB2BGR), 'bgr8': (3, None), 'rgba8': (4, cv2.COLOR_RGBA2BGR),
             'bgra8': (4, cv2.COLOR_BGRA2BGR), 'mono8': (1, cv2.COLOR_GRAY2BGR)}


def decode_raw(msg):
    """sensor_msgs/Image (8-bit encodings) -> BGR, or None for an encoding this does not handle."""
    if msg.encoding not in ENCODINGS:
        return None
    channels, conversion = ENCODINGS[msg.encoding]
    rows = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.step)
    frame = rows[:, :msg.width * channels].reshape(msg.height, msg.width, channels)
    return cv2.cvtColor(frame, conversion) if conversion is not None else frame.copy()


def encode(frame, quality):
    ok, data = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, int(quality)])
    if not ok:
        raise ValueError('JPEG encode failed')
    return data.tobytes()


class PerceptionOverlay(Node):
    def __init__(self):
        super().__init__('perception_overlay')
        self.cfg = {key: self.declare_parameter(key, value).value for key, value in DEFAULTS.items()}
        self.pub = self.create_publisher(CompressedImage, OUTPUT,
                                         QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
        self.subs = []
        self.tf = self.tf_listener = None
        self.image = None
        self.last_width = None
        self.history = deque(maxlen=40)
        self.tracks = None
        self.intrinsics = None
        self.render_timer = None
        self.create_timer(1.0, self.check_subscribers)

    # Lazy start and stop
    def check_subscribers(self):
        wanted = self.pub.get_subscription_count() > 0
        if wanted and not self.subs:
            self.start()
        elif not wanted and self.subs:
            self.stop()

    def start(self):
        cfg = self.cfg
        image_type = CompressedImage if cfg['image_compressed'] else Image
        self.subs = [
            self.create_subscription(image_type, cfg['image_topic'], self.on_image, qos_profile_sensor_data),
            self.create_subscription(ObservationArray, cfg['observations_topic'], self.on_observations,
                                     QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)),
            self.create_subscription(TrackArray, cfg['tracks_topic'], self.on_tracks,
                                     QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)),
            self.create_subscription(CameraInfo, cfg['camera_info_topic'], self.on_camera_info,
                                     qos_profile_sensor_data),
        ]
        from tf2_ros import Buffer, TransformListener
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.render_timer = self.create_timer(1.0 / cfg['rate_hz'], self.render)
        self.get_logger().info(f'overlay on: {cfg["image_topic"]} -> {OUTPUT}')

    def stop(self):
        for sub in self.subs:
            self.destroy_subscription(sub)
        self.subs = []
        if self.tf_listener is not None:
            self.tf_listener.unregister()
        self.tf = self.tf_listener = None
        if self.render_timer is not None:
            self.destroy_timer(self.render_timer)
            self.render_timer = None
        self.image, self.tracks = None, None
        self.history.clear()
        self.get_logger().info('overlay off: no subscribers')

    def on_image(self, msg):
        self.image = msg            # decoded only when rendered

    def on_camera_info(self, msg):
        if msg.width and msg.height and msg.k[0] > 0:
            self.intrinsics = (msg.k[0], msg.k[4], msg.k[2], msg.k[5], msg.width, msg.height)

    def on_observations(self, msg):
        self.history.append(msg)

    def on_tracks(self, msg):
        self.tracks = msg

    # Rendering
    def track_positions(self, frame_id, tracks, map_frame, stamp):
        """Each track's position in frame_id (None per track when TF has no transform)."""
        if self.tf is None or not tracks:
            return None
        try:
            t = self.tf.lookup_transform(frame_id, map_frame, Time())
        except Exception:
            return None
        from mhseals_nav.robot_geometry import quat_matrix
        q, p = t.transform.rotation, t.transform.translation
        R, offset = quat_matrix(q.x, q.y, q.z, q.w), np.array([p.x, p.y, p.z])
        return [R @ np.array([tr.pose.pose.position.x, tr.pose.pose.position.y, tr.pose.pose.position.z])
                + offset for tr in tracks]

    def render(self):
        msg, self.image = self.image, None
        if msg is None:
            return
        cfg = self.cfg
        if cfg['image_compressed']:
            frame = decode_compressed(msg.data, cfg['width'], self.last_width)
            if frame is not None and self.last_width is None:
                self.last_width = frame.shape[1]
        else:
            frame = decode_raw(msg)
        if frame is None:
            self.get_logger().warning('cannot decode the camera image', throttle_duration_sec=10.0)
            return
        frame = resize_to(frame, cfg['width'])
        image_t = stamp_s(msg.header.stamp)
        detections = pick_detections(self.history, image_t, cfg['match_stamp_s'], cfg['max_detection_age_s'])
        tracks = [t for t in (self.tracks.tracks if self.tracks else []) if t.source == Track.SOURCE_LIVE]
        rows, banner = [], 'no detections'
        if detections is not None:
            positions = self.track_positions(detections.header.frame_id, tracks,
                                             self.tracks.header.frame_id if self.tracks else 'map',
                                             detections.header.stamp)
            ids = match_tracks(detections.observations, tracks, positions, cfg['match_deg'])
            rows = rows_for(detections.observations, ids, self.intrinsics,
                            'optical' in detections.header.frame_id)
            banner = (f'{detections.backend} {len(rows)} det  {sum(r["track"] is not None for r in rows)} trk'
                      f'  {len(tracks)} tracks')
        out = CompressedImage()
        out.header = msg.header
        out.format = 'jpeg'
        out.data = encode(draw(frame, rows, banner), cfg['quality'])
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = PerceptionOverlay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
