"""camera_snap: save one camera frame to this computer (astro camera snap).

Takes the next frame of the detection overlay (/perception/overlay/compressed), else of the camera
preview (/front_camera/preview/compressed), and writes it to $ASTRO_DATA/<UTC day>/snaps/<HHMMSS>_<which>.jpg
(else ~/.local/state/astro/...). Prints the path. --topic picks one topic; --out names the file.
"""

import argparse
import datetime
from pathlib import Path
import sys
import time

from mhseals_nav.image_capture import data_root

TOPICS = [('overlay', '/perception/overlay/compressed'), ('preview', '/front_camera/preview/compressed')]


def snap_path(root, which, now=None):
    now = now or datetime.datetime.now(datetime.timezone.utc)
    return Path(root) / now.date().isoformat() / 'snaps' / f'{now:%H%M%S}_{which}.jpg'


def grab(topics, timeout, settle=1.5):
    """(name, bytes) of the newest frame on the first topic that sends one, the first topic preferred.

    The overlay starts lazily, and its first frames come before it has detections: keep taking frames for
    `settle` s after the first and return the newest.
    """
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CompressedImage
    rclpy.init()
    node = rclpy.create_node('camera_snap')
    got, first_at = {}, {}

    def take(msg, name):
        got[name] = bytes(msg.data)
        first_at.setdefault(name, time.monotonic())
    try:
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for name, topic in topics:
            node.create_subscription(CompressedImage, topic, lambda msg, name=name: take(msg, name), qos)
        start = time.monotonic()
        preferred = topics[0][0]
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.monotonic()
            if preferred in first_at and now - first_at[preferred] >= settle:
                break
            if now - start > timeout or (got and preferred not in got and now - start > timeout / 2
                                         and now - min(first_at.values()) >= settle):
                break
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    for name, _ in topics:
        if name in got:
            return name, got[name]
    return None, None


def main(args=None):
    parser = argparse.ArgumentParser(prog='camera snap', description=__doc__)
    parser.add_argument('--topic', default='auto', help='a CompressedImage topic; auto: overlay, else preview')
    parser.add_argument('--out', default=None, help='file to write; default under the day folder')
    parser.add_argument('--timeout', type=float, default=8.0)
    opts = parser.parse_args(sys.argv[1:] if args is None else args)
    topics = TOPICS if opts.topic == 'auto' else [('snap', opts.topic)]
    which, data = grab(topics, opts.timeout)
    if data is None:
        print(f'camera snap: no frame on {", ".join(t for _, t in topics)} in {opts.timeout:.0f} s '
              '(is perception up on the camera computer? astro status)', file=sys.stderr)
        return 1
    path = Path(opts.out) if opts.out else snap_path(data_root(), which)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(data)
    print(path)
    return 0


if __name__ == '__main__':
    sys.exit(main())
