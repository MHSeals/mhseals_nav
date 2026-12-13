"""images start|stop|status: drive the camera computer's image_capture node (astro images ...).

    images start [--rate 1] [--tag NAME]   start (or retag) the capture; prints where the files go
    images stop                            stop it; prints the count
    images status [--json]                 the counts from <root>/<day>/images/summary.json (no ROS)

start and stop set image_capture's parameters (active, rate, tag); the node runs with the camera
(sensors.launch.py) and needs no restart. status reads the summary file the node writes, newest day first.
"""

import argparse
import json
import sys
import time

from mhseals_nav.image_capture import data_root, safe_tag

NODE = '/image_capture'


def latest_summary(root=None):
    """(path, data) of the newest <root>/<day>/images/summary.json, or (None, None)."""
    base = data_root(root or '')
    found = sorted(base.glob('*/images/summary.json'), key=lambda p: p.parent.parent.name)
    if not found:
        return None, None
    path = found[-1]
    try:
        return path, json.loads(path.read_text())
    except (OSError, ValueError):
        return path, None


def describe(data):
    if not data:
        return 'no image capture yet today'
    state = 'CAPTURING' if data.get('active') else 'stopped'
    age = time.time() - float(data.get('updated') or 0)
    stale = f'  (summary {age:.0f} s old: is the node running?)' if data.get('active') and age > 10 else ''
    tags = '  '.join(f'{tag} {n}' for tag, n in sorted((data.get('by_tag') or {}).items()))
    session = data.get('session') or {}
    light = (data.get('light') or {}).get('state')
    return (f'{state}  tag {data.get("tag")}  rate {data.get("rate")}/s  total {data.get("total", 0)}'
            f'  (this run {session.get("saved", 0)} saved, {session.get("duplicate", 0)} dup,'
            f' {session.get("errors", 0)} errors){stale}\n'
            f'by tag: {tags or "-"}\n'
            f'light: {light or "-"}   dir: {data.get("dir")}\n'
            f'last: {data.get("last_file") or "-"}')


def set_params(values, timeout=5.0):
    import rclpy
    from rclpy.parameter import Parameter
    from rclpy.parameter_client import AsyncParameterClient
    rclpy.init()
    node = rclpy.create_node('images_cli')
    try:
        client = AsyncParameterClient(node, NODE)
        if not client.wait_for_services(timeout_sec=timeout):
            raise SystemExit(f'images: {NODE} is not running on this computer\'s ROS graph '
                             '(it starts with the camera: astro up sensors)')
        future = client.set_parameters([Parameter(k, value=v) for k, v in values.items()])
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        if not future.done():
            raise SystemExit('images: no answer from image_capture')
        bad = [r.reason for r in future.result().results if not r.successful]
        if bad:
            raise SystemExit(f'images: refused: {"; ".join(bad)}')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main(args=None):
    parser = argparse.ArgumentParser(prog='images', description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('action', choices=['start', 'stop', 'status'])
    parser.add_argument('--rate', type=float, default=1.0, help='frames per second (default 1)')
    parser.add_argument('--tag', default=None, help='folder name for this set, e.g. sunset')
    parser.add_argument('--json', action='store_true', help='status: print the summary JSON')
    opts = parser.parse_args(sys.argv[1:] if args is None else args)
    if opts.action == 'status':
        path, data = latest_summary()
        if opts.json:
            print(json.dumps({'path': str(path) if path else None, **(data or {})}))
        else:
            print(describe(data))
        return 0
    if opts.action == 'start':
        values = {'active': True, 'rate': float(opts.rate)}
        if opts.tag:
            values['tag'] = safe_tag(opts.tag)
        set_params(values)
    else:
        set_params({'active': False})
    time.sleep(0.5)
    print(describe(latest_summary()[1]))
    return 0


if __name__ == '__main__':
    sys.exit(main())
