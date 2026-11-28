"""Known-heading compass calibration from an RTK straight leg (MAV_CMD_FIXED_MAG_CAL_YAW, 42006).

ArduPilot's 42006 solves the compass offsets (hard iron) from the WMM field at the current
position and one true heading. Here the true heading comes from the boat itself: a straight leg
at steady speed with an RTK fix gives the course over ground, and the gyro carries it to the
moment the boat has stopped. A crab or a turn shows as a spread of course - gyro over the leg,
and a leg that spreads more than ``--max-spread`` is refused.

  ros2 run mhseals_nav magcal leg --direction forward [--send]   # water: RTK leg -> 42006
  ros2 run mhseals_nav magcal yaw --yaw-deg D [--send]  # land: a known true heading -> 42006
  ros2 run mhseals_nav magcal orient                    # land: is COMPASS_ORIENT right? (tilt, turn)
  ros2 run mhseals_nav magcal full [--send]             # land: onboard calibration 42424 / 42425
  ros2 run mhseals_nav magcal check [--yaw-deg D]       # land: turn 360 deg slowly; pass or fail
  ros2 run mhseals_nav magcal restore FILE              # write a snapshot's COMPASS_OFS* back

Every FCU write is behind --send or restore. The snapshot (COMPASS_*) is written before
anything else, as NAME,VALUE lines like a ground station's .param file.
"""
import argparse
import math
import os
import sys
import time

SNAPSHOT = ('COMPASS_OFS_X', 'COMPASS_OFS_Y', 'COMPASS_OFS_Z', 'COMPASS_DIA_X', 'COMPASS_DIA_Y',
            'COMPASS_DIA_Z', 'COMPASS_ODI_X', 'COMPASS_ODI_Y', 'COMPASS_ODI_Z', 'COMPASS_MOT_X',
            'COMPASS_MOT_Y', 'COMPASS_MOT_Z', 'COMPASS_MOTCT', 'COMPASS_ORIENT', 'COMPASS_USE',
            'COMPASS_USE2', 'COMPASS_USE3', 'COMPASS_AUTODEC', 'COMPASS_DEC', 'COMPASS_SCALE',
            'COMPASS_DEV_ID', 'COMPASS_DEV_ID2', 'COMPASS_DEV_ID3', 'COMPASS_PRIO1_ID',
            'COMPASS_PRIO2_ID', 'COMPASS_PRIO3_ID', 'COMPASS_LEARN', 'EK3_SRC1_YAW', 'EK3_MAG_CAL')
RESTORE = ('COMPASS_OFS_X', 'COMPASS_OFS_Y', 'COMPASS_OFS_Z')   # what 42006 writes
FIXED_MAG_CAL_YAW = 42006       # param1 true yaw deg, param2 mask, param3/4 lat/lon (0: the FCU's)
START_MAG_CAL, ACCEPT_MAG_CAL, CANCEL_MAG_CAL = 42424, 42425, 42426
EARTH_R = 6371000.0


def wrap(angle):
    """Return the angle in [-pi, pi)."""
    return (angle + math.pi) % (2 * math.pi) - math.pi


def circular(angles):
    """Return (mean, spread) of angles (rad); spread is the circular standard deviation."""
    s = sum(math.sin(a) for a in angles) / len(angles)
    c = sum(math.cos(a) for a in angles) / len(angles)
    r = min(1.0, math.hypot(s, c))
    return math.atan2(s, c), math.sqrt(-2 * math.log(r)) if r > 0 else math.inf


def compass_deg(enu_yaw):
    """ENU yaw (rad, counter-clockwise from east) as a compass heading (deg clockwise from north)."""
    return (90.0 - math.degrees(enu_yaw)) % 360.0


def compass_mask(params):
    """The 42006 mask of the first-priority compass (ArduPilot orders compasses by PRIO*_ID).

    Mask 0 asks every compass, and a single unhealthy or unused one fails the whole command.
    """
    first = params.get('COMPASS_PRIO1_ID')
    if not first:
        raise ValueError('COMPASS_PRIO1_ID unknown or 0: give --mask')
    return 1


class Leg:
    """A straight leg: RTK fixes, the gyro's yaw rate, the commanded surge and the FCU heading.

    ``result`` returns the true ENU heading now: the mean of course - gyro over every steady
    sample, plus the gyro now. Ahead or astern is the operator's ``direction``, checked against
    the commanded body surge; never inferred from the compass, which may be off by anything.
    """

    def __init__(self, direction='forward', min_speed=0.5, window=1.0, min_fix=5, surge_min=0.05):
        if direction not in ('forward', 'reverse'):
            raise ValueError('direction: forward or reverse')
        self.sign = 1.0 if direction == 'forward' else -1.0
        self.min_speed, self.window, self.min_fix = min_speed, window, min_fix
        self.surge_min = surge_min
        self.fixes = []          # (t, east, north, fix ok)
        self.origin = None
        self.gyro, self.last = 0.0, None
        self.gyro_at = []        # (t, gyro)
        self.fcu = []            # (t, FCU ENU yaw)
        self.surges = []         # (t, commanded body surge)
        self.samples = []        # (t, course - gyro, commanded: +1 agrees, -1 disagrees, 0 unknown)
        self.anchored = False
        self.gap = 0.0           # the longest gyro gap since the last steady sample, s

    def rate(self, t, yaw_rate):
        if self.last is not None:
            dt = max(t - self.last, 0.0)
            if self.samples:
                self.gap = max(self.gap, dt)
            self.gyro += yaw_rate * min(dt, 0.5)
        self.last = t
        self.gyro_at.append((t, self.gyro))

    def heading(self, t, enu_yaw):
        self.fcu.append((t, enu_yaw))

    def surge(self, t, x):
        self.surges.append((t, x))

    def _at(self, rows, t):
        for row in reversed(rows):
            if row[0] <= t:
                return row[1]
        return rows[0][1] if rows else None

    def _commanded(self, t0, t1):
        """+1 if the surge commanded over [t0, t1] agrees with the direction, -1 if not, 0 unknown."""
        xs = [x for t, x in self.surges if t0 - 0.5 <= t <= t1]
        if not xs or max(abs(x) for x in xs) < self.surge_min:
            return 0
        strong = [x for x in xs if abs(x) >= self.surge_min]
        return 1 if all(x * self.sign > 0 for x in strong) else -1

    def fix(self, t, lat, lon, fix_type):
        if self.origin is None:
            self.origin = (lat, lon)
        east = math.radians(lon - self.origin[1]) * EARTH_R * math.cos(math.radians(self.origin[0]))
        north = math.radians(lat - self.origin[0]) * EARTH_R
        ok = fix_type >= self.min_fix
        self.fixes.append((t, east, north, ok))
        before = [f for f in self.fixes if f[0] <= t - self.window]
        if not before or not ok or not before[-1][3] or not self.gyro_at:
            return None
        t0, e0, n0, _ = before[-1]
        speed = math.hypot(east - e0, north - n0) / (t - t0)
        if speed < self.min_speed or self.anchored:
            return speed
        course = math.atan2(north - n0, east - e0)
        if self.sign < 0:
            course = wrap(course + math.pi)
        mid = (t + t0) / 2
        self.samples.append((mid, wrap(course - self._at(self.gyro_at, mid)), self._commanded(t0, t)))
        self.gap = 0.0
        return speed

    def anchor(self, true_enu):
        """A known true heading now (a sighted bearing) instead of a leg; fixes are then ignored."""
        self.samples = [(self.last or 0.0, wrap(true_enu - self.gyro), 0)]
        self.anchored, self.gap = True, 0.0

    def steady(self):
        """Seconds between the first and last steady sample."""
        return self.samples[-1][0] - self.samples[0][0] if self.samples else 0.0

    def fcu_spread(self, seconds):
        """The spread (deg) of FCU heading - gyro over the last ``seconds``: a settled FCU is small."""
        if not self.fcu or not self.gyro_at:
            return math.inf
        end = self.fcu[-1][0]
        rows = [wrap(h - self._at(self.gyro_at, t)) for t, h in self.fcu if t >= end - seconds]
        return math.degrees(circular(rows)[1]) if rows else math.inf

    def result(self):
        """Return {true ENU yaw now, spread, seconds, samples, surge agreement, carry, FCU error}."""
        if not self.samples:
            return None
        offset, spread = circular([s[1] for s in self.samples])
        truth = wrap(offset + self.gyro)
        n = len(self.samples)
        out = {'true_enu': truth, 'true_deg': compass_deg(truth), 'spread_deg': math.degrees(spread),
               'seconds': self.steady(), 'samples': n,
               'agree': sum(s[2] > 0 for s in self.samples) / n,
               'disagree': sum(s[2] < 0 for s in self.samples) / n,
               'carry_s': (self.last or 0.0) - self.samples[-1][0], 'gap_s': self.gap}
        if self.fcu:
            out['fcu_error_deg'] = math.degrees(wrap(self.fcu[-1][1] - truth))
        return out


def refusals(result, max_spread=3.0, max_disagree=0.1, max_error=90.0, max_gap=0.2,
             drift=0.05, budget=3.0, need_surge=True):
    """Why the result must not be sent (empty: it may)."""
    out = []
    if result['spread_deg'] > max_spread:
        out.append(f"course - gyro spread {result['spread_deg']:.1f} deg over {max_spread} "
                   '(turning or crabbing)')
    if result['disagree'] > max_disagree:
        out.append(f"the commanded surge disagrees with the direction in {result['disagree']:.0%} "
                   'of the leg (mixed or wrong --direction)')
    if need_surge and result['agree'] < 0.5:
        out.append(f"the commanded surge confirms the direction in only {result['agree']:.0%} "
                   'of the leg (no surge topic? --no-surge-check to rely on --direction alone)')
    if abs(result.get('fcu_error_deg', 0.0)) > max_error:
        out.append(f"FCU {result['fcu_error_deg']:+.1f} deg off: over {max_error} is a flip, a "
                   'wrong direction or a wrong COMPASS_ORIENT, not hard iron (magcal orient)')
    if result['gap_s'] > max_gap:
        out.append(f"gyro gap {result['gap_s']:.2f} s since the leg: the carried heading is broken")
    if result['carry_s'] * drift > budget:
        out.append(f"carried {result['carry_s']:.0f} s on the gyro: {result['carry_s'] * drift:.1f} deg "
                   f'of drift is over the {budget} deg budget; drive the leg again')
    return out


def command_text(command, *params):
    """The ros2 service call that sends ``command`` with ``params`` (param1 first)."""
    values = ', '.join(f'param{i + 1}: {float(v)}' for i, v in enumerate(params))
    return ('ros2 service call /mavros/cmd/command mavros_msgs/srv/CommandLong '
            f'"{{broadcast: false, command: {command}, confirmation: 0, {values}}}"')


def write_snapshot(path, params):
    with open(path, 'w') as handle:
        for name in SNAPSHOT:
            if params.get(name) is not None:
                handle.write(f'{name},{params[name]}\n')


def read_snapshot(path):
    out = {}
    with open(path) as handle:
        for line in handle:
            line = line.strip()
            if line and not line.startswith('#'):
                name, value = line.split(',', 1)
                out[name.strip()] = float(value)
    return out


# ---- land checks: orientation and a 360 deg turn ---------------------------------------------

# ArduPilot's Rotation enum (COMPASS_ORIENT): (roll, pitch, yaw) deg, applied as Rz Ry Rx in FRD.
ROTATIONS = {0: (0, 0, 0), 1: (0, 0, 45), 2: (0, 0, 90), 3: (0, 0, 135), 4: (0, 0, 180),
             5: (0, 0, 225), 6: (0, 0, 270), 7: (0, 0, 315), 8: (180, 0, 0), 9: (180, 0, 45),
             10: (180, 0, 90), 11: (180, 0, 135), 12: (0, 180, 0), 13: (180, 0, 225),
             14: (180, 0, 270), 15: (180, 0, 315), 16: (90, 0, 0), 17: (90, 0, 45),
             18: (90, 0, 90), 19: (90, 0, 135), 20: (270, 0, 0), 21: (270, 0, 45),
             22: (270, 0, 90), 23: (270, 0, 135), 24: (0, 90, 0), 25: (0, 270, 0),
             26: (0, 180, 90), 27: (0, 180, 270), 28: (90, 90, 0), 29: (180, 90, 0),
             30: (270, 90, 0), 31: (90, 180, 0), 32: (270, 180, 0), 33: (90, 270, 0),
             34: (180, 270, 0), 35: (270, 270, 0), 36: (90, 180, 90), 37: (90, 0, 270)}
FLU = ((1, 0, 0), (0, -1, 0), (0, 0, -1))     # FRD <-> FLU (its own inverse)


def matrix(roll, pitch, yaw):
    """Rz(yaw) Ry(pitch) Rx(roll), radians."""
    import numpy as np
    cr, sr, cp, sp, cy, sy = (np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch),
                              np.cos(yaw), np.sin(yaw))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def rotation(enum):
    """COMPASS_ORIENT ``enum`` as a matrix acting on FLU vectors (MAVROS's body frame)."""
    import numpy as np
    flu = np.array(FLU, float)
    return flu @ matrix(*np.radians(ROTATIONS[enum])) @ flu


def nearest_rotation(m):
    """The ROTATIONS enum closest to the FLU matrix ``m``."""
    import numpy as np
    return min(ROTATIONS, key=lambda k: np.abs(rotation(k) - m).sum())


def orientation_fit(mag, att, current=0):
    """Which extra rotation of the reported field makes Earth's field constant?

    ``mag`` rows (t, x, y, z) FLU, ``att`` rows (t, roll, pitch, FCU yaw, gyro yaw). The yaw is the
    gyro's, never the FCU's (that comes from this compass). For each candidate M, solve
    R_i M m_i = e + R_i b (e Earth's field, b a body hard-iron offset) by least squares and score
    the residual over |e|. Return [(score, enum of COMPASS_ORIENT to set, correction enum)],
    best first, and the tilt range (deg) the recording covered.
    """
    import numpy as np
    mag, att = np.asarray(mag, float), np.asarray(att, float)
    roll = np.interp(mag[:, 0], att[:, 0], att[:, 1])
    pitch = np.interp(mag[:, 0], att[:, 0], att[:, 2])
    yaw = np.interp(mag[:, 0], att[:, 0], att[:, 4])
    bodies = [matrix(r, p, y) for r, p, y in zip(roll, pitch, yaw)]
    current_m = rotation(current)
    out = []
    for k in ROTATIONS:
        m = rotation(k)
        rows, rhs = [], []
        for r, v in zip(bodies, mag[:, 1:]):
            rows.append(np.hstack([np.eye(3), r]))
            rhs.append(r @ m @ v)
        a, y = np.vstack(rows), np.hstack(rhs)
        x, *_ = np.linalg.lstsq(a, y, rcond=None)
        residual = np.sqrt(np.mean((a @ x - y) ** 2))
        out.append((residual / max(np.linalg.norm(x[:3]), 1e-12), nearest_rotation(m @ current_m), k))
    out.sort()
    tilt = float(np.degrees(max(np.ptp(roll), np.ptp(pitch))))
    return out, tilt


def turn_check(mag, att, true_start_deg=None):
    """A slow 360 deg turn: the level field's circle and the FCU heading against the gyro.

    Return {centre_ratio (hard-iron left over / Earth's horizontal field), turned_deg,
    heading_error_deg (largest |FCU - gyro| once the mean is removed), absolute_error_deg
    (against the known start heading, if given)}.
    """
    import numpy as np
    mag, att = np.asarray(mag, float), np.asarray(att, float)
    roll = np.interp(mag[:, 0], att[:, 0], att[:, 1])
    pitch = np.interp(mag[:, 0], att[:, 0], att[:, 2])
    level = np.array([matrix(r, p, 0.0) @ v for r, p, v in zip(roll, pitch, mag[:, 1:])])
    x, y = level[:, 0], level[:, 1]
    solution, *_ = np.linalg.lstsq(np.c_[2 * x, 2 * y, np.ones_like(x)], x * x + y * y, rcond=None)
    cx, cy, c = solution
    radius = np.sqrt(c + cx * cx + cy * cy)
    fcu, gyro = np.unwrap(att[:, 3]), att[:, 4]
    error = np.degrees(np.arctan2(np.sin(fcu - gyro), np.cos(fcu - gyro)))
    mean = np.degrees(circular(np.radians(error))[0])
    relative = (error - mean + 180) % 360 - 180
    out = {'centre_ratio': float(np.hypot(cx, cy) / radius),
           'turned_deg': float(np.degrees(np.ptp(gyro))),
           'heading_error_deg': float(np.abs(relative).max())}
    if true_start_deg is not None:
        truth = np.radians(90.0 - true_start_deg) + gyro - gyro[0]      # ENU
        absolute = np.degrees(np.arctan2(np.sin(fcu - truth), np.cos(fcu - truth)))
        out['absolute_error_deg'] = float(np.abs(absolute).max())
        out['absolute_mean_deg'] = float(np.degrees(circular(np.radians(absolute))[0]))
    return out


# ---- ROS ------------------------------------------------------------------------------------

class Fcu:
    """MAVROS access: FCU parameters (the /mavros/param node's ROS parameters) and commands."""

    def __init__(self, node, timeout=5.0):
        self.node, self.timeout = node, timeout

    def _call(self, client, request):
        import rclpy
        if not client.wait_for_service(timeout_sec=self.timeout):
            raise RuntimeError(f'{client.srv_name}: no service')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=self.timeout)
        if not future.done():
            raise RuntimeError(f'{client.srv_name}: no answer in {self.timeout} s')
        return future.result()

    def get(self, names):
        from rcl_interfaces.srv import GetParameters
        from rclpy.parameter import parameter_value_to_python
        client = self.node.create_client(GetParameters, '/mavros/param/get_parameters')
        values = self._call(client, GetParameters.Request(names=list(names))).values
        return {n: parameter_value_to_python(v) for n, v in zip(names, values)}

    def set(self, values):
        from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
        from rcl_interfaces.srv import SetParameters
        client = self.node.create_client(SetParameters, '/mavros/param/set_parameters')
        request = SetParameters.Request(parameters=[
            Parameter(name=n, value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE,
                                                   double_value=float(v)))
            for n, v in values.items()])
        return [r.successful for r in self._call(client, request).results]

    def command(self, command, *params):
        from mavros_msgs.srv import CommandLong
        client = self.node.create_client(CommandLong, '/mavros/cmd/command')
        values = [float(v) for v in params] + [0.0] * (7 - len(params))
        request = CommandLong.Request(broadcast=False, command=command, confirmation=0,
                                      **{f'param{i + 1}': v for i, v in enumerate(values)})
        response = self._call(client, request)
        return response.success, response.result


def listen(node, leg, surge_topic=None):
    """Feed ``leg`` from MAVROS for as long as the node spins; return the live speed/fix state."""
    from mavros_msgs.msg import GPSRAW
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu, MagneticField, NavSatFix

    from .heading_guard import yaw_of
    state = {'fix_type': 0, 'speed': 0.0, 'mag': [], 'att': []}

    def now():
        return node.get_clock().now().nanoseconds * 1e-9

    def on_imu(m):
        t = now()
        leg.rate(t, m.angular_velocity.z)
        roll, pitch, yaw = yaw_of(m.orientation)
        leg.heading(t, yaw)
        state['att'].append((t, roll, pitch, yaw, leg.gyro))

    def on_mag(m):
        f = m.magnetic_field
        state['mag'].append((now(), f.x, f.y, f.z))

    def on_raw(m):
        state['fix_type'] = m.fix_type

    def on_fix(m):
        state['speed'] = leg.fix(now(), m.latitude, m.longitude, state['fix_type']) or 0.0

    node.create_subscription(Imu, '/mavros/imu/data', on_imu, qos_profile_sensor_data)
    if surge_topic:
        from geometry_msgs.msg import Twist
        node.create_subscription(Twist, surge_topic, lambda m: leg.surge(now(), m.linear.x), 10)
    node.create_subscription(MagneticField, '/mavros/imu/mag', on_mag, qos_profile_sensor_data)
    node.create_subscription(GPSRAW, '/mavros/gpsstatus/gps1/raw', on_raw, qos_profile_sensor_data)
    node.create_subscription(NavSatFix, '/mavros/global_position/raw/fix', on_fix,
                             qos_profile_sensor_data)
    return state, now


def at_rest(leg, state, now, args, seconds=2.0):
    """Stopped and not turning (gyro within 1 deg) over the last ``seconds``."""
    t = now()
    recent = [g for u, g in leg.gyro_at if u >= t - seconds]
    return (state['speed'] < args.stop_speed and len(recent) > 10
            and math.degrees(max(recent) - min(recent)) < 1.0)


def spin(node, now, seconds):
    """Spin ``seconds``: the gyro keeps carrying the truth while the script waits."""
    import rclpy
    end = now() + seconds
    while rclpy.ok() and now() < end:
        rclpy.spin_once(node, timeout_sec=0.05)


def record(node, leg, state, now, args):
    """Spin until the leg is done (steady long enough, then stopped ``stop_s``) or ``max_s``."""
    import rclpy
    start, shown, slow_since = now(), 0.0, None
    while rclpy.ok() and now() - start < args.max_s:
        rclpy.spin_once(node, timeout_sec=0.1)
        t = now()
        slow_since = (slow_since or t) if state['speed'] < args.stop_speed else None
        if t - shown >= 1.0:
            shown = t
            print(f"  {t - start:5.0f} s  speed {state['speed']:.2f} m/s  fix {state['fix_type']}"
                  f"  steady {leg.steady():4.1f} s", flush=True)
        if leg.steady() >= args.min_steady and slow_since and t - slow_since >= args.stop_s:
            return True
    return False


def snapshot(fcu, out):
    params = fcu.get(SNAPSHOT)
    stamp = time.strftime('%Y%m%d_%H%M%S')
    path = os.path.join(out, f'fcu_compass_{stamp}.param')
    write_snapshot(path, params)
    print(f'snapshot {path}:', ', '.join(f'{n}={params.get(n)}' for n in SNAPSHOT[:3]))
    print(f"change-log line: {time.strftime('%Y-%m-%d %H:%M')} compass snapshot "
          f"{os.path.basename(path)} OFS {params.get('COMPASS_OFS_X')}/{params.get('COMPASS_OFS_Y')}/"
          f"{params.get('COMPASS_OFS_Z')} ORIENT {params.get('COMPASS_ORIENT')} "
          f"PRIO1 {params.get('COMPASS_PRIO1_ID')}")
    return params, path


def parser():
    top = argparse.ArgumentParser(prog='magcal', description=__doc__.split('\n\n')[0])
    top.add_argument('--out', default='.', help='snapshot directory (default: here)')
    top.add_argument('--mask', type=int, help='compass mask (default 1: the PRIO1 compass)')
    top.add_argument('--tolerance', type=float, default=5.0, help='deg for a pass')
    top.add_argument('--check-s', type=float, default=15.0, help='s at rest for the read-back')
    modes = top.add_subparsers(dest='mode', required=True)
    leg = modes.add_parser('leg', help='water: true heading from an RTK straight leg, then 42006')
    leg.add_argument('--direction', required=True, choices=('forward', 'reverse'),
                     help='how the leg is driven: bow first (forward) or stern first (reverse)')
    leg.add_argument('--send', action='store_true', help='send 42006 (an FCU write)')
    leg.add_argument('--surge-topic', default='/cmd_vel/applied',
                     help='commanded body velocity (Twist) that confirms the direction')
    leg.add_argument('--no-surge-check', action='store_true',
                     help='rely on --direction alone (no commanded surge topic)')
    leg.add_argument('--drift', type=float, default=0.05, help='deg/s gyro drift assumed')
    leg.add_argument('--budget', type=float, default=3.0, help='deg of gyro drift allowed')
    leg.add_argument('--min-speed', type=float, default=0.5, help='m/s for a steady sample')
    leg.add_argument('--min-steady', type=float, default=8.0, help='s of steady leg needed')
    leg.add_argument('--min-fix', type=int, default=5, help='GPSRAW fix_type: 5 float, 6 fixed')
    leg.add_argument('--max-spread', type=float, default=3.0, help='deg of course - gyro')
    leg.add_argument('--stop-speed', type=float, default=0.15, help='m/s counted as stopped')
    leg.add_argument('--stop-s', type=float, default=3.0, help='s stopped that end the leg')
    leg.add_argument('--max-s', type=float, default=120.0, help='s to wait for the leg')
    yaw = modes.add_parser('yaw', help='land: a known true heading (deg from true north), then 42006')
    yaw.add_argument('--yaw-deg', type=float, required=True,
                     help='true heading of the bow now (a magnetic bearing + declination east)')
    yaw.add_argument('--send', action='store_true', help='send 42006 (an FCU write)')
    orient = modes.add_parser('orient', help='land: tilt and turn the boat; is COMPASS_ORIENT right?')
    orient.add_argument('--seconds', type=float, default=60.0)
    full = modes.add_parser('full', help='land: onboard calibration (42424), turning every way')
    full.add_argument('--send', action='store_true', help='start it (an FCU write once accepted)')
    full.add_argument('--max-s', type=float, default=300.0)
    check = modes.add_parser('check', help='land: turn 360 deg slowly; centred circle, heading < 5 deg')
    check.add_argument('--seconds', type=float, default=90.0)
    check.add_argument('--yaw-deg', type=float, help='true heading at the start, if known')
    restore = modes.add_parser('restore', help="write a snapshot's COMPASS_OFS* back")
    restore.add_argument('file')
    return top


def run_full(node, fcu, now, args, mask):
    from mavros_msgs.msg import MagnetometerReporter
    from std_msgs.msg import UInt8
    start = command_text(START_MAG_CAL, mask, 0, 0, 0, 0)   # retry 0, autosave 0, delay 0, reboot 0
    accept = command_text(ACCEPT_MAG_CAL, mask)
    print('start: ', start, '\naccept:', accept, '\ncancel:', command_text(CANCEL_MAG_CAL, mask))
    print('progress: ros2 topic echo /mavros/mag_calibration/status   '
          'result: ros2 topic echo /mavros/mag_calibration/report')
    if not args.send:
        print('not sent (--send starts it)')
        return 0
    reports, progress = [], {'pct': None}
    node.create_subscription(UInt8, '/mavros/mag_calibration/status',
                             lambda m: progress.update(pct=m.data), 10)
    node.create_subscription(MagnetometerReporter, '/mavros/mag_calibration/report',
                             reports.append, 10)
    print('42424:', fcu.command(START_MAG_CAL, mask, 0, 0, 0, 0))
    print('Turn the boat through every orientation (each side down, bow up and down, a full turn).')
    end, shown = now() + args.max_s, None
    while now() < end and not reports:
        spin(node, now, 1.0)
        if progress['pct'] != shown:
            shown = progress['pct']
            print(f'  {shown} %', flush=True)
    if not reports:
        print('no report: cancel with', command_text(CANCEL_MAG_CAL, mask))
        return 1
    r = reports[-1]
    print(f'report: status {r.cal_status} fitness {r.fitness:.1f} ofs {r.ofs_x:.1f}/{r.ofs_y:.1f}/'
          f'{r.ofs_z:.1f} diag {r.diag_x:.3f}/{r.diag_y:.3f}/{r.diag_z:.3f} '
          f'offdiag {r.offdiag_x:.3f}/{r.offdiag_y:.3f}/{r.offdiag_z:.3f}')
    if input('accept and save? [y/N] ').strip().lower() != 'y':
        print('not accepted:', fcu.command(CANCEL_MAG_CAL, mask))
        return 1
    print('42425:', fcu.command(ACCEPT_MAG_CAL, mask))
    print('Then: magcal yaw --yaw-deg D --send at a known heading, and magcal check.')
    return 0


def main(argv=None):
    args = parser().parse_args(argv)
    import rclpy
    rclpy.init()
    node = rclpy.create_node('magcal')
    fcu = Fcu(node)
    try:
        if args.mode == 'restore':
            values = {n: v for n, v in read_snapshot(args.file).items() if n in RESTORE}
            print(f'restore {values} from {args.file}')
            print('written' if all(fcu.set(values)) else 'FAILED', fcu.get(RESTORE))
            return 0
        params, path = snapshot(fcu, args.out)
        mask = args.mask if args.mask is not None else compass_mask(params)
        leg = Leg(getattr(args, 'direction', 'forward'), getattr(args, 'min_speed', 0.5),
                  min_fix=getattr(args, 'min_fix', 5))
        state, now = listen(node, leg, None if args.mode != 'leg' or args.no_surge_check
                            else args.surge_topic)
        spin(node, now, 1.0)
        if args.mode == 'full':
            return run_full(node, fcu, now, args, mask)
        if args.mode in ('orient', 'check'):
            print(f'recording {args.seconds:.0f} s: '
                  + ('tilt it each way and turn it' if args.mode == 'orient'
                     else 'turn it one full turn slowly (about 1 minute), level'))
            state['mag'].clear()
            state['att'].clear()
            spin(node, now, args.seconds)
            if len(state['mag']) < 50:
                print('too few /mavros/imu/mag samples')
                return 1
            if args.mode == 'orient':
                ranked, tilt = orientation_fit(state['mag'], state['att'],
                                               int(params.get('COMPASS_ORIENT') or 0))
                for score, enum, correction in ranked[:4]:
                    print(f'  COMPASS_ORIENT {enum:2d} (correction {ROTATIONS[correction]}): '
                          f'misfit {score:.3f}')
                best = ranked[0]
                print(f'tilt covered {tilt:.0f} deg (under 20: only a mirror or an upside-down '
                      'compass shows; a turn in the plane needs a known heading: magcal check '
                      '--yaw-deg)')
                if tilt < 20 or ranked[1][0] < 2 * best[0]:
                    print('inconclusive: tilt each side 20 deg or more and turn it, then again '
                          '(a hard-iron offset hides a mount turned in the plane without tilt)')
                    return 1
                print(f"COMPASS_ORIENT now {params.get('COMPASS_ORIENT')}, best {best[1]}"
                      + (' (keep it)' if best[2] == 0 else ' (change it; not written)'))
                return 0
            result = turn_check(state['mag'], state['att'], args.yaw_deg)
            passed = (result['turned_deg'] >= 330 and result['centre_ratio'] < 0.1
                      and result['heading_error_deg'] < args.tolerance
                      and result.get('absolute_error_deg', 0) < args.tolerance)
            print(', '.join(f'{k} {v:.2f}' for k, v in result.items()),
                  '->', 'PASS' if passed else 'FAIL',
                  '(needs turned >= 330, centre < 0.1, errors < tolerance)')
            return 0 if passed else 1
        if args.mode == 'leg':
            print(f'Drive straight {args.direction} at a steady speed (>= {args.min_speed} m/s, '
                  f'RTK fix >= {args.min_fix}) for {args.min_steady:.0f} s or more, then stop.')
            if not record(node, leg, state, now, args):
                print('no steady leg: nothing sent')
                return 1
            print(f'You may move: the gyro carries the heading from the leg on (drift budget '
                  f'{args.budget} deg at {args.drift} deg/s: {args.budget / args.drift:.0f} s).')
            checks = dict(max_spread=args.max_spread, drift=args.drift, budget=args.budget,
                          need_surge=not args.no_surge_check)
        else:
            leg.anchor(math.radians(90.0 - args.yaw_deg))
            print('Keep the boat where it is: the known heading is carried on the gyro from now.')
            checks = dict(need_surge=False, drift=0.05, budget=3.0)
        result = leg.result()
        print(f"truth: {result['seconds']:.1f} s, {result['samples']} samples, course-gyro spread "
              f"{result['spread_deg']:.1f} deg, surge agrees {result['agree']:.0%} / disagrees "
              f"{result['disagree']:.0%}; true heading now {result['true_deg']:.1f} deg, FCU off by "
              f"{result.get('fcu_error_deg', 0):+.1f} deg")
        wait = now() + 30.0
        while not at_rest(leg, state, now, args) and now() < wait:
            spin(node, now, 0.2)
        result = leg.result()
        problems = refusals(result, **checks)
        if not at_rest(leg, state, now, args):
            problems.append('the boat is not at rest (stopped, turning under 1 deg in 2 s)')
        if leg.fcu_spread(3.0) > 2.0:
            problems.append(f'FCU heading not settled against the gyro: {leg.fcu_spread(3.0):.1f} deg')
        yaw = result['true_deg']
        fcu_deg = (yaw + result.get('fcu_error_deg', 0.0)) % 360
        print(f"at rest: FCU {fcu_deg:.1f} deg, true {yaw:.1f} deg: 42006 should move the FCU "
              f"heading by {-result.get('fcu_error_deg', 0.0):+.1f} deg; carried "
              f"{result['carry_s']:.0f} s, longest gyro gap {result['gap_s']:.2f} s")
        for problem in problems:
            print('REFUSED:', problem)
        if problems:
            print('nothing sent')
            return 1
        print('command:', command_text(FIXED_MAG_CAL_YAW, round(yaw, 2), mask, 0, 0))
        if not args.send:
            print('not sent (--send sends it)')
            return 0
        ok, code = fcu.command(FIXED_MAG_CAL_YAW, yaw, mask, 0, 0)
        print(f'42006 yaw {yaw:.2f} mask {mask}: success {ok} result {code}')
        if not ok or code != 0:
            return 1
        spin(node, now, 2.0)
        print('read-back:', fcu.get(RESTORE), f'(rollback: magcal restore {path})')
        spin(node, now, args.check_s)    # EKF3 takes the new offsets over some seconds
        error = leg.result().get('fcu_error_deg')
        passed = error is not None and abs(error) <= args.tolerance
        print(f'heading at rest vs the gyro-carried truth: {error:+.1f} deg -> '
              f"{'PASS' if passed else 'FAIL'} ({args.tolerance} deg)")
        print('Then: magcal check (a slow full turn), and on the water straight legs in 2-3 '
              'directions (magcal leg without --send prints each leg\'s FCU error).')
        return 0 if passed else 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
