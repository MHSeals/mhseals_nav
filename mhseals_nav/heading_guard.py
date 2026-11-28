"""Hold the FCU heading on the gyro while the compass is disturbed.

heading_guard turns /mavros/imu/data into /imu/raw. The FCU's yaw comes from the compass, and
thruster current near the compass bends the field: at high thrust the field strength swings far
from normal and the FCU heading jumps with no rotation (Blastoise, 11-24 and 11-27). Everything
that reads /imu/raw (ekf_global's yaw, navsat_transform's datum, the adapter's velocity
rotation, lidar fusion) would take those jumps.

The guard trusts the compass only while both hold:
  * field: the magnetometer's |B| is within [field_low, field_high] of its usual strength (a
    slow median of trusted samples, seeded at start);
  * jump: over the last ``window`` seconds the FCU heading moved with the gyro, to ``jump``.
Distrust is immediate; trust returns after ``recover`` seconds of both holding. A bent field
alone holds the heading at most ``hold`` seconds. Past that the guard follows the FCU again at
``slew``, still refusing jumps: a steel pool can bend the field for minutes, and the gyro is no
truer than the compass it last trusted, so its drift then costs more than it saves.

Output heading = gyro-integrated heading + offset. While trusted the offset is the FCU's, so a
healthy compass passes straight through. After a hold it moves at most ``slew`` rad/s, and a
disagreement over ``jump`` is taken only once it has stood ``accept`` seconds with no jump (the
FCU EKF has reconverged). While held, the yaw variance grows by ``drift`` rad/s of gyro drift.

The course aid corrects the compass, it never replaces it: a fix that is good to ``aid_sigma``
(RTK) while the boat goes straight (|yaw rate| <= ``aid_rate``) at ``aid_speed`` or more gives
the true course over ``aid_window``. Ahead or astern is the sign of the commanded body surge
(``surge``, at least ``aid_surge`` and one sign over the whole window), never the compass, which
may be off by anything; with no such command nothing is learned. The course's
difference from the output heading is learned into one of ``aid_bins`` heading bins, with time
constant ``aid_time`` and at most half ``slew``; the output heading adds the correction of its
own heading, interpolated between learned bins (none learned: no correction). While the
heading is held on the gyro, the course corrects the held heading itself instead (its error is
the hold's: where it started and the gyro's drift), and a hold the course keeps correcting does
not end at ``hold``: a bent field under long thrust never hands the heading back to a compass
that is 60-170 deg off. A compass that is
wrong by heading (hard iron) is so corrected at every heading the boat has driven; the field and
jump checks still judge the FCU heading itself. A current or wind crab is learned as compass
error: keep ``aid_speed`` well above the drift.

``ready`` gates the node's output: /imu/raw starts once the compass has been trusted ``start``
seconds (or ``hold`` seconds have passed), so navsat_transform does not take its datum from a
heading the FCU has not settled on yet.
Angles are radians, times seconds. The core has no ROS: bag replays and tests drive it directly.
"""
from collections import deque
import json
import math
import statistics

PARAMETERS = ('field_low', 'field_high', 'jump', 'window', 'recover', 'accept', 'slew', 'drift',
              'seed', 'field_time', 'hold', 'start', 'aid_speed', 'aid_sigma', 'aid_rate',
              'aid_window', 'aid_time', 'aid_bins', 'aid_surge')
FIX_TOPIC = '/gps/fix'   # the stack's fix (mavros_odometry's, with the receiver's covariance)
SURGE_TOPIC = '/cmd_vel/applied'   # the body velocity commanded to the thrusters (Twist)
MAG_STALE = 1.0     # s: a magnetometer sample older than this says nothing about the field now


def wrap(angle):
    """Return the angle in [-pi, pi)."""
    return (angle + math.pi) % (2 * math.pi) - math.pi


class HeadingGuard:
    """Feed ``mag`` with field samples and ``imu`` with heading samples.

    ``imu`` returns the heading to publish. ``params`` maps PARAMETERS to values and is read on
    every sample, so a live parameter set applies at once.
    """

    def __init__(self, params):
        self.params = params
        self.gyro = None            # integrated gyro heading (unwrapped), rad
        self.last = None            # time of the last heading sample
        self.offset = None          # output heading - gyro heading
        self.history = deque()      # (time, FCU heading - gyro heading) over the jump window
        self.trusted, self.reason = True, 'starting'
        self.good_since = self.bad_since = None
        self.pending = None         # since when a disagreement over ``jump`` has stood
        self.settled = True         # converged while trusted: the FCU passes through exactly
        self.following = False      # held past ``hold`` of a bent field: following the FCU slowly
        self.field = None           # usual |B|
        self.seeding, self.started = [], None
        self.ratio, self.mag_time = None, None   # the last |B| / usual, and when
        self.first = None           # time of the first heading sample
        self.heading = None         # the guarded heading before the course aid
        self.rates = deque()        # (time, yaw rate) over the aid window
        self.surges = deque()       # (time, commanded body surge) over the aid window
        self.fixes = deque()        # (time, east, north) over the aid window
        self.origin = None          # (lat, lon) the fixes are measured from
        self.aid = {}               # heading bin -> learned correction (rad)
        self.aided = None           # when the course last corrected a held heading

    # ---- inputs -----------------------------------------------------------------------------

    def mag(self, t, x, y, z):
        """Take a magnetometer sample; any unit, only its ratio to the usual strength counts."""
        strength = math.sqrt(x * x + y * y + z * z)
        if not math.isfinite(strength) or strength <= 0:
            return
        p = self.params
        if self.field is None:
            self.started = t if self.started is None else self.started
            self.seeding.append(strength)
            if t - self.started >= p['seed']:
                self.field = statistics.median(self.seeding)
                self.seeding = []
            self.ratio, self.mag_time = 1.0, t
            return
        dt = 0.0 if self.mag_time is None else max(0.0, t - self.mag_time)
        self.ratio, self.mag_time = strength / self.field, t
        if self.trusted and p['field_low'] <= self.ratio <= p['field_high']:
            # the usual strength drifts with heading (hard iron) and temperature: follow slowly
            self.field += (strength - self.field) * min(1.0, dt / p['field_time'])

    def imu(self, t, heading, rate):
        """Take the FCU's yaw (rad, ENU) and the gyro's yaw rate (rad/s).

        Return (heading to publish, extra yaw variance, or None while trusted).
        """
        p = self.params
        if self.gyro is None:
            self.gyro, self.offset, self.last, self.first = 0.0, wrap(heading), t, t
        dt = min(max(t - self.last, 0.0), 0.5)    # a gap or a clock step must not spin the gyro
        self.gyro += rate * dt
        self.last = t
        measured = wrap(heading - self.gyro)
        self.history.append((t, measured))
        while self.history and t - self.history[0][0] > p['window']:
            self.history.popleft()
        self._judge(t, measured)
        if self.trusted or self.following:
            self._follow(t, dt, measured)
        self.rates.append((t, rate))
        while self.rates and t - self.rates[0][0] > p['aid_window']:
            self.rates.popleft()
        self.heading = wrap(self.gyro + self.offset)
        out = wrap(self.heading + self.correction(self.heading))
        if self.trusted:
            return out, None
        return out, (p['drift'] * min(t - self.bad_since, p['hold'])) ** 2

    def surge(self, t, x):
        """Take the commanded body surge (m/s, + ahead): it alone says ahead or astern."""
        self.surges.append((t, x))
        while self.surges and t - self.surges[0][0] > self.params['aid_window'] + 0.5:
            self.surges.popleft()

    def _direction(self, t0, t):
        """+1 ahead, -1 astern, 0 unknown: the commanded surge over [t0, t]."""
        xs = [x for u, x in self.surges if t0 - 0.5 <= u <= t]
        if not xs or not all(abs(x) >= self.params['aid_surge'] for x in xs):
            return 0
        return 1 if all(x > 0 for x in xs) else -1 if all(x < 0 for x in xs) else 0

    def fix(self, t, lat, lon, sigma):
        """Take a position fix (deg) and its horizontal standard deviation (m); learn the aid."""
        p = self.params
        if self.origin is None:
            self.origin = (lat, lon)
        east = math.radians(lon - self.origin[1]) * 6371000.0 * math.cos(math.radians(self.origin[0]))
        north = math.radians(lat - self.origin[0]) * 6371000.0
        if not (math.isfinite(sigma) and sigma <= p['aid_sigma']):
            self.fixes.clear()          # a poor fix breaks the leg
            return
        self.fixes.append((t, east, north))
        while len(self.fixes) > 1 and t - self.fixes[1][0] >= p['aid_window']:
            self.fixes.popleft()
        t0, e0, n0 = self.fixes[0]
        if (self.heading is None or t - t0 < p['aid_window'] * 0.8 or not self.rates
                or max(abs(r) for _, r in self.rates) > p['aid_rate']):
            return
        if math.hypot(east - e0, north - n0) / (t - t0) < p['aid_speed']:
            return
        direction = self._direction(t0, t)
        if direction == 0:
            return
        heading = self.heading
        course = math.atan2(north - n0, east - e0) + (0.0 if direction > 0 else math.pi)
        error = wrap(course - (heading + self.correction(heading)))
        dt = t - self.fixes[-2][0]      # this fix's share of the learning
        step = error * min(1.0, dt / p['aid_time'])
        limit = 0.5 * p['slew'] * dt
        step = max(-limit, min(limit, step))
        if not self.trusted and not self.following:
            # Held on the gyro: the error is the hold's (its start and the gyro's drift), not the
            # compass's at this heading. Correct the held heading itself, and keep holding.
            self.offset = wrap(self.offset + step)
            self.aided = t
            return
        k = self._bin(heading)
        self.aid[k] = self.aid.get(k, self.correction(heading)) + step

    def _bin(self, heading):
        n = max(1, int(round(self.params['aid_bins'])))
        return int((heading % (2 * math.pi)) / (2 * math.pi) * n) % n

    def correction(self, heading):
        """The learned course correction at ``heading``: interpolated between learned bins."""
        if not self.aid:
            return 0.0
        n = max(1, int(round(self.params['aid_bins'])))
        width = 2 * math.pi / n
        x = (heading % (2 * math.pi)) / width - 0.5      # bin centres at integers
        learned = sorted(self.aid)
        if len(learned) == 1:
            return self.aid[learned[0]]
        below = max((k for k in learned if k <= x), default=learned[-1] - n)
        above = min((k for k in learned if k > x), default=learned[0] + n)
        lo, hi = self.aid[below % n], self.aid[above % n]
        return lo + (hi - lo) * (x - below) / (above - below)

    def ready(self, t):
        """Whether the output may start: trusted ``start`` s, or ``hold`` s since the first sample."""
        if self.first is None:
            return False
        if self.trusted and self.good_since is not None and t - self.good_since >= self.params['start']:
            return True
        return t - self.first >= self.params['hold']

    # ---- decisions --------------------------------------------------------------------------

    def _judge(self, t, measured):
        p = self.params
        jumped = any(abs(wrap(measured - m)) > p['jump'] for _, m in self.history)
        fresh = (self.mag_time is not None and t - self.mag_time <= MAG_STALE
                 and self.field is not None)
        bent = fresh and not p['field_low'] <= self.ratio <= p['field_high']
        if jumped or bent:
            if self.trusted:
                self.bad_since = t
            # Exact pass-through only while trusted: while held or following, every change slews.
            self.trusted, self.good_since, self.settled = False, None, False
            if jumped:
                self.pending = None     # a large disagreement must stand ``accept`` s unjumped
            aided = self.aided is not None and t - self.aided < p['hold']
            self.following = not jumped and not aided and t - self.bad_since >= p['hold']
            self.reason = ('jump' if jumped else
                           'field: following the FCU slowly' if self.following else 'field')
            return
        self.following = False
        self.good_since = t if self.good_since is None else self.good_since
        if not self.trusted:
            if t - self.good_since >= p['recover']:
                self.trusted, self.bad_since = True, None
            else:
                self.reason = 'recovering'
                return
        self.reason = 'ok' if fresh else 'ok (no magnetometer: jump check only)'

    def _follow(self, t, dt, measured):
        """Move the offset toward the FCU's.

        Settled, it is the FCU's as it is. After a hold it moves at most ``slew`` rad/s, and a
        disagreement over ``jump`` first waits ``accept`` s.
        """
        p = self.params
        if self.settled:
            self.offset = measured
            return
        error = wrap(measured - self.offset)
        if abs(error) > p['jump']:
            self.pending = t if self.pending is None else self.pending
            if t - self.pending < p['accept']:
                return
        else:
            self.pending = None
        step = p['slew'] * dt
        if abs(error) <= step:
            self.offset, self.settled, self.pending = measured, True, None
        else:
            self.offset = wrap(self.offset + math.copysign(step, error))

    def state(self):
        """Return what the guard is doing, for /localization/heading_guard."""
        held = (None if self.bad_since is None or self.last is None
                else round(self.last - self.bad_since, 1))
        return {'trusted': self.trusted, 'reason': self.reason,
                'field_ratio': None if self.ratio is None else round(self.ratio, 3),
                'offset_deg': None if self.offset is None else round(math.degrees(self.offset), 2),
                'held_s': held, 'pending': self.pending is not None,
                'aid_deg': (None if self.heading is None or not self.aid
                            else round(math.degrees(self.correction(self.heading)), 2)),
                'aid_bins': len(self.aid)}


# ---- ROS ------------------------------------------------------------------------------------

def yaw_of(q):
    """Return (roll, pitch, yaw) of a quaternion with x, y, z, w."""
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return roll, pitch, yaw


def quaternion(roll, pitch, yaw):
    """Return (x, y, z, w) of roll, pitch, yaw (ZYX)."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def guarded(message, guard, t, copy=True):
    """Return the Imu ``message`` with the guard's yaw.

    Its yaw variance grows while the compass is distrusted; roll, pitch, rates, accelerations
    and stamp are unchanged. ``copy=False`` edits the message itself: the node owns each one it
    receives, and a copy per sample costs time at 100 Hz.
    """
    roll, pitch, yaw = yaw_of(message.orientation)
    heading, extra = guard.imu(t, yaw, message.angular_velocity.z)
    if copy:
        from copy import deepcopy
        out = deepcopy(message)
    else:
        out = message
    o = out.orientation
    o.x, o.y, o.z, o.w = quaternion(roll, pitch, heading)
    if extra is not None:
        covariance = list(out.orientation_covariance)
        covariance[8] = max(covariance[8], 0.0) + extra
        out.orientation_covariance = covariance
    return out


def main(args=None):
    """Run the guard: /mavros/imu/data and /mavros/imu/mag in, /imu/raw out."""
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from geometry_msgs.msg import Twist
    from sensor_msgs.msg import Imu, MagneticField, NavSatFix
    from std_msgs.msg import String

    from .odometry_configuration import resolve_odometry
    from .utils.live_params import LiveParams, positive, unit

    defaults = resolve_odometry().guard_parameters
    rclpy.init(args=args)
    node = Node('heading_guard')
    for name in PARAMETERS:
        node.declare_parameter(name, defaults[name])
    rules = {name: positive for name in PARAMETERS}
    rules['field_low'] = unit

    def bands(values):
        if not values['field_low'] < 1 < values['field_high']:
            raise ValueError('field_low < 1 < field_high')
    live = LiveParams(node, rules, joint=bands)
    guard = HeadingGuard(live)
    out = node.create_publisher(Imu, '/imu/raw', qos_profile_sensor_data)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    status = node.create_publisher(String, '/localization/heading_guard', latched)
    last = {'state': None}
    started = {'yes': False}

    def now():
        return node.get_clock().now().nanoseconds * 1e-9

    def receive(message):
        try:
            t = now()
            message = guarded(message, guard, t, copy=False)
            if not started['yes']:
                if not guard.ready(t):
                    return
                started['yes'] = True
                node.get_logger().info(f'heading settled ({guard.reason}): /imu/raw starts')
            out.publish(message)
        except Exception as error:     # never stall /imu/raw: the EKFs need every sample
            node.get_logger().warning(
                f'heading guard: {type(error).__name__}: {error}; passing the FCU attitude',
                throttle_duration_sec=5.)
            out.publish(message)

    def report():
        state = guard.state()
        if state == last['state']:
            return
        if last['state'] and state['trusted'] != last['state']['trusted']:
            node.get_logger().info(
                'compass trusted again' if state['trusted'] else
                f"compass distrusted ({state['reason']}): heading held on the gyro")
        status.publish(String(data=json.dumps(state)))
        last['state'] = state

    def receive_mag(message):
        f = message.magnetic_field
        guard.mag(now(), f.x, f.y, f.z)

    node.create_subscription(Imu, '/mavros/imu/data', receive, qos_profile_sensor_data)
    node.create_subscription(MagneticField, '/mavros/imu/mag', receive_mag,
                             qos_profile_sensor_data)
    def receive_fix(message):
        if message.status.status < 0:
            return
        c = message.position_covariance
        guard.fix(now(), message.latitude, message.longitude,
                  math.sqrt(max(c[0], c[4])) if message.position_covariance_type else math.inf)

    node.create_subscription(NavSatFix, FIX_TOPIC, receive_fix, qos_profile_sensor_data)
    node.create_subscription(Twist, SURGE_TOPIC, lambda m: guard.surge(now(), m.linear.x), 10)
    node.create_timer(0.5, report)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if node.context.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
