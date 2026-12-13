"""run_task: tick one task tree on ROS time and report what it does.

Interface the test suite scores and the TUI shows (all reliable, transient local):
  /task/events      std_msgs/String JSON, mhseals.task_events/1, one per event: {schema,
                    task, event, time, elapsed, ...}; ``decision`` events carry {kind,
                    reason} for the operator's log
  /task/status      std_msgs/String JSON, mhseals.mission_status/1: {task, status, elapsed,
                    tip, stage, phase, behaviour, goal, stages, remaining, recent}; on change
                    (at most 5 Hz) and at 1 Hz
  /task/hypotheses  std_msgs/String JSON, mhseals.task_hypotheses/1 (tasks/recognition.py)
  exit code         0 succeeded, 1 failed, 2 timed out, 3 stopped by a human override,
                    4 refused: a human had control when it was started

A human override ends the task at once, cancelling its Nav2 goals; it never resumes by itself.
The override is command_mux's latched ~/state (runner.yaml mux_state_topic) naming rc,
manual or hold, or that state missing or older than mux_state_max_age (fails closed; tasks/mux.py).
Started while a human has control, or with no state within mux_start_wait_s, the task refuses.
"""

import argparse
import json
import math
import sys
import time

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Point, PoseStamped, Twist, Vector3Stamped
from mavros_msgs.msg import GPSRAW
from mhseals_nav import robot_geometry
from mhseals_nav.layers import sim_time_args
from mhseals_nav.msg import TrackArray
from mhseals_nav.startup_projection import PRECISE_TREE
from mhseals_nav.tasks import geometry, load_config, tracks
from mhseals_nav.tasks.conditions import speed as conditions_speed
from mhseals_nav.tasks.host import MissionHost
from mhseals_nav.tasks.mux import mux_state, mux_suspends
from mhseals_nav.tasks.params import load_params, role_map, role_text, setting
from mhseals_nav.tasks.trees import TREES
from nav2_msgs.action import BackUp, NavigateThroughPoses, NavigateToPose
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener


EXIT_CODES = {'SUCCESS': 0, 'FAILURE': 1, 'TIMEOUT': 2, 'PREEMPTED': 3, 'REFUSED': 4}


class Goal:
    """One Nav2 goal, polled without blocking."""

    def __init__(self, request):
        self.request, self.handle, self.result, self.cancelling = request, None, None, None
        self.direct = False  # drives /cmd_vel itself (BackUp), past the smoother
        self.cancel_requested = False
        request.add_done_callback(self._accepted)

    def _accepted(self, future):
        self.handle = future.result()
        if self.handle.accepted:
            self.result = self.handle.get_result_async()
            if self.cancel_requested:  # cancelled while the request was in flight
                self.cancelling = self.handle.cancel_goal_async()

    @property
    def settled(self):
        """Nav2 can no longer drive it: rejected, ended, or its cancel acknowledged."""
        if self.handle is None:
            return False
        return (not self.handle.accepted or self.result.done()
                or (self.cancelling is not None and self.cancelling.done()))

    @property
    def done(self):
        if self.handle is not None and not self.handle.accepted:
            return True
        return self.result is not None and self.result.done()

    @property
    def status(self):
        if self.handle is not None and not self.handle.accepted:
            return 'REJECTED'
        return {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_ABORTED: 'ABORTED',
                GoalStatus.STATUS_CANCELED: 'CANCELED'}.get(self.result.result().status, 'UNKNOWN')

    def cancel(self):
        self.cancel_requested = True
        if (self.handle is not None and self.handle.accepted and not self.done
                and self.cancelling is None):
            self.cancelling = self.handle.cancel_goal_async()


class Legs:
    """A route longer than Nav2's global costmap reaches, driven as one goal of legs.

    ``send(leg, last)`` sends one leg (a Goal); when a leg succeeds the next is sent from
    where the boat is (``split(rest)`` -> (leg, rest)). It looks like one Goal to a
    task: done when the last leg ends or any leg does not succeed, with that status.
    """

    def __init__(self, send, split, rest):
        self.send_leg, self.split, self.rest = send, split, rest
        self.goal, self.cancel_requested, self.direct = None, False, False

    def _advance(self):
        if (self.rest and not self.cancel_requested and self.goal is not None
                and self.goal.done and self.goal.status == 'SUCCEEDED'):
            leg, self.rest = self.split(self.rest)
            self.goal = self.send_leg(leg, not self.rest)

    @property
    def settled(self):
        self._advance()
        return self.goal is None or self.goal.settled

    @property
    def done(self):
        self._advance()
        return self.goal is None or self.goal.done

    @property
    def status(self):
        return 'ABORTED' if self.goal is None else self.goal.status

    def cancel(self):
        self.cancel_requested = True
        if self.goal is not None:
            self.goal.cancel()


class Navigator:
    """Sends routes of (x, y, yaw) map poses to Nav2 without blocking the tick.

    Every goal sent stays tracked until Nav2 can no longer drive it, so ``close``
    can cancel them all, including one whose request is still in flight.
    """

    def __init__(self, node, frame='map', hold_topic='/cmd_vel_nav', backup_wait_s=0.0,
                 speed_limit_topic='/speed_limit', controller='controller_server',
                 vx_max_param='FollowPath.vx_max', reach=None, pose=None,
                 costmap='global_costmap/global_costmap', window_margin_m=5.0):
        self.node, self.frame, self.report, self.last = node, frame, None, None
        # runner.yaml reach and the boat's map pose (a callable, None until TF has it):
        # every planned route is made reachable here, the one way out to Nav2.
        self.reach, self.where = reach, pose
        self.backup_wait_s, self.backup_since = backup_wait_s, None
        self.goals, self.closed = [], False
        self.zero = node.create_publisher(Twist, hold_topic, 1)
        self.driven_at = None  # monotonic time of Nav2's last non-zero command on hold_topic
        node.create_subscription(Twist, hold_topic, self._driven, 10)
        self.limit = node.create_publisher(SpeedLimit, speed_limit_topic, 10)
        self.limits = node.create_client(GetParameters, f'{controller}/get_parameters')
        self.vx_max_param, self.vx_max, self.vx_asked = vx_max_param, None, None
        # The global costmap's rolling window bounds every plan (window_reach).
        self.window = node.create_client(GetParameters, f'{costmap}/get_parameters')
        self.window_margin_m, self.window_m, self.window_asked = window_margin_m, None, None
        self.to_pose = ActionClient(node, NavigateToPose, 'navigate_to_pose')
        self.through = ActionClient(node, NavigateThroughPoses, 'navigate_through_poses')
        self.backup = ActionClient(node, BackUp, 'backup')  # behavior_server's backup plugin
        self.precise_tree = str(PRECISE_TREE)   # docking ends on the tight goal checker

    def pose(self, x, y, yaw):
        pose = PoseStamped()
        pose.header.frame_id = self.frame
        pose.header.stamp = self.node.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = float(x), float(y)
        pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return pose

    def hold(self):
        """Command zero velocity through Nav2's smoother: holding still, with no goal on.

        Nothing goes out once the run is closed (an override, or the end): the task
        must not command the boat after a human took it.
        """
        if not self.closed:
            self.zero.publish(Twist())

    def nudge(self, vx, vy):
        """Command a small raw body velocity through the smoother (the unstick's last resort).

        Nav2's own behaviours refuse to move a footprint that already overlaps an
        obstacle (COLLISION_AHEAD); the smoother still passes this. Never after close.
        """
        if not self.closed:
            twist = Twist()
            twist.linear.x, twist.linear.y = float(vx), float(vy)
            self.zero.publish(twist)

    def _driven(self, message):
        v, w = message.linear, message.angular
        if any((v.x, v.y, v.z, w.x, w.y, w.z)):
            self.driven_at = time.monotonic()

    def keep_still(self, quiet_s=0.3):
        """Hold station with fresh zeros whenever Nav2 is not commanding the boat.

        Silence is not a hold: 0.5 s without a command the command_mux idles and the
        velocity controller gives neutral effort, so the boat drifts in the current.
        Nav2 is silent between goals, after an abort and through its recovery Wait.
        Nothing goes out while Nav2 drove within ``quiet_s`` (one publisher at a time),
        while a BackUp goal drives /cmd_vel itself, nor once an override or the end
        closed the run.
        """
        if self.closed or any(goal.direct and not goal.settled for goal in self.goals):
            return
        if self.driven_at is None or time.monotonic() - self.driven_at > quiet_s:
            self.hold()

    def speed_limit(self, speed):
        """Cap Nav2's controller at ``speed`` m/s; 0 lifts the cap.

        Lifting it still goes out after an override: it commands no motion, and a
        cap left behind would slow whoever drives with Nav2 next.
        """
        self.limit.publish(SpeedLimit(percentage=False, speed_limit=float(speed)))

    def controller_vx_max(self):
        """Return the controller's own forward limit (m/s), as launched; None until known.

        Asked of the controller server once it answers, without blocking the tick.
        Raises ValueError, naming why, when the answer is no positive double.
        """
        if self.vx_max is None:
            if self.vx_asked is None and self.limits.service_is_ready():
                self.vx_asked = self.limits.call_async(
                    GetParameters.Request(names=[self.vx_max_param]))
            if self.vx_asked is not None and self.vx_asked.done():
                asked, self.vx_asked = self.vx_asked, None
                try:
                    answer = asked.result()
                except Exception as error:  # the service call itself failed
                    raise ValueError(f'{self.vx_max_param}: read failed ({error})') from error
                values = answer.values if answer is not None else []
                if not values or values[0].type != ParameterType.PARAMETER_DOUBLE:
                    kind = values[0].type if values else 'no value'
                    raise ValueError(f'{self.vx_max_param}: not a double ({kind})')
                if not math.isfinite(values[0].double_value) or values[0].double_value <= 0:
                    raise ValueError(f'{self.vx_max_param}: {values[0].double_value} m/s')
                self.vx_max = values[0].double_value
        return self.vx_max

    def window_reach(self):
        """Return how far (m) from the boat a pose may lie: inside the rolling global costmap.

        Half its smaller side less ``window_margin_m`` (the boat moves while it plans),
        asked of the costmap once it answers; None until then, or with no rolling window
        (a static map bounds nothing here).
        """
        if self.window_m is None:
            if self.window_asked is None and self.window.service_is_ready():
                self.window_asked = self.window.call_async(GetParameters.Request(
                    names=['rolling_window', 'width', 'height', 'resolution']))
            if self.window_asked is not None and self.window_asked.done():
                asked, self.window_asked = self.window_asked, None
                try:
                    rolling, width, height, _ = asked.result().values
                except (TypeError, ValueError, AttributeError):  # no answer: ask again
                    return None
                side = min(width.integer_value or width.double_value,
                           height.integer_value or height.double_value)
                self.window_m = (side / 2.0 - self.window_margin_m
                                 if rolling.bool_value and side > 0 else math.inf)
        return self.window_m if self.window_m != math.inf else None

    def ready(self):
        """Nav2's navigators are up, and the backup behaviour or ``backup_wait_s`` gone by.

        Without the backup server a dock exit drives out instead of reversing, so it is
        waited for, but only so long: no other task needs it.
        """
        if not (self.to_pose.server_is_ready() and self.through.server_is_ready()):
            return False
        if self.backup.server_is_ready():
            return True
        now = time.monotonic()
        self.backup_since = self.backup_since or now
        if now - self.backup_since < self.backup_wait_s:
            return False
        self.node.get_logger().warning(
            f'no backup server after {self.backup_wait_s} s: a dock exit will drive out',
            once=True)
        return True

    def close(self):
        """Cancel every goal sent; none is sent after this (None, as for a refusal)."""
        self.closed = True
        for goal in self.goals:
            goal.cancel()

    def settled(self):
        """Tell whether Nav2 holds no goal of this run that it could still drive."""
        self.goals = [goal for goal in self.goals if not goal.settled]
        return not self.goals

    def send(self, route, precise=False, quiet=False, why='', reverse=None):
        """Send a route; every send is a ``goal`` event unless ``quiet`` (a retry).

        ``reverse`` (distance m, speed m/s, allowed s) reverses straight towards the
        route's end with Nav2's BackUp instead of planning to it.
        """
        if self.closed or (reverse is not None and not self.backup.server_is_ready()):
            return None
        if self.reach and reverse is None and not precise and self.where is not None:
            # No turn in place, no end faced off the way in (geometry.reachable). A
            # precise end (the berth) is lined up by its task; BackUp reverses straight.
            route = geometry.reachable(route, self.where(), **self.reach)
        if route and not quiet:
            x, y, yaw = route[-1]
            self.last = {'x': round(x, 2), 'y': round(y, 2), 'yaw': round(yaw, 2), 'why': why}
            if self.report is not None:
                self.report('goal', **self.last)
        if reverse is not None:
            distance, speed, seconds = reverse
            goal = Goal(self.backup.send_goal_async(BackUp.Goal(
                target=Point(x=float(distance)), speed=float(speed),
                time_allowance=Duration(sec=int(seconds)))))
            goal.direct = True
        else:
            # Beyond the global costmap's window Nav2 refuses the whole goal ("outside
            # bounds"): a far route goes as legs, each in reach of where it starts.
            reach, here = self.window_reach(), self.where() if self.where else None
            leg, rest = (geometry.legs(route, here, reach) if reach and here and route
                         else (route, []))
            if rest:
                def split(more):
                    return geometry.legs(more, self.where() or more[0], reach)
                goal = Legs(lambda part, last: self.dispatch(part, precise and last),
                            split, rest)
                goal.goal = self.dispatch(leg, False)
            else:
                goal = self.dispatch(route, precise)
        self.settled()  # forget goals Nav2 is done with
        self.goals.append(goal)
        return goal

    def dispatch(self, route, precise):
        """Send one route to NavigateToPose (one pose, or precise: its end) or ThroughPoses."""
        if self.closed:
            return None
        poses = [self.pose(*waypoint) for waypoint in route]
        if len(poses) == 1 or precise:
            request = NavigateToPose.Goal(pose=poses[-1])
            if precise:
                request.behavior_tree = self.precise_tree
            return Goal(self.to_pose.send_goal_async(request))
        return Goal(self.through.send_goal_async(NavigateThroughPoses.Goal(poses=poses)))


class TaskRunner(Node):
    """The ROS side of a run: topics, TF, Nav2 and the human override around MissionHost.

    Every per-tick decision is the host's (tasks/host.py); this node feeds it the pose,
    tracks and field of view, publishes what it reports, and ends it on an override.
    """

    def __init__(self, task, params):
        super().__init__(f'task_{task}')
        self.task = task
        self.config = load_config('runner', params.get('runner'))
        self.frame = params.get('map_frame', 'map')
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        # Kept for late joiners: a run's first events go out before a watcher that
        # started with it has matched the publisher.
        self.events = self.create_publisher(
            String, '/task/events',
            QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.status = self.create_publisher(String, '/task/status', latched)
        self.hypotheses = self.create_publisher(String, '/task/hypotheses', latched)
        navigator = Navigator(self, self.frame, params.get('hold_topic', '/cmd_vel_nav'),
                              float(self.config['backup_wait_s']),
                              reach=self.config.get('reach'), pose=self.pose,
                              window_margin_m=float(self.config['window_margin_m']))
        self.host = MissionHost(
            task, params, navigator, self._publish_event, lambda: self.now(),
            status_sink=lambda status: self.status.publish(
                String(data=json.dumps(status, default=str))),
            hypotheses_sink=lambda message: self.hypotheses.publish(
                String(data=json.dumps(message))),
            on_tick=self._tracking)
        self.create_subscription(TrackArray, params.get('tracks_topic', '/perception/tracks'),
                                 self._tracks, 10)
        self.create_subscription(DiagnosticArray, '/perception/status', self._status, 10)
        self.watch_conditions(self.host.conditions)
        # A human override (the mux input rc, manual or hold) ends the task the moment it arrives.
        self.mux = {key: self.config[key] for key in ('mux_state_topic', 'mux_state_max_age',
                                                      'mux_start_wait_s')}
        self.mux_input, self.mux_at, self.born = None, None, time.monotonic()
        self.create_subscription(String, self.mux['mux_state_topic'], self._mux, latched)
        self.create_timer(1.0 / float(params.get('tick_hz', 10.0)), self.tick)

    def _publish_event(self, payload):
        self.events.publish(String(data=json.dumps(payload, default=str)))
        details = {k: v for k, v in payload.items()
                   if k not in ('schema', 'task', 'event', 'time', 'elapsed')}
        self.get_logger().info(f"{payload['event']} {details}")

    def _tracks(self, message):
        self.host.remember(tracks.from_track_array(message))  # as MissionHost.tick does

    def _status(self, message):
        """Take the camera's field of view from the perception backend's status."""
        for status in message.status:
            values = {kv.key: kv.value for kv in status.values}
            try:
                if 'hfov_deg' in values and 'range_m' in values:
                    self.host.fov = (math.radians(float(values['hfov_deg'])),
                                     float(values['range_m']))
            except ValueError:
                pass

    def watch_conditions(self, conditions):
        """Feed tasks/conditions.py from small live topics; an empty topic disables one.

        GPS_RAW_INT and the drift estimate arrive at a few Hz. The velocity check keeps
        only the latest applied command, odometry twist and effort, judged at the tick.
        """
        topics = conditions.cfg
        self.velocity = {'command': None, 'measured': None, 'effort': None}
        if topics['fix_topic']:
            self.create_subscription(GPSRAW, topics['fix_topic'],
                                     lambda m: setattr(conditions, 'fix', m.fix_type), 1)
        if topics['drift_topic']:
            self.create_subscription(
                Vector3Stamped, topics['drift_topic'],
                lambda m: conditions.drift(conditions_speed(m.vector), self.now()), 1)
        if topics['command_topic'] and topics['odom_topic'] and topics['effort_topic']:
            def keep(key, value):
                self.velocity[key] = value
            self.create_subscription(Twist, topics['command_topic'], lambda m: keep(
                'command', (m.linear.x, m.angular.z)), 1)
            self.create_subscription(Odometry, topics['odom_topic'], lambda m: keep(
                'measured', (m.twist.twist.linear.x, m.twist.twist.angular.z)), 1)
            self.create_subscription(Twist, topics['effort_topic'], lambda m: keep(
                'effort', (m.linear.x, m.linear.y, m.angular.z)), 1)
        return conditions

    def _tracking(self, now):
        if None not in self.velocity.values():
            self.host.conditions.tracking(self.velocity['command'], self.velocity['measured'],
                                          self.velocity['effort'], now)

    def _mux(self, message):
        self.mux_input, _ = mux_state(message.data)
        self.mux_at = time.monotonic()
        self.check_mux()

    def check_mux(self):
        """End or refuse the task unless the mux's fresh state lets auto drive (True: stopped).

        Not started yet with no state, it waits up to mux_start_wait_s for the latched one:
        discovery on a loaded computer can take longer than a state may be old.
        """
        now, limit = time.monotonic(), self.mux['mux_state_max_age']
        why = mux_suspends(self.mux_input, None if self.mux_at is None else now - self.mux_at,
                           limit)
        if not why or self.host.outcome is not None:
            return bool(why)
        self.host.owner = self.mux_input
        if self.host.started is not None:
            self.preempt(why)
        elif self.mux_at is not None or now - self.born > self.mux['mux_start_wait_s']:
            self.refuse(why)
        return True

    def refuse(self, why=None):
        self.host.refuse(why)

    def preempt(self, why=None):
        self.host.preempt(why)

    def decide(self, kind, reason, **details):
        self.host.decide(kind, reason, **details)

    def report(self, event, **details):
        self.host.report(event, **details)

    def finish(self, outcome):
        self.host.finish(outcome)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def pose(self):
        try:
            t = self.tf.lookup_transform(self.frame, 'base_link', Time()).transform
        except TransformException:
            return None
        q = t.rotation
        return (t.translation.x, t.translation.y,
                robot_geometry.yaw(q))

    def tick(self):
        if self.host.outcome is not None:
            return
        if self.check_mux():
            return
        if self.host.started is None and self.now() == 0:  # waiting for /clock
            self.say_waiting('/clock (is the sim running, on this ROS_DOMAIN_ID?)')
            return
        pose = self.pose()
        if self.host.started is None:
            if pose is None:
                self.say_waiting(f'a pose ({self.frame} -> base_link in TF)')
            elif not self.host.navigator.ready():
                self.say_waiting('Nav2 navigate_to_pose (bt_navigator up? sim: '
                                 'astro sim restart nav)')
        self.host.tick(pose)

    def say_waiting(self, what, every=10.0):
        """Warn every EVERY s (wall) while a run not yet started waits for WHAT."""
        now = time.monotonic()
        if now - self.born >= every and now - getattr(self, 'said_waiting', 0.0) >= every:
            self.said_waiting = now
            waited = now - self.born
            self.get_logger().warning(f'not started after {waited:.0f} s: waiting for {what}')

    def settle(self):
        """Spin until Nav2 holds no goal of this run, at most ``exit_settle_s`` (wall).

        A goal still in flight is cancelled once Nav2 accepts it, so the process must
        live until then: else Nav2 drives an orphan as soon as the mux returns to auto.
        """
        deadline = time.monotonic() + float(self.config['exit_settle_s'])
        while rclpy.ok() and not self.host.navigator.settled() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
        settled = self.host.navigator.settled()
        if not settled:  # an operator must know a goal may still be live in Nav2
            open_goals = len(self.host.navigator.goals)
            self.get_logger().warning(f'{open_goals} Nav2 goal(s) still open after '
                                      f"{self.config['exit_settle_s']} s")
            self.report('goals_unsettled', count=open_goals)
        for _ in range(5):  # let the final events and status go out
            rclpy.spin_once(self, timeout_sec=0.05)
        return settled


def run(runner):
    """Tick until the task ends, then stay until Nav2 holds none of its goals."""
    try:
        while rclpy.ok() and runner.host.outcome is None:
            rclpy.spin_once(runner, timeout_sec=0.1)
    except KeyboardInterrupt:
        runner.finish('FAILURE')
    try:
        runner.settle()
    except KeyboardInterrupt:  # a second Ctrl+C: leave now
        pass


def main(args=None):
    parser = argparse.ArgumentParser(description='Run one RoboBoat task tree')
    parser.add_argument('--task', choices=sorted(TREES))
    parser.add_argument('--params', help='task YAML (default: config/tasks/<task>.yaml)')
    parser.add_argument('--profile', help='overlay config/tasks/profiles/<name>.yaml, e.g. field '
                        "(today's course); default: the mission YAML's profile")
    parser.add_argument('--set', action='append', default=[], metavar='KEY=VALUE',
                        help='change one setting of the task for this run (YAML value; '
                        'dotted into a block), e.g. --set mark=red_buoy')
    parser.add_argument('--list', action='store_true', help='print the task trees, one per line')
    argv = rclpy.utilities.remove_ros_args(args=sys.argv if args is None else args)
    options = parser.parse_args(argv[1:])
    if options.list:
        print('\n'.join(sorted(TREES)))
        return
    if not options.task:
        parser.error('--task is required (--list prints the trees)')
    params = load_params(options.task, options.params, options.profile)
    try:
        for assignment in options.set:
            params = setting(params, assignment)
    except (KeyError, ValueError) as error:
        parser.error(str(error).strip('"'))
    print(role_text(role_map(options.task, params)), flush=True)
    # Without rclpy's SIGINT handler, Ctrl+C reaches finish() with a live context, so
    # the final event goes out and a running Nav2 goal is cancelled. On a simulator robot
    # ($MHSEALS_SIM) it follows /clock unless --ros-args -p use_sim_time:=false says otherwise.
    rclpy.init(args=sim_time_args(sys.argv if args is None else args),
               signal_handler_options=SignalHandlerOptions.NO)
    runner = TaskRunner(options.task, params)
    try:
        run(runner)
    finally:
        runner.destroy_node()
        rclpy.try_shutdown()
    sys.exit(EXIT_CODES[runner.host.outcome or 'FAILURE'])


if __name__ == '__main__':
    main()
