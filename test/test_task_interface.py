"""Task startup must wait for TF even when Nav2 and detections are ready."""

import importlib.util
import json
from types import SimpleNamespace

import pytest

# Never a module-level importorskip: Jazzy's launch_testing plugin turns it into a skip
# of the whole test directory.
pytestmark = pytest.mark.skipif(
    importlib.util.find_spec('rclpy') is None or importlib.util.find_spec('py_trees') is None,
    reason='needs rclpy and py_trees')
if not pytestmark.args[0]:
    import rclpy
    from mhseals_nav.tasks.interface import TaskRunner

BASE = ('schema', 'task', 'event', 'time', 'elapsed')  # every event's own keys


def capture(events, details=True):
    """Return a host sink that keeps (event, details), or only the event's name."""
    return lambda payload: events.append(
        (payload['event'], {k: v for k, v in payload.items() if k not in BASE})
        if details else payload['event'])


def mux(source):
    """Return a command_mux ~/state message with ``source`` as its input."""
    return SimpleNamespace(data=json.dumps({'input': source, 'holds': []}))


def live(runner):
    """``runner`` with the mux at auto for the whole test (its state never goes stale)."""
    runner.mux['mux_state_max_age'] = float('inf')
    runner._mux(mux('auto'))
    return runner


CIRCLE = {'mark': 'yellow_buoy', 'search_distance': 15.0, 'circle_radius': 3.0,
          'circle_clockwise': False, 'circle_points': 12}


def test_circle_waits_for_initial_tf_before_planning(monkeypatch):
    """A late TF subscriber must not fail a task with an already-visible buoy."""
    rclpy.init()
    runner = None
    goals = []

    def send(route, precise=False, quiet=False, why=''):
        goals.append(route)
        return SimpleNamespace(done=False, cancel=lambda: None)

    try:
        runner = live(TaskRunner('circle_test', dict(CIRCLE)))
        runner.host.objects = [('yellow_buoy', 9.0, 0.0)]
        monkeypatch.setattr(runner.host.navigator, 'ready', lambda: True)
        monkeypatch.setattr(runner.host.navigator, 'send', send)
        monkeypatch.setattr(runner, 'pose', lambda: None)
        for _ in range(3):
            runner.tick()
        assert runner.host.outcome is None and runner.host.started is None
        assert runner.host.board.home is None and not goals

        home = (1.0, 0.0, 0.5)
        monkeypatch.setattr(runner, 'pose', lambda: home)
        runner.tick()
        assert runner.host.outcome is None and runner.host.started is not None
        assert runner.host.board.home == home
        assert goals[0][0][:2] == pytest.approx((6.0, 0.0))
    finally:
        if runner is not None:
            runner.destroy_node()
        rclpy.try_shutdown()


def test_home_reported_once_and_goal_per_send(monkeypatch):
    """/task/events carries home once and one goal per route, not per retry."""
    rclpy.init()
    runner = None
    try:
        runner = live(TaskRunner('circle_test', dict(CIRCLE)))
        runner.host.objects = [('yellow_buoy', 9.0, 0.0)]
        events = []
        monkeypatch.setattr(runner.host, 'sink', capture(events))
        monkeypatch.setattr(runner.host.navigator, 'ready', lambda: True)
        monkeypatch.setattr(runner.host.navigator, 'send',
                            lambda route, precise=False, quiet=False, why='': SimpleNamespace(
                                done=False, cancel=lambda: None))
        monkeypatch.setattr(runner, 'pose', lambda: (1.0, 2.0, 0.5))
        for _ in range(3):
            runner.tick()
        homes = [d for e, d in events if e == 'home']
        assert homes == [{'x': 1.0, 'y': 2.0}]
    finally:
        if runner is not None:
            runner.destroy_node()
        rclpy.try_shutdown()


def reporting_navigator(events):
    """Return a real Navigator with stubbed Nav2 clients, so ``send`` reports for real."""
    from mhseals_nav.tasks.interface import Navigator
    navigator = Navigator.__new__(Navigator)
    navigator.report = lambda event, **d: events.append((event, d))
    navigator.pose = lambda x, y, yaw: (x, y, yaw)
    client = SimpleNamespace(send_goal_async=lambda goal: SimpleNamespace(
        done=lambda: False, result=lambda: None, add_done_callback=lambda f: None))
    navigator.to_pose = navigator.through = client
    navigator.goals, navigator.closed = [], False
    navigator.reach = navigator.where = None  # routes go out as planned
    navigator.window_m = float('inf')  # no rolling window: no legs
    return navigator


def board(route, pose=(0.0, 0.0, 0.0)):
    return SimpleNamespace(get=lambda key: route, exists=lambda key: True, now=0.0, pose=pose)


def test_navigate_reports_one_goal_across_retries(monkeypatch):
    from mhseals_nav.tasks import interface
    from mhseals_nav.tasks.behaviours import Navigate
    refused = SimpleNamespace(done=True, status='REJECTED', cancel=lambda: None, settled=True)
    monkeypatch.setattr(interface, 'Goal', lambda future: refused)
    monkeypatch.setattr(interface, 'NavigateToPose', SimpleNamespace(Goal=lambda **k: None))
    monkeypatch.setattr(interface, 'NavigateThroughPoses', SimpleNamespace(Goal=lambda **k: None))
    events = []
    node = Navigate('go', 'route', retries=0)
    node.setup(navigator=reporting_navigator(events),
               report=lambda event, **d: events.append((event, d)))
    node.board = board([(0.0, 0.0, 0.0), (4.0, 5.0, 1.5)])
    node.initialise()
    for _ in range(40):
        node.update()
    assert events == [('goal', {'x': 4.0, 'y': 5.0, 'yaw': 1.5, 'why': 'go'})]


def test_navigate_on_an_empty_route_fails_without_event_or_raising():
    from py_trees.common import Status
    from mhseals_nav.tasks.behaviours import Navigate
    events = []
    node = Navigate('go', 'route')
    node.setup(navigator=SimpleNamespace(send=lambda route, precise=False, quiet=False,
                                         why='': None),
               report=lambda event, **d: events.append(event))
    node.board = board([])
    node.initialise()
    assert node.update() == Status.FAILURE and events == []


def test_empty_route_send_reports_nothing(monkeypatch):
    from mhseals_nav.tasks import interface
    monkeypatch.setattr(interface, 'Goal', lambda future: SimpleNamespace(
        done=False, settled=False))
    monkeypatch.setattr(interface, 'NavigateThroughPoses', SimpleNamespace(Goal=lambda **k: None))
    events = []
    reporting_navigator(events).send([])
    assert events == []


def test_pass_gates_through_a_gate_reports_one_goal(monkeypatch):
    from mhseals_nav.tasks import geometry, interface
    events = []
    navigator = reporting_navigator(events)
    monkeypatch.setattr(interface, 'Goal', lambda future: SimpleNamespace(
        done=False, settled=False))
    monkeypatch.setattr(interface, 'NavigateThroughPoses', SimpleNamespace(Goal=lambda **k: None))
    navigator.send(geometry.through((10.0, 0.0, 0.0), after=1.1))
    assert len(events) == 1 and events[0][0] == 'goal'


def test_no_mux_state_refuses_after_the_wait_and_a_stale_one_preempts(monkeypatch):
    rclpy.init()
    runner = None
    events = []
    try:
        runner = TaskRunner('circle_test', dict(CIRCLE))
        runner.host.objects = [('yellow_buoy', 9.0, 0.0)]
        monkeypatch.setattr(runner.host.navigator, 'ready', lambda: True)
        monkeypatch.setattr(runner.host.navigator, 'send', lambda *a, **k: SimpleNamespace(
            done=False, cancel=lambda: None))
        monkeypatch.setattr(runner, 'pose', lambda: (1.0, 0.0, 0.5))
        monkeypatch.setattr(runner.host, 'sink', capture(events))
        runner.tick()  # within mux_start_wait_s of the start: waits for the latched state
        assert runner.host.outcome is None and runner.host.started is None
        runner.born -= runner.mux['mux_state_max_age'] + 0.1  # discovery may be slow
        runner.tick()
        assert runner.host.outcome is None and runner.host.started is None
        runner.born -= runner.mux['mux_start_wait_s']
        runner.tick()
        assert runner.host.outcome == 'REFUSED' and runner.host.started is None
        assert 'no command_mux state: not starting' in [
            d.get('reason') for e, d in events if e == 'decision']
    finally:
        if runner is not None:
            runner.destroy_node()
        rclpy.try_shutdown()

    rclpy.init()
    runner = None
    try:
        runner = TaskRunner('circle_test', dict(CIRCLE))
        runner.host.objects = [('yellow_buoy', 9.0, 0.0)]
        monkeypatch.setattr(runner.host.navigator, 'ready', lambda: True)
        monkeypatch.setattr(runner.host.navigator, 'send', lambda *a, **k: SimpleNamespace(
            done=False, cancel=lambda: None))
        monkeypatch.setattr(runner, 'pose', lambda: (1.0, 0.0, 0.5))
        runner._mux(mux('auto'))
        runner.tick()
        assert runner.host.started is not None and runner.host.outcome is None
        runner.mux_at -= runner.mux['mux_state_max_age'] + 0.1  # the mux went silent
        runner.tick()
        assert runner.host.outcome == 'PREEMPTED'
    finally:
        if runner is not None:
            runner.destroy_node()
        rclpy.try_shutdown()


def test_human_override_ends_the_task_at_once_and_never_resumes(monkeypatch):
    """An rc/manual/hold mux input cancels the goal in the callback and ends the run."""
    from mhseals_nav.tasks.interface import EXIT_CODES

    rclpy.init()
    runner = None
    goals, cancels, events = [], [], []

    def send(route, precise=False, quiet=False, why=''):
        goals.append(route)
        return SimpleNamespace(done=False, cancel=lambda: cancels.append(1))

    try:
        runner = live(TaskRunner('circle_test', dict(CIRCLE)))
        runner.host.objects = [('yellow_buoy', 9.0, 0.0)]
        monkeypatch.setattr(runner.host.navigator, 'ready', lambda: True)
        monkeypatch.setattr(runner.host.navigator, 'send', send)
        monkeypatch.setattr(runner, 'pose', lambda: (1.0, 0.0, 0.5))
        monkeypatch.setattr(runner.host, 'sink', capture(events, details=False))
        runner._mux(mux('auto'))
        runner.tick()
        assert len(goals) == 1 and not cancels
        runner._mux(mux('rc'))  # no tick needed
        assert cancels and runner.host.outcome == 'PREEMPTED' and 'task_suspended' in events
        assert EXIT_CODES['PREEMPTED'] == 3
        runner._mux(mux('auto'))
        for _ in range(3):
            runner.tick()
        assert len(goals) == 1 and runner.host.outcome == 'PREEMPTED'
    finally:
        if runner is not None:
            runner.destroy_node()
        rclpy.try_shutdown()


def test_the_mux_state_suspends_a_task_unless_fresh_and_not_outranking_auto():
    """rc, manual and hold suspend; so do no state, a stale one and an unreadable one."""
    from mhseals_nav.tasks.mux import mux_state, mux_suspends
    for source in ('rc', 'manual', 'hold'):
        assert mux_suspends(source, 0.1, 2.5) == f'{source} has control'
    for source in ('auto', 'idle'):
        assert mux_suspends(source, 0.1, 2.5) == ''
    assert mux_suspends('auto', None, 2.5) == 'no command_mux state'
    assert mux_suspends('auto', 3.0, 2.5) == 'command_mux state older than 2.5 s'
    for bad in ('', 'not json', 'null', '[]', '{}', '{"input": 3}'):
        assert mux_suspends(mux_state(bad)[0], 0.1, 2.5) == 'unreadable command_mux state'


@pytest.mark.parametrize('owner', ['rc', 'manual', 'hold'])
def test_a_task_started_while_a_human_has_control_refuses_and_never_starts(
        monkeypatch, owner):
    from mhseals_nav.tasks.interface import EXIT_CODES
    rclpy.init()
    runner = None
    goals, events = [], []
    try:
        runner = live(TaskRunner('circle_test', dict(CIRCLE)))
        runner.host.objects = [('yellow_buoy', 9.0, 0.0)]
        monkeypatch.setattr(runner.host.navigator, 'ready', lambda: True)
        monkeypatch.setattr(runner.host.navigator, 'send', lambda *a, **k: goals.append(a))
        monkeypatch.setattr(runner, 'pose', lambda: (1.0, 0.0, 0.5))
        monkeypatch.setattr(runner.host, 'sink', capture(events))
        runner._mux(mux(owner))
        assert runner.host.outcome == 'REFUSED' and EXIT_CODES['REFUSED'] == 4
        assert ('task_refused', {'owner': owner, 'reason': f'{owner} has control'}) in events
        assert f'{owner} has control: not starting' in [
            d.get('reason') for e, d in events if e == 'decision']
        runner._mux(mux('auto'))  # released
        for _ in range(3):
            runner.tick()
        assert runner.host.started is None and not goals
        assert 'task_started' not in [e for e, _ in events]
    finally:
        if runner is not None:
            runner.destroy_node()
        rclpy.try_shutdown()


def test_a_goal_cancelled_by_someone_else_ends_the_run_after_the_tick(monkeypatch):
    rclpy.init()
    runner = None
    goals, events = [], []

    def send(route, precise=False, quiet=False, why=''):
        if runner.host.navigator.closed:
            return None
        goals.append(SimpleNamespace(done=False, status=None, cancel_requested=False,
                                     cancel=lambda: None))
        return goals[-1]

    try:
        runner = live(TaskRunner('circle_test', dict(CIRCLE)))
        runner.host.objects = [('yellow_buoy', 9.0, 0.0)]
        monkeypatch.setattr(runner.host.navigator, 'ready', lambda: True)
        monkeypatch.setattr(runner.host.navigator, 'send', send)
        monkeypatch.setattr(runner, 'pose', lambda: (1.0, 0.0, 0.5))
        monkeypatch.setattr(runner.host, 'sink', capture(events))
        runner.tick()
        goals[0].done, goals[0].status = True, 'CANCELED'  # the TUI revoked it
        runner.tick()
        assert runner.host.outcome == 'PREEMPTED' and len(goals) == 1
        assert ('task_finished', {'outcome': 'PREEMPTED'}) in events
        for _ in range(3):
            runner.tick()
        assert len(goals) == 1
    finally:
        if runner is not None:
            runner.destroy_node()
        rclpy.try_shutdown()


def test_a_hold_in_the_tick_a_mandatory_task_fails_skips_the_exit(monkeypatch):
    """A goal cancelled outside the task fails the channel and closes the run at once.

    The failed mandatory task would hand over to the exit; a human has the boat now,
    so the run ends there: no exit, no goal after the tick.
    """
    from mhseals_nav.tasks.params import load_params
    from mhseals_nav.tasks.tracks import Track
    rclpy.init()
    runner = None
    goals, events = [], []

    def send(route, precise=False, quiet=False, why=''):
        if runner.host.navigator.closed:
            return None
        goals.append(SimpleNamespace(done=False, status=None, cancel_requested=False,
                                     cancel=lambda: None))
        return goals[-1]

    try:
        params = {'tasks': ['nav_channel', 'return_home'], 'timeout': 100.0}
        for name in params['tasks']:
            params[name] = load_params(name)
        runner = live(TaskRunner('mission', params))
        monkeypatch.setattr(runner.host.navigator, 'ready', lambda: True)
        monkeypatch.setattr(runner.host.navigator, 'send', send)
        monkeypatch.setattr(runner, 'pose', lambda: (0.0, 0.0, 0.0))
        monkeypatch.setattr(runner, 'now', lambda: 10.0)
        monkeypatch.setattr(runner.host, 'sink', capture(events))
        runner.host.remember([Track('red_pole_buoy', 7.0, 1.5, 0.9, None, True, False, '1'),
                              Track('green_pole_buoy', 7.0, -1.5, 0.9, None, True, False, '2')])
        runner.tick()
        started = [d['stage'] for e, d in events if e == 'stage_started']
        assert goals and started == ['nav_channel']
        goals[-1].done, goals[-1].status = True, 'CANCELED'  # the TUI revoked it
        sent = len(goals)
        for _ in range(4):
            runner.tick()
        assert runner.host.outcome == 'PREEMPTED' and len(goals) == sent
        assert [d['stage'] for e, d in events if e == 'stage_started'] == ['nav_channel']
        assert 'course failed: on to return_home' not in [
            d.get('reason') for e, d in events if e == 'decision']
    finally:
        if runner is not None:
            runner.destroy_node()
        rclpy.try_shutdown()


def test_an_override_before_nav2_accepts_cancels_the_goal_on_the_way_out(monkeypatch):
    """Cancel a goal still in flight at an override on the real exit path.

    Once Nav2 accepts it, however busy high-rate topics keep the executor, it is
    cancelled and never left to drive.
    """
    import threading
    import time
    from geometry_msgs.msg import Twist
    from nav2_msgs.action import NavigateThroughPoses, NavigateToPose
    from nav_msgs.msg import Odometry
    from rclpy.action import ActionServer, CancelResponse
    from rclpy.executors import MultiThreadedExecutor
    from mhseals_nav.tasks import interface
    rclpy.init()
    runner = server = executor = None
    cancelled = []

    def server_for(kind):
        def execute(handle):
            deadline = time.monotonic() + 10.0
            while not handle.is_cancel_requested and time.monotonic() < deadline:
                time.sleep(0.01)
            if handle.is_cancel_requested:
                cancelled.append(kind.__name__)
                handle.canceled()
            else:
                handle.abort()  # left driving: what the fix prevents
            return kind.Result()
        return execute

    try:
        runner = live(TaskRunner('circle_test', dict(CIRCLE)))
        runner.host.objects = [('yellow_buoy', 9.0, 0.0)]
        monkeypatch.setattr(runner, 'pose', lambda: (1.0, 0.0, 0.5))
        runner.host.navigator.backup_wait_s = 0.0  # this fake Nav2 has no backup server
        server = rclpy.create_node('fake_nav2')
        for kind, name in ((NavigateToPose, 'navigate_to_pose'),
                           (NavigateThroughPoses, 'navigate_through_poses')):
            ActionServer(server, kind, name, server_for(kind),
                         cancel_callback=lambda request: CancelResponse.ACCEPT)
        odom = server.create_publisher(Odometry, '/odom/local', 10)
        applied = server.create_publisher(Twist, '/cmd_vel/applied', 10)
        server.create_timer(0.001, lambda: (odom.publish(Odometry()), applied.publish(Twist())))
        deadline = time.monotonic() + 10.0  # Nav2 not spinning: the goal stays unaccepted
        while not runner.host.navigator.goals and time.monotonic() < deadline:
            rclpy.spin_once(runner, timeout_sec=0.05)
        goal = runner.host.navigator.goals[0]
        assert goal.handle is None
        runner._mux(mux('rc'))
        assert runner.host.outcome == 'PREEMPTED'
        executor = MultiThreadedExecutor()
        executor.add_node(server)
        threading.Thread(target=executor.spin, daemon=True).start()  # Nav2 wakes up, busy
        interface.run(runner)  # what main() does before the process exits
        assert goal.handle is not None and goal.handle.accepted and goal.settled
        deadline = time.monotonic() + 3.0
        while not cancelled and time.monotonic() < deadline:
            time.sleep(0.01)
        assert cancelled == ['NavigateToPose']
    finally:
        if executor is not None:
            executor.shutdown()
        for node in (server, runner):
            if node is not None:
                node.destroy_node()
        rclpy.try_shutdown()


def test_an_override_cancels_a_back_out_in_flight_and_none_goes_out_after(monkeypatch):
    """Track a BackUp goal like a navigation goal: cancel it on the way out."""
    import threading
    import time
    from nav2_msgs.action import BackUp
    from rclpy.action import ActionServer, CancelResponse
    from rclpy.executors import MultiThreadedExecutor
    from mhseals_nav.tasks import interface
    rclpy.init()
    runner = server = executor = None
    cancelled = []

    def execute(handle):
        deadline = time.monotonic() + 10.0
        while not handle.is_cancel_requested and time.monotonic() < deadline:
            time.sleep(0.01)
        if handle.is_cancel_requested:
            cancelled.append('BackUp')
            handle.canceled()
        else:
            handle.abort()
        return BackUp.Result()

    try:
        runner = live(TaskRunner('circle_test', dict(CIRCLE)))
        monkeypatch.setattr(runner, 'pose', lambda: None)  # no pose: the tree sends nothing
        runner.host.started = runner.get_clock().now().nanoseconds / 1e9  # the task is under way
        server = rclpy.create_node('fake_behavior_server')
        ActionServer(server, BackUp, 'backup', execute,
                     cancel_callback=lambda request: CancelResponse.ACCEPT)
        assert runner.host.navigator.backup.wait_for_server(timeout_sec=10.0)
        reverse = (1.8, 0.1, 40.0)
        goal = runner.host.navigator.send([(0.0, 0.0, 0.0)], why='back out', reverse=reverse)
        assert goal is not None and goal.handle is None  # Nav2 not spinning: in flight
        runner._mux(mux('rc'))
        assert runner.host.outcome == 'PREEMPTED'
        assert runner.host.navigator.send([(0.0, 0.0, 0.0)], reverse=reverse) is None
        executor = MultiThreadedExecutor()
        executor.add_node(server)
        threading.Thread(target=executor.spin, daemon=True).start()
        interface.run(runner)
        assert goal.handle is not None and goal.handle.accepted and goal.settled
        deadline = time.monotonic() + 3.0
        while not cancelled and time.monotonic() < deadline:
            time.sleep(0.01)
        assert cancelled == ['BackUp']
    finally:
        if executor is not None:
            executor.shutdown()
        for node in (server, runner):
            if node is not None:
                node.destroy_node()
        rclpy.try_shutdown()


def test_the_controllers_own_limit_is_asked_once_it_answers_and_kept():
    from mhseals_nav.tasks.interface import Navigator
    from rcl_interfaces.msg import ParameterType, ParameterValue
    navigator = Navigator.__new__(Navigator)
    navigator.vx_max_param, navigator.vx_max, navigator.vx_asked = 'FollowPath.vx_max', None, None
    up, asked, answers = [False], [], []

    def call(request):
        asked.append(list(request.names))
        future = SimpleNamespace(done=lambda: bool(answers), result=lambda: answers[-1])
        return future
    navigator.limits = SimpleNamespace(service_is_ready=lambda: up[0], call_async=call)
    assert navigator.controller_vx_max() is None and not asked  # no server yet
    up[0] = True
    assert navigator.controller_vx_max() is None and asked == [['FollowPath.vx_max']]
    answers.append(SimpleNamespace(values=[ParameterValue(type=ParameterType.PARAMETER_NOT_SET)]))
    # Asked only once Nav2 is ready, so the controller's plugin has declared it: unset or
    # not a double is a refusal with its reason, not a silent wait.
    with pytest.raises(ValueError, match=r'FollowPath.vx_max: not a double \(0\)'):
        navigator.controller_vx_max()

    def failed():
        raise RuntimeError('service gone')
    navigator.vx_asked = SimpleNamespace(done=lambda: True, result=failed)
    with pytest.raises(ValueError, match=r'read failed \(service gone\)'):
        navigator.controller_vx_max()
    answers.append(SimpleNamespace(values=[ParameterValue(
        type=ParameterType.PARAMETER_DOUBLE, double_value=0.4)]))
    assert navigator.controller_vx_max() == 0.4 and len(asked) == 2
    assert navigator.controller_vx_max() == 0.4 and len(asked) == 2


def test_ready_waits_for_the_backup_server_but_not_for_good(monkeypatch):
    from mhseals_nav.tasks import interface
    from mhseals_nav.tasks.interface import Navigator
    navigator = Navigator.__new__(Navigator)
    up = SimpleNamespace(server_is_ready=lambda: True)
    backup = [False]
    navigator.to_pose = navigator.through = up
    navigator.backup = SimpleNamespace(server_is_ready=lambda: backup[0])
    navigator.backup_wait_s, navigator.backup_since = 15.0, None
    warnings = []
    navigator.node = SimpleNamespace(get_logger=lambda: SimpleNamespace(
        warning=lambda message, once=False: warnings.append(message)))
    clock = [100.0]
    monkeypatch.setattr(interface.time, 'monotonic', lambda: clock[0])
    assert not navigator.ready()
    backup[0] = True
    assert navigator.ready() and not warnings
    backup[0], clock[0] = False, 116.0  # never came up: start anyway, and say so
    assert navigator.ready() and len(warnings) == 1


def test_cancel_before_acceptance_still_cancels():
    """A goal cancelled while its request is in flight is cancelled once accepted."""
    from mhseals_nav.tasks.interface import Goal
    callbacks, cancelled = [], []
    request = SimpleNamespace(add_done_callback=callbacks.append)
    goal = Goal(request)
    goal.cancel()
    handle = SimpleNamespace(accepted=True, get_result_async=lambda: SimpleNamespace(
        done=lambda: False), cancel_goal_async=lambda: cancelled.append(1))
    callbacks[0](SimpleNamespace(result=lambda: handle))
    assert cancelled == [1]


def test_events_carry_their_schema_and_the_fixture_keys(monkeypatch):
    from pathlib import Path
    from mhseals_nav.tasks.host import EVENTS_SCHEMA
    fixture = json.loads((Path(__file__).parent / 'fixtures/task_events.json').read_text())
    assert {e['schema'] for e in fixture} == {EVENTS_SCHEMA}
    decision = next(e for e in fixture if e['event'] == 'decision')
    rclpy.init()
    runner = None
    try:
        runner = live(TaskRunner('circle_test', dict(CIRCLE)))
        published = []
        monkeypatch.setattr(runner.events, 'publish', lambda m: published.append(
            json.loads(m.data)))
        runner.host.stage = 'docking'
        runner.decide('start', 'starting docking')
        assert set(decision) <= set(published[-1])
        assert published[-1]['schema'] == EVENTS_SCHEMA
    finally:
        if runner is not None:
            runner.destroy_node()
        rclpy.try_shutdown()


def test_status_follows_the_mission_and_stale_tracks_expire(monkeypatch):
    """The status carries the fixture's keys; tracks the tracker stopped sending go."""
    from pathlib import Path
    from mhseals_nav.tasks.tracks import Track
    fixture = json.loads((Path(__file__).parent / 'fixtures/mission_status.json').read_text())
    rclpy.init()
    runner = None
    try:
        params = {'tasks': ['nav_channel', 'return_home'], 'timeout': 100.0}
        from mhseals_nav.tasks.params import load_params
        for name in params['tasks']:
            params[name] = load_params(name)
        runner = live(TaskRunner('mission', params))
        published = []
        monkeypatch.setattr(runner.status, 'publish', lambda m: published.append(
            json.loads(m.data)))
        monkeypatch.setattr(runner.host.navigator, 'ready', lambda: True)
        monkeypatch.setattr(runner.host.navigator, 'send',
                            lambda route, precise=False, quiet=False, why='': SimpleNamespace(
                                done=False, cancel=lambda: None))
        monkeypatch.setattr(runner, 'pose', lambda: (0.0, 0.0, 0.0))
        clock = [10.0]
        monkeypatch.setattr(runner, 'now', lambda: clock[0])
        runner.host.remember([Track('red_pole_buoy', 7.0, 1.5, 0.9, None, True, False, '3')])
        position = SimpleNamespace(x=20.0, y=5.0)
        runner._tracks(SimpleNamespace(tracks=[SimpleNamespace(  # a course-map prior
            class_id='green_pole_buoy', confidence=0.0, motion=1, source=1, id=9,
            pose=SimpleNamespace(covariance=[0.0] * 36, pose=SimpleNamespace(
                position=position)))]))
        runner.tick()
        assert runner.host.objects == [('red_pole_buoy', 7.0, 1.5)]
        status = published[-1]
        assert set(fixture) <= set(status) and status['stage'] == 'nav_channel'
        assert status['stages']['nav_channel']['state'] == 'running'
        assert status['remaining'] == ['return_home']
        assert 'starting nav_channel' in [d['reason'] for d in status['recent']]
        clock[0] += runner.host.memory_horizon + 1  # the tracker went quiet
        runner.tick()
        assert runner.host.objects == [] and runner.host.board.objects == []
        assert [(t.label, t.prior) for t in runner.host.board.tracks] == [
            ('green_pole_buoy', True)]
    finally:
        if runner is not None:
            runner.destroy_node()
        rclpy.try_shutdown()


def test_no_zero_twist_after_the_run_is_closed():
    """Navigator.hold sends nothing once an override (or the end) closed the run."""
    from mhseals_nav.tasks.interface import Navigator
    sent = []
    navigator = Navigator.__new__(Navigator)
    navigator.closed, navigator.goals = False, []
    navigator.zero = SimpleNamespace(publish=sent.append)
    navigator.hold()
    navigator.close()
    navigator.hold()
    assert len(sent) == 1


def keep_still_navigator():
    from mhseals_nav.tasks.interface import Navigator
    sent = []
    navigator = Navigator.__new__(Navigator)
    navigator.closed, navigator.goals, navigator.driven_at = False, [], None
    navigator.zero = SimpleNamespace(publish=sent.append)
    return navigator, sent


def twist(x=0.0, w=0.0):
    from geometry_msgs.msg import Twist
    message = Twist()
    message.linear.x, message.angular.z = x, w
    return message


def test_keep_still_fills_only_the_silence_nav2_leaves():
    """Zeros go out when Nav2 is not commanding (a goal on or not), never over its commands."""
    import time
    navigator, sent = keep_still_navigator()
    navigator.keep_still()  # no goal, never driven: between goals
    assert len(sent) == 1
    navigator.goals.append(SimpleNamespace(direct=False, settled=False))
    navigator._driven(twist(0.3))  # Nav2 is driving this goal
    navigator.keep_still()
    assert len(sent) == 1
    navigator._driven(twist())  # zeros, ours or Nav2's, are not driving
    navigator.keep_still()
    assert len(sent) == 1
    navigator.driven_at = time.monotonic() - 1.0  # its Wait / recovery went quiet
    navigator.keep_still()
    assert len(sent) == 2


def test_keep_still_leaves_a_back_up_alone_and_stops_after_close():
    navigator, sent = keep_still_navigator()
    back = SimpleNamespace(direct=True, settled=False, cancel=lambda: None)  # drives /cmd_vel
    navigator.goals.append(back)
    navigator.keep_still()
    assert not sent
    back.settled = True
    navigator.keep_still()
    assert len(sent) == 1
    navigator.close()
    navigator.keep_still()
    assert len(sent) == 1


def test_the_runner_holds_station_in_silence_and_stops_at_an_override(monkeypatch):
    """Each quiet tick sends zeros, a driving Nav2 sends none, a human owner stops them."""
    import time
    rclpy.init()
    runner = None
    zeros = []

    try:
        runner = live(TaskRunner('circle_test', dict(CIRCLE)))
        runner.host.objects = [('yellow_buoy', 9.0, 0.0)]
        navigator = runner.host.navigator

        def send(route, precise=False, quiet=False, why=''):
            goal = SimpleNamespace(done=False, settled=False, direct=False,
                                   cancel=lambda: None)
            navigator.goals.append(goal)
            return goal

        monkeypatch.setattr(navigator, 'ready', lambda: True)
        monkeypatch.setattr(navigator, 'send', send)
        monkeypatch.setattr(navigator.zero, 'publish', zeros.append)
        monkeypatch.setattr(runner, 'pose', lambda: (1.0, 0.0, 0.5))
        runner._mux(mux('auto'))
        navigator._driven(twist(0.3))
        for _ in range(3):
            runner.tick()
        assert navigator.goals and not zeros  # Nav2 drives: it is the one publisher
        navigator.driven_at = time.monotonic() - 1.0  # it went quiet: Wait or an abort
        runner.tick()
        assert len(zeros) == 1
        runner._mux(mux('hold'))
        assert runner.host.outcome == 'PREEMPTED'
        for _ in range(3):
            runner.tick()
        navigator.keep_still()
        assert len(zeros) == 1
    finally:
        if runner is not None:
            runner.destroy_node()
        rclpy.try_shutdown()


def test_settle_reports_goals_still_open(monkeypatch):
    """When exit_settle_s runs out with a goal open, it is warned and reported."""
    from mhseals_nav.tasks import interface
    events, warnings = [], []
    runner = SimpleNamespace(
        config={'exit_settle_s': 0.0},
        host=SimpleNamespace(navigator=SimpleNamespace(settled=lambda: False,
                                                       goals=[object()])),
        get_logger=lambda: SimpleNamespace(warning=warnings.append),
        report=lambda event, **d: events.append((event, d)))
    monkeypatch.setattr(interface.rclpy, 'ok', lambda: True)
    monkeypatch.setattr(interface.rclpy, 'spin_once', lambda *a, **k: None)
    assert interface.TaskRunner.settle(runner) is False
    assert events == [('goals_unsettled', {'count': 1})] and warnings


@pytest.mark.parametrize('end, outcome', [
    (None, 'SUCCESS'), ('timeout', 'TIMEOUT'), ('failure', 'FAILURE'),
    ('preempt', 'PREEMPTED'), ('refuse', 'REFUSED')])
def test_the_node_and_the_bare_host_emit_the_same_events_for_the_same_world(
        monkeypatch, end, outcome):
    """The node adds only ROS around MissionHost: one scripted course, one event list.

    The kinematic course of test_mission_course drives the day-layout mission twice,
    once through the node (tracks by its callback, pose by TF, Nav2 stubbed by the
    course, a human by the mux state) and once through the bare host the
    fast sim uses, to each end: success, the run's timeout, a failed mandatory task
    (no channel: the exit still runs), a hold mid-run, and a hold before the start.
    """
    import py_trees
    from mhseals_nav.tasks.host import MissionHost
    from mhseals_nav.tasks.params import config_path, load_params
    from test_mission_course import COURSE, Course

    params = load_params('mission', config_path('mission_crane.yaml'))
    course = COURSE
    if end == 'timeout':
        params['timeout'] = 120.0
    elif end == 'failure':  # no channel gates: the mandatory first task fails
        course = [o for o in COURSE if 'pole' not in o[0]]
        params['nav_channel']['time_limit'] = 60.0
    dt, t0, ticks = 0.5, 1.0, 2400  # the node waits out time 0 (no /clock yet)
    hold_at = {'preempt': 200, 'refuse': 0}.get(end)

    def through_json(payload):
        return json.loads(json.dumps(payload, default=str))

    host_events = []
    world = Course(params, dt=dt, host=False, course=course)
    host = MissionHost('mission', params, world, lambda p: host_events.append(
        through_json(p)), lambda: world.now)
    for tick in range(ticks):
        pose, seen = world.step(t0 + tick * dt)
        if tick == hold_at:  # what the node does on a mux hold (interface.check_mux)
            host.owner = 'hold'
            if host.started is not None:
                host.preempt('hold has control')
            else:
                host.refuse('hold has control')
        if host.tick(pose, seen, world.fov) is not None:
            break
    assert host.outcome == outcome

    py_trees.blackboard.Blackboard.clear()
    rclpy.init()
    runner = None
    try:
        world = Course(params, dt=dt, host=False, course=course)
        runner = live(TaskRunner('mission', params))
        node_events = []
        monkeypatch.setattr(runner.events, 'publish', lambda m: node_events.append(
            json.loads(m.data)))
        for name in ('send', 'ready', 'keep_still', 'close', 'speed_limit',
                     'controller_vx_max'):
            monkeypatch.setattr(runner.host.navigator, name, getattr(world, name))
        monkeypatch.setattr(runner, 'now', lambda: world.now)
        monkeypatch.setattr(runner, 'pose', lambda: world.pose)
        runner.host.fov = world.fov  # as /perception/status would set it
        for tick in range(ticks):
            _, seen = world.step(t0 + tick * dt)
            runner._tracks(SimpleNamespace(tracks=[as_message(t) for t in seen]))
            if tick == hold_at:
                runner._mux(mux('hold'))
            runner.tick()
            if runner.host.outcome is not None:
                break
        assert runner.host.outcome == outcome
        assert node_events == host_events
        names = [e['event'] for e in host_events]
        if end is None:
            assert names.count('stage_completed') == 5
        if end == 'failure':  # the exit runs after the failed channel
            assert names.count('stage_completed') == 1 and 'returned_home' in names
    finally:
        if runner is not None:
            runner.destroy_node()
        rclpy.try_shutdown()


def as_message(track):
    """Return a /perception/tracks Track message for a tasks.tracks.Track (STATIC, live)."""
    position = SimpleNamespace(x=track.x, y=track.y)
    return SimpleNamespace(class_id=track.label, confidence=track.confidence, motion=1,
                           source=0, id=int(track.id), pose=SimpleNamespace(
                               covariance=[0.0] * 36, pose=SimpleNamespace(position=position)))


def test_a_route_beyond_the_costmap_window_is_driven_as_legs_in_reach():
    """A 120 m course with a 40 m reach: legs in reach of where each starts, in order.

    Each leg goes out only once the last one succeeded; a leg that fails ends the
    route with its status, and a cancel sends no further leg.
    """
    import math
    from mhseals_nav.tasks import geometry
    from mhseals_nav.tasks.interface import Legs
    route = [(10.0 * k, 3.0 * (k % 2), 0.0) for k in range(1, 13)]
    for ending in ('SUCCEEDED', 'ABORTED', 'cancel'):
        boat, sent = [(0.0, 0.0, 0.0)], []

        def dispatch(leg, last):
            sent.append((list(leg), last))
            return SimpleNamespace(done=False, status=None, settled=False, cancel=lambda: None)

        def split(more):
            return geometry.legs(more, boat[0], 40.0)

        leg, rest = split(route)
        goal = Legs(dispatch, split, rest)
        goal.goal = dispatch(leg, False)
        while not goal.done:
            leg_goal = goal.goal
            assert all(math.dist(boat[0][:2], p[:2]) <= 40.0 for p in sent[-1][0])
            boat[0] = sent[-1][0][-1]  # the boat drives the leg to its end
            if ending == 'cancel' and len(sent) == 2:
                goal.cancel()
            leg_goal.done = True
            leg_goal.status = 'ABORTED' if ending == 'ABORTED' and len(sent) == 2 else 'SUCCEEDED'
        driven = [p for leg, _ in sent for p in leg]
        if ending == 'SUCCEEDED':
            assert driven == route and goal.status == 'SUCCEEDED' and sent[-1][1]
            assert len(sent) == 3 and not any(last for _, last in sent[:-1])
        else:
            assert len(sent) == 2 and driven == route[:len(driven)]
            assert goal.status == ('ABORTED' if ending == 'ABORTED' else 'SUCCEEDED')
