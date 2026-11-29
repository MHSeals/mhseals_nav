"""The whole mission on crane_ml's roboboat_2025 layout, in a kinematic world.

The boat drives each Nav2 route at a steady speed, Nav2-style (via-poses within a
metre are passed), and the camera sees only what is inside its cone and range, as
the sim's would. It checks the task logic end to end: every stage in succession,
search when things are out of view, and no stop-and-go between gates.
"""

from fnmatch import fnmatch
import importlib.util
import json
import math
import os
from pathlib import Path
import subprocess
import sys

from mhseals_nav.layers import load_strict
from mhseals_nav.startup_projection import effective_limits
from mhseals_nav.tasks import geometry
from mhseals_nav.tasks.params import config_path, load_params
from mhseals_nav.tasks.tracks import Track
import pytest

pytestmark = pytest.mark.skipif(importlib.util.find_spec('py_trees') is None,
                                reason='needs py_trees')
if importlib.util.find_spec('py_trees') is not None:
    from mhseals_nav.tasks.host import MissionHost
    import py_trees


# crane_ml Tools/RoboBoat/courses/roboboat_2025.json in the start frame; the dock's
# banners stand on its spine behind each bay (course truth bays at y -18.25).
COURSE = [
    ('black_buoy', -2.5, 1.6), ('black_buoy', -2.5, -1.6),
    ('red_pole_buoy', 7.0, 1.5), ('green_pole_buoy', 7.0, -1.5),
    ('red_pole_buoy', 13.0, 1.5), ('green_pole_buoy', 13.0, -1.5),
    ('red_buoy', 19.0, 1.2), ('green_buoy', 19.0, -1.2), ('yellow_buoy', 21.5, 0.5),
    ('red_buoy', 24.0, -0.8), ('green_buoy', 24.0, -3.2), ('yellow_buoy', 26.5, -2.6),
    ('black_target_boat', 27.0, 2.5),
    ('red_buoy', 28.5, -4.3), ('green_buoy', 28.5, -6.7), ('yellow_buoy', 30.5, -6.0),
    ('red_buoy', 32.0, -8.8), ('green_buoy', 32.0, -11.2),
    ('blue_square', 10.0, -20.0), ('red_circle', 12.0, -20.0), ('blue_square', 14.0, -20.0),
    ('black_target_boat', 10.0, -18.25),
    ('red_buoy', 3.0, 12.25), ('green_buoy', 3.0, 9.75),
    ('black_buoy', 10.0, 12.6), ('black_buoy', 14.0, 9.4), ('blue_buoy', 19.0, 11.0),
]


BASE = ('schema', 'task', 'event', 'time', 'elapsed')  # every event's own keys


class Goal:
    def __init__(self, route, precise):
        self.route, self.precise = [tuple(p) for p in route], precise
        self.done, self.status = False, None

    def cancel(self):
        if not self.done:
            self.done, self.status = True, 'CANCELED'


TRACKER = load_strict((Path(__file__).resolve().parents[1] / 'config/tracker.yaml').read_text(
    encoding='utf-8'), 'tracker.yaml')['/**']['ros__parameters']


def hold_over(label):
    """Return how long (s) the object tracker keeps a track of ``label`` after its last sighting.

    Its timeout for the class group's prior motion: a buoy is STATIC (900 s); a class
    of no group (banners, light beacons) stays UNKNOWN when seen from beyond ~9 m, so it
    goes 10 s after it leaves the view (test_a_marker_seen_from_afar_stays_unknown_and_goes_soon in
    test_track_filter); a boat 3 s.
    """
    groups = TRACKER['class_groups']
    group = next((g for g, spec in groups.items() if g != 'unknown' and any(
        fnmatch(label, p) for p in spec['match'])), 'unknown')
    return TRACKER['timeout'][groups[group]['prior']]


def field():
    """Return Course keywords for the boat as the launch resolves it: speed and turn rate."""
    limits = effective_limits()
    (vx, vy, wz), back = limits['velocity']['max'], -limits['velocity']['min'][0]
    checkers = limits['goal_checkers']
    return {'speed': vx, 'omni': (vy, back, wz, {
        False: checkers['general_goal_checker']['yaw'],
        True: checkers['precise_goal_checker']['yaw']})}


class Course:
    """A boat that drives Nav2 routes at ``speed`` under any cap; a camera with a cone of view.

    The tracks it hands the host are the object tracker's: everything seen, until the
    tracker's hold-over for its class runs out (``hold_over``).
    """

    def __init__(self, params, dt=0.5, speed=1.0, hfov=math.radians(110), range_m=20.0,
                 course=COURSE, host=True, omni=None):
        self.dt, self.speed, self.fov, self.course = dt, speed, (hfov, range_m), course
        self.omni = omni
        py_trees.blackboard.Blackboard.clear()  # one run per process, as for real
        self.pose, self.seen, self.goal, self.now = (0.0, 0.0, 0.0), {}, None, 0.0
        self.events, self.goals, self.stops, self.path = [], [], 0, 0.0
        self.trace = []  # (time, metres moved) per step
        self.cap, self.caps = 0.0, []
        if host:  # else the caller drives its own host (the ROS node, in its test)
            self.host = MissionHost('mission', params, self, self.sink, lambda: self.now)

    def sink(self, payload):
        details = {k: v for k, v in payload.items() if k not in BASE}
        self.events.append((payload['event'], details))

    def ready(self):
        return True

    def speed_limit(self, speed):
        """Nav2's /speed_limit: a cap on the controller's own (``speed``); 0 lifts it."""
        self.cap = speed
        self.caps.append((self.now, speed))

    def controller_vx_max(self):
        return self.speed

    def keep_still(self):
        pass

    def close(self):
        if self.goal is not None:
            self.goal.cancel()

    def send(self, route, precise=False, quiet=False, why='', reverse=None):
        if self.goal is not None and not self.goal.done:
            self.goal.done, self.goal.status = True, 'ABORTED'  # preempted
        self.goal = Goal(route, precise)
        self.goal.why = why
        self.goals.append(self.goal)
        return self.goal

    def drive(self):
        goal = self.goal
        if goal is None or goal.done:
            return
        if self.omni:
            return self.drive_omni(goal)
        x, y, yaw = self.pose
        # Nav2 passes via-poses within a metre; the last one must be reached.
        while len(goal.route) > 1 and math.dist(goal.route[0][:2], (x, y)) < 1.0:
            goal.route.pop(0)
        tx, ty, tyaw = goal.route[0]
        gap = math.dist((tx, ty), (x, y))
        step = (min(self.speed, self.cap) if self.cap else self.speed) * self.dt
        if gap <= step:
            x, y = tx, ty
            if len(goal.route) == 1:
                self.pose = (x, y, tyaw)
                goal.done, goal.status = True, 'SUCCEEDED'
                return
            goal.route.pop(0)
        else:
            yaw = math.atan2(ty - y, tx - x)
            x, y = x + step * math.cos(yaw), y + step * math.sin(yaw)
        self.path += min(gap, step)
        self.pose = (x, y, yaw)

    def drive_omni(self, goal):
        """Drive as the holonomic boat does: ``omni`` = (vy, vx astern, wz, {precise: yaw tol}).

        It translates any way (forward at ``speed``, sideways at vy, astern at vx_back,
        an ellipse between) while it turns at wz: toward the way it goes, and to the
        goal's heading for the last metre, which the goal checker holds to its tolerance.
        """
        vy, back, wz, tolerance = self.omni
        x, y, yaw = self.pose
        while len(goal.route) > 1 and math.dist(goal.route[0][:2], (x, y)) < 1.0:
            goal.route.pop(0)
        tx, ty, tyaw = goal.route[0]
        final, gap = len(goal.route) == 1, math.dist((tx, ty), (x, y))
        way = math.atan2(ty - y, tx - x) if gap > 1e-6 else tyaw
        want = tyaw if final and gap < 1.0 else way
        turn = math.atan2(math.sin(want - yaw), math.cos(want - yaw))
        yaw += max(-wz * self.dt, min(wz * self.dt, turn))
        off = way - yaw
        ahead = self.speed if math.cos(off) >= 0 else back
        step = self.dt / math.hypot(math.cos(off) / ahead, math.sin(off) / vy)
        moved = min(gap, step)
        if gap > 1e-6:
            x, y = x + moved * math.cos(way), y + moved * math.sin(way)
        self.path += moved
        self.pose = (x, y, yaw)
        if gap <= step and not final:
            goal.route.pop(0)
        elif gap <= step and abs(math.atan2(math.sin(tyaw - yaw), math.cos(tyaw - yaw))) <= (
                tolerance[goal.precise]):
            goal.done, goal.status = True, 'SUCCEEDED'

    def stalls(self, limit, speed=0.05):
        """Return the (start, seconds) of every span over ``limit`` s moving under ``speed``."""
        spans, since = [], None
        for now, moved in self.trace + [(self.now + self.dt, math.inf)]:
            if moved < speed * self.dt:
                since = now if since is None else since
            elif since is not None:
                if now - since > limit:
                    spans.append((since, now - since))
                since = None
        return spans

    def look(self):
        x, y, yaw = self.pose
        for i, (label, ox, oy) in enumerate(self.course):
            bearing = math.atan2(oy - y, ox - x) - yaw
            if (math.dist((ox, oy), (x, y)) <= self.fov[1]
                    and abs(math.atan2(math.sin(bearing), math.cos(bearing))) <= self.fov[0] / 2):
                self.seen[(i, label, ox, oy)] = self.now

    def step(self, now):
        """Move the boat on to ``now``; return its pose and the tracks seen so far."""
        self.now = now
        moving, travelled = self.goal is not None and not self.goal.done, self.path
        self.drive()
        self.trace.append((now, self.path - travelled))
        if moving and (self.goal.done or self.goal is None):
            self.stops += 1
        self.look()
        return self.pose, [Track(label, x, y, 0.9, None, True, False, str(i))
                           for (i, label, x, y), at in self.seen.items()
                           if self.now - at <= hold_over(label)]

    def run(self, seconds=1800.0):
        for tick in range(int(seconds / self.dt)):
            pose, tracks = self.step(tick * self.dt)
            outcome = self.host.tick(pose, tracks, self.fov)
            if outcome is not None:
                return outcome, self.now
        return 'RUNNING', seconds

    def names(self):
        """List the trees' own events: no goals, decisions or the host's start and finish."""
        return [event for event, _ in self.events
                if event not in ('goal', 'decision', 'task_started', 'home', 'task_finished')]


NO_ROS = """
import importlib.abc, sys
class NoRos(importlib.abc.MetaPathFinder):
    def find_spec(self, name, path=None, target=None):
        if name.split('.')[0] in ('ament_index_python', 'rclpy'):
            raise ModuleNotFoundError(name)
sys.meta_path.insert(0, NoRos())
from mhseals_nav.tasks.host import MissionHost
from mhseals_nav.tasks.params import config_path, load_params
print(config_path('mission_2026.yaml'))
print(sorted(load_params('mission', config_path('mission_2026.yaml'))['tasks']))
"""


def test_the_host_finds_its_config_with_no_ros_on_the_host():
    """The fast sim imports the host on a bare host: no ament index, no rclpy."""
    env = {**os.environ, 'PYTHONPATH': os.pathsep.join(sys.path)}
    out = subprocess.run([sys.executable, '-c', NO_ROS], env=env, capture_output=True,
                         text=True, check=True).stdout.splitlines()
    assert out[0].endswith('/config/tasks/mission_2026.yaml')  # the source tree's
    assert 'docking' in out[1]  # and it read


NO_PY_TREES = """
import importlib.abc, sys
class NoPyTrees(importlib.abc.MetaPathFinder):
    def find_spec(self, name, path=None, target=None):
        if name.split('.')[0] in ('py_trees', 'numpy', 'ament_index_python', 'rclpy'):
            raise ModuleNotFoundError(name)
sys.meta_path.insert(0, NoPyTrees())
from mhseals_nav.tasks.budget import choose
from mhseals_nav.tasks.params import config_path, load_params
params = load_params('mission', config_path('mission_2026.yaml'), 'finals')
print(params['timeout'], params['exit_reserve'], params['speed_challenge']['expected_s'])
task = {'name': 'a', 'points': 1, 'expected_s': 50}
print(load_params('mission')['timeout'], *choose(60.0, [task], {}))
"""


def test_the_run_budget_resolves_with_no_py_trees_on_the_host():
    """A harness reads the run budget, the profile's params and the budget's choice alone."""
    env = {**os.environ, 'PYTHONPATH': os.pathsep.join(sys.path)}
    out = subprocess.run([sys.executable, '-c', NO_PY_TREES], env=env, capture_output=True,
                         text=True, check=True).stdout.split()
    assert [float(v) for v in out[:4]] == [720.0, 300.0, 380.0, 720.0] and out[4] == 'a'


def mission(path):
    return load_params('mission', config_path(path))


def check(world, outcome, elapsed):
    names = world.names()
    assert outcome == 'SUCCESS', [d for e, d in world.events if e == 'decision'][-6:]
    assert 'stage_skipped' not in names
    assert names.count('stage_completed') == 5
    assert names.count('gate_cleared') >= 2 + 4 + 1 + 1
    docked = next(d for e, d in world.events if e == 'docked')
    assert docked['banner'] == 'blue_square' and docked['bay'] == pytest.approx((14.0, -20.0))
    assert next(d for e, d in world.events if e == 'species_count')['count'] == 3
    assert next(d for e, d in world.events if e == 'spill_count')['count'] == 2
    assert 'speed_finished' in names and names[-2:] == ['returned_home', 'stage_completed']
    return elapsed


def test_full_mission_with_the_day_layout_runs_every_task_in_succession():
    world = Course(mission('mission_crane.yaml'))
    elapsed = check(world, *world.run())
    # One route per visible chain of gates: the 6 gates of channel and path are driven
    # as a handful of goals, not one stop per gate.
    gates = [g for g in world.goals if len(g.route) >= 4]
    assert gates and elapsed < 900


def test_full_mission_without_a_layout_searches_and_recognises_its_way():
    """With no approaches, tasks are found by search and recognition alone.

    Without the day's layout (or a course area) the dock and speed course can lie
    out of reach of a bounded search, so only the required stages must succeed here;
    every stage must still be attempted in order, each search explained.
    """
    world = Course(mission('mission.yaml'))
    outcome, elapsed = world.run()
    names = world.names()
    assert outcome == 'SUCCESS' and names[-2:] == ['returned_home', 'stage_completed']
    assert names.count('stage_started') == 5
    assert 'speed_finished' in names  # found by its mark
    reasons = [d['reason'] for e, d in world.events if e == 'decision']
    assert any(r.startswith('red_circle not seen') for r in reasons)
    assert elapsed < 1400


# crane_ml course-gen seed 1 (2026 rules) in the start frame: test/fixtures/course_2026_s1.json.
ELEMENTS_2026 = json.loads(
    (Path(__file__).parent / 'fixtures/course_2026_s1.json').read_text())['elements']
SEED_2026 = [tuple(e[:3]) for e in ELEMENTS_2026]
# Seed 1 with a boat in green slip 1, 1.2 m out from banner_1 toward the far pier: the
# piers' slips open toward each other, as the far pier's boat stands from its banner_2
# and the docked hull from banner_3. The run sees it only at the start look, so docking
# starts on remembered slips and must find it taken at the staging pose.
SLIP_1_BOAT = ('boat', 2.419, 13.546)
# Truth slip centres of the near pier (crane seed 1, 1.45 m out from each banner).
SLIPS_2026 = {1: (2.22, 13.69), 2: (1.03, 12.05)}
# The logic tests run the course with time to spare; the timeslot's budget has its own.
UNHURRIED = 1800.0
COURSE_2026 = SEED_2026 + [SLIP_1_BOAT]
SWAP = {'red_pole_buoy': 'green_pole_buoy', 'green_pole_buoy': 'red_pole_buoy',
        'red_buoy': 'green_buoy', 'green_buoy': 'red_buoy'}
# The same course with side S on the other side: mirrored across the start line, the
# gates' colours swapped so red stays to port, lights and banners as they were.
MIRRORED_2026 = [(SWAP.get(label, label) if role == 'gate' else label, x, -y)
                 for label, x, y, _task, role in ELEMENTS_2026 + [[*SLIP_1_BOAT, '', '']]]


@pytest.mark.parametrize('course, side', [(COURSE_2026, 1), (MIRRORED_2026, -1)],
                         ids=['side-port', 'side-starboard'])
def test_full_2026_mission_finds_and_completes_every_task_by_search(course, side):
    """The 2026 course with no layout: every stage by search, in the fixed order.

    Side S is unknown at the start: the start look finds the marina on either side,
    and the speed challenge is searched for on the side the marina fixed.
    """
    world = Course(dict(mission('mission_2026.yaml'), timeout=UNHURRIED), course=course)
    outcome, elapsed = world.run()
    names = world.names()
    decisions = [d['reason'] for e, d in world.events if e == 'decision']
    assert outcome == 'SUCCESS', decisions[-8:]
    # Only the supply drop is skipped: no delivery actuator is fitted yet.
    skipped = [d['stage'] for e, d in world.events if e == 'stage_skipped']
    assert skipped == ['supply_drop'], decisions
    assert 'supply_drop: capability off (water_gun, ball_dropper)' in decisions
    assert names.count('stage_completed') == 5
    # Marina: green slip 1 holds a boat, so the lowest-numbered free green slip is
    # slip 2 (banner_2, truth 2.20, 11.20).
    docked = next(d for e, d in world.events if e == 'docked')
    assert docked['bay_number'] == 2 and docked['bay_colour'] == 'green'
    assert docked['bay'] == pytest.approx((2.199, side * 11.2))
    # In the slip, on the side it opens to (toward the far pier), not behind the pier.
    slip = (SLIPS_2026[2][0], side * SLIPS_2026[2][1])
    assert math.dist(docked['bay_slip'], slip) < 0.5
    berth = next(g.route[-1] for g in world.goals if g.why == 'slide into the bay')
    assert math.dist(berth[:2], slip) < 0.5
    # Debris: both green beacons circled, and the debris positions reported.
    assert sum(1 for g in world.goals if g.why.startswith('round the beacon')) >= 4
    reported = {tuple(d['position']) for e, d in world.events if e == 'debris'}
    assert len(reported) >= 8
    # Speed: the red indicator turns the lap counter-clockwise, round the turn mark and
    # not the harbor buoy off the marina.
    assert any(r.startswith('red indicator: counter') for r in decisions)
    started = next(d for e, d in world.events if e == 'speed_started')
    assert math.dist(started['pose'][:2], (48.0, side * 40.0)) < 3.0
    assert names[-2:] == ['returned_home', 'stage_completed']
    assert elapsed < 840  # at 1 m/s, under the debris gates' cap and the speed profile's


@pytest.mark.parametrize('landmarks', [True, False], ids=['remembered', 'forgotten'])
def test_the_marina_found_at_the_start_is_docked_at_field_speed(landmarks):
    """At 0.4 m/s the marina, seen at the start look, is docked at ~10 min.

    The tracker has dropped its banners and lights 10 s after they left the view
    (``hold_over``), so only the host's landmark memory keeps the slips: without it,
    docking has to search for the marina again (with the debris gates' 0.25 cap
    honoured, the unhurried run has the time to find it).
    """
    params = dict(mission('mission_2026.yaml'), timeout=UNHURRIED)
    if not landmarks:
        params['docking'].pop('landmarks')
    world = Course(params, course=COURSE_2026, speed=0.4)
    outcome, _ = world.run()
    docked = [d for e, d in world.events if e == 'docked']
    assert outcome == 'SUCCESS'
    if landmarks:
        # The boat in slip 1 was forgotten by docking: slip 1 was chosen from memory,
        # then found taken at its staging pose.
        assert [(d['bay_colour'], d['bay_number']) for d in docked] == [('green', 2)]
        assert 'green slip 2: the chosen one is not free' in [
            d['reason'] for e, d in world.events if e == 'decision']
    else:
        assert any(d['reason'].startswith('green_light_beacon not seen: head for the likely')
                   for e, d in world.events if e == 'decision')


class Changing(Course):
    """A course that changes (``change``: old element -> new) as the boat lines up on a slip."""

    def __init__(self, params, change, **kwargs):
        super().__init__(params, **kwargs)
        self.change = change

    def send(self, route, precise=False, quiet=False, why='', reverse=None):
        if why.startswith('line up on') and self.change:
            self.course = [self.change.get(e, e) for e in self.course]
            self.course += [new for old, new in self.change.items() if old is None]
            self.change = None
        return super().send(route, precise, quiet, why, reverse)


GREEN_1 = ('green_light_beacon', 3.654, 13.206)


@pytest.mark.parametrize('change', [{None: SLIP_1_BOAT},
                                    {GREEN_1: ('red_light_beacon', *GREEN_1[1:])}],
                         ids=['a-boat-moves-in', 'the-light-turns-red'])
def test_a_slip_taken_while_the_boat_lines_up_is_not_entered(change):
    """Slip 1 is free and green when docking starts, then not as the boat lines up on it.

    At the staging pose, with the slip in view, the choice is made again: the boat
    lines up on green slip 2 instead and docks there, never driving into slip 1.
    """
    world = Changing(dict(mission('mission_2026.yaml'), timeout=UNHURRIED), change,
                     course=SEED_2026)
    outcome, _ = world.run()
    docked = [(d['bay_colour'], d['bay_number']) for e, d in world.events if e == 'docked']
    slips = [d['reason'] for e, d in world.events if e == 'decision' and d['kind'] == 'slip']
    assert outcome == 'SUCCESS' and docked == [('green', 2)], slips
    assert slips == ['green slip 1', 'green slip 2: the chosen one is not free']
    berths = [g.route[-1][:2] for g in world.goals if g.why == 'slide into the bay']
    assert berths and all(math.dist(b, SLIPS_2026[1]) > 1.5 for b in berths)
    assert math.dist(berths[-1], SLIPS_2026[2]) < 0.5


def test_a_failed_mandatory_task_still_goes_home():
    """With no channel to pass, the run still goes home, and fails.

    The mandatory first task fails; the exit runs all the same.
    """
    params = mission('mission_crane.yaml')
    params['nav_channel']['time_limit'] = 60.0
    world = Course(params, course=[o for o in COURSE if 'pole' not in o[0]])
    outcome, _ = world.run()
    decisions = [d['reason'] for e, d in world.events if e == 'decision']
    assert outcome == 'FAILURE' and 'course failed: on to return_home' in decisions
    assert world.names()[-2:] == ['returned_home', 'stage_completed']
    started = [d['stage'] for e, d in world.events if e == 'stage_started']
    assert started == ['nav_channel', 'return_home']


def test_the_host_hands_the_trees_its_actuators_and_none_is_on_by_default():
    from mhseals_nav.tasks.actuators import Unavailable
    from mhseals_nav.tasks.behaviours import Deliver
    params = mission('mission_2026.yaml')
    world = Course(params, course=COURSE_2026)
    assert all(isinstance(a, Unavailable) for a in world.host.actuators.values())
    assert sorted(world.host.actuators) == ['ball_dropper', 'horn', 'water_gun']
    gun = object()
    params['capabilities'] = dict(params['capabilities'], water_gun=True)
    host = MissionHost('mission', params, world, world.sink, lambda: world.now,
                       actuators={'water_gun': gun, 'ball_dropper': object()})
    delivers = [b for b in host.tree.root.iterate() if isinstance(b, Deliver)]
    assert delivers and all(d.actuator is gun for d in delivers)
    assert isinstance(host.actuators['ball_dropper'], Unavailable)  # given, but off


SKIPPED = ['docking', 'speed_challenge', 'supply_drop']


@pytest.mark.parametrize('profile, base, done, skipped', [
    ('qualifying', 0.4, ['follow_path'], SKIPPED), ('finals', 0.4, ['follow_path'], SKIPPED),
    ('qualifying', 0.8, ['follow_path'], SKIPPED), ('finals', 0.8, ['follow_path'], SKIPPED)])
@pytest.mark.parametrize('course', [COURSE_2026, MIRRORED_2026], ids=['port', 'starboard'])
def test_the_timeslot_budget_at_field_speed(profile, base, done, skipped, course):
    """A 900 s slot less 180 s of set-up leaves a 720 s run, which the run states.

    At 0.4 m/s, through the debris gates at their 0.25 m/s cap, it holds the channel
    and the debris field: an optional task starts only if it fits before the exit's
    reserve. Qualifying's corner-safe reserve (1.2 x the way out from the padded far
    corner at most 0.35 m/s, plus 30 s) leaves no time for the marina or the speed run;
    finals keeps the fixed 300 s and heads home there too. With the controller at the
    0.8 ceiling (``base``) the speed profile brings it home sooner (442-471 s, against
    475-477 s), but admits no more: the tasks' expected_s are fitted at 0.4.
    """
    params = load_params('mission', config_path('mission_2026.yaml'), profile)
    world = Course(params, course=course, speed=base)
    outcome, elapsed = world.run()
    started = next(d for e, d in world.events if e == 'task_started')
    assert started['time_limit_s'] == params['timeout'] == 720.0
    decisions = [d['reason'] for e, d in world.events if e == 'decision']
    completed = [d['stage'] for e, d in world.events if e == 'stage_completed']
    assert outcome == 'SUCCESS' and completed == ['nav_channel', *done, 'return_home']
    assert [d['stage'] for e, d in world.events if e == 'stage_skipped'] == skipped
    assert all(any(r.startswith(f'no time for {task}') or r.startswith(f'{task}: capability')
                   for r in decisions) for task in skipped)
    # Home with the exit reserve's margin to spare, never on the limit.
    assert elapsed < 720.0 - 60.0 - (40.0 if base > 0.4 and profile == 'qualifying' else 0.0)


def capped(world, elapsed):
    """Return the seconds the run spent under each cap (0: none)."""
    spent = {}
    for (start, cap), (end, _) in zip(world.caps, world.caps[1:] + [(elapsed, 0.0)]):
        spent[cap] = spent.get(cap, 0.0) + end - start
    return spent


@pytest.mark.parametrize('profile, base, most', [
    ('qualifying', 0.4, 900.0), ('qualifying', 0.8, 770.0), ('finals', 0.8, 850.0)])
@pytest.mark.parametrize('course', [COURSE_2026, MIRRORED_2026], ids=['port', 'starboard'])
def test_the_speed_profile_runs_open_water_fast_and_buoys_at_the_field_speed(
        profile, base, most, course):
    """The whole course by segment speed, unhurried: every task done.

    ``base`` is the controller's own limit: 0.4 today, 0.8 at most (the ceiling, once a
    measured limits overlay allows it); no cap goes above it. At 0.4 the profile only
    ever caps at 0.4. At 0.8 the open legs run at 0.8, approaches at 0.6, and the boat
    stays at the field speed by buoys, and for the dwell after them (the debris gates at
    their own 0.25). It still takes more than the 720 s run (qualifying 755-756 s,
    finals 836-837 s, 0.4 everywhere 894-896 s): most of it is inside tasks (240 s at
    0.25 through the debris gates, the rest mostly at 0.4 by buoys), not open water.
    """
    params = load_params('mission', config_path('mission_2026.yaml'), profile)
    world = Course(dict(params, timeout=UNHURRIED), course=course, speed=base)
    outcome, elapsed = world.run()
    completed = [d['stage'] for e, d in world.events if e == 'stage_completed']
    assert outcome == 'SUCCESS' and completed == [
        'nav_channel', 'follow_path', 'speed_challenge', 'docking', 'return_home']
    assert elapsed < most
    spent, speeds = capped(world, elapsed), params['speed_profile']
    assert max(spent) <= base and spent[params['follow_path']['speed']] > 200.0
    assert set(spent) <= {0.0, base, params['follow_path']['speed'], speeds['open'],
                          speeds['approach'], speeds['near']}
    if base > speeds['open']:
        assert spent[speeds['open']] > 100.0 and spent[speeds['near']] > 100.0


def test_the_run_waits_for_the_controllers_own_limit_and_caps_below_it():
    params = load_params('mission', config_path('mission_2026.yaml'), 'qualifying')
    world = Course(params, course=COURSE_2026, speed=0.5)
    asked = []
    world.controller_vx_max = lambda: asked.append(1) or (0.5 if len(asked) > 2 else None)
    for tick in range(3):
        pose, tracks = world.step(tick * world.dt)
        world.host.tick(pose, tracks, world.fov)
        started = [d for e, d in world.events if e == 'task_started']
        assert bool(started) == (tick == 2) and (started or not world.caps)
    for tick in range(3, 240):  # on for 2 minutes: open water, buoys, the debris gates
        pose, tracks = world.step(tick * world.dt)
        world.host.tick(pose, tracks, world.fov)
    assert world.caps and max(cap for _, cap in world.caps) == 0.5


def test_the_run_caps_at_the_slowest_within_a_tick_of_the_tracker_going_silent():
    params = load_params('mission', config_path('mission_2026.yaml'), 'qualifying')
    world = Course(params, course=[], speed=0.8)
    speeds = params['speed_profile']
    for tick in range(4):  # fresh messages, nothing anywhere: open water
        pose, tracks = world.step(tick * world.dt)
        world.host.tick(pose, tracks, world.fov)
    assert world.cap == speeds['open']
    silent = world.now
    for tick in range(4, 12):  # the tracker dies: the host is ticked with no message
        pose, _ = world.step(tick * world.dt)
        world.host.tick(pose, None, world.fov)
        if world.now - silent > speeds['stale_s']:
            assert world.cap == speeds['near'], world.now
            break
    else:
        pytest.fail('never stale')


@pytest.mark.parametrize('error', ['FollowPath.vx_max: not a double (4)',
                                   'FollowPath.vx_max: read failed (timeout)'])
def test_a_controller_limit_that_cannot_be_read_refuses_the_run_and_says_why(error):
    params = load_params('mission', config_path('mission_2026.yaml'), 'qualifying')
    world = Course(params, course=COURSE_2026, speed=0.5)

    def unreadable():
        raise ValueError(error)
    world.controller_vx_max = unreadable
    pose, tracks = world.step(0.0)
    assert world.host.tick(pose, tracks, world.fov) == 'REFUSED'
    assert ('task_refused', {'owner': None,
                             'reason': f'controller vx_max unknown: {error}'}) in world.events
    assert not world.goals and not world.caps


def test_a_timeslot_sets_the_run_budget_and_a_profile_changes_only_known_keys(tmp_path):
    finals = load_params('mission', config_path('mission_2026.yaml'), 'finals')
    assert finals['timeout'] == 720.0 and finals['profile'] == 'finals'
    assert finals['exit_reserve'] == 300.0 and finals['docking']['attempts'] == 1
    assert finals['docking']['berth'] == 1.3  # untouched keys stay the mission's
    assert finals['docking']['search']['regions']  # merged key by key
    path = tmp_path / 'mission.yaml'
    path.write_text('tasks: [return_home]\ntimeslot: {slot_s: 900.0, setup_reserve_s: 300.0}\n'
                    'exit_reserve: 240.0\n')
    assert load_params('mission', str(path))['timeout'] == 600.0
    path.write_text('tasks: [return_home]\ntimeslot: {slot_s: 900.0, setup_reserve_s: 700.0}\n'
                    'exit_reserve: 240.0\n')
    with pytest.raises(ValueError):
        load_params('mission', str(path))
    path.write_text('tasks: [return_home]\ntimeout: 600.0\nprofile: finals\n')
    with pytest.raises(KeyError, match='exit_reserve is not a mission key'):
        load_params('mission', str(path))


@pytest.mark.parametrize('course, side', [(COURSE_2026, 1), (MIRRORED_2026, -1)],
                         ids=['side-port', 'side-starboard'])
def test_the_sweep_mows_the_speed_region_on_the_side_the_marina_fixed(course, side):
    """With no views left (none here), the sweep mows for the turn mark.

    Side S is known from the marina, so the lawnmower covers the speed challenge's
    region on that side only, never the mirrored half of the course box.
    """
    params = mission('mission_2026.yaml')
    speed = params['speed_challenge']
    params['speed_challenge'] = dict(speed, search=dict(speed['search'], enable={
        **speed['search']['enable'], 'next_view': False, 'head_for': False}))
    world = Course(dict(params, timeout=UNHURRIED), course=course, speed=0.4)
    outcome, _ = world.run()
    sweeps = [g.route for g in world.goals if 'sweep' in g.why]
    assert outcome == 'SUCCESS' and sweeps
    assert all(10.0 - 1e-6 <= side * y <= 60.0 and 15.0 <= x <= 80.0
               for route in sweeps for x, y, _ in route)


@pytest.mark.parametrize('profile', ['finals', 'qualifying'])
@pytest.mark.parametrize('course, side', [(COURSE_2026, 1), (MIRRORED_2026, -1)],
                         ids=['side-port', 'side-starboard'])
def test_a_seen_speed_gate_leads_the_views_on_to_its_turn_mark_at_field_speed(
        course, side, profile):
    """At 0.4 m/s the views pass the speed gate with its mark beyond camera range.

    The mark lies 10-33 m past its gate, so a gate seen first is a cue: the views go on
    through it toward the mark. Finals has no sweep to fall back on, so without the cue
    the views run out and the speed run is given up; qualifying has one, and the cue
    finds the mark before it is reached.
    """
    params = load_params('mission', config_path('mission_2026.yaml'), profile)
    world = Course(dict(params, timeout=UNHURRIED), course=course, speed=0.4)
    outcome, _ = world.run()
    decisions = [d['reason'] for e, d in world.events if e == 'decision']
    completed = [d['stage'] for e, d in world.events if e == 'stage_completed']
    assert outcome == 'SUCCESS' and 'speed_challenge' in completed, decisions[-8:]
    assert not any('sweep' in g.why for g in world.goals)
    gate = (48.0, side * 40.0)
    started = next(d for e, d in world.events if e == 'speed_started')
    assert math.dist(started['pose'][:2], gate) < 3.0
    # A view from the gate or past it (away from the start) found the mark, or the
    # layout's guess of the task already led the boat to where it saw it.
    views = [g.route[-1] for g in world.goals if g.why.startswith(('next view', 'head for past'))]
    assert any(math.dist(v[:2], gate) < 15.0 and side * v[1] >= side * gate[1] - 1.0
               for v in views) or (not views and any(
                   g.why.startswith('head for the likely speed') for g in world.goals))


@pytest.mark.parametrize('spacing', [20.1, 25.0, 30.0, 40.0])
def test_the_channel_is_entered_through_both_gates_however_far_apart(spacing):
    """The second entry gate may lie past the camera's 20 m range from the first.

    The channel is two gates: after the first, the boat searches forward until it sees
    and crosses the second, rather than calling the channel done after one.
    """
    red, green = ELEMENTS_2026[0][:3], ELEMENTS_2026[1][:3]
    course = [red, green, ('red_pole_buoy', red[1] + spacing, 1.36),
              ('green_pole_buoy', green[1] + spacing, -1.36)]
    params = dict(mission('mission_2026.yaml'), tasks=['nav_channel'])
    world = Course(params, course=course)
    outcome, _ = world.run(300.0)
    decisions = [d['reason'] for e, d in world.events if e == 'decision']
    cleared = [d['position'] for e, d in world.events if e == 'gate_cleared']
    assert outcome == 'SUCCESS' and len(cleared) == 2, decisions
    assert cleared[1][0] == pytest.approx(red[1] + spacing, abs=0.5)


def test_a_channel_short_of_its_second_gate_is_never_claimed_done():
    """With gate 2 past the whole forward search, one gate fails the channel."""
    red, green = ELEMENTS_2026[0][:3], ELEMENTS_2026[1][:3]
    course = [red, green, ('red_pole_buoy', red[1] + 90.0, 1.36),
              ('green_pole_buoy', green[1] + 90.0, -1.36)]
    world = Course(dict(mission('mission_2026.yaml'), tasks=['nav_channel']), course=course)
    outcome, _ = world.run(300.0)
    decisions = [d['reason'] for e, d in world.events if e == 'decision']
    assert outcome != 'SUCCESS' and 'stage_completed' not in world.names()
    assert any(r.startswith('1 of 2 gates: none ahead') for r in decisions), decisions


class ShortArrival(Course):
    """Nav2's goal checker: a route is done ``short`` metres before its last pose.

    Seed 1 in Unity (session 20261027_161837, run 001): the goal checker (0.4 m) passed
    the 1.1 m gate exit with the task's pose 0.5 m past the line, short of the 0.6 m a
    crossing needs; each resend of the same route then ended at once, three in a second.
    """

    def __init__(self, params, short, **kwargs):
        super().__init__(params, **kwargs)
        self.short = short

    def drive(self):
        goal = self.goal
        if (goal is not None and not goal.done and len(goal.route) == 1
                and math.dist(goal.route[0][:2], self.pose[:2]) <= self.short):
            goal.done, goal.status = True, 'SUCCEEDED'
            return
        super().drive()


@pytest.mark.parametrize('short', [0.4, 0.6])
def test_a_gate_reached_within_the_goal_tolerance_is_driven_on_through(short):
    """A route that ends short of a crossing is sent again further past, not the same."""
    # Unity first saw gate 2 (20 m on) only after the give-up: here it is out of range too.
    world = ShortArrival(dict(mission('mission_2026.yaml'), tasks=['nav_channel']), short,
                         course=SEED_2026, range_m=15.0)
    outcome, _ = world.run(300.0)
    decisions = [d['reason'] for e, d in world.events if e == 'decision']
    cleared = [d['position'] for e, d in world.events if e == 'gate_cleared']
    assert outcome == 'SUCCESS' and len(cleared) == 2, decisions
    assert not any(r.startswith('gate 1 short') and 'giving up' in r for r in decisions)


class Aborting(ShortArrival):
    """Arrivals short of each crossing, and routes aborted 2 s in.

    The first route of each ``why`` in ``abort`` is aborted (sooner reads as a refusal
    and is sent again).
    """

    def __init__(self, params, short, abort, **kwargs):
        super().__init__(params, short, **kwargs)
        self.abort, self.aborted = list(abort), []

    def drive(self):
        goal = self.goal
        if goal is not None and not goal.done:
            goal.ticks = getattr(goal, 'ticks', 0) + 1
            why = next((w for w in self.abort if goal.why.startswith(w)), None)
            if why is not None and goal.ticks > 2.0 / self.dt:
                self.abort.remove(why)
                self.aborted.append(why)
                goal.done, goal.status = True, 'ABORTED'
                return
        super().drive()


def test_each_gate_has_its_own_retries():
    """Gate 1 aborted twice and gate 2 short still clear the channel.

    Three retries in the run, yet no gate past its own two.
    """
    world = Aborting(dict(mission('mission_2026.yaml'), tasks=['nav_channel']), 0.6,
                     ('between gate 1', 'between gate 1'), course=SEED_2026, range_m=15.0)
    outcome, _ = world.run(300.0)
    decisions = [d['reason'] for e, d in world.events if e == 'decision']
    retries = [r for r in decisions if r.endswith(': retry')]
    assert len(world.aborted) == 2 and len(retries) == 3, decisions
    assert outcome == 'SUCCESS', decisions


class AbortedAtTheLine(Course):
    """Nav2 aborts the gate 2 route once, with the boat past the line but short of a crossing.

    Unity seed 7 (11-01): the controller gave up 0.3 m past gate 2's line (the crossing
    needs 0.6 m); the re-plan found no gate ahead, and the search ran out the 180 s.
    Past 0.25 m the gate's middle is behind the boat along gate 1's heading too.
    """

    def __init__(self, params, **kwargs):
        super().__init__(params, **kwargs)
        (_, rx, ry), (_, gx, gy) = SEED_2026[2], SEED_2026[3]
        self.gate2 = ((rx + gx) / 2, (ry + gy) / 2, math.atan2(gy - ry, gx - rx) + math.pi / 2)
        self.aborted = False

    def drive(self):
        super().drive()
        goal, gate = self.goal, self.gate2
        dx, dy = self.pose[0] - gate[0], self.pose[1] - gate[1]
        along = dx * math.cos(gate[2]) + dy * math.sin(gate[2])
        across = -dx * math.sin(gate[2]) + dy * math.cos(gate[2])
        if (not self.aborted and goal is not None and not goal.done
                and abs(across) < 1.0 and 0.25 < along < 0.6):
            self.aborted, goal.done, goal.status = True, True, 'ABORTED'


def test_a_gate_aborted_at_its_line_is_driven_on_through():
    """A route aborted just past a gate's line keeps that gate: no search for one ahead."""
    world = AbortedAtTheLine(dict(mission('mission_2026.yaml'), tasks=['nav_channel']),
                             dt=0.25, course=SEED_2026)
    outcome, _ = world.run(300.0)
    decisions = [d['reason'] for e, d in world.events if e == 'decision']
    goals = [goal.why for goal in world.goals]
    assert world.aborted and outcome == 'SUCCESS', decisions
    assert 'on through gate 2' in goals and 'no gate ahead: looking around' not in decisions[
        decisions.index('gate 2 aborted: retry'):], decisions


ROTATED = ['nav_channel', 'speed_challenge', 'follow_path', 'docking', 'supply_drop',
           'return_home']


@pytest.mark.parametrize('course, side', [(COURSE_2026, 1), (MIRRORED_2026, -1)],
                         ids=['side-port', 'side-starboard'])
def test_the_speed_run_before_the_debris_field_is_not_led_off_by_its_gates(course, side):
    """The rotated order: the speed run comes before the debris field, at field speed.

    The debris channel's red/green gates lie straight ahead, not yet cleared (so not
    excluded); they are no cue for the turn mark, being outside the speed challenge's
    region on the course side. The views go to the speed gate, never past the debris.
    """
    params = dict(load_params('mission', config_path('mission_2026.yaml'), 'qualifying'),
                  tasks=ROTATED, agenda=[], timeout=UNHURRIED)
    world = Course(params, course=course, **field())
    outcome, _ = world.run()
    completed = [d['stage'] for e, d in world.events if e == 'stage_completed']
    assert outcome == 'SUCCESS' and completed[:2] == ['nav_channel', 'speed_challenge']
    started = next(d for e, d in world.events if e == 'speed_started')
    assert math.dist(started['pose'][:2], (48.0, side * 40.0)) < 3.0
    searched = [g.route[-1] for g in world.goals if g.why.startswith(('next view', 'head'))]
    assert searched and all(side * y > 5.0 for _, y, _ in searched)


@pytest.mark.parametrize('course, side', [(COURSE_2026, 1), (MIRRORED_2026, -1)],
                         ids=['side-port', 'side-starboard'])
def test_the_layout_plans_the_order_and_the_boat_never_stalls_long(course, side):
    """At the field's speed and turn rate, every scoring task, in the order planned.

    The boat turns at wz while it moves (``field``): the start look stops once the marina
    fixes the side and does not turn back; the speed run heads for where the layout puts
    it, then past the gate it saw; the marina, beside the way out, comes last. Before
    (fixed order, stop-turn-look) this course took 952 s with a 15 s start stall.
    """
    params = load_params('mission', config_path('mission_2026.yaml'), 'qualifying')
    world = Course(dict(params, timeout=UNHURRIED), course=course, **field())
    outcome, elapsed = world.run()
    completed = [d['stage'] for e, d in world.events if e == 'stage_completed']
    assert outcome == 'SUCCESS'
    assert completed == ['nav_channel', 'follow_path', 'speed_challenge', 'docking',
                         'return_home']
    assert any(g.why.startswith('head for the likely speed') for g in world.goals)
    # The start look (one side, or both) is the longest stop; the rest are short.
    assert not world.stalls(13.0) and all(at < 20.0 for at, _ in world.stalls(6.0))
    assert elapsed < 870.0


@pytest.mark.parametrize('speed, done, home', [
    (0.6, ['docking'], 440.0), (0.4, [], 415.0)], ids=['0.6', '0.4'])
@pytest.mark.parametrize('course', [COURSE_2026, MIRRORED_2026], ids=['port', 'starboard'])
def test_the_corner_safe_reserve_skips_what_may_not_fit_the_timeslot(course, speed, done, home):
    """What fits qualifying's 720 s run at 0.6 m/s (the speed policy's pace) and 0.4 m/s.

    The exit's reserve is 1.2 x the way out from the padded far corner of each task's
    region at the slower of the measured speed and exit_mps 0.35, plus 30 s. All five
    tasks do NOT fit: the speed run (its region reaches 80 m out, 60 m aside) is
    skipped at both speeds.
    At 0.6 m/s the marina fits, home at ~432 s on both sides; at 0.4 m/s it does not,
    home at ~408 s. Before (the measured mean, a flat 30 s, unpadded) all five fit at
    0.6 m/s, home at ~612 s, but a real exit at 0.4 m/s left the speed corner 55 s short.
    """
    params = load_params('mission', config_path('mission_2026.yaml'), 'qualifying')
    world = Course(params, course=course, **dict(field(), speed=speed))
    outcome, elapsed = world.run()
    completed = [d['stage'] for e, d in world.events if e == 'stage_completed']
    assert outcome == 'SUCCESS'
    assert completed == ['nav_channel', 'follow_path', *done, 'return_home']
    assert elapsed < home


class Slow(Course):
    """The boat as Nav2's lake preset drives it at a slow boat's limits.

    While it follows a route it turns at most ``wz`` toward the way and moves on at
    ``speed`` times how well it faces it (the rotation shim turns it first). At the end
    there is no goal-heading spin: within ``xy`` of it but off by more than ``yaw``, it
    only creeps round at ``creep`` rad/s. Nav2's progress checker aborts a goal that has
    moved less than ``progress`` (m, s). ``reach`` (runner.yaml) makes every route
    reachable on the way out, as interface.Navigator does.
    """

    def __init__(self, params, reach=None, wz=0.137, xy=0.75, yaw=0.8, creep=0.022,
                 progress=(0.3, 40.0), **kwargs):
        super().__init__(params, **kwargs)
        self.reach, self.wz, self.tolerance, self.creep = reach, wz, (xy, yaw), creep
        self.progress = progress

    def send(self, route, precise=False, quiet=False, why='', reverse=None):
        if self.reach and not precise and reverse is None:
            route = geometry.reachable(route, self.pose, **self.reach)
        goal = super().send(route, precise, quiet, why, reverse)
        goal.check, goal.sent, goal.stalled = (self.pose, self.now), self.now, False
        goal.reverse = reverse is not None  # BackUp: this model only drives ahead
        return goal

    def drive(self):
        goal = self.goal
        if goal is None or goal.done:
            return
        x, y, yaw = self.pose
        while len(goal.route) > 1 and math.dist(goal.route[0][:2], (x, y)) < 1.0:
            goal.route.pop(0)
        tx, ty, tyaw = goal.route[0]
        gap, (xy, tolerance) = math.dist((tx, ty), (x, y)), self.tolerance
        if len(goal.route) == 1 and gap <= xy:
            off = geometry.wrap(tyaw - yaw)
            if abs(off) <= tolerance:
                goal.done, goal.status, goal.ended = True, 'SUCCEEDED', (self.now, self.pose)
                return
            yaw += max(-self.creep * self.dt, min(self.creep * self.dt, off))
        else:
            way = math.atan2(ty - y, tx - x)
            off = geometry.wrap(way - yaw)
            yaw += max(-self.wz * self.dt, min(self.wz * self.dt, off))
            cap = min(self.speed, self.cap) if self.cap else self.speed
            step = min(gap, cap * max(0.0, math.cos(off)) * self.dt)
            x, y = x + step * math.cos(way), y + step * math.sin(way)
            self.path += step
        self.pose = (x, y, geometry.wrap(yaw))
        (cx, cy, _), since = goal.check
        if math.dist((cx, cy), self.pose[:2]) >= self.progress[0]:
            goal.check = (self.pose, self.now)
        elif self.now - since > self.progress[1]:  # Nav2: Failed to make progress
            goal.done, goal.status, goal.stalled = True, 'ABORTED', True
            goal.ended = (self.now, self.pose)


REACH = load_params('runner')['reach']


@pytest.mark.parametrize('reach', [REACH, None], ids=['reachable', 'as-planned'])
def test_a_boat_that_cannot_turn_in_place_looks_and_clears_the_channel(reach):
    """At 0.29 m/s and 0.137 rad/s, the start look and the channel with no turn in place.

    The start look asks for a quarter turn on the spot: as planned, the slow boat only
    creeps round to the goal checker's edge, half the look, in half a minute. Made
    reachable, it turns while it moves on, looks the whole way round in less, and no
    goal stalls; the channel is cleared within its time limit.
    """
    params = dict(mission('mission_2026.yaml'), tasks=['nav_channel'])
    world = Slow(params, reach=reach, course=SEED_2026, speed=0.286)
    outcome, elapsed = world.run(600.0)
    look = next(g for g in world.goals if g.why == 'look around the start')
    took, (_, _, facing) = look.ended[0] - look.sent, look.ended[1]
    want = math.radians(params['start_look_deg'])
    if reach is None:
        assert facing < want - 0.6 and took > 30.0
        return
    decisions = [d['reason'] for e, d in world.events if e == 'decision']
    assert outcome == 'SUCCESS' and not any(g.stalled for g in world.goals), decisions[-6:]
    assert abs(geometry.wrap(facing - want)) <= REACH['final_turn_max'] and took < 30.0
    assert [d['gate'] for e, d in world.events if e == 'gate_cleared'] == [1, 2]
    assert elapsed < params['nav_channel']['time_limit']


def test_a_slower_boat_gets_its_time_limits_stretched_by_its_speed():
    """The channel's limit, written for 0.4 m/s, stretches by 0.4 / vx for a 0.29 m/s boat.

    Here the limit is cut to 80 s, short of what the slow boat needs (~100 s): written
    for 0.4 m/s it stretches to 112 s and the channel is cleared; written for the boat's
    own speed it does not stretch, and the channel runs out of time.
    """
    params = dict(mission('mission_2026.yaml'), tasks=['nav_channel'])
    params['nav_channel'] = dict(params['nav_channel'], time_limit=80.0)
    no_pace = {'pace_after_m': 1e9}  # the controller's limit alone
    for written_at, want in ((0.4, 'SUCCESS'), (0.286, 'FAILURE')):
        world = Slow(dict(params, runner={'time_limits_at_mps': written_at, **no_pace}),
                     reach=REACH, course=SEED_2026, speed=0.286)
        outcome, elapsed = world.run(600.0)
        assert outcome == want and world.host.time_scale == pytest.approx(written_at / 0.286)
        assert world.host.timeout == params['timeout']  # the competition's slot: never
    # Its pace counts too. A controller launched at 0.4 m/s (no vx stretch) on a boat
    # whose turns and look leave the mean near 0.22 m/s, as in sim T1: the limit stretches
    # to the pace (at most time_scale_max), so the slow boat that keeps going clears it.
    for most, want in ((2.5, 'SUCCESS'), (1.0, 'FAILURE')):
        world = Slow(dict(params, runner={'time_scale_max': most}), reach=REACH,
                     course=SEED_2026, speed=0.286)
        world.controller_vx_max = lambda: 0.4
        outcome, _ = world.run(600.0)
        assert outcome == want and 1.0 <= world.host.time_scale <= most


@pytest.mark.parametrize('task', ['speed_challenge', 'docking'])
def test_one_task_runs_alone_as_the_mission_runs_it_at_the_slow_boats_speed(task):
    """``--task T --params mission_2026.yaml``: T's block, the mission's search, alone.

    The buoy lap (round the speed mark and back through its gate) and the marina, each
    from the start at 0.29 m/s with no turn in place, within T's own stretched limit.
    """
    from mhseals_nav.tasks.host import MissionHost
    params = load_params(task, config_path('mission_2026.yaml'))
    assert params['timeout'] == params['time_limit'] and params['search']['task'] == task
    world = Slow(params, reach=REACH, course=COURSE_2026, speed=0.286, host=False)
    world.host = MissionHost(task, params, world, world.sink, lambda: world.now)
    outcome, _ = world.run(1500.0)
    names = world.names()
    assert outcome == 'SUCCESS'
    assert not any(g.stalled for g in world.goals if not g.reverse)
    assert ('speed_finished' if task == 'speed_challenge' else 'undocked') in names


class Beside(Course):
    """The boat starts beside an obstacle Nav2's controller cannot start next to.

    Any goal sent within ``near`` m of ``obstacle`` is given up 1.5 s on ("Optimizer
    fail"), the boat unmoved; a BackUp moves it straight back its distance.
    """

    def __init__(self, params, obstacle, near, **kwargs):
        super().__init__(params, **kwargs)
        self.obstacle, self.near, self.backed = obstacle, near, 0

    def send(self, route, precise=False, quiet=False, why='', reverse=None):
        goal = super().send(route, precise, quiet, why, reverse)
        goal.reverse, goal.sent = reverse, self.now
        goal.blocked = reverse is None and math.dist(self.pose[:2], self.obstacle) < self.near
        return goal

    def drive(self):
        goal = self.goal
        if goal is None or goal.done:
            return
        if goal.reverse is not None:
            x, y, yaw = self.pose
            back = goal.reverse[0]
            self.pose = (x - back * math.cos(yaw), y - back * math.sin(yaw), yaw)
            goal.done, goal.status, self.backed = True, 'SUCCEEDED', self.backed + 1
        elif goal.blocked:
            if self.now - goal.sent >= 1.5:
                goal.done, goal.status = True, 'ABORTED'
        else:
            super().drive()


def test_a_boat_started_beside_an_obstacle_backs_away_and_searches_on():
    """Every goal from beside a pole fails at once: after three the boat backs away, then drives.

    Without it the search spent its views from the same spot and failed unmoved.
    """
    from mhseals_nav.tasks.host import MissionHost
    params = load_params('speed_challenge', config_path('mission_2026.yaml'))
    world = Beside(params, obstacle=(1.0, -0.8), near=1.6, course=COURSE_2026, host=False)
    world.host = MissionHost('speed_challenge', params, world, world.sink, lambda: world.now)
    outcome, _ = world.run(120.0)
    decisions = [d['reason'] for e, d in world.events if e == 'decision']
    assert outcome == 'RUNNING', decisions[-6:]
    assert world.backed >= 1 and any(r.endswith('backing away') for r in decisions)
    assert math.dist(world.pose[:2], (0.0, 0.0)) > 5.0  # searching on, away from the pole


class Overlapping(Beside):
    """As Beside, with Nav2's BackUp refusing at once (its footprint already over the pole:
    COLLISION_AHEAD) and the hold topic's raw command moving the boat, as on Nav2 1.3.12."""

    def __init__(self, params, obstacle, near, **kwargs):
        super().__init__(params, obstacle, near, **kwargs)
        self.cmd, self.nudged = (0.0, 0.0), 0.0
        self.course = self.course + [('green_pole_buoy', *obstacle)]

    def nudge(self, vx, vy):
        self.cmd = (vx, vy)

    def hold(self):
        self.cmd = (0.0, 0.0)

    def drive(self):
        x, y, yaw = self.pose
        vx, vy = self.cmd
        if vx or vy:
            c, s = math.cos(yaw), math.sin(yaw)
            step = (vx * c - vy * s, vx * s + vy * c)
            self.pose = (x + step[0] * self.dt, y + step[1] * self.dt, yaw)
            self.nudged += math.hypot(*step) * self.dt
        goal = self.goal
        if goal is not None and not goal.done and goal.reverse is not None:
            goal.done, goal.status = True, 'ABORTED'  # COLLISION_AHEAD, unmoved
            return
        super().drive()


def test_a_boat_its_backup_cannot_move_is_nudged_clear_and_drives_on():
    """BackUp refuses at once beside the pole; a raw nudge away from it, then the search."""
    from mhseals_nav.tasks.host import MissionHost
    params = load_params('speed_challenge', config_path('mission_2026.yaml'))
    world = Overlapping(params, obstacle=(1.0, -0.8), near=1.6, course=COURSE_2026, host=False)
    world.host = MissionHost('speed_challenge', params, world, world.sink, lambda: world.now)
    outcome, _ = world.run(240.0)
    decisions = [d['reason'] for e, d in world.events if e == 'decision']
    assert outcome in ('RUNNING', 'SUCCESS'), decisions[-6:]
    assert 'BackUp did not move it: nudging back' in decisions  # the rear is clear
    assert 0.0 < world.nudged and math.dist(world.pose[:2], (0.0, 0.0)) > 5.0
