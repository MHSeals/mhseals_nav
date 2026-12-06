import importlib.util
import math

from mhseals_nav.tasks import geometry, load_config, tracks
from mhseals_nav.tasks.tracks import Track
import pytest

# Never a module-level importorskip: Jazzy's launch_testing plugin turns it into a skip
# of the whole test directory.
pytestmark = pytest.mark.skipif(importlib.util.find_spec('py_trees') is None,
                                reason='needs py_trees')
if importlib.util.find_spec('py_trees') is not None:
    import py_trees
    from mhseals_nav.tasks.trees import TREES

EXIT = geometry.gate_exit(0.57)   # the task YAMLs' gate_margin past half the hull (hull.yaml)
NO_SEARCH = {'priors': False, 'scan': False, 'next_view': False, 'sweep': False}


def test_gates_pair_nearest_markers_and_face_away_from_the_boat():
    reds = [(10, 1), (20, 1)]
    greens = [(10, -1), (20, -1.5), (50, 9)]
    gates = geometry.gate_midpoints(reds, greens, origin=(0, 0, 0))
    assert [g[:2] for g in gates] == [(10, 0), (20, -0.25)]
    assert all(abs(g[2]) < 0.1 for g in gates)  # facing +x, through the gate
    behind = geometry.gate_midpoints(reds[:1], greens[:1], origin=(30, 0, math.pi))
    assert abs(abs(behind[0][2]) - math.pi) < 1e-9
    assert geometry.gate_midpoints([(0, 0)], [(20, 0)], (0, 0, 0), max_width=8) == []
    # One colour: each black buoy is used once, and never with itself.
    blacks = [(-2.5, 1.6), (-2.5, -1.6), (10, 12)]
    home = geometry.gate_midpoints(blacks, blacks, (6, 0, math.pi), max_width=4)
    assert [g[:2] for g in home] == [(-2.5, 0)] and abs(abs(home[0][2]) - math.pi) < 1e-9


def test_the_colour_order_sets_a_gate_s_way_in():
    red, green = [(10, 1)], [(10, -1)]  # red to port heading +x
    for origin in ((0, 0, 0), (20, 0, math.pi)):
        assert geometry.gate_midpoints(red, green, origin, red_side='port')[0][2] == 0
        starboard = geometry.gate_midpoints(red, green, origin, red_side='starboard')[0]
        assert abs(starboard[2]) == pytest.approx(math.pi)
    assert abs(geometry.gate_midpoints(red, green, (20, 0, 0))[0][2]) == pytest.approx(math.pi)
    # Through with red to starboard (green to port) is the wrong way: never a crossing.
    gate = geometry.gate_midpoints(red, green, (0, 0, 0), red_side='starboard')[0]
    assert not geometry.crossed(gate, (12, 0, 0), previous=(8, 0, 0))
    assert geometry.crossed(gate, (8, 0, math.pi), previous=(12, 0, math.pi))


@pytest.mark.parametrize('red_side', ['port', 'starboard'])
def test_the_channel_enters_each_gate_by_its_colour_order(red_side):
    world = World('nav_channel', dict(params('nav_channel'), red_side=red_side, gates=1))
    world.state['objects'] = gate(7, 0, 3)  # red at +y: to port heading +x
    assert world.run() == 'SUCCESS' and world.names() == ['gate_cleared']
    way = world.goals[0].route[-1]
    assert math.cos(way[2]) == pytest.approx(1 if red_side == 'port' else -1)
    with pytest.raises(ValueError):
        World('nav_channel', dict(params('nav_channel'), red_side='right'))


def test_next_gate_is_ahead_and_not_cleared():
    gates = [(5, 0, 0), (12, 1, 0), (-4, 0, 0)]
    assert geometry.next_gate(gates, (0, 0, 0), []) == (5, 0, 0)
    assert geometry.next_gate(gates, (6, 0, 0), [(5, 0, 0)]) == (12, 1, 0)
    # Behind the direction of travel, or past the horizon, is not next.
    assert geometry.next_gate(gates, (13, 0, 0), [(5, 0, 0), (12, 1, 0)]) is None
    assert geometry.next_gate([(40, 0, 0)], (0, 0, 0), []) is None
    assert geometry.through((5, 0, 0), after=1.1) == [(3.5, 0, 0), (6.1, 0, 0)]


def test_a_gate_exit_lies_half_the_hull_and_the_margin_past_the_line(tmp_path):
    from mhseals_nav.yaml_params import rectangle
    half = rectangle()['half_length']
    assert geometry.gate_exit(0.57) == pytest.approx(half + 0.57)
    hull = tmp_path / 'hull.yaml'
    hull.write_text('half_length: 1.0\nhalf_width: 0.5\npadding: 0.1\n')
    out = geometry.through((5, 0, 0), after=geometry.gate_exit(0.57, hull))[-1]
    assert out == pytest.approx((6.57, 0, 0))
    for name in ('nav_channel', 'speed_challenge', 'return_home', 'pair_test', 'follow_path'):
        assert 'gate_exit' not in load_config(name) and load_config(name)['gate_margin'] > 0


def test_a_reachable_route_never_turns_in_place_nor_ends_off_its_way_in():
    """Any route, from any pose: a boat that cannot spin on the spot can drive what goes out.

    A turn on the spot becomes a point ahead on the new heading; an end faced off the way
    in gets a lead-in on its heading. The end's heading and the rest of the route stay.
    """
    import random
    reach = load_config('runner')['reach']
    turn, step = reach['final_turn_max'], reach['turn_step']
    rng = random.Random(7)
    for _ in range(2000):
        pose = (rng.uniform(-5, 5), rng.uniform(-5, 5), rng.uniform(-math.pi, math.pi))
        route = [(rng.uniform(-8, 8), rng.uniform(-8, 8), rng.uniform(-math.pi, math.pi))
                 for _ in range(rng.randint(1, 3))]
        if rng.random() < 0.3:  # a look: the boat's own spot, a new heading
            route = [(*pose[:2], rng.uniform(-math.pi, math.pi))]
        out = geometry.reachable(route, pose, **reach)
        end = out[-1]
        assert end[2] == route[-1][2] and out[:len(route) - 1] == route[:-1]
        if len(route) == 1 and math.dist(pose[:2], route[0][:2]) < step:
            assert out == route or (len(out) == 1 and math.dist(pose[:2], end[:2])
                                    == pytest.approx(step))
            if out == route:
                assert abs(geometry.wrap(end[2] - pose[2])) <= turn
            continue
        before = out[-2] if len(out) > 1 else pose
        assert abs(geometry.wrap(end[2] - geometry.heading(before, end))) <= turn + 1e-9


def test_crossed_means_past_the_line_near_the_middle():
    gate = (10, 0, 0)
    assert geometry.crossed(gate, (11, 0.5, 0)) and not geometry.crossed(gate, (10.2, 0, 0))
    assert not geometry.crossed(gate, (11, 4, 0)) and not geometry.crossed(gate, (9, 0, 0))


def test_unique_spin_and_memory():
    assert geometry.unique([(0, 0), (0.5, 0), (3, 0)]) == [(0, 0), (3, 0)]
    turns = geometry.spin((1, 2, 0), 2)
    assert len(turns) == 8 and turns[-1][2] == pytest.approx(0, abs=1e-9)
    buoy = Track('red', 1, 1, 0.9, None, True, False, 'a')
    moved = Track('red', 1.2, 1, 0.9, None, True, False, 'b')
    memory = tracks.remember([], [buoy], now=0.0)
    memory = tracks.remember(memory, [moved], now=2.0)  # the same buoy, moved
    assert memory == [(moved, 2.0)]
    assert tracks.remember(memory, [], now=4.0) == memory  # a short dropout keeps it
    assert tracks.remember(memory, [], now=8.0) == []
    # Priors are not remembered.
    assert tracks.remember([], [buoy._replace(prior=True)], now=0.0) == []


def test_landmarks_outlive_the_memory_and_a_track_id_replaces_its_own_sighting():
    """The host's side of the tracker contract (MissionHost.tick ``tracks``)."""
    banner = Track('banner_1', 5, 5, 0.9, None, False, False, '7')
    boat = Track('black_target_boat', 0, 0, 0.9, None, False, False, '8')
    memory = tracks.remember([], [banner, boat], now=0.0, horizons={'banner_1': 900.0})
    assert tracks.remember(memory, [], now=600.0, horizons={'banner_1': 900.0}) == [
        (banner, 0.0)]
    # The same tracker id 3 m on is the same object, not a second one left behind.
    far = boat._replace(x=3.0)
    assert tracks.remember(memory, [far], now=1.0) == [(banner, 0.0), (far, 1.0)]


def test_a_light_that_changes_colour_replaces_its_old_colour():
    """A slip light's colours are one object: the new one is not kept beside the old."""
    lights = {'green_light_beacon', 'red_light_beacon'}
    green = Track('green_light_beacon', 3.6, 13.2, 0.9, None, False, False, '4')
    red = Track('red_light_beacon', 3.7, 13.2, 0.9, None, False, False, '5')
    horizons = dict.fromkeys(lights, 900.0)
    memory = tracks.remember([], [green], now=0.0, horizons=horizons, exclusive=lights)
    assert tracks.remember(memory, [red], now=1.0, horizons=horizons,
                           exclusive=lights) == [(red, 1.0)]
    # The tracker still holds the old colour a while: the fresher (more confident) wins.
    stale = green._replace(confidence=0.3)
    assert tracks.remember(memory, [red, stale], now=1.0, horizons=horizons,
                           exclusive=lights) == [(red, 1.0)]
    # Without the group (or apart from it) a label only replaces its own.
    assert len(tracks.remember(memory, [red], now=1.0, horizons=horizons)) == 2
    banner = Track('banner_1', 3.6, 13.0, 0.9, None, False, False, '6')
    assert len(tracks.remember(memory, [banner], now=1.0, exclusive=lights)) == 2


def test_dock_bays_open_toward_the_boat():
    banners = [(10, -5), (10, -3), (10, -1)]
    opening = geometry.dock_axis(banners, (10, -3), (0, 0, 0))
    assert opening == pytest.approx(math.pi)  # the spine runs along y; the boat is at -x
    assert geometry.dock_axis([(10, -3)], (10, -3), (0, -3, 0)) == pytest.approx(math.pi)
    poses = geometry.bay((10, -3), opening)
    assert poses['berth'] == pytest.approx((9.15, -3, 0))  # facing the spine, +x
    assert poses['staging'][:2] == pytest.approx((7, -3))


def test_circle_and_reverse_and_relative():
    poses = geometry.circle((0, 0), 2, 4, clockwise=False, start=(-5, 0))
    assert [tuple(round(v, 6) for v in p[:2]) for p in poses] == [
        (0, -2), (2, 0), (0, 2), (-2, 0)]
    assert poses[0][2] == pytest.approx(0)  # counterclockwise at the bottom faces +x
    assert geometry.circle((0, 0), 2, 4, True, (-5, 0))[0][:2] == pytest.approx((0, 2))
    back = geometry.reverse([(0, 0, 0), (5, 0, 0)])
    assert back == [(5, 0, pytest.approx(math.pi)), (0, 0, pytest.approx(math.pi))]
    route = geometry.relative((1, 1, math.pi / 2), [(2, 0), (2, 3)])
    assert route[0][:2] == pytest.approx((1, 3)) and route[1][:2] == pytest.approx((-2, 3))
    assert geometry.forward((0, 0, math.pi / 2), 3)[:2] == pytest.approx((0, 3))


class Goal:
    def __init__(self, world, route, precise=False, ticks=3, status='SUCCEEDED'):
        self.world, self.route, self.precise = world, route, precise
        self.ticks, self.cancelled, self.status = ticks, False, status
        self.sent, self.arrives = world.get('tick', 0), None  # arrives: even if not SUCCEEDED

    @property
    def done(self):
        # The boat arrives a tick before Nav2 reports success, as it would for real.
        left = self.ticks - (self.world.get('tick', 0) - self.sent)
        if left <= 1 and not self.cancelled and (self.arrives or self.status == 'SUCCEEDED'):
            self.world['pose'] = self.route[-1]
        elif left == 2 and len(self.route) > 1 and not self.cancelled:
            self.world['pose'] = self.route[0]  # on the way, at its first pose
        return left <= 0 or self.cancelled

    def cancel(self):
        self.cancelled = True


class World:
    """Ticks a task tree with a fake Nav2 and scripted object sightings."""

    def __init__(self, task, params):
        py_trees.blackboard.Blackboard.clear()  # one run per process, as for real
        self.state = {'objects': [], 'pose': (0.0, 0.0, 0.0), 'tracks': []}
        self.events, self.goals, self.preempted = [], [], None
        self.use(TREES[task](params))
        self.board = py_trees.blackboard.Client(name='world')
        for key in ('objects', 'tracks', 'pose', 'now', 'home', 'fov', 'coverage'):
            self.board.register_key(key=key, access=py_trees.common.Access.WRITE)
        self.board.home = self.board.coverage = None
        self.board.tracks, self.board.fov = [], (1.9, 20.0)

    def use(self, root):
        self.tree = py_trees.trees.BehaviourTree(root)
        # The routes here are the trees' own: one lead-in and the exit per gate. How a
        # gate is passed (runner.yaml gate_pass) has its own test.
        self.tree.setup(navigator=self, preempt=self.preempt,
                        runner=dict(load_config('runner'), gate_pass=None),
                        report=lambda event, **details: self.events.append((event, details)))

    def hold(self):
        self.holds = getattr(self, 'holds', 0) + 1

    def speed_limit(self, speed):
        self.limits = getattr(self, 'limits', []) + [speed]

    def preempt(self, why):
        """As the runner does: no goal goes out after this, and the run ends."""
        self.preempted = why

    @property
    def closed(self):
        return bool(self.preempted)

    def send(self, route, precise=False, quiet=False, why='', reverse=None):
        if self.preempted:
            return None
        self.goals.append(Goal(self.state, route, precise))
        self.goals[-1].reverse = reverse
        return self.goals[-1]

    def run(self, ticks=400, script=None):
        for tick in range(ticks):
            self.state['tick'] = tick
            if script:
                script(tick, self)
            self.board.objects, self.board.pose, self.board.now = (
                self.state['objects'], self.state['pose'], tick / 10)
            self.board.tracks = [Track(label, x, y, 1.0, None, True, False, '')
                                 for label, x, y in self.state['objects']] + self.state['tracks']
            if self.board.home is None:
                self.board.home = self.state['pose']
            self.tree.tick()
            if self.preempted:
                self.tree.root.stop(py_trees.common.Status.INVALID)
                return 'PREEMPTED'
            if self.tree.root.status in (py_trees.common.Status.SUCCESS,
                                         py_trees.common.Status.FAILURE):
                return self.tree.root.status.name
        return 'RUNNING'

    def names(self):
        # Navigation goals are reported too, but these tests follow the task's own events.
        return [event for event, _ in self.events if event not in ('goal', 'decision')]

    def event(self, name):
        return next(details for event, details in self.events if event == name)


def params(task):
    return load_config(task)  # the runner's strict loader


def gate(x, y, width, red='red_pole_buoy', green='green_pole_buoy'):
    return [(red, x, y + width / 2), (green, x, y - width / 2)]


def test_holding_station_drives_back_against_drift():
    from mhseals_nav.tasks.behaviours import Hold
    world = World('nav_channel', params('nav_channel'))
    world.use(Hold('hold', 30.0, station=1.5))

    def drift(tick, world):  # the current carries the boat while it holds
        x, y, yaw = world.state['pose']
        world.state['pose'] = (x, y + 0.05, yaw)

    assert world.run(script=drift) == 'SUCCESS'  # after the hold
    assert world.goals and all(goal.route[-1][:2] == pytest.approx((0, 0.05))
                               for goal in world.goals)  # back to where it began holding
    assert abs(world.state['pose'][1]) < 2.0
    assert world.holds > 0  # zero velocity between re-goals, not free drift


def test_nav_channel_crosses_both_gates():
    world = World('nav_channel', params('nav_channel'))
    world.state['objects'] = gate(7, 0, 3) + gate(13, 0, 3)
    assert world.run() == 'SUCCESS'
    assert world.names() == ['gate_cleared', 'gate_cleared']
    # One flowing route through both gates: no stop between them.
    assert len(world.goals) == 1
    route = [p[:2] for p in world.goals[0].route]
    assert route == [pytest.approx(p)
                     for p in [(5.5, 0.0), (7 + EXIT, 0.0), (11.5, 0.0), (13 + EXIT, 0.0)]]


def test_nav_channel_chains_a_second_gate_at_the_handbook_spacing():
    # Final handbook 3.2.1: gate 2 stands up to 100 ft (30.48 m) past gate 1 (crane 12-06, seed 0:
    # 27.8 m), past the generic 25 m next-gate horizon.
    world = World('nav_channel', params('nav_channel'))
    world.state['objects'] = gate(7, 0, 2.2) + gate(7 + 30.4, 0, 2.2)
    assert world.run() == 'SUCCESS'
    assert world.names() == ['gate_cleared', 'gate_cleared']
    assert len(world.goals) == 1 and world.goals[0].route[-1][:2] == pytest.approx((37.4 + EXIT, 0))


def test_nav_channel_searches_ahead_for_the_second_gate():
    world = World('nav_channel', params('nav_channel'))
    world.state['objects'] = gate(7, 0, 3)

    def appear(tick, world):
        if len(world.goals) == 2:  # the second gate shows up while searching ahead
            world.state['objects'] = gate(7, 0, 3) + gate(20, 0, 3)

    assert world.run(script=appear) == 'SUCCESS'
    assert world.goals[1].cancelled  # the search leg was preempted by the sighting
    assert world.goals[-1].route[-1][:2] == pytest.approx((20 + EXIT, 0))


def test_follow_path_runs_every_gate_and_reports_the_species_count():
    world = World('follow_path', params('follow_path'))
    world.state['objects'] = (
        gate(5, 0, 2.4, 'red_buoy', 'green_buoy') + gate(10, -2, 2.4, 'red_buoy', 'green_buoy')
        + gate(14.5, -5, 2.4, 'red_buoy', 'green_buoy')
        + [('yellow_buoy', 7.5, 0.5), ('yellow_buoy', 12.5, -2.5), ('yellow_buoy', 12.7, -2.6)])
    assert world.run() == 'SUCCESS'
    assert world.names().count('gate_cleared') == 3
    assert world.event('species_count') == {'count': 2, 'method': 'display'}
    assert world.limits == [params('follow_path')['speed'], 0.0]  # capped, then lifted


class Ticks(py_trees.behaviour.Behaviour if importlib.util.find_spec('py_trees') else object):
    """RUNNING for ``n`` ticks, then SUCCESS."""

    def __init__(self, name, n):
        super().__init__(name)
        self.n, self.left = n, n

    def initialise(self):
        self.left = self.n

    def update(self):
        self.left -= 1
        return py_trees.common.Status.RUNNING if self.left > 0 else py_trees.common.Status.SUCCESS


class Limits:
    def __init__(self):
        self.limits = []

    def speed_limit(self, speed):
        self.limits.append(speed)


def test_a_cap_inside_another_takes_the_lower_and_hands_the_outer_back():
    from mhseals_nav.tasks.behaviours import SpeedCap
    py_trees.blackboard.Blackboard.clear()
    board = py_trees.blackboard.Client(name='world')
    for key in ('pose', 'tracks'):
        board.register_key(key=key, access=py_trees.common.Access.WRITE)
    board.pose, board.tracks = (0.0, 0.0, 0.0), []
    profile = {'speed': 0.6}
    inner = SpeedCap('gate speed', Ticks('gates', 3), 0.25)
    root = SpeedCap('speed profile', py_trees.composites.Sequence(
        'run', memory=True, children=[Ticks('leg', 2), inner, Ticks('home', 4)]),
        lambda board: profile['speed'])
    navigator = Limits()
    tree = py_trees.trees.BehaviourTree(root)
    tree.setup(navigator=navigator)
    for tick in range(12):
        profile['speed'] = 0.4 if tick == 2 else 0.6 if tick < 6 else 0.3
        tree.tick()
        if root.status != py_trees.common.Status.RUNNING:
            break
    assert root.status == py_trees.common.Status.SUCCESS
    # Open 0.6; the gates' 0.25 under it (the outer's dip to 0.4 then changes nothing);
    # the outer again once the gates end; its own change; lifted at the end.
    assert navigator.limits == [0.6, 0.25, 0.6, 0.3, 0.0]


def test_an_override_inside_nested_caps_lifts_the_cap_once():
    from mhseals_nav.tasks.behaviours import SpeedCap
    py_trees.blackboard.Blackboard.clear()
    root = SpeedCap('outer', SpeedCap('inner', Ticks('gates', 10), 0.25), 0.5)
    navigator = Limits()
    tree = py_trees.trees.BehaviourTree(root)
    tree.setup(navigator=navigator)
    tree.tick()
    tree.tick()
    root.stop(py_trees.common.Status.INVALID)
    assert navigator.limits == [0.5, 0.25, 0.0]


PROFILE = {'open': 0.6, 'approach': 0.4, 'near': 0.25, 'approach_m': 10.0, 'near_m': 4.0,
           'ahead_deg': 60.0, 'stale_s': 1.0, 'dwell_s': 3.0, 'dwell_m': 3.0,
           'stop': {'decel_mps2': 0.3, 'latency_s': 1.0, 'margin_m': 2.0, 'detect_m': 15.0}}


def test_the_speed_profile_is_fast_in_open_water_and_slow_on_approach_and_by_buoys():
    from mhseals_nav.tasks import speed

    def at(x, y):
        return speed.segment(PROFILE, (0.0, 0.0, 0.0), [buoy(x, y)])
    assert speed.segment(PROFILE, (0.0, 0.0, 0.0), []) == 0.6
    assert at(12.0, 0.0) == 0.6       # beyond approach_m
    assert at(8.0, 1.0) == 0.4        # ahead within approach_m
    assert at(-8.0, 0.0) == 0.6       # behind: passed
    assert at(0.0, 8.0) == 0.6        # abeam, outside the ahead cone
    assert at(-3.0, 1.0) == 0.25      # near, any side
    profile = speed.Profile(PROFILE)
    assert profile.cap(None, [], 0.0, 0.0) == 0.25  # no pose yet
    assert profile.cap((0.0, 0.0, 0.0), [], 0.0, 0.0) == 0.6  # fresh feed, nothing near


def buoy(x, y):
    return Track('red_buoy', x, y, 1.0, None, True, False, '')


def test_the_speed_profile_is_slowest_when_the_tracker_is_silent():
    from mhseals_nav.tasks import speed
    profile = speed.Profile(PROFILE)
    assert profile.cap((0.0, 0.0, 0.0), [], 0.0, None) == 0.25  # perception never reported
    profile = speed.Profile(PROFILE)
    assert profile.cap((0.0, 0.0, 0.0), [], 10.0, 9.9) == 0.6
    # The last message 1.1 s ago: the first tick past stale_s is at the slowest.
    assert profile.cap((0.5, 0.0, 0.0), [], 11.0, 9.9) == 0.25


def test_the_speed_profile_stays_slow_for_the_dwell_after_a_buoy():
    from mhseals_nav.tasks import speed
    profile = speed.Profile(PROFILE)
    assert profile.cap((0.0, 0.0, 0.0), [buoy(1.0, 1.0)], 0.0, 0.0) == 0.25  # near
    # Passed and out of the tracker: slow for dwell_s and dwell_m, both.
    assert profile.cap((1.0, 0.0, 0.0), [], 1.0, 1.0) == 0.25   # 1 s, 1 m
    assert profile.cap((2.5, 0.0, 0.0), [], 3.5, 3.5) == 0.25   # 3.5 s, 2.5 m
    assert profile.cap((3.1, 0.0, 0.0), [], 3.6, 3.6) == 0.6    # 3.6 s, 3.1 m: open
    # Approach then nothing: held at the approach speed, not the near one.
    assert profile.cap((3.1, 0.0, 0.0), [buoy(11.0, 0.0)], 4.0, 4.0) == 0.4
    assert profile.cap((3.1, 0.0, 1.0), [], 5.0, 5.0) == 0.4
    assert profile.cap((6.2, 0.0, 1.0), [], 7.0, 7.0) == 0.6


@pytest.mark.parametrize('change,error', [
    ({'open': 0.9}, 'ceiling'),                       # above nav2_ceilings.yaml vx_max
    ({'approach': 0.7}, 'near <= approach <= open'),
    ({'near_m': 10.0}, 'near_m < approach_m'),
    ({'stop': {**PROFILE['stop'], 'detect_m': 3.0}}, 'open: 0.6 m/s needs'),  # seen too late
    ({'near_m': 2.0}, 'approach: 0.4 m/s needs'),     # 2 m to stop in
    ({'extra': 1.0}, 'expected keys'),
    ({'near': True}, 'positive finite'),
])
def test_the_speed_profile_refuses_a_speed_over_the_ceiling_or_one_that_cannot_stop(
        change, error):
    from mhseals_nav.tasks import speed
    with pytest.raises(ValueError, match=error):
        speed.load({**PROFILE, **change}, speed.ceiling())
    assert speed.load(dict(PROFILE), speed.ceiling()) == PROFILE
    assert speed.ceiling() == 0.8


def test_the_gate_speed_cap_is_lifted_when_an_override_stops_the_task():
    world = World('follow_path', params('follow_path'))
    world.state['objects'] = gate(5, 0, 2.4, 'red_buoy', 'green_buoy')

    def revoke(tick, world):
        if world.goals:
            world.goals[0].status = 'CANCELED'

    assert world.run(script=revoke) == 'PREEMPTED'
    assert world.limits[-1] == 0.0


def test_docking_skips_the_occupied_bay():
    world = World('docking', params('docking'))
    world.state['objects'] = [('blue_square', 10, -1), ('red_circle', 10, -3),
                              ('blue_square', 10, -5), ('yellow_target_boat', 9.25, -1)]
    assert world.run() == 'SUCCESS'
    berth = next(goal for goal in world.goals if goal.precise)
    assert berth.route[-1] == pytest.approx((8.8, -5, 0))
    assert world.names() == ['docked', 'undocked']
    back = world.goals[-1]
    assert back.route[-1][:2] == pytest.approx((7, -5))  # backed out
    # straight back the bay's length on BackUp, never a planned turn inside the bay
    assert back.reverse == (pytest.approx(1.8), 0.1, 40.0)


def test_docking_drives_out_when_the_back_out_fails():
    world = World('docking', params('docking'))
    world.state['objects'] = [('blue_square', 10, -1), ('red_circle', 10, -3)]

    def stuck(tick, world):
        for goal in world.goals:
            if goal.reverse is not None:
                goal.status = 'ABORTED'  # e.g. no backup plugin or something astern

    assert world.run(script=stuck) == 'SUCCESS'
    backs = [goal for goal in world.goals if goal.reverse is not None]
    # each try is resent back_out_resends times, not runner.yaml's 30, then drives out
    docking = params('docking')
    assert world.goals[-1].reverse is None
    assert len(backs) == docking['back_out_resends'] * (1 + docking['back_out_retries'])
    # and each retry waits back_out_pause, held still, so the costmap can settle
    tries = backs[::docking['back_out_resends']]
    gaps = [b.sent - a.sent for a, b in zip(tries, tries[1:])]
    assert min(gaps) >= docking['back_out_pause'] * 10 and world.holds > 0


def test_a_back_out_cancelled_outside_the_task_preempts_it_without_driving_out():
    world = World('docking', params('docking'))
    world.state['objects'] = [('blue_square', 10, -1), ('red_circle', 10, -3)]

    def revoke(tick, world):
        for goal in world.goals:
            if goal.reverse is not None:
                goal.status = 'CANCELED'  # the TUI's revoke while reversing

    assert world.run(script=revoke) == 'PREEMPTED'
    assert world.goals[-1].reverse is not None  # no retry and no drive out after it
    assert 'undocked' not in world.names()


def test_speed_challenge_circles_the_mark_and_counts_spills_past_the_gate():
    world = World('speed_challenge', dict(params('speed_challenge'), approach=[0, 0, 0]))
    start = gate(5, 0, 2.5, 'red_buoy', 'green_buoy') + [('black_buoy', 2, 3)]
    world.state['objects'] = list(start)

    def mark(tick, world):
        if tick == 5:  # seen while driving on from the gate
            world.state['objects'] = start + [
                ('black_buoy', 12, 1.5), ('black_buoy', 15, -1.5), ('blue_buoy', 20, 0)]

    assert world.run(script=mark) == 'SUCCESS'
    names = world.names()
    assert names.index('speed_started') < names.index('spill_count') < names.index(
        'speed_finished')
    assert world.event('spill_count')['count'] == 2  # the one before the gate is not in the task
    # The lap and the return through the gate are one route: no stop at the mark.
    lap = next(goal.route for goal in world.goals if len(goal.route) == 10)
    assert all(math.dist(p[:2], (20, 0)) == pytest.approx(2.5) for p in lap[:8])
    assert lap[-1][0] < 5 and abs(abs(lap[-1][2]) - math.pi) < 1e-9
    assert world.goals[-1].route is lap
    assert world.goals[0].route == [(0, 0, 0)]  # its approach


def test_return_home_finds_the_black_gate_by_home():
    world = World('return_home', params('return_home'))
    world.board.home = (0.0, 0.0, 0.0)
    world.state['pose'] = (20.0, 0.0, math.pi)
    world.state['objects'] = [('black_buoy', -2.5, 1.6), ('black_buoy', -2.5, -1.6),
                              ('black_buoy', 10, 12.6), ('black_buoy', 14, 9.4)]
    assert world.run() == 'SUCCESS'
    assert world.goals[0].route == [pytest.approx((6, 0, math.pi))]
    assert world.goals[-1].route[-1][:2] == pytest.approx((-2.5 - EXIT, 0))
    assert world.names() == ['gate_cleared', 'returned_home']


def test_mission_skips_a_failed_task_and_still_returns_home():
    settings = {'tasks': ['nav_channel', 'follow_path', 'return_home']}
    for name in settings['tasks']:
        settings[name] = params(name)
    settings['follow_path']['time_limit'] = 3.0  # no path in sight: it times out
    world = World('mission', settings)
    world.state['objects'] = gate(7, 0, 3) + gate(13, 0, 3) + [
        ('black_buoy', -2.5, 1.6), ('black_buoy', -2.5, -1.6)]
    assert world.run(ticks=800) == 'SUCCESS'
    names = world.names()
    assert world.event('stage_skipped')['stage'] == 'follow_path'
    assert names[-2:] == ['returned_home', 'stage_completed']


def test_mission_needs_the_channel():
    settings = {'tasks': ['nav_channel', 'return_home']}
    for name in settings['tasks']:
        settings[name] = params(name)
    settings['nav_channel']['time_limit'] = 2.0
    world = World('mission', settings)
    assert world.run() == 'FAILURE'


def test_mission_never_skips_the_exit_without_a_mandatory_list():
    settings = {'tasks': ['nav_channel', 'return_home']}  # no `mandatory`, no exit_reserve
    for name in settings['tasks']:
        settings[name] = params(name)
    settings['return_home']['time_limit'] = 2.0  # no black gate in sight: it times out
    world = World('mission', settings)
    world.state['objects'] = gate(7, 0, 3) + gate(13, 0, 3)
    assert world.run(ticks=800) == 'FAILURE'
    assert 'stage_skipped' not in world.names()


def test_task_labels_are_detector_or_course_classes():
    from pathlib import Path
    import yaml
    root = Path(__file__).parents[1]
    loaded = yaml.safe_load((root / 'config/custom_object_detection.yaml').read_text())
    classes = loaded.get('/**', {}).get('ros__parameters', loaded)
    detector = {value['label'] for key, value in classes['object_detection'].items()
                if key.startswith('class_')}
    banners = {f'{c}_{s}' for c in ('red', 'green', 'blue')
               for s in ('circle', 'triangle', 'square', 'plus')}
    vessels = {'yellow_target_boat', 'black_target_boat'}
    for task in ('nav_channel', 'follow_path', 'docking', 'speed_challenge',
                 'return_home', 'pair_test', 'circle_test'):
        config = params(task)
        labels = {config[k] for k in ('red', 'green', 'count', 'mark', 'marker', 'banner')
                  if k in config}
        labels |= set(config.get('banners', [])) | set(config.get('vessels', []))
        assert labels <= detector | banners | vessels, (task, labels - detector)


def test_a_task_drives_to_its_approach_first():
    settings = dict(params('docking'), approach=[12.0, -14.0, -1.57])
    world = World('docking', settings)
    world.state['objects'] = [('blue_square', 10, -1), ('red_circle', 10, -3),
                              ('blue_square', 10, -5)]
    assert world.run() == 'SUCCESS'
    assert world.goals[0].route == [(12.0, -14.0, -1.57)]


def test_docking_looks_along_the_dock_when_no_empty_bay_is_in_view():
    world = World('docking', params('docking'))
    occupied = [('blue_square', 10, -1), ('yellow_target_boat', 9.25, -1)]
    world.state['objects'] = list(occupied)

    def turn(tick, world):
        if any(len(goal.route) == 1 and goal.route[0][:2] == world.goals[0].route[-1][:2]
               for goal in world.goals[1:]):  # the sweep shows the rest
            world.state['objects'] = occupied + [('red_circle', 10, -3), ('blue_square', 10, -5)]

    assert world.run(script=turn) == 'SUCCESS'
    berth = next(goal for goal in world.goals if goal.precise)
    assert berth.route[-1][:2] == pytest.approx((8.8, -5))


@pytest.mark.parametrize('swapped', [False, True])
@pytest.mark.parametrize('yaw', [0.0, 1.2, -2.0])
def test_pair_test_crosses_both_ways_and_turns_beyond_the_pair(swapped, yaw):
    settings = params('pair_test')
    world = World('pair_test', settings)
    start = (4, -3, yaw)
    centre = geometry.forward(start, 7)
    sign = -1 if swapped else 1
    dx, dy = -1.5 * math.sin(yaw) * sign, 1.5 * math.cos(yaw) * sign
    world.state.update(pose=start, objects=[
        ('red_pole_buoy', centre[0] + dx, centre[1] + dy),
        ('green_pole_buoy', centre[0] - dx, centre[1] - dy),
    ])
    assert world.run() == 'SUCCESS'
    assert world.names() == ['gate_cleared', 'pair_turned', 'pair_returned']
    outward, clearance, turn, back = [goal.route for goal in world.goals]
    assert outward == [pytest.approx(p) for p in geometry.through(
        centre, after=geometry.gate_exit(settings['gate_margin']))]
    far = geometry.forward(centre, settings['clearance'])
    assert clearance == [pytest.approx(far)]
    assert turn[0][:2] == pytest.approx(far[:2])
    assert math.cos(turn[0][2] - yaw) == pytest.approx(-1)
    assert not world.goals[2].precise  # the turn goes out as a turn while moving
    assert back[0] == pytest.approx(turn[0])
    assert back[-1][:2] == pytest.approx(geometry.forward(centre, -1.5)[:2])


def test_pair_test_remembers_the_pair_after_tracks_disappear():
    world = World('pair_test', params('pair_test'))
    world.state['objects'] = gate(7, 0, 3)

    def disappear(tick, world):
        if world.goals:
            # A different pair appears after the outbound goal was chosen.
            world.state['objects'] = gate(20, 10, 3) if tick % 2 else []

    assert world.run(script=disappear) == 'SUCCESS'
    assert world.goals[-1].route[-1][:2] == pytest.approx((5.5, 0))


@pytest.mark.parametrize('objects', [
    [], [('red_pole_buoy', 7, 1.5)], gate(7, 0, 0.5), gate(7, 0, 12)])
def test_pair_test_fails_after_bounded_search_without_a_valid_pair(objects):
    settings = params('pair_test')
    world = World('pair_test', settings)
    world.state['objects'] = objects
    assert world.run() == 'FAILURE'
    assert not world.names()
    positions = [(0, 0)] + [goal.route[-1][:2] for goal in world.goals]
    distance = sum(math.dist(a, b) for a, b in zip(positions, positions[1:]))
    assert distance == pytest.approx(settings['search_distance'])


@pytest.mark.parametrize('clockwise', [False, True])
def test_circle_test_stages_then_completes_a_lap_and_restores_home(clockwise):
    settings = dict(params('circle_test'), circle_clockwise=clockwise)
    world = World('circle_test', settings)
    home, centre = (2, -4, 0.7), (12, -4)
    world.state.update(pose=home, objects=[('yellow_buoy', *centre)])

    def disappear(tick, world):
        if world.goals:
            world.state['objects'] = []  # survive a camera dropout

    assert world.run(script=disappear) == 'SUCCESS'
    assert world.names() == ['buoy_circled', 'returned_home']
    entry, first, second, returned = [goal.route for goal in world.goals]
    assert entry[0][:2] == pytest.approx((9, -4))
    lap = entry + first + second
    assert len(first) == len(second) == settings['circle_points'] // 2
    assert all(math.dist(p[:2], centre) == pytest.approx(3) for p in lap)
    angles = [geometry.heading(centre, pose) for pose in lap]
    swept = sum(math.remainder(b - a, 2 * math.pi)
                for a, b in zip(angles, angles[1:]))
    assert swept == pytest.approx((-1 if clockwise else 1) * 2 * math.pi)
    assert returned == [home] and not world.goals[-1].precise  # a lead-in, no spin
    assert world.state['pose'] == home


def test_circle_test_keeps_the_origin_from_before_searching():
    world = World('circle_test', params('circle_test'))
    home = (3, -2, 0.3)
    world.state['pose'] = home

    def appear(tick, world):
        if world.state['pose'] != home:
            x, y, _ = geometry.forward(world.state['pose'], 8)
            world.state['objects'] = [('yellow_buoy', x, y)]

    assert world.run(script=appear) == 'SUCCESS'
    assert len(world.goals[0].route) == 1  # one search leg, not stop-and-go steps
    assert world.goals[-1].route == [home]


def test_circle_test_fails_if_search_only_finds_other_buoys():
    settings = params('circle_test')
    world = World('circle_test', settings)
    world.state['objects'] = [('blue_buoy', 8, 0), ('red_pole_buoy', 6, 2)]
    assert world.run() == 'FAILURE'
    assert not world.names()
    assert world.state['pose'][0] == pytest.approx(settings['search_distance'])


@pytest.mark.parametrize('task,goal_index', [
    ('pair_test', 1), ('pair_test', 2), ('pair_test', 3),
    ('circle_test', 0), ('circle_test', 1), ('circle_test', 2),
    ('circle_test', 3),
])
def test_commissioning_nav_failure_prevents_completion(task, goal_index):
    world = World(task, params(task))
    world.state['objects'] = gate(7, 0, 3) + [('yellow_buoy', 12, 0)]

    def abort(tick, world):
        if len(world.goals) > goal_index:
            world.goals[goal_index].status = 'CANCELED'  # not the task's: an override

    assert world.run(script=abort) == 'PREEMPTED'
    assert len(world.goals) == goal_index + 1
    completion = 'pair_returned' if task == 'pair_test' else 'returned_home'
    assert completion not in world.names()


@pytest.mark.parametrize('task', ['pair_test', 'circle_test'])
def test_commissioning_tasks_cancel_navigation_when_stopped(task):
    world = World(task, params(task))
    world.state['objects'] = gate(7, 0, 3) + [('yellow_buoy', 12, 0)]
    assert world.run(ticks=1) == 'RUNNING'
    world.tree.root.stop(py_trees.common.Status.INVALID)
    assert world.goals[-1].cancelled


# Audit fixes: failure handling, lost tracks, partial detections, retries, flow.

def test_crossing_between_ticks_counts():
    gate = (10, 0, 0)
    assert geometry.crossed(gate, (11, 3.5, 0), previous=(9, -1, 0))  # met the line at 1.25
    assert not geometry.crossed(gate, (11, 6, 0), previous=(9, 5, 0))  # passed beside it


def test_gate_run_retries_an_aborted_gate_and_keeps_a_lost_gate():
    world = World('nav_channel', params('nav_channel'))
    world.state['objects'] = gate(7, 0, 3) + gate(13, 0, 3)

    def trouble(tick, world):
        if len(world.goals) == 1:
            world.goals[0].status = 'ABORTED'  # Nav2 gives up once
            world.goals[0].ticks = 20
        if len(world.goals) == 2:
            world.state['objects'] = []  # and the tracks drop out

    assert world.run(script=trouble) == 'SUCCESS'
    assert world.names() == ['gate_cleared', 'gate_cleared']
    assert ('decision', {'kind': 'retry', 'reason': 'gate 1 aborted: retry'}) in world.events
    assert world.goals[1].route[-1][:2] == pytest.approx((13 + EXIT, 0))


def test_gate_run_gives_up_after_its_retries():
    world = World('nav_channel', params('nav_channel'))
    world.state['objects'] = gate(7, 0, 3)

    def abort(tick, world):
        for goal in world.goals:
            goal.status, goal.ticks = 'ABORTED', 20  # never reaches the gate

    assert world.run(script=abort) == 'FAILURE'
    assert sum(1 for e, d in world.events if d.get('kind') == 'retry') == 2


def test_channel_with_one_colour_in_view_searches_instead_of_waiting():
    world = World('nav_channel', params('nav_channel'))
    world.state['objects'] = [('red_pole_buoy', 7, 1.5)]

    def green(tick, world):
        if len(world.goals) == 2:  # the search turned the camera onto the green pole
            world.state['objects'] = gate(7, 0, 3) + gate(13, 0, 3)

    assert world.run(script=green) == 'SUCCESS'
    assert world.goals[0].route[-1][:2] != pytest.approx((0, 0))  # it moved to look
    assert world.names() == ['gate_cleared', 'gate_cleared']


def test_mission_retries_a_failed_task_then_skips_it_with_reasons():
    settings = {'tasks': ['nav_channel', 'docking', 'return_home']}
    for name in settings['tasks']:
        settings[name] = params(name)
    settings['docking'].update(attempts=2, search={'enable': NO_SEARCH})
    world = World('mission', settings)
    world.state['objects'] = gate(7, 0, 3) + gate(13, 0, 3) + [
        ('black_buoy', -2.5, 1.6), ('black_buoy', -2.5, -1.6)]
    assert world.run(ticks=1500) == 'SUCCESS'
    failed = [d for e, d in world.events if e == 'stage_failed']
    assert [d['attempt'] for d in failed] == [1, 2]
    reasons = [d['reason'] for e, d in world.events if e == 'decision']
    assert 'docking failed: attempt 2' in reasons
    assert 'docking failed 2x: giving up' in reasons
    assert 'skipping docking: on to return_home' in reasons
    assert all(len(r) <= 60 for r in reasons)


def test_berth_counts_when_nav2_gives_up_inside_the_bay_and_keeps_station():
    world = World('docking', params('docking'))
    world.state['objects'] = [('blue_square', 10, -1), ('red_circle', 10, -3),
                              ('blue_square', 10, -5)]

    def stubborn(tick, world):
        for goal in world.goals:
            if goal.precise:
                goal.status, goal.arrives = 'ABORTED', True  # waves upset the stopped checker
        docked = any(e == 'docked' for e, _ in world.events)
        if docked and not any(e == 'undocked' for e, _ in world.events):
            x, y, yaw = world.state['pose']
            world.state['pose'] = (x - 0.1, y, yaw)  # wind pushes it out

    assert world.run(script=stubborn) == 'SUCCESS'
    assert world.names() == ['docked', 'undocked']
    berth = next(goal.route[-1] for goal in world.goals if goal.precise)
    back = [goal for goal in world.goals if goal.route == [pytest.approx(berth)]]
    assert len(back) >= 2 and all(goal.precise for goal in back)  # drove back in, precisely
    assert world.holds > 0  # and otherwise held zero velocity


def test_the_dock_hold_re_drives_well_outside_the_precise_goal_tolerance():
    """Arriving within the checker's tolerance must leave drift room before a re-goal."""
    import yaml
    from pathlib import Path
    nav2 = yaml.safe_load((Path(__file__).parents[1] / 'config/nav2_params.yaml').read_text())
    checker = nav2['controller_server']['ros__parameters']['precise_goal_checker']
    docking = params('docking')
    assert docking['hold_precise']
    assert docking['hold_redrive'] - checker['xy_goal_tolerance'] >= 0.3 - 1e-9


def test_spin_report_turns_one_quarter_goal_at_a_time():
    settings = dict(params('follow_path'), report='spin')
    world = World('follow_path', settings)
    world.state['objects'] = gate(5, 0, 2.4, 'red_buoy', 'green_buoy') + [
        ('yellow_buoy', 7.5, 0.5)]
    assert world.run() == 'SUCCESS'
    turns = [goal.route for goal in world.goals if len(goal.route) == 1
             and goal.route[0][:2] == pytest.approx(world.state['pose'][:2])]
    assert len(turns) >= 4  # four quarter turns for one buoy


def test_a_task_approach_is_its_own_and_does_not_leak_to_the_next():
    settings = {'tasks': ['nav_channel', 'docking', 'speed_challenge']}
    for name in settings['tasks']:
        settings[name] = params(name)
    settings['docking'].update(approach=[10.0, -5.0, 0.0],
                               search={'enable': NO_SEARCH})  # nothing there: skipped
    world = World('mission', settings)
    speed = gate(20, 11, 2.5, 'red_buoy', 'green_buoy') + [('blue_buoy', 36, 11)]
    world.state['objects'] = gate(7, 0, 3) + gate(13, 0, 3) + speed
    world.run(ticks=1500)
    assert 'speed_started' in world.names()  # its gate was not filtered by the dock's area


def test_recognised_task_is_approached_without_a_layout():
    from mhseals_nav.tasks.plans import PlanHypothesis
    world = World('nav_channel', params('nav_channel'))
    world.board.register_key(key='hypotheses', access=py_trees.common.Access.WRITE)
    world.board.hypotheses = [{'type': 'dock', 'state': 'confirmed', 'confidence': 0.9,
                               'pose': [12.0, -20.0, -math.pi / 2]}]
    world.tree = py_trees.trees.BehaviourTree(PlanHypothesis('dock', 'view', 'dock'))
    world.tree.setup(navigator=world, report=lambda event, **details: None)
    world.board.register_key(key='view', access=py_trees.common.Access.READ)
    assert world.run(ticks=2) == 'SUCCESS'
    assert world.board.view == [pytest.approx((12.0, -14.0, -math.pi / 2))]


def test_a_replanned_gate_route_never_turns_back_to_a_passed_lead_in():
    world = World('nav_channel', params('nav_channel'))
    world.state.update(pose=(6.5, 0.0, 0.0), objects=gate(7, 0, 3) + gate(13, 0, 3))
    world.run(ticks=1)
    assert world.goals[0].route[0][:2] == pytest.approx((7 + EXIT, 0))  # not back to 5.5
    # Passed as runner.yaml has it (a centre pose too): still nothing behind the boat.
    world = World('nav_channel', params('nav_channel'))
    world.tree.setup(navigator=world, preempt=world.preempt, report=lambda e, **d: None)
    world.state.update(pose=(6.5, 0.0, 0.0), objects=gate(7, 0, 3) + gate(13, 0, 3))
    world.run(ticks=1)
    assert all(p[0] >= 6.5 for p in world.goals[0].route)


def test_conditions_gate_precise_tasks_and_catch_a_weak_thruster():
    from mhseals_nav.tasks.conditions import Conditions
    c = Conditions()
    assert c.precise() is None  # nothing known: never blocks
    c.fix = 5
    assert c.precise() is None  # float: dock from perception
    c.fix = 4
    assert 'GPS fix 4' in c.precise()
    c = Conditions({'float_policy': 'skip'})
    c.fix = 5
    assert c.precise()
    c = Conditions()
    for t in range(12):
        c.drift(0.5, float(t))
    assert 'drift' in c.precise()
    c.drift(0.1, 12.0)
    assert c.precise() is None
    for t in range(7):  # off the command while saturated
        c.tracking((0.4, 0.0), (0.1, 0.0), (1.0, 0.0, 0.2), float(t))
    assert c.thrusters()
    c.tracking((0.4, 0.0), (0.1, 0.0), (0.5, 0.0, 0.2), 8.0)  # not saturated: just slow
    assert c.thrusters() is None


def test_mission_skips_docking_without_rtk_and_aborts_a_task_on_weak_thrusters():
    from mhseals_nav.tasks.conditions import Conditions
    settings = {'tasks': ['nav_channel', 'docking', 'return_home']}
    for name in settings['tasks']:
        settings[name] = params(name)
    world = World('mission', settings)
    world.board.register_key(key='conditions', access=py_trees.common.Access.WRITE)
    world.board.conditions = conditions = Conditions()
    conditions.fix = 3
    world.state['objects'] = gate(7, 0, 3) + gate(13, 0, 3) + [
        ('blue_square', 10, -5), ('black_buoy', -2.5, 1.6), ('black_buoy', -2.5, -1.6)]
    assert world.run(ticks=1500) == 'SUCCESS'
    assert 'docked' not in world.names()
    reasons = [d['reason'] for e, d in world.events if e == 'decision']
    assert 'no-go: GPS fix 3 < 6' in reasons

    world = World('mission', settings)
    world.board.register_key(key='conditions', access=py_trees.common.Access.WRITE)
    world.board.conditions = conditions = Conditions()
    world.state['objects'] = gate(7, 0, 3) + gate(13, 0, 3)

    def weaken(tick, world):
        conditions.weak_s = 6.0 if tick > 0 else 0.0

    assert world.run(ticks=60, script=weaken) == 'FAILURE'  # the channel is mandatory
    assert 'no-go: thrusters saturate, velocity off' in [
        d['reason'] for e, d in world.events if e == 'decision']
    assert world.goals and all(goal.cancelled for goal in world.goals)  # stopped at once
    assert 'gate_cleared' not in world.names()


def mission_retrying_the_channel():
    settings = {'tasks': ['nav_channel', 'return_home']}
    for name in settings['tasks']:
        settings[name] = params(name)
    settings['nav_channel']['attempts'] = 2
    world = World('mission', settings)
    world.state['objects'] = gate(7, 0, 3) + gate(13, 0, 3)
    return world


def searching(*strategies, tracks=()):
    """Return a world searching with only ``strategies``, the next ready to carry on."""
    from mhseals_nav.tasks import search
    world = World('nav_channel', params('nav_channel'))
    world.use(search.search('find', ('red_pole_buoy',), search.load_config({'enable': {
        key: key in strategies for key in ('priors', 'scan', 'next_view', 'sweep')}})))
    world.state['tracks'] = list(tracks)
    return world


def reporting_a_spin():
    from mhseals_nav.tasks.behaviours import ReportCount
    world = World('nav_channel', params('nav_channel'))
    world.board.register_key(key='count', access=py_trees.common.Access.WRITE)
    world.board.count = 2
    world.use(ReportCount('report', 'count', 'species_count', spin=True))
    return world


def holding_station():
    from mhseals_nav.tasks.behaviours import Hold
    world = World('docking', params('docking'))
    world.use(Hold('hold', 30.0, station=0.5))
    world.state['pose'] = (0.0, 0.0, 0.0)

    def drift(tick, world):
        if not world.goals:
            x, y, yaw = world.state['pose']
            world.state['pose'] = (x, y + 0.1, yaw)
    return world, drift


@pytest.mark.parametrize('scenario', [
    lambda: World('docking', dict(params('docking'), approach=[12.0, -14.0, -1.57])),
    mission_retrying_the_channel,
    lambda: searching('priors', 'scan', tracks=[
        Track('red_pole_buoy', 20.0, 5.0, 0.3, None, True, True, 'p')]),
    lambda: searching('scan', 'next_view'),
    lambda: searching('next_view', 'sweep'),
    reporting_a_spin,
    holding_station,
], ids=['approach', 'attempts', 'priors', 'scan', 'next_view', 'report_count', 'keep_station'])
def test_a_goal_cancelled_outside_the_task_preempts_it(scenario):
    """Treat a CANCELED the task never asked for as an override (the TUI's revoke).

    Nothing carries on, retries, or sends another goal.
    """
    world, script = scenario(), None
    if isinstance(world, tuple):
        world, script = world

    def revoke(tick, world):
        if script:
            script(tick, world)
        if world.goals:
            world.goals[0].status = 'CANCELED'

    assert world.run(script=revoke) == 'PREEMPTED'
    assert world.preempted and len(world.goals) == 1
    assert 'stage_failed' not in world.names()


def test_gate_reach_and_goal_resends_come_from_yaml():
    from mhseals_nav.tasks import load_config
    from mhseals_nav.tasks.conditions import Conditions
    world = World('nav_channel', dict(params('nav_channel'), first_gate_radius=5.0))
    world.state['objects'] = gate(7, 0, 3)  # 7 m off: beyond the first gate's reach
    world.run(ticks=1)
    assert world.goals and world.goals[0].route[-1][:2] != pytest.approx((8.1, 0))
    driver, _ = replacing_driver([False])
    assert driver.limits == load_config('runner') and driver.limits['goal_retries'] > 0
    assert Conditions().cfg == load_config('mission')['conditions']


def replacing_driver(refuse, driver=None):
    """Return a Driver on a fake Nav2; ``refuse`` (a one-item list) rejects goals sent."""
    from types import SimpleNamespace
    from mhseals_nav.tasks.behaviours import Hold
    goals = []

    def send(route, precise=False, quiet=False, why='', reverse=None):
        goal = SimpleNamespace(route=route, done=refuse[0], cancelled=False, reverse=reverse,
                               status='REJECTED' if refuse[0] else None)
        goal.cancel = lambda: setattr(goal, 'cancelled', True)
        goals.append(goal)
        return goal

    driver = driver or Hold('drive', 10.0)  # any Driver
    driver.setup(navigator=SimpleNamespace(send=send), report=None)
    driver.board = SimpleNamespace(now=0.0, pose=(0.0, 0.0, 0.0), exists=lambda key: False)
    driver.initialise()
    driver.drive([(0, 0, 0), (5, 0, 0)])
    assert driver.driving() == 'RUNNING' and len(goals) == 1
    return driver, goals


def test_a_replaced_goal_is_cancelled_when_its_replacement_is_rejected():
    refuse = [False]
    driver, goals = replacing_driver(refuse)
    refuse[0] = True  # Nav2 refuses the new route on every resend
    driver.drive([(0, 0, 0), (9, 0, 0)])
    assert driver.driving() == 'REJECTED' and len(goals) > 2
    assert goals[0].cancelled  # the old route does not drive on alone


def test_a_replaced_goal_is_cancelled_when_driving_stops_mid_handover():
    driver, goals = replacing_driver([False])
    driver.drive([(0, 0, 0), (9, 0, 0)])  # same action: the running goal is not cancelled
    assert len(goals) == 2 and not goals[0].cancelled
    driver.stop_driving()  # an override while the replacement is in flight
    assert goals[0].cancelled and goals[1].cancelled


def test_a_success_at_once_far_from_the_end_is_the_preempted_goal_s_and_resent():
    """Nav2 can end a preempting goal with the old one's "Reached the goal" (sim lap)."""
    driver, goals = replacing_driver([False])
    goals[0].done, goals[0].status = True, 'SUCCEEDED'  # 5 m short, at once
    assert driver.driving() == 'RUNNING' and len(goals) == 2
    driver.board.pose = (4.5, 0.0, 0.0)  # a real arrival within tolerance counts
    goals[1].done, goals[1].status = True, 'SUCCEEDED'
    assert driver.driving() == 'SUCCEEDED' and len(goals) == 2


def test_a_replaced_back_out_is_kept_and_cancelled_when_driving_stops():
    from mhseals_nav.tasks.behaviours import BackOut
    back_out = BackOut('back out', 'bay_staging', 0.1, 40.0, 2, 2.0)
    driver, goals = replacing_driver([False], back_out)
    driver.drive([(-2, 0, 0)])
    assert len(goals) == 2 and all(goal.reverse for goal in goals)
    assert not goals[0].cancelled and goals[0] in driver.superseded
    driver.stop_driving()
    assert goals[0].cancelled and goals[1].cancelled


def test_drift_never_aborts_a_dock_under_way():
    from mhseals_nav.tasks.conditions import Conditions
    settings = {'tasks': ['nav_channel', 'docking']}
    for name in settings['tasks']:
        settings[name] = params(name)
    world = World('mission', settings)
    world.board.register_key(key='conditions', access=py_trees.common.Access.WRITE)
    world.board.conditions = conditions = Conditions()
    world.state['objects'] = gate(7, 0, 3) + gate(13, 0, 3) + [
        ('blue_square', 10, -1), ('red_circle', 10, -3), ('blue_square', 10, -5)]

    def drift(tick, world):  # drift rises once the dock is under way
        if any(e == 'docked' for e, _ in world.events):
            conditions.drift_s = 60.0

    assert world.run(script=drift) == 'SUCCESS'
    assert world.names()[-2:] == ['undocked', 'stage_completed']


def test_offset_gates_get_a_mid_point_so_the_corner_is_not_cut():
    path = params('follow_path')
    route = geometry.chain([(19, 0, 0), (24, -2, 0), (30, -2, 0)], path['corner_side'],
                           1.1)
    assert route[1][2] == pytest.approx(route[2][2])  # the exit already faces the leg
    assert route[2] == pytest.approx((21.3, -1.0, geometry.heading((20.1, 0), (22.5, -2))))
    assert len(route) == 7  # no mid-point between the two gates in line


def test_the_speed_indicator_is_read_between_the_gate_and_the_mark_when_planned():
    from mhseals_nav.tasks.behaviours import ReadColour
    from mhseals_nav.tasks.plans import PlanCircle
    from py_trees.composites import Sequence
    py_trees.blackboard.Blackboard.clear()
    board = py_trees.blackboard.Client(name='world')
    for key in ('objects', 'pose', 'now', 'speed_gate', 'speed_colour'):
        board.register_key(key=key, access=py_trees.common.Access.WRITE)
    board.pose, board.now, board.speed_gate = (5.0, 0.0, 0.0), 0.0, [(5.0, 0.0, 0.0)]
    # A green light off another task, a red one on the way to the mark.
    board.objects = [('yellow_buoy', 20.0, 0.0), ('red_light_buoy', 12.0, 1.0),
                     ('green_light_buoy', 12.0, 20.0)]
    decisions = []
    tree = py_trees.trees.BehaviourTree(Sequence('lap', memory=True, children=[
        ReadColour('read', 'speed_colour', {'red_light_buoy': 'red',
                                            'green_light_buoy': 'green'},
                   'speed_gate', ('yellow_buoy',)),
        PlanCircle('plan', 'circle', ('yellow_buoy',), 2.5, False,
                   direction=('speed_colour', {'red': False, 'green': True}))]))
    tree.setup(report=lambda event, **d: decisions.append(d.get('reason')))
    tree.tick()
    assert tree.root.status == py_trees.common.Status.SUCCESS
    assert board.speed_colour == 'red' and 'red indicator: counter-clockwise' in decisions
    board.objects = board.objects[:1] + board.objects[2:]  # none in reach: the default way
    tree.tick()
    assert board.speed_colour is None and 'no indicator read: the default way' in decisions


def test_the_budget_keeps_the_most_points_per_second_that_fit():
    from mhseals_nav.tasks import budget
    rows = [{'name': 'path', 'points': 1000, 'expected_s': 400},
            {'name': 'dock', 'points': 450, 'expected_s': 240},
            {'name': 'speed', 'points': 600, 'expected_s': 240},
            {'name': 'drop', 'points': 600, 'expected_s': 300, 'needs': ['water_gun', 'balls']}]
    off = {'water_gun': False, 'balls': False}
    assert budget.choose(2000, rows, off) == {'path', 'dock', 'speed'}
    assert budget.choose(700, rows, off) == {'path', 'speed'}
    assert budget.fits('dock', 700, rows[1:], off) == (True, 'dock fits: 700 s left')
    assert budget.fits('dock', 300, rows[1:], off)[0] is False  # speed is worth more
    assert budget.fits('drop', 2000, rows[3:], off) == (
        False, 'drop: capability off (water_gun, balls)')
    # One actuator fitted is enough for its points to count.
    assert budget.choose(2000, rows, {'water_gun': True}) == {'path', 'dock', 'speed', 'drop'}


def test_a_deadline_is_cut_to_the_budget_written_before_it_starts():
    from mhseals_nav.tasks.behaviours import Deadline
    from py_trees.behaviours import Running
    py_trees.blackboard.Blackboard.clear()
    board = py_trees.blackboard.Client(name='world')
    for key in ('now', 'task_budget_s'):
        board.register_key(key=key, access=py_trees.common.Access.WRITE)
    board.now, board.task_budget_s = 0.0, 5.0
    tree = py_trees.trees.BehaviourTree(Deadline('time', Running(), 60.0, 'task_budget_s'))
    tree.tick()
    board.now = 6.0
    tree.tick()
    assert tree.root.status == py_trees.common.Status.FAILURE
    assert tree.root.feedback_message == 'over 5 s'


def test_an_agenda_tasks_budget_is_the_plans_and_keeps_the_no_points_reasons():
    from mhseals_nav.tasks.trees.mission import Budget
    py_trees.blackboard.Blackboard.clear()
    board = py_trees.blackboard.Client(name='world')
    for key in ('now', 'mission_started', 'plan'):
        board.register_key(key=key, access=py_trees.common.Access.WRITE)
    rows = [{'name': 'dock', 'points': 450.0, 'expected_s': 300.0, 'needs': []},
            {'name': 'drop', 'points': 600.0, 'expected_s': 100.0, 'needs': ['water_gun']},
            {'name': 'nil', 'points': 0.0, 'expected_s': 10.0, 'needs': []}]

    def verdict(task, plan, planned=True):
        board.now, board.mission_started, board.plan = 500.0, 0.0, plan
        leaf = Budget('budget', task, rows, 720.0, 240.0, {}, 'limit', planned)
        tree = py_trees.trees.BehaviourTree(leaf)
        tree.setup(report=lambda event, **details: None)
        tree.tick()
        limit = py_trees.blackboard.Blackboard.get('/limit')
        return leaf.status.name, leaf.feedback_message, limit

    # 720 - 500 - 240 leaves no time for 300 s: the plan's own reserve (120 s) does.
    # A planned task's expected_s (300 s) is not checked here: the plan (layout.plan)
    # already kept the task only if its own cost from where the boat is (travel, search
    # of the guess's spread, service_s) and the exit's reserve after it fit the time
    # left. expected_s is the fixed-order estimate, for a task with no plan or no guess.
    assert verdict('dock', {'dock': 120.0}) == ('SUCCESS', '', 100.0)
    assert verdict('dock', {'dock': 120.0}, planned=False)[:2] == (
        'FAILURE', 'no time for dock: -20 s left')
    assert verdict('dock', {}) == ('FAILURE', 'no time for dock: -20 s left', 0.0)
    assert verdict('drop', {'drop': 120.0})[:2] == (
        'FAILURE', 'drop: capability off (water_gun)')
    assert verdict('nil', {'nil': 120.0})[:2] == ('FAILURE', 'nil: no points')


def speed_board(keys):
    py_trees.blackboard.Blackboard.clear()
    board = py_trees.blackboard.Client(name='world')
    for key in ('objects', 'tracks', 'pose', 'now', 'home', *keys):
        board.register_key(key=key, access=py_trees.common.Access.WRITE)
    board.objects, board.tracks, board.pose, board.now, board.home = [], [], None, 0.0, None
    return board


def tick_once(root):
    tree = py_trees.trees.BehaviourTree(root)
    tree.setup(report=lambda event, **details: None)
    tree.tick()
    return tree.root.status


def test_the_speed_gate_counts_only_inside_its_region_and_not_cleared():
    from mhseals_nav.tasks.trees.speed_challenge import GateNear
    board = speed_board(('speed_mark', 'path', 'channel'))
    gate = {'with': ('red_buoy', 'green_buoy'), 'gate': 8.0,
            'exclude': ('path', 'channel'), 'exclude_radius': 3.0}
    regions = [{'box': [[15.0, 10.0], [80.0, 60.0]], 'mirror': True}]
    banner = Track('banner_1', 10.0, 20.0, 0.9, None, True, False, 'b')  # side: port

    def near(x, y, cleared=()):
        board.tracks = [banner, Track('red_buoy', x, y - 2.0, 0.9, None, True, False, 'r'),
                        Track('green_buoy', x, y + 2.0, 0.9, None, True, False, 'g')]
        board.speed_mark, board.path, board.channel = [(x + 1.0, y, 0.0)], list(cleared), []
        return tick_once(GateNear('gate seen', 'speed_mark', gate, 15.0, regions,
                                  ('banner_1',))).name

    assert near(40.0, 30.0) == 'SUCCESS'  # in the port region, beside the mark
    assert near(5.0, 0.0) == 'FAILURE'  # outside the region (the channel's look-alike)
    assert near(40.0, -30.0) == 'FAILURE'  # the mirrored box, but the course is port
    assert near(40.0, 30.0, cleared=[(40.0, 30.0, 0.0)]) == 'FAILURE'  # debris cleared


def test_the_speed_mark_is_re_placed_by_a_closer_sighting_and_kept_when_unseen():
    from mhseals_nav.tasks.plans import PlanView
    from py_trees.decorators import FailureIsSuccess
    board = speed_board(('speed_mark',))
    board.speed_mark = [(30.0, 0.0, 0.0)]  # placed from the start, 30 m off

    def refresh():
        return tick_once(FailureIsSuccess(name='where the mark is now', child=PlanView(
            'where the mark is now', 'speed_mark', 'yellow_buoy', standoff=0.0))).name

    board.pose, board.objects = (25.0, 0.0, 0.0), [('yellow_buoy', 28.5, 1.0)]
    assert refresh() == 'SUCCESS'
    assert board.speed_mark[0][:2] == pytest.approx((28.5, 1.0))
    board.objects = []  # out of view now: the last place stands, and the run goes on
    assert refresh() == 'SUCCESS'
    assert board.speed_mark[0][:2] == pytest.approx((28.5, 1.0))


class FakeGun:
    def __init__(self, outcome):
        self.outcome, self.started, self.stopped = outcome, None, 0

    def available(self):
        return True

    def start(self, target):
        self.started = target

    def state(self):
        return self.outcome

    def stop(self):
        self.stopped += 1


@pytest.mark.parametrize('fitted, outcome, status', [
    (False, None, 'FAILURE'), (True, 'HIT', 'SUCCESS'), (True, 'UNVERIFIED', 'SUCCESS'),
    (True, 'FAILED', 'FAILURE')])
def test_deliver_needs_a_fitted_actuator_and_stops_it(fitted, outcome, status):
    from mhseals_nav.tasks import actuators
    from mhseals_nav.tasks.behaviours import Deliver
    py_trees.blackboard.Blackboard.clear()
    board = py_trees.blackboard.Client(name='world')
    for key in ('objects', 'pose', 'now'):
        board.register_key(key=key, access=py_trees.common.Access.WRITE)
    board.objects, board.pose, board.now = [('yellow_target_boat', 3.0, 0.0)], (0, 0, 0), 0.0
    gun = FakeGun(outcome)
    events = []
    tree = py_trees.trees.BehaviourTree(Deliver('deliver', 'water_gun', ('yellow_target_boat',)))
    tree.setup(actuators=actuators.fitted({'water_gun': fitted}, {'water_gun': gun}),
               report=lambda event, **d: events.append((event, d)))
    tree.tick()
    assert tree.root.status.name == status
    if not fitted:
        assert gun.started is None and tree.root.feedback_message == 'capability off: water_gun'
    else:
        assert gun.started == ('yellow_target_boat', 3.0, 0.0) and gun.stopped == 1
        assert bool(events) == (status == 'SUCCESS')
        if events:
            assert events[0][1]['verified'] == (outcome == 'HIT')


@pytest.mark.parametrize('zone, buoy', [(1, (50.0, 56.0)), (2, (4.0, 26.0))])
def test_the_harbor_alert_goes_to_its_zone_s_buoy_not_the_look_alike(zone, buoy):
    world = World('harbor_alert', params('harbor_alert'))
    world.board.register_key(key='alert_zone', access=py_trees.common.Access.WRITE)
    world.board.alert_zone = zone
    world.state['pose'] = (20.0, 20.0, 0.0)
    world.state['objects'] = [('yellow_buoy', 4.0, 26.0), ('yellow_buoy', 50.0, 56.0),
                              ('red_buoy', 47.0, 40.0), ('green_buoy', 49.0, 40.0)]
    assert world.run() == 'SUCCESS'
    assert math.dist(world.goals[0].route[-1][:2], buoy) == pytest.approx(2.0)
    assert world.names()[-1] == 'alert_zone_reached'


def test_the_supply_drop_tries_nothing_while_no_actuator_is_fitted():
    world = World('supply_drop', dict(params('supply_drop'), capabilities={}))
    world.state['objects'] = [('yellow_target_boat', 3.0, 0.0)]
    assert world.run() == 'FAILURE' and world.goals == []


def test_a_gate_search_with_no_unexplored_bearing_ends_instead_of_raising():
    from mhseals_nav.tasks.behaviours import GateRun

    class Seen:  # every bearing near the course already looked at
        def bearing_gaps(self, *args):
            return None

    world = World('nav_channel', params('nav_channel'))
    world.use(GateRun('channel', 'channel', 'red_pole_buoy', 'green_pole_buoy', gates=2,
                      search=10.0, step=5.0, first_radius=10.0, exit_after=1.1))
    world.board.coverage = Seen()
    # Looks and legs both count against the search distance: once it is spent with a
    # coverage look still owed, the run ends (it raised AttributeError on int.pop).
    assert world.run() == 'FAILURE'
    assert [goal.route[-1][:2] for goal in world.goals] == [pytest.approx((5, 0))]


def test_circling_takes_only_a_trusted_buoy_and_a_setting_changes_it_for_one_run():
    """A ghost of the class (weak score, few hits) is never circled; ``--set`` picks the class.

    ``--set mark=red_buoy`` circles the real red ball, counter-clockwise by default, and
    ends on the start heading without a precise turn on the spot; an unknown key is refused.
    """
    from mhseals_nav.tasks.params import load_params, setting
    params = load_params('circle_test')
    for assignment in ('mark=red_buoy', 'circle_radius=3', 'circle_clockwise=false'):
        params = setting(params, assignment)
    assert (params['mark'], params['circle_radius'], params['circle_clockwise']) == (
        'red_buoy', 3, False)
    with pytest.raises(KeyError):
        setting(params, 'radius=3')
    ghost = Track('red_buoy', 6.0, 0.0, 0.9, 0.3, True, False, '1', 0.3, 40)
    real = Track('red_buoy', 9.0, 2.0, 0.9, 0.3, True, False, '2', 0.8, 40)
    young = Track('red_buoy', 5.0, -1.0, 0.9, 0.3, True, False, '3', 0.9, 2)
    py_trees.blackboard.Blackboard.clear()
    tree = TREES['circle_test'](params)
    tree.setup_with_descendants()
    client = py_trees.blackboard.Client(name='test')
    for key in ('objects', 'tracks', 'pose', 'now', 'home', 'fov', 'coverage'):
        client.register_key(key=key, access=py_trees.common.Access.WRITE)
    tracks = [ghost, real, young]
    client.objects = tracks_objects = [(t.label, t.x, t.y) for t in tracks]
    client.tracks, client.pose, client.now = tracks, (0.0, 0.0, 0.0), 0.0
    client.home = client.fov = client.coverage = None
    assert tracks_objects
    for _ in range(3):
        tree.tick_once()
    assert py_trees.blackboard.Blackboard.get('/yellow_circle_at') == (9.0, 2.0)
    precise = [n for n in tree.iterate() if getattr(n, 'precise', False)]
    assert not precise


def test_offset_gates_are_each_met_lined_up_on_their_normal():
    """The 2026 debris channel (crane seed 1): gates stepping 0.6-2.2 m sideways every 5 m.

    Each gate gets a pre-gate on its normal (before_m, or back_frac of the way back to the
    last exit) and its centre, both facing through it, so the last leg into every gate
    runs along its normal; only a first gate the boat already faces goes without one.
    """
    passing = load_config('runner')['gate_pass']
    gates = [(31.464, 1.01, -0.0355), (36.718, 0.418, -0.1892), (41.819, -0.973, -0.3429),
             (46.647, -3.128, -0.4967), (51.089, -5.996, -0.6505)]
    route = geometry.chain(gates, 1.0, EXIT, passing, start=(20.0, 6.0, 0.0))
    for index, gate in enumerate(gates):
        at = route.index(gate)
        pre, centre, out = route[at - 1], route[at], route[at + 1]
        reach = passing['before_m'] if not index else min(passing['before_m'], passing[
            'back_frac'] * math.dist(geometry.forward(gates[index - 1], EXIT)[:2], gate[:2]))
        assert pre[:2] == pytest.approx(geometry.forward(gate, -reach)[:2])
        assert abs(geometry.wrap(geometry.heading(pre, centre) - gate[2])) < 1e-6
        assert pre[2] == centre[2] == out[2] == gate[2]
    straight = [(10.0, 0.0, 0.0), (15.0, 0.0, 0.0)]
    met = geometry.chain(straight, 1.0, EXIT, passing, start=(5.0, 0.2, 0.1))
    assert met[:2] == [(10.0, 0.0, 0.0), (10.0 + EXIT, 0.0, 0.0)]
    reach = min(passing['before_m'], passing['back_frac'] * (5.0 - EXIT))
    assert met[2][:2] == pytest.approx((15.0 - reach, 0.0))


def test_a_tight_chicane_keeps_its_pre_gates_clear_of_the_last_gates_buoys():
    """crane seed 3's debris chicane: gates 5 m apart, each stepping aside.

    A later gate's pre-gate comes no farther back than back_frac of the way to the last
    exit, and none lies within clear_m of a buoy (one that would is dropped, the centre and
    exit carrying the alignment); every route pose stays clear of the buoys.
    """
    passing = load_config('runner')['gate_pass']
    gates = [(33.83, -0.91, 0.07), (39.02, -0.3, 0.164), (44.14, 0.79, 0.257),
             (49.12, 2.35, 0.35)]
    buoys = [(33.76, 0.21), (33.91, -2.04), (38.84, 0.81), (39.21, -1.42),
             (43.85, 1.88), (44.42, -0.3), (48.74, 3.41), (49.51, 1.29)]
    route = geometry.chain(gates, 1.0, EXIT, passing, start=(25.0, -0.9, 0.0),
                           obstacles=buoys)
    for index, gate in enumerate(gates):
        at = route.index(gate)
        assert route[at + 1][:2] == pytest.approx(geometry.forward(gate, EXIT)[:2])
        if index:
            before = route[at - 1]
            last_exit = geometry.forward(gates[index - 1], EXIT)
            assert math.dist(before[:2], gate[:2]) <= passing['back_frac'] * math.dist(
                last_exit[:2], gate[:2]) + 1e-6 or before[:2] == pytest.approx(last_exit[:2])
    pres = [p for p in route if p not in gates and all(
        p[:2] != pytest.approx(geometry.forward(g, EXIT)[:2]) for g in gates)]
    assert all(math.dist(p[:2], b) >= passing['clear_m'] for p in pres for b in buoys)


def test_a_speed_gate_keeps_facing_its_mark_once_the_mark_is_out_of_view():
    """Sim T1 seed 2 (1.3.12): the boat viewed the mark past the gate, the mark dropped out
    of view, and the gate flipped to face away from the boat: it was crossed away from the
    mark and the lap searched 40 m the wrong way. The mark last seen keeps the way through.
    """
    from mhseals_nav.tasks.behaviours import GateRun
    py_trees.blackboard.Blackboard.clear()
    run = GateRun('gate', 'speed_gate', 'red_buoy', 'green_buoy', exit_after=EXIT, gates=1,
                  toward='yellow_buoy')
    run.setup()
    run.initialise()
    client = py_trees.blackboard.Client(name='test')
    for key in ('objects', 'pose'):
        client.register_key(key=key, access=py_trees.common.Access.WRITE)
    gate_markers = [('red_buoy', 10.0, 1.0), ('green_buoy', 10.0, -1.0)]
    client.pose = (20.0, 0.0, math.pi)  # past the gate, on the mark's side, facing back
    client.objects = gate_markers + [('yellow_buoy', 25.0, 0.0)]
    assert abs(run.visible_gates()[0][2]) < 1e-9  # toward the mark (+x)
    client.objects = gate_markers  # the mark out of view
    assert abs(run.visible_gates()[0][2]) < 1e-9


def test_after_its_gate_the_speed_run_drives_on_through_it_not_where_the_boat_faces():
    """Sim T1 seed 3 (1.3.12): the gate was crossed with the boat yawed 160 deg off it, and
    the search for the mark drove 30 m the wrong way. It drives along the gate instead."""
    from types import SimpleNamespace
    from mhseals_nav.tasks.behaviours import Search
    py_trees.blackboard.Blackboard.clear()
    sent = []
    leaf = Search('drive on', ('yellow_buoy',), 30.0, along='speed_gate')
    leaf.setup(navigator=SimpleNamespace(send=lambda route, **k: sent.append(route) or
                                         SimpleNamespace(done=False, cancel=lambda: None)),
               report=lambda *a, **k: None)
    client = py_trees.blackboard.Client(name='test')
    for key in ('objects', 'pose', 'now', 'speed_gate'):
        client.register_key(key=key, access=py_trees.common.Access.WRITE)
    client.objects, client.pose, client.now = [], (0.0, 0.0, math.pi), 0.0
    client.speed_gate = [(0.0, 0.0, 0.0)]  # through the gate is +x; the boat faces -x
    leaf.initialise()
    leaf.update()
    assert sent and sent[0][-1][0] > 20.0
