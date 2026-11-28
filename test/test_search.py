"""Search behaviours: coverage, view planning, sweeps and the search subtree."""

import importlib.util
import math

import pytest

pytestmark = pytest.mark.skipif(importlib.util.find_spec('py_trees') is None,
                                reason='py_trees is not installed')

if importlib.util.find_spec('py_trees') is not None:
    import py_trees
    from py_trees.common import Access, Status

    from mhseals_nav.tasks import geometry, search
    from mhseals_nav.tasks.tracks import Track

FOV = (math.radians(90), 10.0)


def cell(cover, x, y):
    return int((x - cover.lo[0]) // cover.cell), int((y - cover.lo[1]) // cover.cell)


def live(label, x, y, confidence=0.9, sigma=0.3):
    return Track(label, x, y, confidence, sigma, True, False, f'{label}{x}{y}')


def prior(label, x, y):
    return Track(label, x, y, 0.5, 2.0, True, True, f'p{label}{x}{y}')


@pytest.fixture
def cfg():
    py_trees.blackboard.Blackboard.clear()
    return search.load_config({'area': [[-40, -40], [40, 40]]})


def test_coverage_marks_the_cone_and_not_behind_the_boat():
    cover = search.Coverage([[-20, -20], [20, 20]], cell=1.0)
    cover.observe((0, 0, 0), FOV, now=5.0)
    seen = cover.seen > -math.inf
    assert seen[cell(cover, 5, 0)] and seen[cell(cover, 6, 3)]
    assert not seen[cell(cover, -5, 0)]  # behind
    assert not seen[cell(cover, 5, 8)] and not seen[cell(cover, 15, 0)]  # beside, too far
    weights = cover.unseen()
    assert weights[cell(cover, 5, 0)] == 0 and weights[cell(cover, -5, 0)] == 1
    assert cover.unseen(now=5 + cover.forget_s / 2)[cell(cover, 5, 0)] == pytest.approx(0.5)


def test_bearing_gaps_picks_the_unseen_side():
    cover = search.Coverage([[-30, -30], [30, 30]], cell=1.0)
    cover.observe((0, 0, math.pi / 4), FOV, now=1.0)  # the left side has been looked at
    bearing = cover.bearing_gaps((0, 0, 0), FOV, math.radians(90), 0.0)
    assert bearing < 0
    cover.seen[:] = 1.0
    assert cover.bearing_gaps((0, 0, 0), FOV, math.radians(90), 0.0) is None


def test_next_view_prefers_the_unexplored_side_and_uncertain_wanted_tracks(cfg):
    cover = search.Coverage(cfg['area'], cfg['cell'], forget_s=1e6)
    cover.seen[:, cover.ys > 0] = 0.0  # the left half has been seen
    view, score = search.next_view(cover, (0, 0, 0), FOV, 1.0, [], ('red',), cfg)
    assert view[1] + FOV[1] / 2 * math.sin(view[2]) < 0 and score > 0  # looks right
    cover.seen[:] = 0.0  # everything seen
    assert search.next_view(cover, (0, 0, 0), FOV, 1.0, [], ('red',), cfg) is None
    weak = Track('red', -12, 0, 0.3, 3.0, True, False, 'r')
    view, _ = search.next_view(cover, (0, 0, 0), FOV, 1.0, [weak], ('red',), cfg)
    assert math.dist(view[:2], (-12, 0)) <= FOV[1]
    assert abs(geometry.wrap(math.atan2(-view[1], -12 - view[0]) - view[2])) <= FOV[0] / 2
    assert search.next_view(cover, (0, 0, 0), FOV, 1.0, [weak], ('green',), cfg) is None


def test_view_pose_stands_off_on_the_boats_side_facing_the_target():
    pose = search.view_pose((10, 0), (0, 0, 1.0), 4.0)
    assert pose == pytest.approx((6, 0, 0))


def test_lawnmower_and_expanding_square_stay_inside_the_area():
    area = [[0, 0], [50, 20]]
    route = search.lawnmower(area, (48, 1, 0), spacing=8.0)
    assert all(0 <= x <= 50 and 0 <= y <= 20 for x, y, _ in route)
    assert route[0][0] > 40 and route[0][1] < 10  # from the corner nearest the boat
    assert len({round(y, 3) for _, y, _ in route}) >= 2  # several legs across
    square = search.expanding_square((45, 18, 0), 6.0, area)
    assert len(square) > 4 and all(0 <= x <= 50 and 0 <= y <= 20 for x, y, _ in square)


class Goal:
    def __init__(self, world, route, why):
        self.world, self.route, self.why = world, route, why
        self.at, self.cancelled, self.status = world.tick, False, 'SUCCEEDED'

    @property
    def done(self):
        return self.cancelled or self.world.tick >= self.at + self.world.travel

    def cancel(self):
        self.cancelled = True


class World:
    """Ticks a search tree with a fake Nav2, scripted tracks and a live coverage grid."""

    def __init__(self, root, cfg, pose=(0.0, 0.0, 0.0), tracks=(), travel=20):
        self.tick, self.pose, self.tracks, self.goals, self.travel = 0, pose, list(tracks), [], \
            travel
        self.cover = search.Coverage(cfg['area'], cfg['cell'], pose, cfg['radius'],
                                     cfg['forget_s'])
        self.fov = search.camera_view()
        self.tree = py_trees.trees.BehaviourTree(root)
        self.tree.setup(navigator=self, report=lambda event, **details: None)
        self.board = py_trees.blackboard.Client(name='world')
        for key in ('objects', 'tracks', 'pose', 'now', 'home', 'fov', 'coverage'):
            self.board.register_key(key=key, access=Access.WRITE)
        self.board.home, self.board.fov, self.board.coverage = pose, self.fov, self.cover

    def send(self, route, precise=False, quiet=False, why=''):
        self.goals.append(Goal(self, route, why))
        return self.goals[-1]

    def run(self, ticks=300, script=None):
        for _ in range(ticks):
            goal = self.goals[-1] if self.goals else None
            if goal and not goal.cancelled and self.tick >= goal.at + self.travel - 1:
                self.pose = goal.route[-1]  # arrives a tick before Nav2 says so
            if script:
                script(self)
            self.cover.observe(self.pose, self.fov, self.tick / 10)
            self.board.pose, self.board.now, self.board.tracks = (
                self.pose, self.tick / 10, self.tracks)
            self.board.objects = [(t.label, t.x, t.y) for t in self.tracks if not t.prior]
            self.tree.tick()
            self.tick += 1
            if self.tree.root.status in (Status.SUCCESS, Status.FAILURE):
                return self.tree.root.status.name
        return 'RUNNING'


def test_search_looks_at_the_prior_first_and_succeeds_when_it_appears(cfg):
    target = prior('red', 20, 10)
    world = World(search.search('find red', ['red'], cfg), cfg, tracks=[target])
    view = search.view_pose((20, 10), (0, 0, 0), cfg['standoff'])

    def appear(world):
        if math.dist(world.pose[:2], view[:2]) < 0.5:
            world.tracks = [live('red', 20, 10)]

    assert world.run(script=appear) == 'SUCCESS'
    assert len(world.goals) == 1 and world.goals[0].route == [view]
    assert world.goals[0].why == 'look at prior red'


def test_scan_turns_toward_the_unseen_side(cfg):
    world = World(search.Scan('scan', ['red'], cfg), cfg)
    world.cover.observe((0, 0, math.radians(50)), world.fov, 0.0)  # the left is seen
    world.run(ticks=1)
    goal = world.goals[0]
    assert goal.route[-1][1] < 0 and goal.why.startswith('look toward unexplored bearing -')
    assert len(goal.why) <= 60
    assert world.run() == 'FAILURE' and len(world.goals) <= cfg['max_scans']


@pytest.mark.parametrize('leaf', ['LookAtPriors', 'Scan', 'NextView', 'Sweep'])
def test_leaves_cancel_their_goal_when_stopped(cfg, leaf):
    world = World(getattr(search, leaf)(leaf, ['red'], cfg), cfg, tracks=[prior('red', 15, 0)])
    assert world.run(ticks=3) == 'RUNNING' and len(world.goals) == 1
    world.tree.root.stop(Status.INVALID)
    assert world.goals[0].cancelled


def test_no_goal_is_resent_every_tick(cfg):
    world = World(search.search('find red', ['red'], cfg), cfg)
    world.run(ticks=600)
    sent = [goal.at for goal in world.goals]
    assert 3 <= len(sent) <= 600 / 15
    assert all(later - earlier >= 5 for earlier, later in zip(sent, sent[1:]))
    assert all(len(goal.why) <= 60 for goal in world.goals)


def test_placement_priors_weigh_both_sides_until_a_cue_fixes_the_side():
    cover = search.Coverage([[-20, -30], [20, 30]], 1.0)
    regions = [{'box': [[-5, 10], [5, 20]], 'weight': 4.0, 'mirror': True}]
    both = cover.prior(regions, None, 0.2)
    assert both[cell(cover, 0, 15)] == pytest.approx(4.2)
    assert both[cell(cover, 0, -15)] == pytest.approx(4.2)
    assert both[cell(cover, 0, 0)] == pytest.approx(0.2)  # never ruled out
    port = cover.prior(regions, 'port', 0.2)
    assert port[cell(cover, 0, 15)] == pytest.approx(4.2)
    assert port[cell(cover, 0, -15)] == pytest.approx(0.2)
    # The weighted gain prefers looking at the likely region.
    left, ahead = (0, 0, math.pi / 2), (0, 0, 0.0)
    assert cover.gain(left, (math.radians(90), 20.0), weight=both) > cover.gain(
        ahead, (math.radians(90), 20.0), weight=both)
    # A view per region box, facing its centre; only the known side once fixed.
    assert len(cover.region_views(regions, (0, 0, 0), 12.0)) == 2
    (view,) = cover.region_views(regions, (0, 0, 0), 12.0, 'starboard')
    assert view[1] < 0 and view[2] == pytest.approx(-math.pi / 2)


def test_the_course_side_comes_from_side_cues_only():
    cues = ('banner_1',)
    assert search.course_side([live('banner_1', 2, 12)], cues) == 'port'
    assert search.course_side([live('banner_1', 2, -12)], cues) == 'starboard'
    assert search.course_side([live('red_buoy', 2, -12), prior('banner_1', 2, 9)], cues) is None


def test_a_paired_label_is_found_only_beside_its_companions():
    cfg = search.load_config({'pair': {'label': 'yellow_buoy', 'with': ['red_buoy', 'green_buoy'],
                                       'min': 10.0, 'max': 33.0}})
    harbor = [live('yellow_buoy', 4, 26)]
    assert not search.found(harbor, ('yellow_buoy',), cfg)
    speed = [live('red_buoy', 47, 40), live('green_buoy', 49, 40), live('yellow_buoy', 50, 56)]
    assert search.found(harbor + speed, ('yellow_buoy',), cfg)
    objects = [(t.label, t.x, t.y) for t in harbor + speed]
    assert geometry.paired(objects, cfg['pair']) == [('yellow_buoy', 50, 56)]


def test_a_turn_only_goal_is_due_only_once_turned_and_held(cfg):
    leaf = search.Scan('scan', ['red'], cfg)
    world = World(leaf, cfg)
    leaf.target = (0.3, 0.0, math.pi / 2)  # a view from where the boat stands
    world.board.pose, world.board.now = (0.0, 0.0, 0.0), 0.0
    assert not leaf.due('RUNNING')  # in place, still facing the wrong way
    world.board.pose = (0.0, 0.0, math.pi / 2 - 0.05)
    assert not leaf.due('RUNNING')  # turned: the camera gets lead_dwell_s first
    world.board.now = cfg['lead_dwell_s']
    assert leaf.due('RUNNING')
    world.board.pose = (0.0, 0.0, 0.0)
    assert not leaf.due('RUNNING')


def test_a_seen_gate_is_a_cue_past_it_and_another_tasks_gate_is_none():
    pair = {'label': 'yellow_buoy', 'with': ['red_buoy', 'green_buoy'], 'min': 10.0,
            'max': 33.0, 'gate': 4.0, 'exclude_radius': 2.0}
    speed = [live('red_buoy', 47, 40), live('green_buoy', 49, 40)]
    debris = [live('red_buoy', 36, 2), live('green_buoy', 36, -1)]
    (gate,) = search.cue_gates(speed + debris, pair, (0, 0, 0), exclude=[(36, 0.5, 0)])
    # Past the gate is away from the start: on toward +y here.
    assert gate[:2] == pytest.approx((48, 40)) and gate[2] == pytest.approx(math.pi / 2)
    assert search.cue_gates(speed, {**pair, 'gate': None}, (0, 0, 0)) == []
    # The stretch 10-33 m past it weighs more, not the near side or the gate itself.
    cover = search.Coverage([[0, 0], [100, 100]], 1.0)
    past = cover.sector(gate, 10.0, 33.0, math.radians(30))
    assert past[cell(cover, 50, 56)] and not past[cell(cover, 48, 45)]
    assert not past[cell(cover, 48, 25)] and not past[cell(cover, 70, 41)]


def test_the_cue_weights_are_reused_while_the_gate_tracks_jitter():
    pair = {'label': 'yellow_buoy', 'with': ['red_buoy', 'green_buoy'], 'min': 10.0,
            'max': 33.0, 'gate': 4.0}
    cfg = search.load_config({'area': [[0, 0], [100, 100]], 'pair': pair})
    leaf = search.Scan('scan', ['yellow_buoy'], cfg)
    world = World(leaf, cfg)
    world.board.pose, world.board.now = (0.0, 0.0, 0.0), 0.0
    world.board.tracks = [live('red_buoy', 47, 40), live('green_buoy', 49, 40)]
    leaf.prior()
    weight = leaf.cfg['_weight']
    world.board.tracks = [live('red_buoy', 47.15, 40.1), live('green_buoy', 48.9, 39.9)]
    leaf.prior()
    assert leaf.cfg['_weight'] is weight  # a few cm of track noise: same weights
    world.board.tracks = [live('red_buoy', 57, 40), live('green_buoy', 59, 40)]
    leaf.prior()
    assert leaf.cfg['_weight'] is not weight  # another gate: weighed again


def test_head_for_follows_a_moving_guess_only_head_moves_times(cfg):
    from mhseals_nav.tasks.layout import Guess

    class Drifting:  # each look moves the guess on, as an unseen region's weight does
        def __init__(self):
            self.y = 0.0

        def guess(self, task, coverage, tracks, side, min_confidence):
            self.y += 10.0
            return Guess((30.0, self.y), 8.0, False)

    cfg = dict(cfg, task='dock')
    world = World(search.HeadFor('head', ['red'], cfg), cfg, travel=10 ** 6)
    world.board.register_key(key='layout', access=Access.WRITE)
    world.board.layout = Drifting()
    assert world.run(ticks=2000) == 'FAILURE'
    assert len(world.goals) == 1 + cfg['head_moves']
    assert all(g.why.startswith('head for the likely dock') for g in world.goals)


def test_a_task_may_put_the_sweep_first_and_an_unknown_strategy_is_refused():
    """``order`` sets which strategy goes first; those it leaves out keep the default order."""
    tree = search.search('find', ('yellow_buoy',), search.load_config({'order': ['sweep']}))
    assert [c.name for c in tree.children] == [
        'find seen', 'find sweep', 'find head_for', 'find priors', 'find scan', 'find next_view']
    with pytest.raises(ValueError):
        search.search('find', ('yellow_buoy',), search.load_config({'order': ['sweeep']}))
