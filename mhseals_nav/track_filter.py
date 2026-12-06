"""World-frame constant-velocity tracks from backend observations (perception-v2 §5.1-5.5).

Pure: no ROS I/O. ``pose_at(t, frame) -> (R 3x3, p 3)`` gives odom<-frame and raises
LookupError when TF cannot answer. Observations may be ``ObservationArray`` messages or
duck-types with the same field names.
"""

from collections import deque
from dataclasses import dataclass, field
from fnmatch import fnmatch
import math

import numpy as np

from mhseals_nav.layers import deep_merge
from mhseals_nav.lidar_support import LidarSupport
from mhseals_nav.yaml_params import camera_fov

MOTION_UNKNOWN, MOTION_STATIC, MOTION_MOVING = 0, 1, 2
MOTION_NAMES = ('unknown', 'static', 'moving')
SOURCE_LIVE, SOURCE_PRIOR = 0, 1
LIDAR_OFF, LIDAR_SUPPORTED, LIDAR_UNCOVERED = 0, 1, 2
VELOCITY_NONE, VELOCITY_RELATIVE, VELOCITY_WORLD = 0, 1, 2


@dataclass
class TrackState:
    id: int
    class_id: str
    group: str
    x: np.ndarray                  # [px, py, vx, vy] in the tracking frame
    P: np.ndarray                  # 4x4
    t: float                       # time x and P refer to
    first_seen: float
    last_seen: float
    score: float
    motion: int
    z: float = 0.0
    size: np.ndarray = field(default_factory=lambda: np.zeros(3))
    backend: str = ''
    backend_id: str = ''
    source: int = SOURCE_LIVE
    hits: int = 0
    confirmed: bool = False
    speed_bound: float = 0.0
    move_s: float = 0.0            # consecutive moving / static evidence (s)
    static_s: float = 0.0
    hit_times: list = field(default_factory=list)
    fov_miss_since: float = None
    anchor: np.ndarray = None
    anchor_t: float = 0.0
    seen_xy: np.ndarray = None     # position and covariance after the last measurement
    seen_P: np.ndarray = None
    co_seen: dict = field(default_factory=dict)   # other id -> last frame both were updated
    lidar_checks: int = 0          # candidate hits the lidar covered, and those it supported
    lidar_hits: int = 0
    lidar: int = 0                 # LIDAR_* at confirmation
    votes: dict = field(default_factory=dict)     # class -> decaying sum of scores
    vote_t: float = 0.0
    owner: object = None           # a confirmed track whose lidar returns this candidate is on

    def __post_init__(self):
        if self.seen_xy is None:
            self.seen_xy, self.seen_P = self.x[:2].copy(), self.P[:2, :2].copy()


def stamp_of(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def yaw_of(R):
    return math.atan2(R[1][0], R[0][0])


def wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


def cv_model(dt, q):
    F = np.eye(4)
    F[0, 2] = F[1, 3] = dt
    Q = np.zeros((4, 4))
    Q[:2, :2] = np.eye(2) * dt ** 3 / 3
    Q[:2, 2:] = Q[2:, :2] = np.eye(2) * dt ** 2 / 2
    Q[2:, 2:] = np.eye(2) * dt
    return F, Q * q


def speed_bound(x, P, cfg, lag_mps=0.0):
    """k_sigma times the speed sigma along the velocity, plus the floor (§5.3).

    ``lag_mps`` is the velocity a stamp lag can fake right now (rho*sigma_lag*|dr/dt|);
    it adds to the filter's own sigma.
    """
    v, Pvv = x[2:], P[2:, 2:]
    speed = float(np.hypot(*v))
    if speed < 1e-6:
        sigma = math.sqrt(max(np.trace(Pvv) / 2, 0.0))
    else:
        u = v / speed
        sigma = math.sqrt(max(float(u @ Pvv @ u), 0.0))
    sigma = math.hypot(sigma, lag_mps)
    return cfg['k_sigma'] * sigma + cfg['floor_mps'], speed


class TrackFilter:
    """Predict, associate (id pass then global Mahalanobis gate), update, classify, expire."""

    def __init__(self, cfg):
        self.cfg = deep_merge({'fov': camera_fov()}, cfg)   # the camera's FOV, cfg on top
        self.all = []               # candidates, live and prior tracks
        self.next_id = 1
        self.last_stamp = -math.inf
        self.heading_samples = []   # (t, a, r, track_id), cleared at the start of step()
        self.assoc = {'id': 0, 'gate': 0}
        self.yaw_rates = deque()    # (t, r, |r|, |dr/dt|) over meas.lag_window_s
        self.lag_speed = 0.0        # sigma_lag * max |dr/dt|: per metre of range, this frame
        self.yaw_rate_from = {'central': 0, 'backward': 0, 'none': 0}
        self.merged = 0
        self._groups = {}
        support = self.cfg.get('lidar_support') or {}
        self.support = LidarSupport(support) if support.get('enabled') else None
        self.lidar_counts = {'supported': 0, 'uncovered': 0, 'held': 0, 'refined': 0,
                             'owned': 0, 'folded': 0}
        self.reclassed = 0
        self._support_of = {}       # id(observation) -> (covered, supported), this frame

    @property
    def tracks(self):
        return [t for t in self.all if t.confirmed]

    def group(self, class_id):
        if class_id not in self._groups:
            groups = self.cfg['class_groups']
            name = next((g for g, spec in groups.items() if g != 'unknown' and any(
                fnmatch(class_id, p) for p in spec.get('match', []))), 'unknown')
            self._groups[class_id] = name
        return self._groups[class_id]

    def _spec(self, track_or_class):
        name = track_or_class.group if isinstance(track_or_class, TrackState) else \
            self.group(track_or_class)
        return self.cfg['class_groups'][name]

    def _prior_motion(self, class_id):
        return MOTION_NAMES.index(self._spec(class_id).get('prior', 'unknown'))

    # ---------------------------------------------------------------- model
    def predict(self, track, t):
        dt = t - track.t
        if dt <= 0:
            return
        F, Q = cv_model(dt, self._spec(track)['q'])
        track.x = F @ track.x
        track.P = F @ track.P @ F.T + Q
        track.t = t

    def predicted(self, track, t):
        """(x, P) at ``t`` without changing the track."""
        dt = max(t - track.t, 0.0)
        F, Q = cv_model(dt, self._spec(track)['q'])
        return F @ track.x, F @ track.P @ F.T + Q

    def confidence(self, track, now):
        motion = MOTION_NAMES[track.motion]
        value = track.score * math.exp(-max(now - track.last_seen, 0.0) / self.cfg['tau'][motion])
        if track.source == SOURCE_PRIOR:
            value = min(self.cfg['course_map']['prior_confidence'], value)
        return value

    # ---------------------------------------------------------- measurement
    def _lag_rates(self, t, yaw_rate):
        """(max |r|, max |dr/dt|) over the last ``lag_window_s`` (§5.1 lag term).

        A stamp lag tau offsets a static object across the bearing by rho*tau*r, so the
        velocity it fakes is rho*tau*dr/dt: largest while r reverses through zero, where
        |r| itself is near zero. The window holds both through the reversal and for as
        long as the filter remembers the velocity the reversal faked.
        """
        meas, h = self.cfg['meas'], self.yaw_rates
        if yaw_rate is not None:
            old = next(((s, r) for s, r, _, _ in h if t - s <= meas['yaw_accel_dt']), None)
            accel = abs(yaw_rate - old[1]) / (t - old[0]) if old and t > old[0] else 0.0
            h.append((t, yaw_rate, abs(yaw_rate), accel))
        while h and t - h[0][0] > meas['lag_window_s']:
            h.popleft()
        return (max((a for _, _, a, _ in h), default=0.0),
                max((d for _, _, _, d in h), default=0.0))

    def _measurement(self, ob, R, p, c, v_cam, yaw_rate):
        """(z, Rz, kind) in the tracking frame; z has 4 entries when velocity is used."""
        meas = self.cfg['meas']
        local = np.array([ob.position.x, ob.position.y, ob.position.z])
        world = R @ local + p
        offset = world[:2] - c[:2]
        rho = max(float(np.hypot(*offset)), 1e-3)
        cov = np.array(ob.position_covariance, dtype=float).reshape(3, 3)
        if np.any(cov):
            Rz = (R @ cov @ R.T)[:2, :2]
        else:
            Rz = np.eye(2) * max(meas['min_sigma_m'], meas['range_frac'] * rho) ** 2
        # Stereo depth error grows with range squared (sigma_z = z^2 sigma_d / (f B)), and the
        # ZED's own object covariance does not carry it: on 2026-10-25 the same buoy came back
        # 0.6-2.5 m deeper or nearer at 6-10 m against a reported 0.15 m, and started new ids.
        # depth_term false: the input (lidar_fusion) already carries it in its covariance.
        if meas.get('depth_term', True):
            u = offset / rho
            Rz = Rz + (meas['depth_k'] * rho ** 2) ** 2 * np.outer(u, u)
        # The tracking frame itself jitters by more than the ZED's millimetre covariance: a
        # 10 cm odom step out of gate started a second track on the same buoy (2026-10-31).
        Rz = Rz + np.eye(2) * meas['pose_sigma_m'] ** 2
        # Heading noise and stamp lag sweep a static object across the bearing.
        n = np.array([-offset[1], offset[0]]) / rho
        tangential = (rho * math.radians(meas['heading_sigma_deg'])) ** 2 + \
            (rho * meas['lag_sigma_s'] * abs(yaw_rate)) ** 2
        Rz = Rz + tangential * np.outer(n, n)
        kind = ob.velocity_kind
        velocity = None
        if kind in (VELOCITY_RELATIVE, VELOCITY_WORLD):
            v = R @ np.array([ob.velocity.x, ob.velocity.y, ob.velocity.z])
            if kind == VELOCITY_RELATIVE:
                v = v + v_cam
            vcov = np.array(ob.velocity_covariance, dtype=float).reshape(3, 3)
            Rv = (R @ vcov @ R.T)[:2, :2] if np.any(vcov) else \
                np.eye(2) * self.cfg['velocity_sigma'] ** 2
            velocity = (v[:2], Rv)
        return world, Rz, velocity

    def _innovation(self, track, z, Rz, velocity):
        use_v = velocity is not None and self.cfg['use_backend_velocity']
        H = np.eye(4) if use_v else np.eye(2, 4)
        zz = np.concatenate([z[:2], velocity[0]]) if use_v else z[:2]
        Rm = Rz
        if use_v:
            Rm = np.zeros((4, 4))
            Rm[:2, :2], Rm[2:, 2:] = Rz, velocity[1]
        nu = zz - H @ track.x
        S = H @ track.P @ H.T + Rm
        d2 = float(nu @ np.linalg.solve(S, nu))
        return d2, H, nu, S, use_v

    def _static_d2(self, track, gate, Rz):
        """Gate a confirmed STATIC track at its last measured covariance, not the predicted one.

        A static track out of view holds its position while P grows with the CV prediction
        (3 m in 10 s at sigma_v0 0.3): 11-28 a coasting green pole took a ghost's detection
        8 m away. Its estimate does not move, so its gate should not grow either.
        """
        if not track.confirmed or track.motion != MOTION_STATIC or gate[4]:
            return gate[0]
        nu = gate[2]
        return float(nu @ np.linalg.solve(track.seen_P + Rz, nu))

    def _compatible(self, track, class_id):
        if track.class_id == class_id:
            return True
        return bool(self.cfg['group_match']) and track.group == self.group(class_id) \
            and track.group != 'unknown'

    # ---------------------------------------------------------------- step
    def step(self, obs, now, pose_at):
        """Fold one ObservationArray in; returns False when it was dropped or TF missing."""
        self.heading_samples = []
        self._support_of = {}
        t = stamp_of(obs.header)
        if t <= self.last_stamp:
            return False
        frame = obs.header.frame_id
        try:
            R, p = (np.asarray(a, dtype=float) for a in pose_at(t, frame))
        except LookupError:
            return False
        meas = self.cfg['meas']
        yaw_rate = v_cam = None
        # Central difference over [t-dt, t+dt]. A fresh frame usually arrives before TF
        # reaches t+dt, so the backward difference over [t-2dt, t] stands in rather than
        # leaving the lag term and the heading check without this frame's yaw rate.
        dt = self.cfg['heading_check']['yaw_dt']
        base = self.cfg.get('base_frame', 'base_link')
        spans = [(-dt, dt, 'central')]
        if meas.get('yaw_rate_backward', False):
            spans.append((-2 * dt, 0.0, 'backward'))
        for lo, hi, how in spans:
            try:
                Ra, _ = pose_at(t + lo, base)
                Rb, _ = pose_at(t + hi, base)
            except LookupError:
                continue
            yaw_rate = wrap(yaw_of(Rb) - yaw_of(Ra)) / (hi - lo)
            self.yaw_rate_from[how] += 1
            break
        else:
            self.yaw_rate_from['none'] += 1
        try:
            dt = meas['cam_vel_dt']
            _, pa = pose_at(t - dt, frame)
            _, pb = pose_at(t + dt, frame)
            v_cam = (np.asarray(pb, dtype=float) - np.asarray(pa, dtype=float)) / (2 * dt)
        except LookupError:
            v_cam = np.zeros(3)
        self.last_stamp = t
        # A coasting STATIC track does not move: its velocity is a noise estimate, and over
        # its 900 s lifetime it would carry the disc and the course map off the buoy.
        held = [(track, track.x[:2].copy()) for track in self.all
                if track.confirmed and track.motion == MOTION_STATIC]
        for track in self.all:
            self.predict(track, t)

        rate, accel = self._lag_rates(t, yaw_rate)
        self.lag_speed = meas['lag_sigma_s'] * accel
        rows = [self._lidar_located(t, ob, *self._measurement(ob, R, p, p, v_cam, rate), rate)
                for ob in obs.observations]
        live = list(self.all)
        matched_obs, matched_tracks, pairs = set(), set(), []
        # Id pass: the backend's own id wins over a nearer track without it. Several tracks
        # can carry the id (a candidate restarted from it), so the nearest one in gate wins.
        for i, (ob, z, Rz, vel) in enumerate(rows):
            if not ob.backend_id:
                continue
            best = None
            for k, track in enumerate(live):
                if k in matched_tracks or track.backend != obs.backend or \
                        track.backend_id != ob.backend_id or track.class_id != ob.class_id:
                    continue
                gate = self._innovation(track, z, Rz, vel)
                if gate[0] < self.cfg['gate_chi2_id'] and (best is None or gate[0] < best[1][0]):
                    best = (k, gate)
            if best is not None:
                pairs.append((i, best[0], best[1], 'id'))
                matched_obs.add(i)
                matched_tracks.add(best[0])
        # Gate pass: global order of increasing d2.
        candidates, d2s = [], []
        for i, (ob, z, Rz, vel) in enumerate(rows):
            if i in matched_obs:
                continue
            owner = self._owner(ob)
            for k, track in enumerate(live):
                if k in matched_tracks or not self._compatible(track, ob.class_id):
                    continue
                if owner is not None and track is not owner:
                    continue        # its lidar returns are another track's object
                if track.confirmed and track.motion == MOTION_STATIC and \
                        not self.in_view(R, p, frame, track.x[:2]):
                    continue        # a fixed object behind or beside the camera: not what it saw
                gate = self._innovation(track, z, Rz, vel)
                d2 = self._static_d2(track, gate, Rz)
                d2s.append((i, k, d2))
                limit = self.cfg['gate_chi2_v'] if gate[4] else self.cfg['gate_chi2']
                if d2 < limit:
                    candidates.append((d2, i, k, gate))
        for _, i, k, gate in sorted(candidates, key=lambda c: c[:3]):
            if i in matched_obs or k in matched_tracks:
                continue
            pairs.append((i, k, gate, 'gate'))
            matched_obs.add(i)
            matched_tracks.add(k)

        for i, k, gate, how in pairs:
            ob, z, Rz, _ = rows[i]
            self._update(live[k], ob, obs.backend, z, Rz, gate, t, p, yaw_rate)
            if live[k].confirmed:
                self.assoc[how] += 1
        updated = {id(live[k]) for k in matched_tracks}
        both = [live[k] for k in matched_tracks]
        for track in both:
            track.co_seen.update((other.id, t) for other in both if other is not track)
        for track, xy in held:
            if id(track) not in updated:
                track.x[:2] = xy            # P keeps its predicted growth
        # A tail outlier of an existing track must not seed its duplicate. Only tracks left
        # unmatched count: one that took its own observation must not hide a neighbour.
        nearest = [math.inf] * len(rows)
        for i, k, d2 in d2s:
            if k not in matched_tracks:
                nearest[i] = min(nearest[i], d2)
        cand = self.cfg['candidate']
        for i, (ob, z, Rz, vel) in enumerate(rows):
            owner = self._owner(ob)
            if i not in matched_obs and owner is not None:
                # The lidar says it is a confirmed track's object: a class vote, not a track.
                self._vote(owner, ob.class_id, ob.score, t)
                self.lidar_counts['folded'] += 1
                continue
            # Nearer than min_range_m an observation may update a track but never seeds one.
            if i not in matched_obs and nearest[i] >= cand['exclusion_chi2'] and \
                    math.hypot(*(z[:2] - p[:2])) >= cand['min_range_m']:  # tracking frame
                self._start(ob, obs.backend, z, Rz, vel, t)
        self._miss_in_fov(R, p, frame, live, matched_tracks, t)
        self._fold_owned(t)
        self._merge(t)
        self.expire(max(now, t))
        return True

    def _merge(self, t):
        """Fold a confirmed same-class duplicate into the older id.

        One object tracked twice (a localization step past the gate started the second)
        sits well inside ``radius_m`` and is never seen twice in one frame; two real
        objects that close are, so a pair the backend saw together within ``co_seen_s``
        stays apart. The fresher track's state wins: it follows the current odom.
        """
        cfg = self.cfg['merge']
        tracks = sorted((tr for tr in self.all if tr.confirmed and tr.group in cfg['groups']),
                        key=lambda tr: tr.id)
        gone = set()
        for i, old in enumerate(tracks):
            for new in tracks[i + 1:]:
                if id(old) in gone or id(new) in gone or old.class_id != new.class_id or \
                        t - max(old.co_seen.get(new.id, -math.inf),
                                new.co_seen.get(old.id, -math.inf)) <= cfg['co_seen_s'] or \
                        math.hypot(*(old.x[:2] - new.x[:2])) >= cfg['radius_m']:
                    continue
                hits, source = old.hits + new.hits, min(old.source, new.source)
                co_seen = {k: max(v, new.co_seen.get(k, v)) for k, v in old.co_seen.items()}
                co_seen.update((k, v) for k, v in new.co_seen.items() if k not in co_seen)
                co_seen.pop(old.id, None)
                co_seen.pop(new.id, None)
                for other in self.all:      # the removed id is now the survivor's
                    if new.id in other.co_seen:
                        stamp = other.co_seen.pop(new.id)
                        other.co_seen[old.id] = max(stamp, other.co_seen.get(old.id, stamp))
                if new.last_seen > old.last_seen:
                    old.__dict__.update({k: v for k, v in vars(new).items()
                                         if k not in ('id', 'first_seen')})
                old.hits, old.source, old.co_seen = hits, source, co_seen
                gone.add(id(new))
                self.merged += 1
        if gone:
            self.all = [tr for tr in self.all if id(tr) not in gone]

    def _update(self, track, ob, backend, z, Rz, gate, t, c, yaw_rate):
        d2, H, nu, S, _ = gate
        prior_xy = track.x[:2].copy()
        K = track.P @ H.T @ np.linalg.inv(S)
        track.x = track.x + K @ nu
        track.P = (np.eye(4) - K @ H) @ track.P
        track.P = (track.P + track.P.T) / 2
        track.seen_xy, track.seen_P = track.x[:2].copy(), track.P[:2, :2].copy()
        alpha = self.cfg['score_alpha']
        track.score += alpha * (ob.score - track.score)
        self._vote(track, ob.class_id, ob.score, t)
        size = np.array([ob.size.x, ob.size.y, ob.size.z])
        if np.any(size):
            track.size = size if not np.any(track.size) else \
                track.size + self.cfg['size_alpha'] * (size - track.size)
        track.z += self.cfg['size_alpha'] * (z[2] - track.z)
        track.hits += 1
        dt, track.last_seen = t - track.last_seen, t
        track.backend, track.backend_id = backend, ob.backend_id
        track.source = SOURCE_LIVE
        track.fov_miss_since = None
        if not track.confirmed:
            cand = self.cfg['candidate']
            track.hit_times = [h for h in track.hit_times if t - h <= cand['time']] + [t]
            self._lidar_check(track, ob)
            if len(track.hit_times) >= cand['hits'] and self._lidar_allows(track):
                track.confirmed = True
                track.hit_times = []
            return
        self._classify(track, dt, Rz, c)
        check = self.cfg['heading_check']
        if track.motion != MOTION_STATIC:
            track.anchor = None
            return
        # The CV prediction follows a turn's sweep, so the residual is taken against a
        # slow anchor of the static position instead of the prior estimate.
        if track.anchor is None:
            track.anchor, track.anchor_t = prior_xy, t
        gain = 1 - math.exp(-(t - track.anchor_t) / check['anchor_tau_s'])
        track.anchor = track.anchor + gain * (z[:2] - track.anchor)
        track.anchor_t = t
        if track.hits >= check['min_hits'] and yaw_rate is not None:
            offset = track.anchor - c[:2]
            rho = float(np.hypot(*offset))
            if rho > 1e-3:
                n = np.array([-offset[1], offset[0]]) / rho
                a = float((z[:2] - track.anchor) @ n) / rho
                self.heading_samples.append((t, a, yaw_rate, track.id))

    def _displaced(self, track, Rz):
        """Return whether a STATIC track's estimate left its slow anchor beyond the noise.

        Velocity alone misses a slow mover: its speed can sit between the release and
        the bound for good. Displacement grows with time while the noise does not. Only
        groups with ``move_chi2`` use it: a moored buoy's heading error (bias that turns
        with the bearing, lag in turns) displaces it by metres at range.
        """
        chi2 = self._spec(track).get('move_chi2')
        if track.anchor is None or not chi2:
            return False
        delta = track.x[:2] - track.anchor
        S = Rz[:2, :2] + track.P[:2, :2]
        return float(delta @ np.linalg.solve(S, delta)) > chi2

    def _classify(self, track, dt, Rz, c):
        """Hysteresis in seconds of consecutive evidence, so it does not depend on the rate."""
        spec, cfg = self._spec(track), self.cfg['motion']
        rho = float(np.hypot(*(track.x[:2] - c[:2])))
        bound, speed = speed_bound(track.x, track.P, cfg, rho * self.lag_speed)
        track.speed_bound = bound
        step = min(max(dt, 0.0), cfg['max_step_s'])
        if speed > bound or self._displaced(track, Rz):
            track.move_s, track.static_s = track.move_s + step, 0.0
        elif speed < cfg['release_frac'] * bound and bound <= cfg['static_bound_max_mps']:
            # A young track's wide bound would call anything static.
            track.move_s, track.static_s = 0.0, track.static_s + step
        else:
            track.move_s = track.static_s = 0.0
        if track.motion == MOTION_UNKNOWN and self._prior_motion(track.class_id) == \
                MOTION_UNKNOWN and track.hits < cfg['n_unknown_min']:
            return
        eps = 1e-6
        if track.motion != MOTION_MOVING and track.move_s >= spec['move_s'] - eps:
            track.motion = MOTION_MOVING
        elif track.motion != MOTION_STATIC and track.static_s >= spec['static_s'] - eps:
            track.motion = MOTION_STATIC

    def _start(self, ob, backend, z, Rz, velocity, t):
        spec = self._spec(ob.class_id)
        x = np.zeros(4)
        x[:2] = z[:2]
        if velocity is not None:
            x[2:] = velocity[0]
        P = np.zeros((4, 4))
        P[:2, :2] = Rz
        P[2:, 2:] = np.eye(2) * spec['sigma_v0'] ** 2
        track = TrackState(
            id=self.next_id, class_id=ob.class_id, group=self.group(ob.class_id), x=x, P=P,
            t=t, first_seen=t, last_seen=t, score=float(ob.score),
            motion=self._prior_motion(ob.class_id), z=float(z[2]),
            size=np.array([ob.size.x, ob.size.y, ob.size.z]), backend=backend,
            backend_id=ob.backend_id, hits=1, hit_times=[t],
            votes={ob.class_id: float(ob.score)}, vote_t=t)
        self.next_id += 1
        self._lidar_check(track, ob)
        track.confirmed = self.cfg['candidate']['hits'] <= 1 and self._lidar_allows(track)
        self.all.append(track)

    def _lidar_located(self, t, ob, z, Rz, velocity, yaw_rate):
        """The measurement row, with the lidar's position where its returns support it.

        Support (covered, supported) is kept per observation for the candidate gate. With
        lidar_support.refine, a supported observation takes the supporting returns' centroid,
        pushed out along the bearing by the class radius, and an isotropic sigma_m (plus the
        frame's pose and heading terms, which the lidar shares) in place of the ZED's depth
        and its depth_k term.
        """
        self._support_of[id(ob)] = (False, False, None)
        if self.support is None:
            return ob, z, Rz, velocity
        radii = self.cfg.get('radius', {})
        radius = radii.get(ob.class_id, radii.get('default', 0.0))
        covered, _, supported, centroid = self.support.locate(t, ob.class_id, z[:2], radius)
        owner = next((tr for tr in self.all if supported and tr.confirmed and math.hypot(
            *(tr.x[:2] - centroid)) <= self.support.cfg['owned_m']), None)
        # Returns a confirmed track already stands on: a second class on the same object
        # (11-28: a camera green_pole on the bearing of the ball and the red pole). It gives
        # no support; a candidate on them folds its class votes into that track instead.
        self._support_of[id(ob)] = (covered, supported and owner is None, owner)
        cfg = self.support.cfg
        if not (supported and cfg.get('refine')):
            return ob, z, Rz, velocity
        meas = self.cfg['meas']
        z = np.array(z, dtype=float)
        origin = self.support.clouds[-1][1]
        offset = centroid - origin
        rho = max(float(np.hypot(*offset)), 1e-3)
        # The returns are the near surface: the centre is a class radius further out.
        z[:2] = centroid + radius * offset / rho
        offset, rho = z[:2] - origin, rho + radius
        n = np.array([-offset[1], offset[0]]) / rho
        tangential = (rho * math.radians(meas['heading_sigma_deg'])) ** 2 + \
            (rho * meas['lag_sigma_s'] * abs(yaw_rate or 0.0)) ** 2
        Rz = np.eye(2) * (cfg['sigma_m'] ** 2 + meas['pose_sigma_m'] ** 2) + \
            tangential * np.outer(n, n)
        self.lidar_counts['refined'] += 1
        return ob, z, Rz, velocity

    def _owner(self, ob):
        owner = self._support_of.get(id(ob), (False, False, None))[2]
        return owner if owner is not None and owner.group == self.group(ob.class_id) else None

    def _vote(self, track, class_id, score, t):
        """Decay the class histogram to t, add one vote, then report its argmax with margin.

        The first class to confirm no longer owns the object: a red pole first seen as a
        red_buoy (11-28) turns red_pole_buoy once its votes lead by class_vote.margin.
        """
        cfg = self.cfg['class_vote']
        decay = math.exp(-max(t - track.vote_t, 0.0) / cfg['tau_s'])
        track.votes = {c: v * decay for c, v in track.votes.items()}
        track.votes[class_id] = track.votes.get(class_id, 0.0) + float(score)
        track.vote_t = t
        best = max(track.votes, key=track.votes.get)
        if best != track.class_id and self.group(best) == track.group and \
                track.votes[best] >= cfg['margin'] * track.votes.get(track.class_id, 0.0):
            track.class_id = best
            self.reclassed += 1

    def _fold_owned(self, t):
        """Fold a candidate standing on a confirmed track's lidar returns into that track.

        The lidar says they are one object: the candidate's class votes join the owner's
        (which may change its class), and the candidate goes.
        """
        keep, live = [], {id(track) for track in self.all}
        for track in self.all:
            owner = track.owner
            if track.confirmed or owner is None or id(owner) not in live or \
                    owner.group != track.group:
                keep.append(track)
                continue
            for class_id, votes in track.votes.items():
                self._vote(owner, class_id, votes * math.exp(
                    -max(t - track.vote_t, 0.0) / self.cfg['class_vote']['tau_s']), t)
            self.lidar_counts['folded'] += 1
        self.all = keep

    def _lidar_check(self, track, ob):
        if self.support is None:
            return
        covered, supported, owner = self._support_of.get(id(ob), (False, False, None))
        track.lidar_checks += covered
        track.lidar_hits += supported
        if owner is not None and owner is not track:
            self.lidar_counts['owned'] += 1
            track.owner = owner

    def _lidar_allows(self, track):
        """Whether a candidate with enough camera hits may confirm; flags how it did."""
        if self.support is None:
            return True
        if not track.lidar_checks:          # the lidar never covered it: as before, flagged
            track.lidar = LIDAR_UNCOVERED
            self.lidar_counts['uncovered'] += 1
            return True
        if track.lidar_checks < self.support.cfg['min_checks']:
            self.lidar_counts['held'] += 1
            return False
        if track.lidar_hits >= self.support.cfg['min_fraction'] * track.lidar_checks:
            track.lidar = LIDAR_SUPPORTED
            self.lidar_counts['supported'] += 1
            return True
        self.lidar_counts['held'] += 1
        return False

    def add_prior(self, class_id, xy, sigma_m, now):
        """Add a course-map entry as a SOURCE_PRIOR STATIC track (§5.6)."""
        cm = self.cfg['course_map']
        spec = self._spec(class_id)
        P = np.zeros((4, 4))
        P[:2, :2] = np.eye(2) * (sigma_m ** 2 + cm['prior_sigma_m'] ** 2)
        P[2:, 2:] = np.eye(2) * spec['sigma_v0'] ** 2
        track = TrackState(
            id=self.next_id, class_id=class_id, group=self.group(class_id),
            x=np.array([xy[0], xy[1], 0.0, 0.0]), P=P, t=now, first_seen=now, last_seen=now,
            score=cm['prior_confidence'], motion=MOTION_STATIC, source=SOURCE_PRIOR,
            confirmed=True)
        self.next_id += 1
        self.all.append(track)
        return track

    def in_view(self, R, p, frame, xy):
        """Whether xy lies within the camera's hfov/2 plus ``assoc_fov_margin_deg``, at any range.

        The gate pass skips a confirmed STATIC track outside it. The radial term (depth_k rho^2: 18 m at
        30 m) otherwise lets a far observation gate on a track that lies along the same bearing
        behind the camera, and each update drags that track out along the ray (crane sim 12-06:
        gate 1's red pole, passed and behind the boat, was pulled 3 -> 40 m out by gate 2's red
        pole seen at 26-30 m, and paired with gate 1's green as a phantom gate 2). The margin is
        for the heading noise (heading_sigma_deg) at the edge of the image.
        """
        forward = R[:, 2] if 'optical' in frame else R[:, 0]
        offset = np.asarray(xy) - p[:2]
        if float(np.hypot(*offset)) < 1e-3 or not np.any(forward[:2]):
            return True
        bearing = wrap(math.atan2(offset[1], offset[0]) - math.atan2(forward[1], forward[0]))
        return abs(bearing) <= self.cfg['fov']['hfov'] / 2 + \
            math.radians(self.cfg.get('assoc_fov_margin_deg', 10.0))

    def in_fov(self, R, p, frame, xy):
        """Return whether xy is in the backend FOV and range; optical frames look along z."""
        fov = self.cfg['fov']
        forward = R[:, 2] if 'optical' in frame else R[:, 0]
        offset = np.asarray(xy) - p[:2]
        rho = float(np.hypot(*offset))
        if rho > fov['range'] or rho < 1e-3 or not np.any(forward[:2]):
            return False
        bearing = wrap(math.atan2(offset[1], offset[0]) - math.atan2(forward[1], forward[0]))
        return abs(bearing) <= fov['hfov'] / 2

    def _miss_in_fov(self, R, p, frame, live, matched, t):
        """Negative evidence: a STATIC track in view that nobody sees for a while is gone."""
        for k, track in enumerate(live):
            if k in matched or not track.confirmed or track.motion != MOTION_STATIC:
                continue
            if not self.in_fov(R, p, frame, track.x[:2]):
                track.fov_miss_since = None
            elif track.fov_miss_since is None:
                track.fov_miss_since = t

    def expire(self, now):
        cfg = self.cfg
        keep = []
        for track in self.all:
            age = now - track.last_seen
            if not track.confirmed:
                alive = age <= cfg['candidate']['timeout']
            else:
                alive = age <= cfg['timeout'][MOTION_NAMES[track.motion]] and (
                    track.fov_miss_since is None
                    or now - track.fov_miss_since <= cfg['miss_in_fov_s'])
            if alive:
                keep.append(track)
        self.all = keep
