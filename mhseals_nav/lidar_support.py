"""Lidar support for camera candidates: a new track confirms only over lidar returns.

A camera candidate (tracker.yaml ``lidar_support``) needs lidar returns near its bearing, in a
range window wide enough for the ZED's depth error, before it confirms. Where the lidar does
not cover it (no recent cloud, or out of range) the candidate confirms as before and is
counted as uncovered. Pure numpy: the node feeds clouds already in the tracking frame.
"""

from collections import deque
from fnmatch import fnmatch
import math

import numpy as np


class LidarSupport:
    def __init__(self, cfg):
        self.cfg = cfg
        self.clouds = deque()       # (t, origin xy, point ranges, point bearings)

    def add(self, t, origin, points):
        """Keep one cloud: ``points`` (N, 3) and the sensor ``origin`` in the tracking frame."""
        cfg = self.cfg
        points = np.asarray(points, dtype=float).reshape(-1, 3)
        low, high = cfg['z_band']
        d = points[:, :2] - np.asarray(origin[:2], dtype=float)
        rho = np.hypot(d[:, 0], d[:, 1])
        keep = (points[:, 2] >= low) & (points[:, 2] <= high) & (rho <= cfg['max_range_m'] * 2)
        self.clouds.append((t, np.asarray(origin[:2], dtype=float), rho[keep],
                            np.arctan2(d[keep, 1], d[keep, 0])))
        while self.clouds and self.clouds[0][0] < t - cfg['buffer_s']:
            self.clouds.popleft()

    def min_points(self, class_id):
        thin = self.cfg.get('thin') or {}
        if any(fnmatch(class_id, pattern) for pattern in thin.get('match', [])):
            return thin['min_points']
        return self.cfg['min_points']

    def check(self, t, class_id, xy, radius=0.0):
        """Return (covered, points, supported) for an object at ``xy`` seen at time ``t``."""
        cfg = self.cfg
        near = [c for c in self.clouds if abs(c[0] - t) <= cfg['max_age_s']]
        if not near:
            return False, 0, False
        origin = near[-1][1]
        rng = float(math.hypot(*(np.asarray(xy[:2], dtype=float) - origin)))
        if not cfg['min_range_m'] <= rng <= cfg['max_range_m']:
            return False, 0, False
        bearing = math.atan2(xy[1] - origin[1], xy[0] - origin[0])
        half = math.radians(cfg['bearing_deg']) + math.atan2(radius, max(rng, 1e-3))
        lo, hi = cfg['range_ratio']
        r_lo, r_hi = rng * lo - cfg['range_margin_m'], rng * hi + cfg['range_margin_m']
        flank = half + math.radians(cfg['flank_deg'])
        need, best = self.min_points(class_id), 0
        # Per scan, not summed over the scans in max_age_s: min_points is a scan's density.
        for _, _, rho, theta in near:
            off = np.abs((theta - bearing + math.pi) % (2 * math.pi) - math.pi)
            band = (rho >= r_lo) & (rho <= r_hi)
            count = int(np.count_nonzero(band & (off <= half)))
            beside = int(np.count_nonzero(band & (off > half) & (off <= flank)))
            # A buoy is a compact return with open water beside it at its range; a shore or
            # a wall at that range fills the flanks as densely as the gate.
            if count >= need and beside <= cfg['flank_ratio'] * count:
                return True, count, True
            best = max(best, count)
        return True, best, False
