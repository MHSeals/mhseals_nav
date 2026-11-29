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

    def add(self, t, origin, points, intensity=None):
        """Keep one cloud: ``points`` (N, 3) and the sensor ``origin`` in the tracking frame.

        Support only (the costmap takes every return): a return counts when it is within
        z_band (its floor above the waterline) and, given ``intensity``, at least
        min_intensity: 11-28 water and wake returns sat at z -0.08 with intensity ~2.
        """
        cfg = self.cfg
        points = np.asarray(points, dtype=float).reshape(-1, 3)
        low, high = cfg['z_band']
        d = points[:, :2] - np.asarray(origin[:2], dtype=float)
        rho = np.hypot(d[:, 0], d[:, 1])
        keep = (points[:, 2] >= low) & (points[:, 2] <= high) & (rho <= cfg['max_range_m'] * 2)
        if intensity is not None:
            keep &= np.asarray(intensity, dtype=float).reshape(-1) >= cfg['min_intensity']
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
        return self.locate(t, class_id, xy, radius)[:3]

    def locate(self, t, class_id, xy, radius=0.0):
        """As ``check``, plus the supporting returns' centroid (tracking frame) or None.

        The centroid is that of the nearest compact group of returns in the gate (within
        cluster_m in range of the nearest), so a second object behind on the same bearing
        does not pull it: the lidar's range replaces the camera's depth.
        """
        cfg = self.cfg
        near = [c for c in self.clouds if abs(c[0] - t) <= cfg['max_age_s']]
        if not near:
            return False, 0, False, None
        origin = near[-1][1]
        rng = float(math.hypot(*(np.asarray(xy[:2], dtype=float) - origin)))
        if not cfg['min_range_m'] <= rng <= cfg['max_range_m']:
            return False, 0, False, None
        bearing = math.atan2(xy[1] - origin[1], xy[0] - origin[0])
        half = math.radians(cfg['bearing_deg']) + math.atan2(radius, max(rng, 1e-3))
        lo, hi = cfg['range_ratio']
        r_lo, r_hi = rng * lo - cfg['range_margin_m'], rng * hi + cfg['range_margin_m']
        flank = half + math.radians(cfg['flank_deg'])
        need, best, scans, centroid = self.min_points(class_id), 0, 0, None
        # Per scan, not summed over the scans in max_age_s: min_points is a scan's density,
        # and min_scans of the recent scans must each hold it on this bearing (an object
        # returns scan after scan; a water or wake return is one scan's speck).
        for _, _, rho, theta in near:
            off = np.abs((theta - bearing + math.pi) % (2 * math.pi) - math.pi)
            band = (rho >= r_lo) & (rho <= r_hi)
            count = int(np.count_nonzero(band & (off <= half)))
            beside = int(np.count_nonzero(band & (off > half) & (off <= flank)))
            # A buoy is a compact return with open water beside it at its range; a shore or
            # a wall at that range fills the flanks as densely as the gate.
            if count >= need and beside <= cfg['flank_ratio'] * count:
                scans += 1
                centroid = self._centroid(origin, rho, theta, band & (off <= half))
            best = max(best, count)
        if scans >= cfg['min_scans']:
            return True, best, True, centroid
        return True, best, False, None

    def _centroid(self, origin, rho, theta, gate):
        r, b = rho[gate], theta[gate]
        group = r <= r.min() + self.cfg['cluster_m']
        r, b = r[group], b[group]
        return origin + np.array([np.mean(r * np.cos(b)), np.mean(r * np.sin(b))])
