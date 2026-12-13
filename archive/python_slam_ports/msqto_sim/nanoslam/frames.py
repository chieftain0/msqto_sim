"""One ToF frame -> a few points in a horizontal slice (port of NanoSLAM scan.c).

NanoSLAM's rule (scan.c, extract_measurements + scan_extract_points), per sensor:
  1. keep only the middle rows (8 x 8: rows 2..5), which see the walls rather than the
     floor or ceiling
  2. per column, the median of the valid middle zones
  3. drop readings beyond `max_range` (0.8 m in NanoSLAM)
  4. if fewer than `min_columns` columns of a sensor are left (3), drop that sensor:
     a couple of isolated points are more often noise than wall
Differences from the original, because our geometry is known exactly:
  * each point is projected along its zone's real ray, including the sensor's mounting
    offset, and through the drone's roll and pitch when given, so a tilted drone still
    gives a level slice (the original assumes a level drone and a 45/8 deg column step)
  * any n x n zone layout works (our Gazebo model has 4 x 4; middle rows = 1..2)
"""
import math

from .. import tof_model

HORIZONTAL = ('front', 'back', 'left', 'right')


class FrameExtractor:
    def __init__(self, zones_per_side=None, max_range=0.8, min_columns=3):
        self.n = zones_per_side or tof_model.PARAMS['zones_per_side']
        self.max_range, self.min_columns = max_range, min_columns
        q = self.n // 4                                   # 8 -> rows 2..5, 4 -> rows 1..2
        self.rows = list(range(q, self.n - q)) if self.n >= 4 else list(range(self.n))
        self.min_columns = min(min_columns, self.n - 1)
        self.fov = tof_model.PARAMS['fov_deg']

    def _rays(self, roll_deg, pitch_deg):
        """{sensor: (offset, ray directions)} in the yaw-free body frame."""
        body_level = tof_model.sensor_rays(roll_deg, pitch_deg, 0.0)
        if self.n == tof_model.PARAMS['zones_per_side']:
            return body_level
        # sensor_rays uses the model's zone count; rebuild the rays for another layout
        from ..planner import _rpy_matrix
        body = _rpy_matrix(math.radians(roll_deg), math.radians(pitch_deg), 0.0)
        dirs = tof_model.zone_directions(self.n, self.fov)
        out = {}
        for name, (xyz, rpy) in tof_model.SENSORS.items():
            mount = _rpy_matrix(*rpy)
            R = [[sum(body[i][m] * mount[m][j] for m in range(3)) for j in range(3)] for i in range(3)]
            offset = [sum(body[i][k] * xyz[k] for k in range(3)) for i in range(3)]
            out[name] = (offset, [[sum(R[i][k] * d[k] for k in range(3)) for i in range(3)] for d in dirs])
        return out

    def points(self, zones, roll_deg=0.0, pitch_deg=0.0):
        """zones: {sensor name: [n*n ranges, row by row, Gazebo conventions]}.
        Returns [(x, y), ...] in the drone's body frame (x forward, y left), at most
        4 x n points."""
        rays = self._rays(roll_deg, pitch_deg)
        n, pts = self.n, []
        for name in HORIZONTAL:
            ranges = zones.get(name)
            if not ranges:
                continue
            offset, dirs = rays[name]
            found = []
            for col in range(n):
                cands = []
                for row in self.rows:
                    k = row * n + col
                    r = ranges[k]
                    if not math.isfinite(r) or r <= 0:
                        continue
                    d = dirs[k]
                    p = (offset[0] + r * d[0], offset[1] + r * d[1])
                    cands.append((math.hypot(p[0] - offset[0], p[1] - offset[1]), p))
                if not cands:
                    continue
                cands.sort()
                dist, p = cands[(len(cands) - 1) // 2]         # median by horizontal distance
                if dist <= self.max_range:
                    found.append(p)
            if len(found) >= self.min_columns:
                pts.extend(found)
        return pts
