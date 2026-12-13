"""NanoSLAM: scans, loop closures and the pose graph (port of NanoSLAM main_app.c,
scan_log.c, with the GAP9 side written from the paper).

Feed it one frame at a time (NanoSLAM uses 7.5 Hz: every second ToF frame):

    slam = NanoSLAM()
    event = slam.update(odom_pose, frame_points)

  odom_pose     (x, y, yaw) from odometry (the drone's own state estimate); it may
                drift, which is what SLAM corrects
  frame_points  FrameExtractor.points(...) for this frame, in the body frame
  event         None, or a dict telling the flight code what to do:
                  {'type': 'scan', 'loop': False}   corner seen: stop, then call
                      slam.start_scan() and spin 45 deg (reference scan)
                  {'type': 'scan', 'loop': True, 'goto': (x, y)}   back near a stored
                      scan: fly to (x, y) (SLAM frame), stop, start_scan(), spin
                  {'type': 'optimized', ...}  loop closure done: ICP result and the
                      graph statistics; slam.pose() has jumped to the corrected pose

Keep calling update() while stopping, flying to the point and spinning: the scan is
the `scan_frames` frames from start_scan() on (NanoSLAM: 20 frames, ~2.7 s).

slam.pose() is the corrected current pose; slam.to_map(odom_pose) corrects any
odometry pose; slam.trajectory() / slam.map_points() give the optimised path and map.

Rules kept from the original (values in NanoSlamConfig):
  * a reference scan when a corner is seen and the last scan is > 1.2 m away
  * a loop-closure scan when a stored scan is < 0.6 m away and the last scan > 1 m away
  * the scan is the points of `scan_frames` frames, each placed with its pose estimate
  * ICP of the new scan against the old one (24 iterations, pairs < 0.3 m); accepted
    if the fit is good, then an edge with 20 x the odometry weight, then optimise
  * the current pose is then corrected by how much the newest scan pose moved
"""
from dataclasses import dataclass
import math

from . import se2
from .corner import corner_detected
from .graph import PoseGraph
from .icp import constraint_ratio, icp


@dataclass
class NanoSlamConfig:
    scan_frames: int = 20              # frames per scan (spin 45 deg while recording)
    corner_scan_spacing: float = 1.2   # m, reference scan only if the last scan is further
    loop_radius: float = 0.6           # m, a stored scan this close -> loop-closure scan
    loop_scan_spacing: float = 1.0     # m, ... and the last scan is further than this
    max_scans: int = 50                # scan log size (as on the drone)
    icp_iterations: int = 24
    icp_max_dist: float = 0.3          # m, pairs further apart are ignored
    icp_max_rms: float = 0.05          # m, accept the match only if the pairs fit this well
    icp_min_matched: float = 0.5       # ... and this fraction of points found a partner
    odom_weight_xy: float = 1.0        # information weights (NanoSLAM: Omega = I and 20 I)
    odom_weight_yaw: float = 1.0
    loop_weight: float = 20.0
    gn_iterations: int = 3
    min_constraint: float = 0.0        # msqto addition, off = as NanoSLAM: reject loop
                                       # closures whose scans only see parallel walls
                                       # (icp.constraint_ratio below this, e.g. 0.1)
    corner_scale: float = 1.0          # corner detector thresholds: points per frame / 32


class NanoSLAM:
    def __init__(self, cfg=None):
        self.cfg = cfg or NanoSlamConfig()
        self.graph = PoseGraph()
        self.odom = []                 # odometry pose of every node
        self.frames = []               # body-frame points of every node
        self.scans = []                # [{'id', 'x', 'y', 'yaw', 'loop_with'}]  (= scan_log)
        self.loops = []                # accepted loop closures (for plots / reports)
        self.rejected = []             # ICP results that were not good enough
        self.last_scan_xy = (100.0, 100.0)
        self.state = 'explore'
        self.pending = None            # scan being recorded: {'id', 'until', 'match'}

    # ---------------------------------------------------------------- poses
    def _add_node(self, odom_pose, points):
        if self.odom:
            delta = se2.between(self.odom[-1], odom_pose)
            est = se2.compose(self.graph.poses[-1], delta)
            k = self.graph.add_pose(est)
            self.graph.add_edge(k - 1, k, delta, self.cfg.odom_weight_xy, self.cfg.odom_weight_yaw)
        else:
            k = self.graph.add_pose(tuple(odom_pose))
        self.odom.append(tuple(odom_pose))
        self.frames.append(list(points))
        return k

    def pose(self):
        """Current pose in the SLAM frame (odometry corrected by every loop closure)."""
        return self.graph.poses[-1] if self.graph.poses else None

    def to_map(self, odom_pose):
        """Correct an odometry pose newer than the last update()."""
        return se2.compose(self.graph.poses[-1], se2.between(self.odom[-1], odom_pose))

    def trajectory(self):
        return list(self.graph.poses)

    def map_points(self, ids=None):
        pts = []
        for k in (range(len(self.frames)) if ids is None else ids):
            pose = self.graph.poses[k]
            pts.extend(se2.apply(pose, p) for p in self.frames[k])
        return pts

    # ---------------------------------------------------------------- scan log
    def _dist_to_last_scan(self, xy):
        return math.dist(xy, self.last_scan_xy)

    def _nearby_scan(self, xy):
        for s in self.scans:            # first match, as in check_for_nearby_scans()
            if math.dist(xy, (s['x'], s['y'])) < self.cfg.loop_radius:
                return s
        return None

    def _log_scan(self, k, match):
        if len(self.scans) >= self.cfg.max_scans:
            return False
        x, y, yaw = self.graph.poses[k]
        self.scans.append({'id': k, 'x': x, 'y': y, 'yaw': yaw,
                           'loop_with': match['id'] if match else None})
        self.last_scan_xy = (x, y)
        return True

    # ---------------------------------------------------------------- main step
    def update(self, odom_pose, points):
        k = self._add_node(odom_pose, points)
        cfg = self.cfg
        if self.state == 'explore':
            xy = self.graph.poses[k][:2]
            match = self._nearby_scan(xy)
            if match and self._dist_to_last_scan(xy) > cfg.loop_scan_spacing:
                self.state = 'goto'
                self.pending = {'match': match}
                return {'type': 'scan', 'loop': True, 'goto': (match['x'], match['y'])}
            if self._dist_to_last_scan(xy) > cfg.corner_scan_spacing and \
                    corner_detected(points, cfg.corner_scale):
                self.state = 'goto'
                self.pending = {'match': None}
                return {'type': 'scan', 'loop': False}
            return None
        if self.state == 'scanning' and k >= self.pending['until']:
            self.state = 'explore'
            match, self.pending = self.pending['match'], None
            if match is not None:
                return self._close_loop(self.scans[-1]['id'], match['id'])
        return None

    def start_scan(self):
        """Begin recording the scan that update() asked for: call it once the drone has
        stopped (and, for a loop closure, reached the 'goto' point), then spin.
        Returns False if the scan log is full (no scan; carry on exploring)."""
        k = len(self.graph.poses) - 1
        match = self.pending['match'] if self.pending else None
        if not self._log_scan(k, match):
            self.state, self.pending = 'explore', None
            return False
        self.state = 'scanning'
        self.pending = {'match': match, 'until': k + self.cfg.scan_frames}
        return True

    # ---------------------------------------------------------------- loop closure
    def _close_loop(self, cur, ref):
        n, cfg = self.cfg.scan_frames, self.cfg
        cur_pts = self.map_points(range(cur, min(cur + n, len(self.frames))))
        ref_pts = self.map_points(range(ref, min(ref + n, len(self.frames))))
        T, rms, matched = icp(ref_pts, cur_pts, iterations=cfg.icp_iterations, max_dist=cfg.icp_max_dist)
        result = {'type': 'optimized', 'cur': cur, 'ref': ref, 'icp': T, 'icp_rms': rms,
                  'icp_matched': matched, 'accepted': False}
        if cfg.min_constraint > 0:
            result['constraint'] = min(constraint_ratio(cur_pts), constraint_ratio(ref_pts))
        if not (rms <= cfg.icp_max_rms and matched >= cfg.icp_min_matched) or \
                result.get('constraint', 1.0) < cfg.min_constraint:
            self.rejected.append(result)
            return result
        # The loop edge: where the corrected current scan pose is, seen from the old scan.
        corrected = se2.compose(T, self.graph.poses[cur])
        z = se2.between(self.graph.poses[ref], corrected)
        self.graph.add_edge(ref, cur, z, cfg.loop_weight * cfg.odom_weight_xy, cfg.loop_weight * cfg.odom_weight_yaw)
        before = self.graph.poses[-1]
        result['chi2'] = self.graph.optimize(cfg.gn_iterations)
        for s in self.scans:            # update_optimized_poses()
            s['x'], s['y'], s['yaw'] = self.graph.poses[s['id']]
        self.last_scan_xy = (self.scans[-1]['x'], self.scans[-1]['y'])
        after = self.graph.poses[-1]
        result.update(accepted=True, jump=(after[0] - before[0], after[1] - before[1],
                                          se2.wrap(after[2] - before[2])))
        self.loops.append(result)
        return result
