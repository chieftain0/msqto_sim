"""SparseGraphSLAM: landmark graph frontend + submap loop-closing pose graph backend
(drone.cpp and submap_loop_closer.cpp of the original).

    slam = SparseGraphSLAM()
    event = slam.update(odom_pose, frame_points)     # every frame; never asks to stop
    slam.pose()                                      # corrected current pose

event is None or {'type': 'loop', ...} after a loop closure. slam.trajectory() gives
the corrected pose of every frame so far, slam.frames the body-frame points.
"""
import math
from collections import deque
from dataclasses import dataclass

from ..nanoslam import PoseGraph, se2
from .landmarks import LandmarkGraph, OdomProp
from .lines import extract
from .submaps import Submap


@dataclass
class GraphSlamConfig:
    keyframe_dist: float = 0.5          # m   new keyframe after this much travel (drone.cpp)
    keyframe_angle: float = math.radians(30)
    multiscan_frames: int = 15          # frames combined for line extraction (~2 s)
    line_inlier: float = 0.04           # m
    line_min_points: int = 10
    line_min_length: float = 0.5        # m  (original 0.75 m; our frames are shorter)
    line_max_gap: float = 0.3           # m
    line_sigma: float = 0.03            # m, point noise for the line covariance
    odom_std_t: float = 0.1             # odometry error per metre (weight of odometry edges)
    odom_std_r: float = 0.1             # rad per rad turned
    odom_std_rt: float = 0.03           # rad per metre travelled
    window: int = 12                    # keyframes optimised in the landmark graph
    assoc_thresh: float = 0.3           # m, eq. 5 (original 0.5; corridors here are 1 m wide)
    landmark_max_gap: float = 0.5       # m
    landmark_max_dist: float = 10.0     # m travelled before a line can no longer be re-associated
    submap_length: float = 3.0          # m of trajectory per submap (original 6)
    submap_overlap: int = 2             # keyframes shared by consecutive submaps
    skip_recent: int = 4                # newest submaps not matched (~6 m of path; original 3 x 3 m)
    match_traj: float = 3.0             # m of trajectory in the query multiscan (original 5)
    match_every: int = 2                # try a loop closure every this many keyframes
    max_match_dist: float = 3.0         # m, only submaps this close (original 5)
    min_score: float = 0.7              # approximate-match score to accept (original 0.7)
    lin_window: float = 0.6             # m, search window (original 5 with branch and bound)
    ang_window: float = math.radians(12)
    loop_std_xy: float = 0.05           # m, loop edge uncertainty
    loop_std_yaw: float = math.radians(2)
    dcs_phi: float = 1.0                # robust kernel (original 1.0)
    pg_iterations: int = 20
    max_query_points: int = 200
    manhattan_deg: float = 0.0          # msqto addition: walls are at multiples of 90 deg in the
                                        # world (std of that prior in deg, e.g. 2); 0 = off
    manhattan_tol_deg: float = 15.0     # only lines within this of a multiple of 90 deg


class SparseGraphSLAM:
    def __init__(self, cfg=None):
        self.cfg = c = cfg or GraphSlamConfig()
        self.lm = LandmarkGraph(c.window, c.assoc_thresh, c.landmark_max_gap, c.landmark_max_dist,
                                manhattan_std=math.radians(c.manhattan_deg) if c.manhattan_deg > 0 else None,
                                manhattan_tol=math.radians(c.manhattan_tol_deg))
        self.lm.min_active = 1
        self.prop = OdomProp(c.odom_std_t, c.odom_std_r, c.odom_std_rt)
        self.pg = PoseGraph()
        self.pg_count = 0                    # keyframes copied into the pose graph
        self.T = (0.0, 0.0, 0.0)             # landmark-graph frame -> pose-graph frame
        self.frames, self.frame_kf = [], []  # per frame: points, (keyframe, offset)
        self.kf_points, self.kf_frame = [], []
        self.recent = deque(maxlen=c.multiscan_frames)
        self.prev_odom = None
        self.submaps, self.submap_start = [], 0
        self.loops, self.rejected, self.scans = [], [], []
        self.attempts = 0
        self.segments_seen = 0

    # ---------------------------------------------------------------- poses
    def _corr(self, k):
        return self.pg.poses[k] if k < self.pg_count else se2.compose(self.T, self.lm.poses[k])

    def pose(self):
        if not self.lm.poses:
            return None
        return se2.compose(self._corr(len(self.lm.poses) - 1), self.prop.pose)

    def trajectory(self):
        return [se2.compose(self._corr(k), off) for k, off in self.frame_kf]

    # ---------------------------------------------------------------- main step
    def update(self, odom_pose, points):
        c = self.cfg
        odom_pose = tuple(odom_pose)
        self.frames.append(list(points))
        self.recent.append((odom_pose, list(points)))
        if self.prev_odom is None:
            self.prev_odom = odom_pose
            self.lm.add_keyframe(odom_pose)
            self.pg.add_pose(odom_pose)
            self.pg_count = 1
            self.kf_points.append(list(points))
            self.kf_frame.append(0)
            self.frame_kf.append((0, (0.0, 0.0, 0.0)))
            return None
        self.prop.step(se2.between(self.prev_odom, odom_pose))
        self.prev_odom = odom_pose
        event = None
        off = self.prop.pose
        if math.hypot(off[0], off[1]) > c.keyframe_dist or abs(off[2]) >= c.keyframe_angle:
            event = self._new_keyframe(odom_pose, points)
        else:
            k = len(self.lm.poses) - 1
            self.kf_points[k].extend(se2.apply(off, p) for p in points)
            self.frame_kf.append((k, off))
        return event

    def _new_keyframe(self, odom_pose, points):
        c = self.cfg
        est = se2.compose(self.lm.poses[-1], self.prop.pose)
        k = self.lm.add_keyframe(est, self.prop.pose, self.prop.cov)
        self.prop.reset()
        self.kf_points.append(list(points))
        self.kf_frame.append(len(self.frames) - 1)
        self.frame_kf.append((k, (0.0, 0.0, 0.0)))
        # multiscan in this keyframe's frame (odometry between the recent frames)
        multiscan = []
        for op, pts in self.recent:
            rel = se2.between(odom_pose, op)
            multiscan.extend(se2.apply(rel, p) for p in pts)
        segs = extract(multiscan, c.line_inlier, c.line_min_points, c.line_min_length, c.line_max_gap,
                       c.line_sigma, seed=k)
        self.segments_seen += len(segs)
        self.lm.add_observations(k, segs)
        self._build_submaps()
        if k % c.match_every == 0:
            return self._try_loop_closure()
        return None

    # ---------------------------------------------------------------- submaps
    def _points_in(self, anchor, ks):
        a = self.lm.poses[anchor]
        out = []
        for k in ks:
            rel = se2.between(a, self.lm.poses[k])
            out.extend(se2.apply(rel, p) for p in self.kf_points[k])
        return out

    def _build_submaps(self):
        c, poses = self.cfg, self.lm.poses
        length, mid = 0.0, None
        for i in range(self.submap_start + 1, len(poses)):
            length += math.dist(poses[i][:2], poses[i - 1][:2])
            if mid is None and length > c.submap_length / 2:
                mid = i
            if length > c.submap_length:
                self.submaps.append(Submap(mid, self._points_in(mid, range(self.submap_start, i + 1))))
                self.submap_start = max(0, mid - c.submap_overlap)
                return

    # ---------------------------------------------------------------- loop closure
    def _try_loop_closure(self):
        c, poses = self.cfg, self.lm.poses
        n = len(poses)
        if len(self.submaps) <= c.skip_recent or n < 3:
            return None
        length, mid, start = 0.0, None, None
        for i in range(n - 2, -1, -1):
            length += math.dist(poses[i + 1][:2], poses[i][:2])
            if mid is None and length >= c.match_traj / 2:
                if i - self.pg_count < 2:
                    return None
                mid = i
            if length >= c.match_traj:
                start = i
                break
        if start is None:
            return None
        pts = self._points_in(mid, range(start, n))
        if len(pts) < 30:                      # too little seen along the last stretch to match
            return None
        if len(pts) > c.max_query_points:
            step = len(pts) / c.max_query_points
            pts = [pts[int(k * step)] for k in range(c.max_query_points)]
        mid_c = self._corr(mid)
        best = None
        for sm in self.submaps[:-c.skip_recent]:
            anchor_c = self._corr(sm.anchor)
            if math.dist(anchor_c[:2], mid_c[:2]) >= c.max_match_dist:
                continue
            guess = se2.between(anchor_c, mid_c)
            score, pose = sm.match(pts, guess, c.lin_window, c.ang_window)
            if best is None or score > best[0]:
                best = (score, pose, sm)
        if best is None:
            return None
        self.attempts += 1
        score, z, sm = best
        result = {'type': 'loop', 'ref': self.kf_frame[sm.anchor], 'cur': self.kf_frame[mid],
                  'ref_kf': sm.anchor, 'cur_kf': mid, 'score': score, 'accepted': False}
        if score < c.min_score:
            self.rejected.append(result)
            return result
        # copy the landmark graph's keyframes into the pose graph (state copying, eq. 20)
        before = self.pose()
        for k in range(self.pg_count, n):
            zk = se2.between(poses[k - 1], poses[k])
            info = self.lm.odo[k - 1][3]
            self.pg.add_pose(se2.compose(self.pg.poses[k - 1], zk))
            self.pg.add_edge(k - 1, k, zk, info=info)
        self.pg_count = n
        wl = 1 / c.loop_std_xy ** 2
        self.pg.add_edge(sm.anchor, mid, z, info=((wl, 0, 0), (0, wl, 0), (0, 0, 1 / c.loop_std_yaw ** 2)),
                         dcs_phi=c.dcs_phi)
        result['chi2'] = self.pg.optimize(c.pg_iterations)
        self.T = se2.compose(self.pg.poses[n - 1], se2.inverse(poses[n - 1]))
        self.lm.min_active = n                # prune: keyframes so far stay as they are
        after = self.pose()
        result.update(accepted=True, jump=(after[0] - before[0], after[1] - before[1],
                                          se2.wrap(after[2] - before[2])))
        self.loops.append(result)
        return result
