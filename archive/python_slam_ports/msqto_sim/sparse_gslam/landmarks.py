"""The landmark graph: keyframe poses + wall lines (paper Sec. III-A, drone.cpp).

Edges:
  odometry   keyframe i-1 -> i, measured by odometry, information from the propagated
             odometry covariance (OdomProp, paper eq. 13-14)
  landmark   keyframe i sees line j at (rho, alpha) in its own frame; information from
             the line fit (lines.fit)
Optimising all of it moves the poses so every keyframe agrees on where each wall is.

Difference from the original: it optimises the whole landmark graph with g2o and
prunes it at each loop closure; here only the newest `window` keyframes move (older
ones are fixed but their line observations still hold the lines in place), which keeps
the pure-Python solve small. Same idea as the paper's pruning, applied continuously.
"""
import math

from ..nanoslam import se2


def _inv2(m):
    (a, b), (c, d) = m
    det = a * d - b * c
    return ((d / det, -b / det), (-c / det, a / det))


def _inv3(m):
    a = m
    det = (a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1]) - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
           + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]))
    inv = [[0.0] * 3 for _ in range(3)]
    for i in range(3):
        for j in range(3):
            r = [k for k in range(3) if k != j]
            c = [k for k in range(3) if k != i]
            minor = a[r[0]][c[0]] * a[r[1]][c[1]] - a[r[0]][c[1]] * a[r[1]][c[0]]
            inv[i][j] = (-1) ** (i + j) * minor / det
    return inv


def chi2_quantile(dof, p=0.99):
    """Wilson-Hilferty approximation of the chi-squared quantile."""
    z = {0.95: 1.6449, 0.99: 2.3263}[p]
    k = max(dof, 1)
    return k * (1 - 2 / (9 * k) + z * math.sqrt(2 / (9 * k))) ** 3


class OdomProp:
    """Odometry between keyframes with first-order covariance propagation."""

    def __init__(self, std_t, std_r, std_rt):
        self.std_t, self.std_r, self.std_rt = std_t, std_r, std_rt
        self.reset()

    def reset(self):
        self.pose = (0.0, 0.0, 0.0)
        self.cov = [[1e-6, 0, 0], [0, 1e-6, 0], [0, 0, 1e-6]]

    def step(self, d):
        dist = math.hypot(d[0], d[1])
        cu = ((self.std_t * dist) ** 2 + 1e-8, (self.std_t * dist) ** 2 + 1e-8,
              (self.std_r * abs(d[2]) + self.std_rt * dist) ** 2 + 1e-8)
        th = self.pose[2]
        c, s = math.cos(th), math.sin(th)
        J1 = [[1, 0, -s * d[0] - c * d[1]], [0, 1, c * d[0] - s * d[1]], [0, 0, 1]]
        J2 = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
        P = self.cov
        new = [[0.0] * 3 for _ in range(3)]
        for i in range(3):
            for j in range(3):
                new[i][j] = (sum(J1[i][k] * P[k][m] * J1[j][m] for k in range(3) for m in range(3))
                             + sum(J2[i][k] * cu[k] * J2[j][k] for k in range(3)))
        self.cov = new
        self.pose = se2.compose(self.pose, d)


def _line_in_frame(pose, rho, alpha):
    """Global line -> line seen from `pose`: (rho_l, alpha_l, flipped)."""
    a_l = alpha - pose[2]
    r_l = rho - (pose[0] * math.cos(alpha) + pose[1] * math.sin(alpha))
    if r_l < 0:
        return -r_l, se2.wrap(a_l + math.pi), True
    return r_l, se2.wrap(a_l), False


def line_to_global(pose, rho_l, alpha_l):
    a = alpha_l + pose[2]
    r = rho_l + pose[0] * math.cos(a) + pose[1] * math.sin(a)
    if r < 0:
        r, a = -r, a + math.pi
    return r, se2.wrap(a)


class LandmarkGraph:
    def __init__(self, window=12, assoc_thresh=0.3, max_gap=0.5, max_dist=10.0, iterations=10,
                 manhattan_std=None, manhattan_tol=math.radians(15)):
        self.window, self.assoc_thresh, self.max_gap = window, assoc_thresh, max_gap
        # msqto addition ("soft Manhattan world", as in SoMaSLAM): pull every line within
        # manhattan_tol of 0/90/180/270 deg onto it with this std; None = off
        self.manhattan_std, self.manhattan_tol = manhattan_std, manhattan_tol
        self.max_dist, self.iterations = max_dist, iterations
        self.poses = []          # keyframe estimates
        self.odo = []            # (i, j, z, info3)
        self.lms = []            # {'rho', 'alpha', 'seen_at' (travelled m), 's': (lo, hi), 'edges': [...]}
        self.obs = []            # {'kf', 'lm', 'z': (rho, alpha), 'info', 'start', 'end'} (local frame)
        self.travelled = 0.0
        self.rejected_batches = 0
        self.min_active = 1      # keyframes before this never move (pruned at loop closures)

    # ---------------------------------------------------------------- building
    def add_keyframe(self, pose, odo_z=None, odo_cov=None):
        self.poses.append(tuple(pose))
        k = len(self.poses) - 1
        if odo_z is not None:
            self.odo.append((k - 1, k, tuple(odo_z), _inv3(odo_cov)))
            self.travelled += math.hypot(odo_z[0], odo_z[1])
        return k

    def _associate(self, p1, p2):
        best, best_e = None, math.inf
        for j, lm in enumerate(self.lms):
            if self.travelled - lm['seen_at'] >= self.max_dist:
                continue
            ca, sa = math.cos(lm['alpha']), math.sin(lm['alpha'])
            a = (lm['rho'] * ca, lm['rho'] * sa)
            d = (-sa, ca)
            t1 = (p1[0] - a[0]) * d[0] + (p1[1] - a[1]) * d[1]
            t2 = (p2[0] - a[0]) * d[0] + (p2[1] - a[1]) * d[1]
            e = (math.dist(p1, (a[0] + t1 * d[0], a[1] + t1 * d[1]))
                 + math.dist(p2, (a[0] + t2 * d[0], a[1] + t2 * d[1])))
            lo, hi = min(t1, t2), max(t1, t2)
            s_lo, s_hi = lm['s']
            if s_lo > hi + self.max_gap or s_hi + self.max_gap < lo:
                continue
            if e < best_e:
                best, best_e = j, e
        return best if best_e <= self.assoc_thresh else None

    def add_observations(self, k, segments):
        """Associate segments seen from keyframe k, add edges, optimise, check.
        Returns (added, accepted)."""
        pose = self.poses[k]
        n_lm, n_obs = len(self.lms), len(self.obs)
        backup = (list(self.poses), [(lm['rho'], lm['alpha'], lm['s'], lm['seen_at']) for lm in self.lms])
        for seg in segments:
            p1, p2 = se2.apply(pose, seg.start), se2.apply(pose, seg.end)
            j = self._associate(p1, p2)
            if j is None:
                rho, alpha = line_to_global(pose, seg.rho, seg.alpha)
                ca, sa = math.cos(alpha), math.sin(alpha)
                d = (-sa, ca)
                ts = sorted(((p[0] - rho * ca) * d[0] + (p[1] - rho * sa) * d[1]) for p in (p1, p2))
                self.lms.append({'rho': rho, 'alpha': alpha, 'seen_at': self.travelled, 's': tuple(ts)})
                j = len(self.lms) - 1
            self.lms[j]['seen_at'] = self.travelled
            self.obs.append({'kf': k, 'lm': j, 'z': (seg.rho, seg.alpha), 'info': _inv2(seg.cov),
                             'start': seg.start, 'end': seg.end})
        if len(self.obs) == n_obs:
            self.optimize()
            return 0, True
        chi2, dof = self.optimize()
        if chi2 > chi2_quantile(dof, 0.99):
            # an association is wrong: drop this keyframe's line edges, restore the estimates
            self.obs = self.obs[:n_obs]
            self.lms = self.lms[:n_lm]
            self.poses = backup[0]
            for lm, (r, a, s, seen) in zip(self.lms, backup[1]):
                lm.update(rho=r, alpha=a, s=s, seen_at=seen)
            self.rejected_batches += 1
            self.optimize()
            return len(segments), False
        self._update_endpoints()
        return len(segments), True

    def _update_endpoints(self):
        """Algorithm 2: a line's extent = span of all its observed endpoints."""
        span = {}
        for o in self.obs:
            lm = self.lms[o['lm']]
            ca, sa = math.cos(lm['alpha']), math.sin(lm['alpha'])
            d = (-sa, ca)
            pose = self.poses[o['kf']]
            for p in (o['start'], o['end']):
                g = se2.apply(pose, p)
                t = (g[0] - lm['rho'] * ca) * d[0] + (g[1] - lm['rho'] * sa) * d[1]
                lo, hi = span.get(o['lm'], (math.inf, -math.inf))
                span[o['lm']] = (min(lo, t), max(hi, t))
        for j, s in span.items():
            self.lms[j]['s'] = s

    # ---------------------------------------------------------------- optimisation
    def _odo_error(self, i, j, z):
        e = se2.between(z, se2.between(self.poses[i], self.poses[j]))
        return (e[0], e[1], se2.wrap(e[2]))

    def optimize(self):
        """Gauss-Newton over the newest `window` keyframes and the lines they see.
        Returns (chi2, dof) of the active edges after optimising."""
        n = len(self.poses)
        first = max(self.min_active, n - self.window)  # keyframe 0 and old ones stay fixed
        active_kf = list(range(first, n))
        lm_set = sorted({o['lm'] for o in self.obs if o['kf'] >= first})
        var = {('p', k): 3 * i for i, k in enumerate(active_kf)}
        base = 3 * len(active_kf)
        for i, j in enumerate(lm_set):
            var[('l', j)] = base + 2 * i
        N = base + 2 * len(lm_set)
        odo = [e for e in self.odo if e[1] >= first]
        obs = [o for o in self.obs if o['kf'] >= first or ('l', o['lm']) in var]
        chi2 = 0.0
        for _ in range(self.iterations if N else 1):
            H = [[0.0] * N for _ in range(N)]
            b = [0.0] * N
            chi2 = 0.0
            for i, j, z, info in odo:
                e = self._odo_error(i, j, z)
                Ji, Jj = self._odo_jac(i, j, z)
                chi2 += _quad(e, info)
                blocks = [(var.get(('p', i)), Ji), (var.get(('p', j)), Jj)]
                _accumulate(H, b, e, info, blocks)
            for o in obs:
                e, Jp, Jl = self._obs_error(o)
                chi2 += _quad(e, o['info'])
                blocks = [(var.get(('p', o['kf'])), Jp), (var.get(('l', o['lm'])), Jl)]
                _accumulate(H, b, e, o['info'], blocks)
            for j in lm_set:
                e = self._manhattan_error(j)
                if e is not None:
                    _accumulate(H, b, (e,), ((1 / self.manhattan_std ** 2,),), [(var[('l', j)], ((0.0, 1.0),))])
            if not N:
                break
            for d in range(N):
                H[d][d] += 1e-6 + 1e-3 * H[d][d]      # light Levenberg-Marquardt damping
            dx = _solve(H, [-v for v in b])
            for k in active_kf:
                o_ = var[('p', k)]
                p = self.poses[k]
                self.poses[k] = (p[0] + dx[o_], p[1] + dx[o_ + 1], se2.wrap(p[2] + dx[o_ + 2]))
            for j in lm_set:
                o_ = var[('l', j)]
                lm = self.lms[j]
                r, a = lm['rho'] + dx[o_], lm['alpha'] + dx[o_ + 1]
                if r < 0:
                    r, a = -r, a + math.pi
                lm['rho'], lm['alpha'] = r, se2.wrap(a)
            if max((abs(v) for v in dx), default=0) < 1e-5:
                break
        chi2 = sum(_quad(self._odo_error(i, j, z), info) for i, j, z, info in odo) + \
            sum(_quad(self._obs_error(o)[0], o['info']) for o in obs)
        dof = 3 * len(odo) + 2 * len(obs)
        return chi2, dof

    def _manhattan_error(self, j):
        """Angle from line j's direction to the nearest multiple of 90 deg, or None."""
        if not self.manhattan_std:
            return None
        a = self.lms[j]['alpha']
        e = se2.wrap(a - round(a / (math.pi / 2)) * (math.pi / 2))
        return e if abs(e) <= self.manhattan_tol else None

    def _odo_jac(self, i, j, z):
        """Numerical Jacobians of the odometry error (3 x 3 each)."""
        e0 = self._odo_error(i, j, z)
        out = []
        for k in (i, j):
            J = [[0.0] * 3 for _ in range(3)]
            p = self.poses[k]
            for c in range(3):
                h = 1e-6
                q = list(p)
                q[c] += h
                self.poses[k] = tuple(q)
                e1 = self._odo_error(i, j, z)
                for r in range(3):
                    J[r][c] = (e1[r] - e0[r]) / h if r < 2 else se2.wrap(e1[r] - e0[r]) / h
            self.poses[k] = p
            out.append(J)
        return out

    def _obs_error(self, o):
        """Error of a line observation and its Jacobians (pose 2 x 3, line 2 x 2)."""
        lm = self.lms[o['lm']]
        p = self.poses[o['kf']]
        rho, alpha = lm['rho'], lm['alpha']
        r_l, a_l, flip = _line_in_frame(p, rho, alpha)
        e = (o['z'][0] - r_l, se2.wrap(o['z'][1] - a_l))
        s = -1.0 if flip else 1.0
        ca, sa = math.cos(alpha), math.sin(alpha)
        Jp = ((s * ca, s * sa, 0.0), (0.0, 0.0, 1.0))
        Jl = ((-s, s * (-p[0] * sa + p[1] * ca)), (0.0, -1.0))
        return e, Jp, Jl


def _quad(e, info):
    n = len(e)
    return sum(e[r] * info[r][c] * e[c] for r in range(n) for c in range(n))


def _accumulate(H, b, e, info, blocks):
    n = len(e)
    Ie = [sum(info[r][c] * e[c] for c in range(n)) for r in range(n)]
    for oa, Ja in blocks:
        if oa is None:
            continue
        ca = len(Ja[0])
        JtI = [[sum(Ja[r][i] * info[r][c] for r in range(n)) for c in range(n)] for i in range(ca)]
        for i in range(ca):
            b[oa + i] += sum(Ja[r][i] * Ie[r] for r in range(n))
        for ob, Jb in blocks:
            if ob is None:
                continue
            cb = len(Jb[0])
            for i in range(ca):
                for j in range(cb):
                    H[oa + i][ob + j] += sum(JtI[i][r] * Jb[r][j] for r in range(n))


def _solve(A, b):
    """Dense Cholesky solve (A symmetric positive definite)."""
    n = len(A)
    L = [[0.0] * n for _ in range(n)]
    for i in range(n):
        for j in range(i + 1):
            s = A[i][j] - sum(L[i][k] * L[j][k] for k in range(j))
            if i == j:
                L[i][i] = math.sqrt(max(s, 1e-12))
            else:
                L[i][j] = s / L[j][j]
    y = [0.0] * n
    for i in range(n):
        y[i] = (b[i] - sum(L[i][k] * y[k] for k in range(i))) / L[i][i]
    x = [0.0] * n
    for i in range(n - 1, -1, -1):
        x[i] = (y[i] - sum(L[k][i] * x[k] for k in range(i + 1, n))) / L[i][i]
    return x
