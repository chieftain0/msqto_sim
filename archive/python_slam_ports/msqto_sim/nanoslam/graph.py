"""2D pose-graph optimisation, as described in the NanoSLAM paper (Sec. V-B).

Nodes are poses (x, y, yaw). Each edge says "pose j, seen from pose i, is at z":
odometry edges link consecutive poses, loop-closure edges come from ICP. An edge with
information weight w costs w * |e|^2, e being how far the current poses are from
agreeing with z. Gauss-Newton repeatedly linearises all edges and solves
H dx = -b for the correction of every pose at once (Grisetti et al., "A Tutorial on
Graph-Based SLAM", 2010). The first pose is held fixed, which fixes the map's origin.

Solving H dx = -b fast (also as in NanoSLAM): H is sparse, because a pose only
touches its neighbours. Reverse Cuthill-McKee (RCM) renumbers the poses so that
non-zeros sit close to the diagonal (a loop of N poses becomes a band 2 poses wide);
a "skyline" Cholesky factorisation then only works inside that band.
"""
import math
from collections import deque

from . import se2

ANCHOR_WEIGHT = 1e6


class PoseGraph:
    def __init__(self):
        self.poses = []          # [(x, y, yaw)]
        self.edges = []          # [(i, j, z, info 3x3, dcs_phi or None)]

    def add_pose(self, pose):
        self.poses.append(tuple(pose))
        return len(self.poses) - 1

    def add_edge(self, i, j, z, w_xy=1.0, w_yaw=1.0, info=None, dcs_phi=None):
        """Edge "pose j seen from pose i is z". Weight it either with diagonal weights
        (w_xy, w_xy, w_yaw) or a full 3 x 3 information matrix `info`. dcs_phi makes it
        robust (Dynamic Covariance Scaling, Agarwal et al. 2013): an edge that disagrees
        with the rest of the graph is down-weighted instead of bending it."""
        if info is None:
            info = ((w_xy, 0.0, 0.0), (0.0, w_xy, 0.0), (0.0, 0.0, w_yaw))
        self.edges.append((i, j, tuple(z), tuple(tuple(r) for r in info), dcs_phi))

    @staticmethod
    def _quad(e, info):
        return sum(e[r] * info[r][c] * e[c] for r in range(3) for c in range(3))

    def _scale(self, e, info, phi):
        """DCS weight (applied to the information matrix as s^2)."""
        if phi is None:
            return 1.0
        s = min(1.0, 2 * phi / (phi + self._quad(e, info)))
        return s * s

    # ---------------------------------------------------------------- error terms
    def _error(self, i, j, z):
        """e (3) and Jacobians A = de/dxi, B = de/dxj (3 x 3 each)."""
        xi, xj = self.poses[i], self.poses[j]
        ci, si = math.cos(xi[2]), math.sin(xi[2])
        cz, sz = math.cos(z[2]), math.sin(z[2])
        dx, dy = xj[0] - xi[0], xj[1] - xi[1]
        # pose j in i's frame, minus the measurement, rotated into z's frame
        lx, ly = ci * dx + si * dy - z[0], -si * dx + ci * dy - z[1]
        e = (cz * lx + sz * ly, -sz * lx + cz * ly, se2.wrap(xj[2] - xi[2] - z[2]))
        # d(Ri^T d)/dyaw_i
        rdx, rdy = -si * dx + ci * dy, -ci * dx - si * dy
        RzRi = ((cz * ci - sz * si, cz * si + sz * ci), (-sz * ci - cz * si, -sz * si + cz * ci))
        A = ((-RzRi[0][0], -RzRi[0][1], cz * rdx + sz * rdy),
             (-RzRi[1][0], -RzRi[1][1], -sz * rdx + cz * rdy),
             (0.0, 0.0, -1.0))
        B = ((RzRi[0][0], RzRi[0][1], 0.0),
             (RzRi[1][0], RzRi[1][1], 0.0),
             (0.0, 0.0, 1.0))
        return e, A, B

    def chi2(self):
        total = 0.0
        for i, j, z, info, phi in self.edges:
            e, _, _ = self._error(i, j, z)
            total += self._scale(e, info, phi) * self._quad(e, info)
        return total

    # ---------------------------------------------------------------- ordering
    def _rcm(self):
        n = len(self.poses)
        nbrs = [set() for _ in range(n)]
        for i, j, *_ in self.edges:
            if i != j:
                nbrs[i].add(j)
                nbrs[j].add(i)
        order, seen = [], [False] * n
        for start in sorted(range(n), key=lambda k: len(nbrs[k])):
            if seen[start]:
                continue
            seen[start] = True
            q = deque([start])
            while q:
                v = q.popleft()
                order.append(v)
                for w in sorted(nbrs[v] - {u for u in nbrs[v] if seen[u]}, key=lambda k: len(nbrs[k])):
                    seen[w] = True
                    q.append(w)
        order.reverse()
        return order

    # ---------------------------------------------------------------- solve
    def optimize(self, iterations=3, tol=1e-6):
        """Gauss-Newton; returns the chi2 after each iteration (index 0 = before)."""
        n = len(self.poses)
        history = [self.chi2()]
        if n < 2 or not self.edges:
            return history
        order = self._rcm()
        pos = [0] * n                     # pose -> position in the new numbering
        for k, v in enumerate(order):
            pos[v] = k
        for _ in range(iterations):
            H, b = {}, [0.0] * (3 * n)    # H: lower triangle {(row, col): value}, row >= col

            def add(r, c, v):
                if r < c:
                    r, c = c, r
                H[(r, c)] = H.get((r, c), 0.0) + v

            for i, j, z, info, phi in self.edges:
                e, A, B = self._error(i, j, z)
                sc = self._scale(e, info, phi)
                W = [[sc * info[r][c] for c in range(3)] for r in range(3)]
                for (bi, Ja), (bj, Jb) in (((i, A), (i, A)), ((i, A), (j, B)), ((j, B), (j, B))):
                    oa, ob = 3 * pos[bi], 3 * pos[bj]
                    WJb = [[sum(W[k][m] * Jb[m][c] for m in range(3)) for c in range(3)] for k in range(3)]
                    for r in range(3):
                        for c in range(3):
                            v = sum(Ja[k][r] * WJb[k][c] for k in range(3))
                            if v != 0.0 and (bi != bj or oa + r >= ob + c):
                                add(oa + r, ob + c, v)
                We = [sum(W[k][m] * e[m] for m in range(3)) for k in range(3)]
                for blk, J in ((i, A), (j, B)):
                    o = 3 * pos[blk]
                    for r in range(3):
                        b[o + r] += sum(J[k][r] * We[k] for k in range(3))
            o = 3 * pos[0]                # anchor pose 0
            for r in range(3):
                add(o + r, o + r, ANCHOR_WEIGHT)
            dx = _skyline_solve(H, [-v for v in b], 3 * n)
            for v in range(n):
                o = 3 * pos[v]
                x = self.poses[v]
                self.poses[v] = (x[0] + dx[o], x[1] + dx[o + 1], se2.wrap(x[2] + dx[o + 2]))
            history.append(self.chi2())
            if max(abs(v) for v in dx) < tol:
                break
        return history


def _skyline_solve(H, rhs, n):
    """Solve H x = rhs for symmetric positive definite H given as its lower triangle."""
    first = list(range(n))
    for (r, c) in H:
        if c < first[r]:
            first[r] = c
    L = []                                # L[i][k - first[i]] for k in first[i]..i
    for i in range(n):
        fi = first[i]
        row = [H.get((i, k), 0.0) for k in range(fi, i + 1)]
        for j in range(fi, i + 1):
            fj = first[j]
            Lj = L[j] if j < i else row
            s = row[j - fi]
            for k in range(max(fi, fj), j):
                s -= row[k - fi] * Lj[k - fj]
            if j < i:
                row[j - fi] = s / L[j][j - fj]
            else:
                if s <= 0.0:
                    raise ArithmeticError('pose graph matrix not positive definite')
                row[j - fi] = math.sqrt(s)
        L.append(row)
    y = [0.0] * n                         # L y = rhs
    for i in range(n):
        fi = first[i]
        s = rhs[i] - sum(L[i][k - fi] * y[k] for k in range(fi, i))
        y[i] = s / L[i][i - fi]
    x = y[:]                              # L^T x = y
    for i in range(n - 1, -1, -1):
        fi = first[i]
        x[i] /= L[i][i - fi]
        xi = x[i]
        for k in range(fi, i):
            x[k] -= L[i][k - fi] * xi
    return x
