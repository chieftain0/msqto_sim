"""Grid path planning on a known map, read straight from a Gazebo world file.

    world SDF --load_obstacles--> boxes/cylinders/cones --OccupancyGrid--> 2-D grid at flight height
              --astar--> chain of grid cells --shortcut--> a few straight-line waypoints

Only <collision> shapes of static models count as obstacles (visual-only models do not).
Each obstacle is grown ("inflated") by the drone's radius plus a safety margin, so the
planner can treat the drone as a single point: any free cell is a safe place for its centre.

Pure Python (no numpy) so it also runs on a laptop without Gazebo.
"""
import heapq
import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass

DRONE_RADIUS = 0.065   # m, centre to propeller tip (props at +-0.03, radius 0.02, rotated 45 deg)


# ------------------------------------------------------------------ poses
def _rpy_matrix(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch),
                              math.sin(pitch), math.cos(yaw), math.sin(yaw))
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


class Pose:
    """Rigid transform: rotation R (3x3) and translation t."""

    def __init__(self, R=None, t=(0.0, 0.0, 0.0)):
        self.R = R or [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
        self.t = list(t)

    @classmethod
    def from_sdf(cls, element):
        text = element.findtext('pose') if element is not None else None
        if not text:
            return cls()
        x, y, z, roll, pitch, yaw = (list(map(float, text.split())) + [0.0] * 6)[:6]
        return cls(_rpy_matrix(roll, pitch, yaw), (x, y, z))

    def __matmul__(self, other):
        R = [[sum(self.R[i][k] * other.R[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
        return Pose(R, self.apply(other.t))

    def apply(self, p):
        return [sum(self.R[i][k] * p[k] for k in range(3)) + self.t[i] for i in range(3)]

    def inverse_apply(self, p):
        d = [p[i] - self.t[i] for i in range(3)]
        return [sum(self.R[k][i] * d[k] for k in range(3)) for i in range(3)]


# ------------------------------------------------------------------ obstacles
@dataclass
class Obstacle:
    name: str
    kind: str            # 'box', 'cylinder' or 'cone'
    pose: Pose           # centre of the shape in the world
    size: tuple          # box: (sx, sy, sz); cylinder: (radius, length);
                         # cone: (base radius, length), base at z = -length/2, tip at +length/2 (SDF)

    def half_extents(self):
        if self.kind == 'box':
            return [s / 2 for s in self.size]
        r, length = self.size
        return [r, r, length / 2]

    def world_aabb(self):
        """Axis-aligned bounds (min xyz, max xyz) in the world."""
        h = self.half_extents()
        ext = [sum(abs(self.pose.R[i][k]) * h[k] for k in range(3)) for i in range(3)]
        return ([self.pose.t[i] - ext[i] for i in range(3)], [self.pose.t[i] + ext[i] for i in range(3)])

    def contains(self, p, grow=0.0):
        """Is world point p inside the shape, grown by `grow` metres?"""
        lx, ly, lz = self.pose.inverse_apply(p)
        if self.kind == 'box':
            hx, hy, hz = self.half_extents()
            return abs(lx) <= hx + grow and abs(ly) <= hy + grow and abs(lz) <= hz + grow
        if self.kind == 'cone':
            return self.distance(p) <= grow
        r, length = self.size
        return math.hypot(lx, ly) <= r + grow and abs(lz) <= length / 2 + grow

    def raycast(self, origin, direction):
        """Distance along a ray (world origin, unit direction) to the shape's surface,
        or None if the ray misses. A ray starting inside returns 0."""
        o = self.pose.inverse_apply(origin)
        d = [sum(self.pose.R[k][i] * direction[k] for k in range(3)) for i in range(3)]
        if self.kind == 'box':
            t0, t1 = -math.inf, math.inf               # slab method
            for oi, di, h in zip(o, d, self.half_extents()):
                if abs(di) < 1e-12:
                    if abs(oi) > h:
                        return None
                    continue
                a, b = (-h - oi) / di, (h - oi) / di
                t0, t1 = max(t0, min(a, b)), min(t1, max(a, b))
            if t0 > t1 or t1 < 0:
                return None
            return max(0.0, t0)
        if self.kind == 'cone':
            return self._raycast_cone(o, d, origin)
        r, length = self.size
        hits = []
        a = d[0] ** 2 + d[1] ** 2                      # side: |o_xy + t d_xy| = r
        if a > 1e-12:
            b = 2 * (o[0] * d[0] + o[1] * d[1])
            c = o[0] ** 2 + o[1] ** 2 - r * r
            disc = b * b - 4 * a * c
            if disc >= 0:
                for t in ((-b - math.sqrt(disc)) / (2 * a), (-b + math.sqrt(disc)) / (2 * a)):
                    if abs(o[2] + t * d[2]) <= length / 2:
                        hits.append(t)
        if abs(d[2]) > 1e-12:                          # end caps
            for zc in (-length / 2, length / 2):
                t = (zc - o[2]) / d[2]
                if math.hypot(o[0] + t * d[0], o[1] + t * d[1]) <= r:
                    hits.append(t)
        if self.contains(origin):
            return 0.0
        hits = [t for t in hits if t >= 0]
        return min(hits) if hits else None

    def _raycast_cone(self, o, d, origin):
        R, length = self.size
        h, k2 = length / 2, (R / length) ** 2          # surface: x^2 + y^2 = k^2 (h - z)^2, -h <= z <= h
        hits = []
        w = h - o[2]
        a = d[0] ** 2 + d[1] ** 2 - k2 * d[2] ** 2
        b = 2 * (o[0] * d[0] + o[1] * d[1] + k2 * w * d[2])
        c = o[0] ** 2 + o[1] ** 2 - k2 * w * w
        if abs(a) > 1e-12:
            disc = b * b - 4 * a * c
            roots = [] if disc < 0 else [(-b - math.sqrt(disc)) / (2 * a), (-b + math.sqrt(disc)) / (2 * a)]
        else:
            roots = [-c / b] if abs(b) > 1e-12 else []
        hits += [t for t in roots if -h <= o[2] + t * d[2] <= h]   # the real cone, not its mirror image
        if abs(d[2]) > 1e-12:                          # base disc
            t = (-h - o[2]) / d[2]
            if math.hypot(o[0] + t * d[0], o[1] + t * d[1]) <= R:
                hits.append(t)
        if self.contains(origin):
            return 0.0
        hits = [t for t in hits if t >= 0]
        return min(hits) if hits else None

    def distance(self, p):
        """Distance (m) from world point p to the shape's surface; 0 if inside."""
        lx, ly, lz = self.pose.inverse_apply(p)
        if self.kind == 'box':
            return math.hypot(*(max(0.0, abs(v) - h) for v, h in zip((lx, ly, lz), self.half_extents())))
        if self.kind == 'cone':                        # 2-D: the triangle (0,-h) (R,-h) (0,h) in (rho, z)
            R, length = self.size
            h, rho = length / 2, math.hypot(lx, ly)
            if -h <= lz <= h and rho <= R * (h - lz) / length:
                return 0.0

            def seg(ax, az, bx, bz):
                ux, uz = bx - ax, bz - az
                s = max(0.0, min(1.0, ((rho - ax) * ux + (lz - az) * uz) / (ux * ux + uz * uz)))
                return math.hypot(rho - ax - s * ux, lz - az - s * uz)
            return min(seg(0.0, -h, R, -h), seg(R, -h, 0.0, h))
        r, length = self.size
        return math.hypot(max(0.0, math.hypot(lx, ly) - r), max(0.0, abs(lz) - length / 2))


def load_obstacles(world_sdf):
    """All box/cylinder/cone collisions of static models in a world file."""
    world = ET.parse(world_sdf).getroot().find('world')
    obstacles = []
    for model in world.findall('model'):
        if (model.findtext('static') or 'false').strip().lower() not in ('true', '1'):
            continue
        model_pose = Pose.from_sdf(model)
        for link in model.findall('link'):
            link_pose = model_pose @ Pose.from_sdf(link)
            for col in link.findall('collision'):
                pose = link_pose @ Pose.from_sdf(col)
                geom = col.find('geometry')
                name = f"{model.get('name')}/{col.get('name')}"
                if geom.find('box') is not None:
                    size = tuple(map(float, geom.findtext('box/size').split()))
                    obstacles.append(Obstacle(name, 'box', pose, size))
                elif geom.find('cylinder') is not None:
                    size = (float(geom.findtext('cylinder/radius')), float(geom.findtext('cylinder/length')))
                    obstacles.append(Obstacle(name, 'cylinder', pose, size))
                elif geom.find('cone') is not None:
                    size = (float(geom.findtext('cone/radius')), float(geom.findtext('cone/length')))
                    obstacles.append(Obstacle(name, 'cone', pose, size))
    return obstacles


# ------------------------------------------------------------------ grid
class OccupancyGrid:
    """2-D grid (cells of `res` metres) of a horizontal slice of the world.
    occ[row][col]: 0 free, 1 obstacle, 2 inflation zone (too close for the drone's centre).
    A cell counts as blocked if an obstacle is present anywhere within height +-band."""

    def __init__(self, obstacles, height, res=0.05, band=0.15, clearance=DRONE_RADIUS + 0.12, bounds=None):
        self.res, self.height, self.clearance = res, height, clearance
        relevant = [o for o in obstacles
                    if o.world_aabb()[0][2] <= height + band and o.world_aabb()[1][2] >= height - band]
        if bounds is None:
            if not relevant:
                raise ValueError(f'no obstacles between {height - band:.2f} and {height + band:.2f} m; '
                                 'pass bounds=(x0, y0, x1, y1)')
            boxes = [o.world_aabb() for o in relevant]
            bounds = (min(b[0][0] for b in boxes), min(b[0][1] for b in boxes),
                      max(b[1][0] for b in boxes), max(b[1][1] for b in boxes))
        self.x0, self.y0, x1, y1 = bounds
        self.cols = int(math.ceil((x1 - self.x0) / res))
        self.rows = int(math.ceil((y1 - self.y0) / res))
        self.occ = [bytearray(self.cols) for _ in range(self.rows)]
        zs = [height - band + k * band / 3 for k in range(7)]       # 7 slices through the band
        for o in relevant:
            (ax, ay, _), (bx, by, _) = o.world_aabb()
            c0, r0 = self.to_cell(ax - clearance, ay - clearance)
            c1, r1 = self.to_cell(bx + clearance, by + clearance)
            for r in range(max(0, r0), min(self.rows, r1 + 1)):
                for c in range(max(0, c0), min(self.cols, c1 + 1)):
                    if self.occ[r][c] == 1:
                        continue
                    x, y = self.to_world(c, r)
                    if any(o.contains((x, y, z)) for z in zs):
                        self.occ[r][c] = 1
                    elif self.occ[r][c] == 0 and any(o.contains((x, y, z), clearance) for z in zs):
                        self.occ[r][c] = 2

    def to_cell(self, x, y):
        return int(math.floor((x - self.x0) / self.res)), int(math.floor((y - self.y0) / self.res))

    def to_world(self, col, row):
        """Centre of a cell."""
        return self.x0 + (col + 0.5) * self.res, self.y0 + (row + 0.5) * self.res

    def free(self, col, row):
        return 0 <= col < self.cols and 0 <= row < self.rows and self.occ[row][col] == 0

    def line_free(self, a, b):
        """Is the straight segment between world points a and b free everywhere?"""
        n = max(1, int(math.ceil(math.dist(a, b) / (self.res / 2))))
        return all(self.free(*self.to_cell(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n))
                   for k in range(n + 1))


# ------------------------------------------------------------------ search
def astar(grid, start_xy, goal_xy):
    """Shortest 8-connected path of free cells, as a list of world (x, y) cell centres."""
    start, goal = grid.to_cell(*start_xy), grid.to_cell(*goal_xy)
    for name, cell in (('start', start), ('goal', goal)):
        if not grid.free(*cell):
            raise ValueError(f'{name} {grid.to_world(*cell)} is inside an obstacle or too close to one '
                             f'(clearance {grid.clearance:.2f} m)')

    def h(cell):   # octile distance: exact cost on an empty 8-connected grid, never overestimates
        dx, dy = abs(cell[0] - goal[0]), abs(cell[1] - goal[1])
        return max(dx, dy) + (math.sqrt(2) - 1) * min(dx, dy)

    came_from, cost = {start: None}, {start: 0.0}
    frontier = [(h(start), start)]
    while frontier:
        _, cell = heapq.heappop(frontier)
        if cell == goal:
            path = []
            while cell is not None:
                path.append(grid.to_world(*cell))
                cell = came_from[cell]
            return path[::-1]
        c, r = cell
        for dc, dr in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
            nxt = (c + dc, r + dr)
            if not grid.free(*nxt):
                continue
            if dc and dr and not (grid.free(c + dc, r) and grid.free(c, r + dr)):
                continue   # no squeezing diagonally between two blocked cells
            new_cost = cost[cell] + (math.sqrt(2) if dc and dr else 1.0)
            if new_cost < cost.get(nxt, math.inf):
                cost[nxt], came_from[nxt] = new_cost, cell
                heapq.heappush(frontier, (new_cost + h(nxt), nxt))
    raise ValueError('no path: the goal is unreachable with this clearance')


def shortcut(grid, path):
    """Keep only the corners: from each kept point jump to the farthest point still in line of sight."""
    out, i = [path[0]], 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1 and not grid.line_free(path[i], path[j]):
            j -= 1
        out.append(path[j])
        i = j
    # Second pass: drop any remaining corner whose two neighbours can see each other.
    k = 1
    while k < len(out) - 1:
        if grid.line_free(out[k - 1], out[k + 1]):
            del out[k]
            k = max(1, k - 1)
        else:
            k += 1
    return out


def plan(world_sdf, start_xy, goal_xy, height, clearance=DRONE_RADIUS + 0.12, res=0.05):
    """Returns (grid, raw cell path, simplified waypoints [(x, y), ...])."""
    grid = OccupancyGrid(load_obstacles(world_sdf), height, res=res, clearance=clearance)
    raw = astar(grid, start_xy, goal_xy)
    waypoints = shortcut(grid, raw)
    waypoints[0], waypoints[-1] = tuple(start_xy), tuple(goal_xy)   # exact ends, not cell centres
    return grid, raw, waypoints
