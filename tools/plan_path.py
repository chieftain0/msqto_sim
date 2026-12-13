#!/usr/bin/env python3
"""Plan a collision-free path through a world file and save it as a waypoint mission.

  python3 tools/plan_path.py --goal 5.25 0 --plot
  python3 tools/plan_path.py --world worlds/obstacle_course.sdf --start 0 0 --goal 5.25 0 \
      --height 0.8 --out missions/obstacle_course.json --plot

Then fly it with:  /usr/bin/python3 fly.py waypoints missions/obstacle_course.json --tof
(`fly.py navigate` does the same planning on the fly from the drone's actual position.)
Runs anywhere (no Gazebo needed); --plot needs matplotlib.
"""
import argparse
import json
import math
import sys
from pathlib import Path

SIM = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SIM))
from msqto_sim.planner import DRONE_RADIUS, plan  # noqa: E402


def draw(grid, raw, waypoints, title, out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    fig, ax = plt.subplots(figsize=(11, 6))
    extent = (grid.x0, grid.x0 + grid.cols * grid.res, grid.y0, grid.y0 + grid.rows * grid.res)
    ax.imshow(grid.occ, origin='lower', extent=extent, interpolation='nearest',
              cmap=ListedColormap(['white', '#444444', '#f4c7a1']), vmin=0, vmax=2)
    ax.plot(*zip(*raw), '-', color='#1f77b4', alpha=0.4, lw=1, label='A* cell path')
    ax.plot(*zip(*waypoints), 'o-', color='#d62728', lw=2, label='waypoints')
    for i, (x, y) in enumerate(waypoints):
        ax.annotate(str(i), (x, y), textcoords='offset points', xytext=(5, 5), fontsize=9)
    ax.set(xlabel='world x (m)', ylabel='world y (m)', title=title, aspect='equal')
    ax.legend(loc='upper left', fontsize=8)
    fig.text(0.01, 0.01, 'dark = obstacle at flight height, orange = too close for the drone centre',
             fontsize=8)
    fig.tight_layout()
    fig.savefig(out, dpi=140)
    print('Plot:', out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--world', type=Path, default=SIM / 'worlds/obstacle_course.sdf')
    ap.add_argument('--start', type=float, nargs=2, default=(0.0, 0.0), metavar=('X', 'Y'))
    ap.add_argument('--goal', type=float, nargs=2, required=True, metavar=('X', 'Y'))
    ap.add_argument('--height', type=float, default=0.8, help='flight height (m)')
    ap.add_argument('--margin', type=float, default=0.12,
                    help=f'extra gap kept from obstacles, on top of the drone radius {DRONE_RADIUS} m')
    ap.add_argument('--res', type=float, default=0.05, help='grid cell size (m)')
    ap.add_argument('--out', type=Path, default=SIM / 'missions/planned.json')
    ap.add_argument('--plot', action='store_true', help='also save <out>.png')
    args = ap.parse_args()

    grid, raw, waypoints = plan(args.world, args.start, args.goal, args.height,
                                clearance=DRONE_RADIUS + args.margin, res=args.res)
    length = sum(math.dist(a, b) for a, b in zip(waypoints, waypoints[1:]))
    print(f'Grid {grid.cols} x {grid.rows} cells of {grid.res} m; A* path {len(raw)} cells; '
          f'{len(waypoints)} waypoints, {length:.2f} m')
    for i, (x, y) in enumerate(waypoints):
        print(f'  {i}: ({x:+.2f}, {y:+.2f})')
    mission = {
        'description': f'Planned by tools/plan_path.py in {args.world.name}: '
                       f'{tuple(args.start)} -> {tuple(args.goal)}, clearance {DRONE_RADIUS + args.margin:.3f} m',
        'frame': 'world',
        'height_m': args.height,
        'hold_s': 0.5,
        'waypoints': [[round(x, 3), round(y, 3)] for x, y in waypoints],
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(mission, indent=2) + '\n')
    print('Mission:', args.out)
    if args.plot:
        draw(grid, raw, waypoints, f'{args.world.name} at {args.height} m', args.out.with_suffix('.png'))


if __name__ == '__main__':
    main()
