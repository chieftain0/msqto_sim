#!/usr/bin/env python3
"""Animate a flight log as a video: 3-D view of the drone flying its path.

  python3 tools/animate_flight.py logs/flight_waypoints_<time>.csv --mission missions/helix.csv --z-offset 0.3
  python3 tools/animate_flight.py LOG --speed 4 --fps 25        # 4x real time

Writes <log>.mp4 when ffmpeg is installed (sudo apt install ffmpeg), otherwise <log>.gif.
Works over SSH (no window needed). For a video of the Gazebo window itself, see
docs/2_running_and_testing.md, "Recording a video".
"""
import argparse
import math
import shutil
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import waypoint_error as we  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('log', type=Path)
    ap.add_argument('--mission', type=Path, help='waypoint file to draw (.json or .csv)')
    ap.add_argument('--z-offset', type=float, default=0.0, help='the --z-offset used in flight')
    ap.add_argument('--speed', type=float, default=2.0, help='playback speed (x real time)')
    ap.add_argument('--fps', type=int, default=20)
    ap.add_argument('--gif', action='store_true', help='write a GIF even if ffmpeg is available')
    args = ap.parse_args()

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib import animation

    rows = we.read_log(args.log)
    pos = we.positions(rows)
    t = [p[0] for p in pos]
    xs, ys, hs = ([p[2][k] for p in pos] for k in range(3))
    yaw = [math.radians(float(r['yaw_deg'])) for r in rows]
    phase = [p[1] for p in pos]

    # One frame every speed/fps seconds of flight.
    frames, step, nxt = [], args.speed / args.fps, t[0]
    for i, ti in enumerate(t):
        if ti >= nxt:
            frames.append(i)
            nxt = ti + step

    fig = plt.figure(figsize=(8, 7))
    ax = fig.add_subplot(projection='3d')
    pad = 0.2
    ax.set_xlim(min(xs) - pad, max(xs) + pad)
    ax.set_ylim(min(ys) - pad, max(ys) + pad)
    ax.set_zlim(0, max(hs) + pad)
    ax.set(xlabel='x (m)', ylabel='y (m)', zlabel='height (m)')
    if args.mission:
        wx, wy, wh = zip(*we.mission_waypoints(rows, args.mission, args.z_offset))
        ax.plot(wx, wy, wh, 'o', ms=2, color='C3', alpha=0.6, label='waypoints')
    trail, = ax.plot([], [], [], lw=1.2, color='C0', label='path')
    body, = ax.plot([], [], [], 'o', ms=7, color='k')
    nose, = ax.plot([], [], [], lw=2.5, color='C1', label='nose (heading)')
    label = ax.text2D(0.02, 0.95, '', transform=ax.transAxes, fontsize=9)
    ax.legend(loc='upper right', fontsize=8)

    def draw(i):
        trail.set_data(xs[:i + 1], ys[:i + 1])
        trail.set_3d_properties(hs[:i + 1])
        body.set_data([xs[i]], [ys[i]])
        body.set_3d_properties([hs[i]])
        nx, ny = xs[i] + 0.12 * math.cos(yaw[i]), ys[i] + 0.12 * math.sin(yaw[i])
        nose.set_data([xs[i], nx], [ys[i], ny])
        nose.set_3d_properties([hs[i], hs[i]])
        label.set_text(f't = {t[i] - t[0]:5.1f} s   {phase[i]}   h = {hs[i]:.2f} m')
        return trail, body, nose, label

    anim = animation.FuncAnimation(fig, draw, frames=frames, blit=False)
    if shutil.which('ffmpeg') and not args.gif:
        out = args.log.with_suffix('.mp4')
        anim.save(out, writer=animation.FFMpegWriter(fps=args.fps, bitrate=2400))
    else:
        out = args.log.with_suffix('.gif')
        if not args.gif:
            print('[info] ffmpeg not found (sudo apt install ffmpeg for MP4); writing a GIF')
        anim.save(out, writer=animation.PillowWriter(fps=args.fps))
    print(f'Video: {out} ({len(frames)} frames, {args.speed:g}x real time)')


if __name__ == '__main__':
    main()
