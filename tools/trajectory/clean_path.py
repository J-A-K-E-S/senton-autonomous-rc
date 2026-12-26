#!/usr/bin/env python3
"""Turn a recorded lap into one smooth, closed path for pure pursuit.

Run in WSL:  python3 clean_path.py ~/rc_ws/lap_3.csv
Makes:       lap_3_path.csv (x, y) and lap_3_path.png, beside the lap
"""
import csv
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

STEP = 0.10                    # one path point every 10 cm
SMOOTHING = 0.50               # metres: larger is smoother but cuts corners more
START_X, START_Y = 0.0, 3.0    # where the launch file places the car in Gazebo
TIGHTEST_TURN = 0.77           # metres: about 0.40 rad of steering


def one_lap(points):
    """Keep the first lap: stop at the closest pass to the start."""
    steps = np.linalg.norm(np.diff(points, axis=0), axis=1)
    travelled = np.concatenate([[0], np.cumsum(steps)])
    away = np.linalg.norm(points - points[0], axis=1)
    near = np.where((travelled > 10) & (away < 0.8))[0]
    if not len(near):
        sys.exit("The lap doesn't come back to its start. Record it again.")
    breaks = np.where(np.diff(near) > 1)[0]
    first_pass = near[:breaks[0] + 1] if len(breaks) else near
    return points[:first_pass[np.argmin(away[first_pass])] + 1]


def even_loop(points, spacing):
    """Place points at equal distances around the closed loop."""
    loop = np.vstack([points, points[:1]])
    steps = np.linalg.norm(np.diff(loop, axis=0), axis=1)
    keep = np.concatenate([[True], steps > 1e-9])
    loop = loop[keep]
    along = np.concatenate([[0], np.cumsum(steps[steps > 1e-9])])
    count = max(8, round(along[-1] / spacing))
    where = np.linspace(0, along[-1], count, endpoint=False)
    return np.column_stack([np.interp(where, along, loop[:, i]) for i in (0, 1)])


def smooth(points, spacing):
    """Average each point with its neighbours, going round the loop."""
    n = len(points)
    offset = np.minimum(np.arange(n), n - np.arange(n)) * spacing
    weight = np.exp(-0.5 * (offset / SMOOTHING) ** 2)
    weight /= weight.sum()
    turned = np.fft.fft(points, axis=0) * np.fft.fft(weight)[:, None]
    return np.fft.ifft(turned, axis=0).real


def turn_radius(points):
    """Radius of the circle through each point and its neighbours 20 cm away."""
    a, b, c = np.roll(points, 2, axis=0), points, np.roll(points, -2, axis=0)
    ab, bc, ca = (np.linalg.norm(u, axis=1) for u in (b - a, c - b, a - c))
    area = np.abs((b - a)[:, 0] * (c - a)[:, 1] - (b - a)[:, 1] * (c - a)[:, 0]) / 2
    return ab * bc * ca / np.maximum(4 * area, 1e-9)


def main():
    if len(sys.argv) != 2:
        sys.exit("Use: python3 clean_path.py ~/rc_ws/lap_3.csv")
    source = Path(sys.argv[1]).expanduser().resolve()
    if not source.is_file():
        sys.exit(f"Can't find {source}. Run show_lap.py first.")
    with open(source, newline="") as file:
        raw = np.array([[float(r["x"]), float(r["y"])] for r in csv.DictReader(file)])

    path = even_loop(smooth(even_loop(one_lap(raw), 0.05), 0.05), STEP)
    table = source.with_name(source.stem + "_path.csv")
    picture = source.with_name(source.stem + "_path.png")
    np.savetxt(table, path, delimiter=",", header="x,y", comments="", fmt="%.4f")

    world = path + [START_X, START_Y]
    wall = np.min([5.95 - np.abs(world[:, 0]), 3.95 - np.abs(world[:, 1])])
    outside = np.maximum(np.abs(world) - [3, 2], 0)
    island = np.linalg.norm(outside, axis=1).min()
    tightest = turn_radius(path).min()

    fig, ax = plt.subplots(figsize=(10, 7))
    ax.add_patch(plt.Rectangle((-5.95, -3.95), 11.9, 7.9, fill=False, lw=3, ec="dimgray"))
    ax.add_patch(plt.Rectangle((-3, -2), 6, 4, fc="lightgray", ec="dimgray"))
    ax.plot(raw[:, 0] + START_X, raw[:, 1] + START_Y, color="tab:orange", lw=1, label="Recorded")
    closed = np.vstack([world, world[:1]])
    ax.plot(closed[:, 0], closed[:, 1], color="tab:blue", lw=2.5, label="Clean path")
    ax.plot(*world[0], "o", color="tab:green", ms=11, label="Start")
    ax.set(aspect="equal", xlabel="x (m)", ylabel="y (m)", title="Path for pure pursuit")
    ax.margins(0.05)
    ax.legend(loc="upper left", bbox_to_anchor=(1.01, 1))
    fig.savefig(picture, dpi=130, bbox_inches="tight")

    print(f"Path points: {len(path)}, one lap is {len(path) * STEP:.1f} m")
    print(f"Closest to a wall: {wall:.2f} m, closest to the island: {island:.2f} m")
    verdict = "OK" if tightest >= TIGHTEST_TURN else "too tight for the car"
    print(f"Tightest turn: {tightest:.2f} m radius ({verdict})")
    print(f"Saved {table}\nSaved {picture}")


if __name__ == "__main__":
    main()
