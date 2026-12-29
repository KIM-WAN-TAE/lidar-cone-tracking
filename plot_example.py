"""Recreate the README figure from synthetic points using the ROS node's geometry."""

import random
from pathlib import Path
import matplotlib.pyplot as plt
from track_geometry import centerline, fit_boundary


def plot():
    left = [
        (0.5, 1.54),
        (1.4, 1.68),
        (2.2, 1.74),
        (3.0, 1.86),
        (4.0, 1.95),
        (2.5, 2.72),
    ]
    right = [(0.5, -1.44), (1.5, -1.31), (2.3, -1.27)]
    fig, axes = plt.subplots(
        1, 2, figsize=(10, 3.15), layout="constrained", sharey=True
    )
    for ax, observed, title in zip(
        axes, (right, []), ("Partial right boundary", "Left boundary only")
    ):
        boundaries = []
        for pts, color in [(left, "#C98908"), (observed, "#2171CC")]:
            fit = fit_boundary(pts, rng=random.Random(42))
            boundaries.append(fit)
            if pts:
                ax.scatter(*zip(*pts), color=color, s=46, zorder=4)
                ax.plot(*zip(*fit), color=color, lw=1.3)
        path = centerline(*boundaries)
        ax.plot(*zip(*path), color="#007F71", lw=2.3, marker="o", ms=4)
        ax.annotate("Offset path", (2.3, -0.46), color="#007F71")
        ax.annotate("Outlier", (2.68, 2.57), color="#835E12", fontsize=9)
        ax.set(title=title, xlim=(0, 4.7), ylim=(-2, 3.2), xlabel="Forward (m)")
        ax.grid(color="#DBE3EC", alpha=0.6)
        ax.spines[:].set_visible(False)
        ax.set_axisbelow(True)
    axes[0].set_ylabel("Lateral (m)")
    fig.savefig(Path(__file__).with_name("track-example.png"), dpi=155)


if __name__ == "__main__":
    plot()
