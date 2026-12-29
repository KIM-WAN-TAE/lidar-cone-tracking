"""Estimate a centerline from one observed cone boundary in vehicle coordinates."""

import math
import random


def fit_boundary(points, iterations=100, tolerance=0.3, rng=random):
    """RANSAC with perpendicular distances in metres, independent of point spacing."""
    points = sorted(
        set((x, y) for x, y in points if math.isfinite(x) and math.isfinite(y))
    )
    if len(points) < 2:
        return []
    best = []
    for _ in range(iterations):
        (x1, y1), (x2, y2) = rng.sample(points, 2)
        dx, dy = x2 - x1, y2 - y1
        limit = tolerance * math.hypot(dx, dy)
        inliers = [
            (x, y) for x, y in points if abs(dx * (y - y1) - dy * (x - x1)) <= limit
        ]
        if len(inliers) > len(best):
            best = inliers
    return best


def centerline(left, right, half_width=1.5):
    """Offset the longer visible boundary inward, using the local tangent."""

    def span(points):
        return sum(math.dist(a, b) for a, b in zip(points, points[1:]))

    if span(left) >= span(right):
        edge, sign = left, -1
    else:
        edge, sign = right, 1
    result = []
    for i, (x, y) in enumerate(edge):
        x0, y0 = edge[max(i - 1, 0)]
        x1, y1 = edge[min(i + 1, len(edge) - 1)]
        dx, dy = x1 - x0, y1 - y0
        norm = math.hypot(dx, dy)
        if norm:
            step = sign * half_width / norm
            result.append([x - step * dy, y + step * dx])
    return result
