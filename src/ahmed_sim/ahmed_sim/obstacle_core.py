"""Obstacle detection from a 2D LiDAR scan (numpy only, no ROS)."""
import math
import numpy as np


def find_obstacles(ranges, angle_min, angle_inc, range_min, range_max,
                   lidar_x=0.12, y_lim=0.9, gap=0.08, min_points=3, max_width=0.6):
    """Cluster the LiDAR hits into obstacles.
    Returns a list of (x_near, y_mean, width) in the ROBOT frame (origin = rear axle, X forward, Y left):
      x_near = distance from the rear axle to the nearest point of the obstacle
      y_mean = lateral position of its middle, width = its lateral size."""
    r = np.asarray(ranges, dtype=np.float64)
    a = angle_min + angle_inc * np.arange(r.size)
    ok = np.isfinite(r) & (r >= range_min) & (r <= range_max)
    X = lidar_x + r * np.cos(a)
    Y = r * np.sin(a)
    ok &= np.abs(Y) <= y_lim
    idx = np.where(ok)[0]
    clusters, cur = [], []
    for i in idx:
        if cur and (i - cur[-1] > 2 or math.hypot(X[i] - X[cur[-1]], Y[i] - Y[cur[-1]]) > gap):
            clusters.append(cur)
            cur = []
        cur.append(i)
    if cur:
        clusters.append(cur)
    out = []
    for c in clusters:
        if len(c) < min_points:
            continue
        xs, ys = X[c], Y[c]
        width = float(ys.max() - ys.min())
        if width > max_width:                      # a wall, not a box or a bag
            continue
        out.append((float(xs.min()), float(ys.mean()), width))
    out.sort()
    return out
