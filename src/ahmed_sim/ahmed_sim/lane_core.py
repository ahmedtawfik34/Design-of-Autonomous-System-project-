"""Lane detection core (numpy + OpenCV only, no ROS): camera pixels -> tape lines on the floor."""
import numpy as np
import cv2


class LaneGeometry:
    """Maps every camera pixel to a point (X forward, Y left) on the floor, in the robot frame.
    Robot frame: origin = middle of the rear axle on the floor, X forward, Y left."""

    def __init__(self, width=320, height=240, hfov=1.2,
                 cam_x=0.18, cam_y=0.0, cam_z=0.20, pitch=0.5):
        fx = (width / 2.0) / np.tan(hfov / 2.0)          # focal length in pixels
        u = np.arange(width) + 0.5 - width / 2.0
        v = np.arange(height) + 0.5 - height / 2.0
        xn, yn = np.meshgrid(u / fx, v / fx)               # normalised image coordinates
        # ray of each pixel in the robot frame (camera pitched down by `pitch`)
        dx = np.cos(pitch) - np.sin(pitch) * yn
        dy = -xn
        dz = -np.sin(pitch) - np.cos(pitch) * yn
        with np.errstate(divide='ignore', invalid='ignore'):
            t = np.where(dz < -1e-6, cam_z / (-dz), np.nan)  # ray length to reach the floor
        self.X = cam_x + t * dx
        self.Y = cam_y + t * dy


def tape_mask(rgb):
    """Black tape = very dark AND colourless. (Brown boxes are dark in shadow but coloured.)"""
    img = rgb.astype(np.int16)
    vmax = img.max(axis=2)
    vmin = img.min(axis=2)
    mask = (((vmax < 60) & ((vmax - vmin) < 25)).astype(np.uint8)) * 255
    return cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))  # remove specks


def detect_lines(mask, geom, x_min=0.30, x_max=1.10, y_lim=0.8, psi_max=0.6):
    """Returns (psi, [c1, c2, ...], used_pixels_mask) or None.
    Every tape line is  Y = c + X*tan(psi)  in the robot frame:
      psi = direction of the lane relative to the robot (rad, left positive)
      c   = lateral position of the line at X = 0 (m, left positive).
    All lines share psi (lane lines are parallel)."""
    sel = (mask > 0) & np.isfinite(geom.X) & (geom.X >= x_min) & (geom.X <= x_max) \
        & (np.abs(geom.Y) <= y_lim)
    if sel.sum() < 30:
        return None
    X = geom.X[sel]
    Y = geom.Y[sel]
    edges = np.arange(-2.0, 2.0 + 1e-9, 0.01)              # 1 cm bins
    # 1) find psi: the angle at which the points pile up into the sharpest lines
    best_psi, best_score = 0.0, -1.0
    for psi in np.linspace(-psi_max, psi_max, 121):
        h, _ = np.histogram(Y - X * np.tan(psi), bins=edges)
        score = float(np.sum(h.astype(np.float64) ** 2))
        if score > best_score:
            best_psi, best_score = psi, score
    # 2) find the lines: peaks of the histogram at that angle
    c = Y - X * np.tan(best_psi)
    h, _ = np.histogram(c, bins=edges)
    hs = np.convolve(h.astype(np.float64), np.ones(3), mode='same')
    centres = 0.5 * (edges[:-1] + edges[1:])
    peak_min = max(12.0, 0.15 * hs.max())
    peaks = []
    hw = hs.copy()
    for _ in range(4):
        i = int(np.argmax(hw))
        if hw[i] < peak_min:
            break
        peaks.append(centres[i])
        hw[np.abs(centres - centres[i]) < 0.10] = 0.0       # suppress neighbours
    if not peaks:
        return None
    # 3) refine: fit each line, average the slopes, recompute offsets with that common angle
    slopes, weights, groups = [], [], []
    for pk in peaks:
        g = np.abs(c - pk) < 0.04
        if g.sum() < 10:
            continue
        b = np.polyfit(X[g], Y[g], 1)[0] if np.ptp(X[g]) > 0.1 else np.tan(best_psi)
        slopes.append(b)
        weights.append(g.sum())
        groups.append(g)
    if not groups:
        return None
    psi = float(np.arctan(np.average(slopes, weights=weights)))
    offsets = sorted((float(np.mean(Y[g] - X[g] * np.tan(psi))) for g in groups), reverse=True)
    used = np.zeros_like(sel)
    used[sel] = np.any(groups, axis=0)
    return psi, offsets, used
