"""Performance evaluation from the TRUE robot pose (no ROS): tape contacts, collisions, clearance.
The motion between two received poses is interpolated, so a fast crossing of a 2 cm tape cannot be missed
even when some pose messages are dropped."""
import math
import numpy as np

# sample points on the robot footprint, in the robot frame (origin = rear axle)
WHEELS = np.array([(px, py) for px in (-0.033, 0.0, 0.033) for py in (0.075, 0.0875, 0.1, -0.075, -0.0875, -0.1)])
BODY = np.array([(-0.04 + 0.0625 * i, py) for i in range(5) for py in (-0.07, -0.035, 0.0, 0.035, 0.07)])


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def world_pts(P, X, Y, YAW):
    """P: (m,2) points in the robot frame; X, Y, YAW: (n,) poses -> (n, m, 2) points in the world."""
    c, s = np.cos(YAW)[:, None], np.sin(YAW)[:, None]
    px, py = P[:, 0][None, :], P[:, 1][None, :]
    return np.stack([X[:, None] + px * c - py * s, Y[:, None] + px * s + py * c], axis=-1)


def rising(prev_state, flags):
    seq = np.concatenate([[prev_state], flags])
    return np.where(~seq[:-1] & seq[1:])[0]


class Evaluator:
    """lines: world y of every tape line.  boxes: world (x, y) of every obstacle (15 cm squares)."""

    def __init__(self, lines, boxes, tape_half=0.01, box_half=0.075):
        self.lines, self.boxes = lines, boxes
        self.th, self.bh = tape_half, box_half
        self.tape_active = [False] * len(lines)
        self.col_active = [False] * len(boxes)
        self.tape_events, self.collisions = [], 0
        self.min_clear = float('inf')
        self.prev = None
        self.samples, self.max_gap = 0, 0.0

    def update(self, x, y, yaw):
        """Returns a list of event descriptions (rising edges only)."""
        if self.prev is None or math.hypot(x - self.prev[0], y - self.prev[1]) > 0.5:
            xs, ys, ya, dist = np.array([x]), np.array([y]), np.array([yaw]), 0.0
        else:
            x0, y0, a0 = self.prev
            da = wrap(yaw - a0)
            dist = math.hypot(x - x0, y - y0)
            n = int(min(600, max(1, math.ceil(max(dist / 0.003, abs(da) / 0.01)))))
            t = np.linspace(0.0, 1.0, n + 1)[1:]
            xs, ys, ya = x0 + (x - x0) * t, y0 + (y - y0) * t, a0 + da * t
        self.prev = (x, y, yaw)
        self.samples += 1
        self.max_gap = max(self.max_gap, dist)
        out = []
        wheels = world_pts(WHEELS, xs, ys, ya)
        for k, ly in enumerate(self.lines):
            touching = (np.abs(wheels[..., 1] - ly) < self.th).any(axis=1)
            for r in rising(self.tape_active[k], touching):
                self.tape_events.append((round(float(xs[r]), 2), ly))
                out.append('TAPE CONTACT #%d at x=%.2f m (tape line y=%+.1f)' % (len(self.tape_events), xs[r], ly))
            self.tape_active[k] = bool(touching[-1])
        body = np.concatenate([world_pts(BODY, xs, ys, ya), wheels], axis=1)
        for k, (bx, by) in enumerate(self.boxes):
            clear = (np.maximum(np.abs(body[..., 0] - bx), np.abs(body[..., 1] - by)) - self.bh).min(axis=1)
            self.min_clear = min(self.min_clear, float(clear.min()))
            hit = clear < 0.0
            for r in rising(self.col_active[k], hit):
                self.collisions += 1
                out.append('COLLISION with obstacle %d at x=%.2f m' % (k + 1, xs[r]))
            self.col_active[k] = bool(hit[-1])
        return out

    def summary(self):
        clear = 'n/a' if self.min_clear == float('inf') else '%.1f cm' % (100 * self.min_clear)
        return ('tape contacts: %d %s | collisions: %d | closest approach to an obstacle: %s | '
                'pose samples: %d, largest gap %.1f cm'
                % (len(self.tape_events), [e[0] for e in self.tape_events], self.collisions, clear,
                   self.samples, 100 * self.max_gap))
