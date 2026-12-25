"""Mission controller for Task 1 and Task 2 (no ROS): lane keeping, obstacle-triggered lane change.

World frame used here = the odometry frame: x along the road (0 at the start), y to the left,
y = 0 is the centre of the RIGHT lane (where the robot starts), y = 0.4 the centre of the LEFT lane.
Tape lines are at y = -0.2 and +0.2 (Task 1) or -0.2, +0.2, +0.6 (Task 2)."""
import math


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def smoothstep(s):
    s = max(0.0, min(1.0, s))
    return s * s * (3.0 - 2.0 * s)


class MissionController:
    def __init__(self, task='task1', v_ref=0.40, lookahead=None, lane_width=0.40,
                 trigger=None, change_len=None, w_max=2.0, kp_v=0.8, ki_v=0.5, fresh=0.30):
        self.task = task
        self.known = [-0.2, 0.2] if task == 'task1' else [-0.2, 0.2, 0.6]
        # Speed schedule (found by simulation with the measured sensor delay): the faster the robot,
        # the farther it looks ahead, the earlier it reacts and the longer (gentler) the lane change.
        sp = max(0.0, v_ref - 0.4)
        self.v_ref, self.W = v_ref, lane_width
        self.L = lookahead if lookahead is not None else 0.5 + 1.0 * sp
        self.D = change_len if change_len is not None else 1.0 + 2.5 * sp
        self.trigger = trigger if trigger is not None else 1.4 + 1.0 * sp
        self.w_max = w_max
        self.kp_v, self.ki_v, self.fresh = kp_v, ki_v, fresh
        self.lane = 0                       # 0 = right lane, 1 = left lane
        self.state = 'WAIT'                 # WAIT, FOLLOW, CHANGE
        self.change = None                  # (x_start, y_from, y_to)
        self.off = 0.0                      # lateral correction measured by the camera (m)
        self.t_pos = -1e9
        self.lane_heading, self.t_lane = None, -1e9
        self.rho = None                     # direction of the road in the odometry frame (from the camera)
        self.x_road = 0.0                   # distance travelled along the road
        self.t_prev, self.int_v = None, 0.0
        self.y_hat, self.y_L, self.mode = 0.0, 0.0, 'WAIT'
        self.events = []

    # ----- helpers -----
    def lane_center(self, lane):
        return lane * self.W

    def y_ref(self, x):
        if self.change is None:
            return self.lane_center(self.lane)
        xs, y0, y1 = self.change
        return y0 + (y1 - y0) * smoothstep((x - xs) / self.D)

    def _lateral(self, t, lines, y_road):
        """Use the tape lines to measure the robot's lateral position in the road frame."""
        psi, cs = lines
        prior = y_road + self.off
        est = []
        for c in cs:
            y_line = prior + c * math.cos(psi)            # where this line is in the road frame
            k = min(self.known, key=lambda yk: abs(yk - y_line))
            if abs(k - y_line) < 0.12:                    # it is one of the known tape lines
                est.append(k - c * math.cos(psi))         # robot y implied by this line
        if est:
            y_cam = sum(est) / len(est)
            self.off += 0.3 * (y_cam - (y_road + self.off))
            self.t_pos = t

    # ----- main step -----
    def step(self, t, lines, obstacles, x_odom, y_odom, yaw, v_meas):
        """lines: (psi, [c..]) or None (new camera result).  obstacles: list of (x_near, y_mean, w) in the
        robot frame (latest LiDAR).  x_r, y_odom, yaw: filtered odometry.  Returns (v_cmd, w_cmd)."""
        dt = 0.05 if self.t_prev is None else max(1e-3, t - self.t_prev)
        self.t_prev = t
        if lines is not None:
            new_h = yaw + lines[0]                        # lane direction seen by the camera, in the odometry frame
            self.lane_heading = new_h if self.lane_heading is None else \
                wrap(self.lane_heading + 0.6 * wrap(new_h - self.lane_heading))
            self.t_lane = t
            if self.rho is None:
                self.rho = new_h                          # the road direction is set by the FIRST camera frame
        if self.lane_heading is None:
            return 0.0, 0.0
        # odometry -> road frame (x along the road, y to its left), so the start pose does not matter
        c0, s0 = math.cos(self.rho), math.sin(self.rho)
        x_r = x_odom * c0 + y_odom * s0
        y_road = -x_odom * s0 + y_odom * c0
        self.x_road = x_r
        if lines is not None:
            self._lateral(t, lines, y_road)
        if self.state == 'WAIT':
            self.state = 'FOLLOW'
        self.y_hat = y_road + self.off
        self.mode = 'CAMERA' if t - self.t_pos < self.fresh else 'ODOM'
        theta = -wrap(self.lane_heading - yaw)            # robot heading relative to the road
        ct, st = math.cos(theta), math.sin(theta)

        # obstacles from the robot frame to the road frame
        obs = []
        for xn, ym, w in obstacles:
            px = x_r + xn * ct - ym * st
            py = self.y_hat + xn * st + ym * ct
            obs.append((px - x_r, py, 0 if py < 0.5 * self.W else 1))   # (distance ahead, y, lane)

        # ----- state machine -----
        if self.state == 'FOLLOW' and self.task.startswith('task2'):
            other = 1 - self.lane
            mine = [d for d, py, ln in obs if ln == self.lane and 0.0 < d <= self.trigger]
            if mine:
                d_obs = min(mine)
                blocked = [d for d, py, ln in obs if ln == other and -0.35 < d < self.trigger + 1.5]
                if not blocked:
                    self.change = (x_r, self.lane_center(self.lane), self.lane_center(other))
                    self.events.append('OBSTACLE in %s lane, %.2f m ahead -> changing to the %s lane'
                                       % (('right', 'left')[self.lane], d_obs, ('right', 'left')[other]))
                    self.lane, self.state = other, 'CHANGE'
        elif self.state == 'CHANGE':
            xs, y0, y1 = self.change
            if x_r >= xs + self.D and abs(self.y_hat - y1) < 0.05:
                self.events.append('Lane change finished (x=%.2f m)' % x_r)
                self.change, self.state = None, 'FOLLOW'

        # ----- pure pursuit on the reference path -----
        dx = self.L
        dy = self.y_ref(x_r + dx) - self.y_hat
        self.y_L = -st * dx + ct * dy
        kappa = 2.0 * self.y_L / (dx * dx + dy * dy)

        # ----- speed: slower in curves, PI on the encoder speed, emergency stop before a collision -----
        v_des = self.v_ref * max(0.6, 1.0 - abs(self.y_L) / 0.6)
        if any(0.0 < d < 0.35 and abs(py - self.y_hat) < 0.17 for d, py, ln in obs):
            v_des = 0.0
            self.mode = 'STOP'
        err = v_des - v_meas
        self.int_v = max(-0.3, min(0.3, self.int_v + err * dt))
        v_cmd = max(0.0, min(1.2 * self.v_ref, v_des + self.kp_v * err + self.ki_v * self.int_v))
        if v_des == 0.0:
            v_cmd = 0.0
        w_cmd = max(-self.w_max, min(self.w_max, v_cmd * kappa))
        return v_cmd, w_cmd
