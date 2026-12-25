"""Pose estimation: Extended Kalman filter fusing wheel odometry and the IMU gyro (no ROS)."""
import math
import numpy as np


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class PoseEKF:
    """State  x = [X, Y, theta, b]   (position, heading, gyro bias)
    Prediction (every IMU sample):  X += v cos(theta) dt,  Y += v sin(theta) dt,
                                    theta += (gyro_z - b) dt          b stays constant
       v comes from the wheel encoders, gyro_z from the IMU.
    Correction (every odometry message): the heading computed from the wheels is a measurement of theta."""

    def __init__(self, gyro_sigma=0.002, odom_yaw_sigma=0.05):
        self.gyro_sigma = gyro_sigma
        self.R = odom_yaw_sigma ** 2
        self.x = np.zeros(4)
        self.P = np.diag([1e-4, 1e-4, 1e-3, 1e-4])
        self.ready = False

    def init(self, X, Y, theta):
        self.x = np.array([X, Y, theta, 0.0])
        self.ready = True

    def predict(self, v, gyro_z, dt):
        X, Y, th, b = self.x
        w = gyro_z - b
        self.x = np.array([X + v * math.cos(th) * dt, Y + v * math.sin(th) * dt,
                           wrap(th + w * dt), b])
        F = np.eye(4)
        F[0, 2] = -v * math.sin(th) * dt
        F[1, 2] = v * math.cos(th) * dt
        F[2, 3] = -dt
        Q = np.diag([(0.005 * dt) ** 2, (0.005 * dt) ** 2, (self.gyro_sigma * dt) ** 2, 1e-10 * dt])
        self.P = F @ self.P @ F.T + Q

    def update_yaw(self, yaw_meas):
        innov = wrap(yaw_meas - self.x[2])
        S = self.P[2, 2] + self.R
        K = self.P[:, 2] / S
        self.x = self.x + K * innov
        self.x[2] = wrap(self.x[2])
        H = np.zeros((1, 4)); H[0, 2] = 1.0
        self.P = (np.eye(4) - np.outer(K, H[0])) @ self.P
