"""ROS 2 node: sensor fusion. Wheel odometry + IMU gyro -> filtered pose.
Subscribes : /odom (nav_msgs/Odometry, from the wheel encoders)   /imu (sensor_msgs/Imu)
Publishes  : /odometry/filtered (nav_msgs/Odometry)   pose and heading from an Extended Kalman filter"""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu

from ahmed_sim.ekf_core import PoseEKF


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Localization(Node):
    def __init__(self):
        super().__init__('localization')
        self.ekf = PoseEKF(gyro_sigma=0.002, odom_yaw_sigma=0.05)
        self.v = 0.0                 # forward speed from the wheel encoders
        self.t_prev = None
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(Imu, '/imu', self.on_imu, qos_profile_sensor_data)
        self.pub = self.create_publisher(Odometry, '/odometry/filtered', 10)
        self.get_logger().info('localization ready (EKF: wheel odometry + IMU gyro)')

    def on_odom(self, msg):
        self.v = msg.twist.twist.linear.x
        yaw = yaw_of(msg.pose.pose.orientation)
        if not self.ekf.ready:
            p = msg.pose.pose.position
            self.ekf.init(p.x, p.y, yaw)
        else:
            self.ekf.update_yaw(yaw)             # correction with the wheel-odometry heading

    def on_imu(self, msg):
        if not self.ekf.ready:
            return
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.t_prev is None or t - self.t_prev <= 0.0 or t - self.t_prev > 0.5:
            self.t_prev = t
            return
        dt = t - self.t_prev
        self.t_prev = t
        gyro_z = msg.angular_velocity.z
        self.ekf.predict(self.v, gyro_z, dt)     # prediction with encoders speed and IMU yaw rate
        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'odom'
        out.child_frame_id = 'base_footprint'
        X, Y, th, b = self.ekf.x
        out.pose.pose.position.x = float(X)
        out.pose.pose.position.y = float(Y)
        out.pose.pose.orientation.z = math.sin(th / 2.0)
        out.pose.pose.orientation.w = math.cos(th / 2.0)
        cov = [0.0] * 36
        cov[0], cov[7], cov[35] = float(self.ekf.P[0, 0]), float(self.ekf.P[1, 1]), float(self.ekf.P[2, 2])
        out.pose.covariance = cov
        out.twist.twist.linear.x = float(self.v)
        out.twist.twist.angular.z = float(gyro_z - b)
        self.pub.publish(out)


def main():
    rclpy.init()
    node = Localization()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
