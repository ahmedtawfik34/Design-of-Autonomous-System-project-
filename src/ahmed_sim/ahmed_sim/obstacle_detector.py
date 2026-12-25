"""ROS 2 node: obstacle detection from the LiDAR.
Subscribes : /scan (sensor_msgs/LaserScan)
Publishes  : /obstacle/clusters (std_msgs/Float32MultiArray)  data = [n, x_1, y_1, w_1, ... x_n, y_n, w_n]
             x = distance from the rear axle to the nearest point of the obstacle (m)
             y = lateral position of its middle (m, left +),  w = its width (m)"""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32MultiArray

from ahmed_sim.obstacle_core import find_obstacles


class ObstacleDetector(Node):
    def __init__(self):
        super().__init__('obstacle_detector')
        self.declare_parameter('lidar_x', 0.12)      # LiDAR position on the robot (must match ahmed.sdf)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.pub = self.create_publisher(Float32MultiArray, '/obstacle/clusters', 10)
        self.get_logger().info('obstacle_detector ready')

    def on_scan(self, msg):
        obs = find_obstacles(msg.ranges, msg.angle_min, msg.angle_increment,
                             msg.range_min, msg.range_max, self.get_parameter('lidar_x').value)
        out = Float32MultiArray()
        data = [float(len(obs))]
        for x, y, w in obs:
            data += [float(x), float(y), float(w)]
        out.data = data
        self.pub.publish(out)
        if obs:
            self.get_logger().info('obstacles (x, y, width): %s' %
                                   [(round(x, 2), round(y, 2), round(w, 2)) for x, y, w in obs],
                                   throttle_duration_sec=1.0)


def main():
    rclpy.init()
    node = ObstacleDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
