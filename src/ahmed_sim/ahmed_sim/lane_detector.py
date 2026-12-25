"""ROS 2 node: camera image -> tape lines in the robot frame.
Subscribes : /camera/image_raw  (sensor_msgs/Image, rgb8)
Publishes  : /lane/lines  (std_msgs/Float32MultiArray)  data = [psi, n, c_1 ... c_n]
                 psi = lane direction relative to the robot (rad, left +)
                 c_i = lateral position of tape line i at X=0 (m, left +), sorted left to right
             /lane/debug  (sensor_msgs/Image)  camera image with the detected tape in red"""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray

from ahmed_sim.lane_core import LaneGeometry, tape_mask, detect_lines


class LaneDetector(Node):
    def __init__(self):
        super().__init__('lane_detector')
        # camera mounting: must match models/ahmed.sdf
        self.declare_parameter('hfov', 1.2)
        self.declare_parameter('cam_x', 0.18)
        self.declare_parameter('cam_z', 0.20)
        self.declare_parameter('pitch', 0.5)
        self.declare_parameter('x_min', 0.30)     # look at the floor from 0.30 m ...
        self.declare_parameter('x_max', 1.10)     # ... to 1.10 m ahead of the rear axle
        self.geom = None
        self.sub = self.create_subscription(Image, '/camera/image_raw', self.on_image,
                                            qos_profile_sensor_data)
        self.pub = self.create_publisher(Float32MultiArray, '/lane/lines', 10)
        self.dbg = self.create_publisher(Image, '/lane/debug', 1)
        self.get_logger().info('lane_detector ready, waiting for /camera/image_raw')

    def on_image(self, msg):
        if msg.encoding != 'rgb8':
            self.get_logger().error('expected rgb8, got ' + msg.encoding, once=True)
            return
        if self.geom is None:
            self.geom = LaneGeometry(msg.width, msg.height,
                                     self.get_parameter('hfov').value,
                                     self.get_parameter('cam_x').value, 0.0,
                                     self.get_parameter('cam_z').value,
                                     self.get_parameter('pitch').value)
        rgb = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
        rgb = rgb.reshape(msg.height, msg.width, 3)

        mask = tape_mask(rgb)                                           # 1) find black pixels
        res = detect_lines(mask, self.geom,                             # 2) lines on the floor
                           self.get_parameter('x_min').value,
                           self.get_parameter('x_max').value)
        out = Float32MultiArray()
        dbg = rgb.copy()
        if res is None:
            out.data = [0.0, 0.0]
        else:
            psi, offsets, used = res
            out.data = [float(psi), float(len(offsets))] + [float(c) for c in offsets]
            dbg[used] = (255, 0, 0)
            self.get_logger().info('psi=%+.3f rad  lines at %s m' %
                                   (psi, [round(c, 3) for c in offsets]),
                                   throttle_duration_sec=1.0)
        self.pub.publish(out)
        d = Image()
        d.header = msg.header
        d.height, d.width, d.encoding = msg.height, msg.width, 'rgb8'
        d.step = msg.width * 3
        d.data = dbg.tobytes()
        self.dbg.publish(d)


def main():
    rclpy.init()
    node = LaneDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
