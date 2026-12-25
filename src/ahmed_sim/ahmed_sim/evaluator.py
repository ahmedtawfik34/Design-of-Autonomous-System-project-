"""ROS 2 node: performance evaluation from Gazebo's TRUE robot pose (ground truth).
Subscribes : /ground_truth (tf2_msgs/TFMessage, bridged from Gazebo's dynamic_pose/info)
Counts wheel-on-tape contacts and collisions, measures the closest approach to the obstacles and
prints a RESULT line when the robot reaches the end of the road. It never controls the robot."""
import rclpy
from rclpy.node import Node
from tf2_msgs.msg import TFMessage

from ahmed_sim.evaluator_core import Evaluator
from ahmed_sim.localization import yaw_of

WORLDS = {   # world coordinates of the tape lines and obstacles (see worlds/task1.sdf, task2.sdf)
    'task1': dict(lines=[-0.2, 0.2], boxes=[]),
    'task2': dict(lines=[-0.4, 0.0, 0.4], boxes=[(4.0, -0.2), (8.0, 0.2)]),
}


WORLDS['task2b'] = dict(lines=[-0.4, 0.0, 0.4], boxes=[(3.0, -0.2), (6.5, 0.2)])
WORLDS['task2c'] = dict(lines=[-0.4, 0.0, 0.4], boxes=[(3.0, 0.2), (6.0, -0.2)])


LOCAL = [(0.0, 0.0, 0.0), (0.0, 0.0875, 0.033), (0.0, -0.0875, 0.033),   # base_link, wheels
         (0.085, 0.0, 0.09), (0.12, 0.0, 0.10), (0.18, 0.0, 0.20)]         # IMU, LiDAR, camera


def pick_robot(transforms):
    """Gazebo sends the robot pose in the WORLD frame together with the poses of its links relative to
    the robot. The links have fixed, known local poses: drop those, what remains is the robot."""
    for tr in transforms:
        t = tr.transform.translation
        if any(abs(t.x - a) < 0.004 and abs(t.y - b) < 0.004 and abs(t.z - c) < 0.004 for a, b, c in LOCAL):
            continue
        return tr.transform
    return None


class EvaluatorNode(Node):
    def __init__(self):
        super().__init__('evaluator')
        self.declare_parameter('task', 'task1')
        self.declare_parameter('end_x', 10.0)
        w = WORLDS[self.get_parameter('task').value]
        self.ev = Evaluator(w['lines'], w['boxes'])
        self.end_x = self.get_parameter('end_x').value
        self.done = False
        self.create_subscription(TFMessage, '/ground_truth', self.on_pose, 200)
        self.get_logger().info('evaluator ready (ground truth, does not control the robot)')

    def on_pose(self, msg):
        pose = pick_robot(msg.transforms)
        if pose is None:                # only link poses in this message (robot exactly at the origin)
            return
        x, y = pose.translation.x, pose.translation.y
        for e in self.ev.update(x, y, yaw_of(pose.rotation)):
            self.get_logger().info(e)
        if x >= self.end_x and not self.done:
            self.done = True
            self.get_logger().info('RESULT  ' + self.ev.summary())


def main():
    rclpy.init()
    node = EvaluatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
