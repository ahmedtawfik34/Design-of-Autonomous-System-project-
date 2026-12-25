"""ROS 2 node: motion controller and mission logic for Task 1 and Task 2.
Subscribes : /lane/lines (Float32MultiArray)  /obstacle/clusters (Float32MultiArray)
             /odometry/filtered (Odometry)
Publishes  : /cmd_vel (Twist)   /mission/state (String)"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32MultiArray, String

from ahmed_sim.mission_core import MissionController
from ahmed_sim.localization import yaw_of


class MissionControl(Node):
    def __init__(self):
        super().__init__('mission_control')
        self.declare_parameter('task', 'task1')         # task1 or task2
        self.declare_parameter('v_ref', 0.40)           # cruise speed (m/s)
        self.declare_parameter('lookahead', -1.0)       # pure-pursuit look-ahead (m), -1 = automatic
        self.declare_parameter('trigger', -1.0)         # react to an obstacle this close (m), -1 = automatic
        self.declare_parameter('change_len', -1.0)      # length of a lane change (m), -1 = automatic
        self.declare_parameter('end_x', 10.0)           # stop after this distance (m)
        self.declare_parameter('start_delay', 2.0)      # let the sensors settle (s)
        p = lambda n: self.get_parameter(n).value
        auto = lambda n: None if p(n) < 0 else p(n)      # negative = choose from the speed
        self.ctrl = MissionController(task=p('task'), v_ref=p('v_ref'), lookahead=auto('lookahead'),
                                      trigger=auto('trigger'), change_len=auto('change_len'))
        self.end_x, self.start_delay = p('end_x'), p('start_delay')
        self.new_lines, self.obstacles, self.odom = None, [], None
        self.state, self.t_ready, self.t0 = 'WAIT', None, None
        self.sum_e, self.n_e, self.max_e = 0.0, 0, 0.0
        self.create_subscription(Float32MultiArray, '/lane/lines', self.on_lines, 10)
        self.create_subscription(Float32MultiArray, '/obstacle/clusters', self.on_obstacles, 10)
        self.create_subscription(Odometry, '/odometry/filtered', self.on_odom, 10)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_state = self.create_publisher(String, '/mission/state', 10)
        self.create_timer(0.05, self.tick)               # 20 Hz control loop
        self.get_logger().info('mission_control ready: %s, v_ref=%.2f m/s' % (p('task'), p('v_ref')))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_lines(self, msg):
        d = list(msg.data)
        if len(d) >= 2 and int(round(d[1])) > 0:
            n = int(round(d[1]))
            self.new_lines = (d[0], d[2:2 + n])

    def on_obstacles(self, msg):
        d = list(msg.data)
        n = int(round(d[0])) if d else 0
        self.obstacles = [(d[1 + 3 * i], d[2 + 3 * i], d[3 + 3 * i]) for i in range(n)]

    def on_odom(self, msg):
        p = msg.pose.pose.position
        self.odom = (p.x, p.y, yaw_of(msg.pose.pose.orientation), msg.twist.twist.linear.x)

    def send(self, v, w):
        cmd = Twist()
        cmd.linear.x = float(v)
        cmd.angular.z = float(w)
        self.pub.publish(cmd)

    def tick(self):
        if self.odom is None:
            return
        t = self.now()
        x, y, yaw, v_meas = self.odom
        if self.state == 'DONE':
            self.send(0.0, 0.0)
            return
        new, self.new_lines = self.new_lines, None
        v_cmd, w_cmd = self.ctrl.step(t, new, self.obstacles, x, y, yaw, v_meas)
        x = self.ctrl.x_road                  # distance along the road (direction set by the camera)
        for e in self.ctrl.events:
            self.get_logger().info('t=%.1f s  x=%.2f m  %s' % (t, x, e))
        self.ctrl.events.clear()
        if self.state == 'WAIT':
            if self.ctrl.state != 'WAIT':
                if self.t_ready is None:
                    self.t_ready = t
                if t - self.t_ready >= self.start_delay:
                    self.state, self.t0 = 'RUN', t
                    self.ctrl.int_v = 0.0
                    self.get_logger().info('GO')
            self.send(0.0, 0.0)
            return
        if x >= self.end_x:
            self.state = 'DONE'
            self.send(0.0, 0.0)
            self.get_logger().info(
                'FINISHED %.1f m in %.1f s (simulation time). Path-tracking error: mean %.1f cm, max %.1f cm'
                % (x, t - self.t0, 100 * self.sum_e / max(1, self.n_e), 100 * self.max_e))
            return
        e = abs(self.ctrl.y_hat - self.ctrl.y_ref(x))
        self.sum_e, self.n_e, self.max_e = self.sum_e + e, self.n_e + 1, max(self.max_e, e)
        st = String()
        st.data = '%s lane=%s mode=%s' % (self.ctrl.state, ('right', 'left')[self.ctrl.lane], self.ctrl.mode)
        self.pub_state.publish(st)
        self.get_logger().info('x=%.2f m  %s  y=%+.2f m  v=%.2f  w=%+.2f' %
                               (x, st.data, self.ctrl.y_hat, v_cmd, w_cmd), throttle_duration_sec=1.0)
        self.send(v_cmd, w_cmd)


def main():
    rclpy.init()
    node = MissionControl()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
