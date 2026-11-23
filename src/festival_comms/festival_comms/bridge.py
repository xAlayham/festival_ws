import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped
from festival_interface.msg import Incident, CrowdMap, RobotStatus

REQUIRED = ['drone.incident_topic', 'drone.crowd_map_topic',
            'ground_robot.goal_topic', 'ground_robot.status_topic']


class CommsBridge(Node):
    def __init__(self):
        super().__init__('festival_comms')
        for key in REQUIRED:
            self.declare_parameter(key, 'TODO_' + key)
        self.declare_parameter('shared.frame_id', 'map')
        self.declare_parameter('shared.stale_after_s', 5.0)
        p = lambda k: self.get_parameter(k).value

        missing = [k for k in REQUIRED if str(p(k)).startswith('TODO_')]
        if missing:
            raise RuntimeError(f'Fill these in interface.yaml: {missing}')

        self.frame = p('shared.frame_id')
        self.stale = p('shared.stale_after_s')
        self.robot_state = 'IDLE'
        self.latest_map = None

        self.create_subscription(Incident, p('drone.incident_topic'), self.on_incident, 10)
        self.create_subscription(CrowdMap, p('drone.crowd_map_topic'), self.on_map, 10)
        self.create_subscription(RobotStatus, p('ground_robot.status_topic'), self.on_status, 10)
        self.goal_pub = self.create_publisher(PoseStamped, p('ground_robot.goal_topic'), 10)
        self.get_logger().info('Comms bridge up, all topics configured.')

    def age(self, stamp):
        t = Time.from_msg(stamp, clock_type=self.get_clock().clock_type)
        return (self.get_clock().now() - t).nanoseconds / 1e9

    def on_map(self, msg):
        if self.age(msg.stamp) > self.stale:
            self.get_logger().warn('Ignoring stale crowd map')
            return
        self.latest_map = msg

    def on_status(self, msg):
        self.robot_state = msg.state

    def on_incident(self, msg):
        if self.age(msg.stamp) > self.stale:
            self.get_logger().warn(f'Ignoring stale incident {msg.id}')
            return
        if self.robot_state == 'EMERGENCY':
            self.get_logger().info(f'Robot busy, {msg.id} not sent')
            return
        goal = PoseStamped()
        goal.header.frame_id = self.frame
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position = msg.position
        goal.pose.orientation.w = 1.0
        self.goal_pub.publish(goal)
        self.get_logger().info(f'Incident {msg.id} ({msg.kind}) -> goal sent to robot')


def main():
    rclpy.init()
    rclpy.spin(CommsBridge())
    rclpy.shutdown()