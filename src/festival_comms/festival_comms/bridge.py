import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped
from festival_interface.msg import Incident, RobotStatus


class CommsBridge(Node):
    def __init__(self):
        super().__init__('festival_comms')
        self.declare_parameter('drone.incident_topic', '/drone/incident')
        self.declare_parameter('ground_robot.goal_topic', '/robot/goal')
        self.declare_parameter('ground_robot.status_topic', '/robot/status')
        self.declare_parameter('shared.frame_id', 'map')
        self.declare_parameter('shared.stale_after_s', 5.0)
        p = lambda k: self.get_parameter(k).value

        self.frame = p('shared.frame_id')
        self.stale = p('shared.stale_after_s')
        self.robot_state = 'IDLE'

        self.create_subscription(Incident, p('drone.incident_topic'), self.on_incident, 10)
        self.create_subscription(RobotStatus, p('ground_robot.status_topic'), self.on_status, 10)
        self.goal_pub = self.create_publisher(PoseStamped, p('ground_robot.goal_topic'), 10)

    def age(self, stamp):
        t = Time.from_msg(stamp, clock_type=self.get_clock().clock_type)
        return (self.get_clock().now() - t).nanoseconds / 1e9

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
