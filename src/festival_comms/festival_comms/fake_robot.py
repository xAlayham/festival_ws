import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from festival_interface.msg import RobotStatus


class FakeRobot(Node):
    def __init__(self):
        super().__init__('fake_robot')
        self.pub = self.create_publisher(RobotStatus, '/robot/status', 10)
        self.create_subscription(PoseStamped, '/robot/goal', self.on_goal, 10)
        self.create_timer(1.0, self.send_status)
        self.state = 'IDLE'
        self.busy_timer = None

    def on_goal(self, msg):
        self.get_logger().info(
            f'Goal received: ({msg.pose.position.x:.1f}, {msg.pose.position.y:.1f})')
        self.state = 'EMERGENCY'
        if self.busy_timer:
            self.busy_timer.cancel()
        self.busy_timer = self.create_timer(5.0, self.finish)

    def finish(self):
        self.state = 'IDLE'
        self.busy_timer.cancel()

    def send_status(self):
        s = RobotStatus()
        s.state, s.battery, s.cargo = self.state, 0.8, ['water', 'kit']
        self.pub.publish(s)


def main():
    rclpy.init()
    rclpy.spin(FakeRobot())
    rclpy.shutdown()