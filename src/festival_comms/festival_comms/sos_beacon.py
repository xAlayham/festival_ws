import random
import rclpy
from rclpy.node import Node
from ros_gz_interfaces.srv import SetEntityPose
from festival_interface.msg import Incident

ACTORS = [('actor_10', -5.3, -3.9, -6.5, -3.9), ('actor_40', -5.11, -0.49, -6.31, -0.49),
          ('actor_0', -5.1, -4.64, -6.3, -4.64), ('actor_5', 0.59, -5.29, 0.59, -6.49),
          ('actor_7', 2.77, -5.36, 2.77, -6.56), ('actor_29', 5.14, -3.05, 6.34, -3.05)]


class SosBeacon(Node):
    def __init__(self):
        super().__init__('sos_beacon')
        self.pub = self.create_publisher(Incident, '/festival/sos', 10)
        self.move = self.create_client(SetEntityPose, '/world/festival/set_pose')
        self.move.wait_for_service()
        self.move_icon(0.0, 0.0, -5.0)
        self.create_timer(60.0, self.send_sos)

    def move_icon(self, x, y, z):
        req = SetEntityPose.Request()
        req.entity.name = 'water_35'
        req.entity.type = 2
        req.pose.position.x = x
        req.pose.position.y = y
        req.pose.position.z = z
        self.move.call_async(req)

    def send_sos(self):
        name, ax, ay, x, y = random.choice(ACTORS)
        self.move_icon(ax, ay, 2.4)
        msg = Incident()
        msg.id = name
        msg.kind = 'sos'
        msg.position.x = x
        msg.position.y = y
        msg.severity = 2
        msg.stamp = self.get_clock().now().to_msg()
        self.pub.publish(msg)
        print(f'SOS from {name} at ({x}, {y})')


def main():
    rclpy.init()
    rclpy.spin(SosBeacon())
