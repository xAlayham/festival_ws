import random
import rclpy
from rclpy.node import Node
from festival_interface.msg import Incident

ACTORS = [('actor_10', -6.5, -3.9), ('actor_40', -6.31, -0.49), ('actor_0', -6.3, -4.64),
          ('actor_5', 0.59, -6.49), ('actor_7', 2.77, -6.56), ('actor_29', 6.34, -3.05)]


class SosBeacon(Node):
    def __init__(self):
        super().__init__('sos_beacon')
        self.pub = self.create_publisher(Incident, '/festival/sos', 10)
        self.create_timer(60.0, self.send_sos)

    def send_sos(self):
        name, x, y = random.choice(ACTORS)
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
