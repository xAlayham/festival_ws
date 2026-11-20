import random
import rclpy
from rclpy.node import Node
from festival_interface.msg import Incident, CrowdMap


class FakeDrone(Node):
    def __init__(self):
        super().__init__('fake_drone')
        self.map_pub = self.create_publisher(CrowdMap, '/drone/crowd_map', 10)
        self.inc_pub = self.create_publisher(Incident, '/drone/incident', 10)
        self.create_timer(1.0, self.send_map)
        self.create_timer(10.0, self.send_incident)
        self.n = 0

    def send_map(self):
        m = CrowdMap()
        m.cell_size, m.width, m.height = 2.0, 10, 10
        m.density = [random.random() for _ in range(100)]
        m.stamp = self.get_clock().now().to_msg()
        self.map_pub.publish(m)

    def send_incident(self):
        i = Incident()
        self.n += 1
        i.id, i.kind, i.severity = f'inc-{self.n:02d}', 'medical', 2
        i.position.x = random.uniform(0, 20)
        i.position.y = random.uniform(0, 20)
        i.stamp = self.get_clock().now().to_msg()
        self.inc_pub.publish(i)
        self.get_logger().info(f'Fake incident {i.id}')


def main():
    rclpy.init()
    rclpy.spin(FakeDrone())
    rclpy.shutdown()