import math
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from ros_gz_interfaces.srv import SetEntityPose, SpawnEntity
from festival_interface.msg import RobotStatus

BOX = ('<sdf version="1.9"><model name="{}"><static>true</static><link name="l"><visual name="v">'
       '<geometry><box><size>0.14 0.14 0.14</size></box></geometry>'
       '<material><diffuse>{} 1</diffuse></material></visual></link></model></sdf>')


class CargoDisplay(Node):
    def __init__(self):
        super().__init__('cargo_display')
        self.spawn = self.create_client(SpawnEntity, '/world/festival/create')
        self.move = self.create_client(SetEntityPose, '/world/festival/set_pose')
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.carrying = False
        self.trip = 0
        self.spawn.wait_for_service()
        self.move.wait_for_service()
        self.new_boxes()
        self.create_subscription(RobotStatus, '/robot/status', self.status_callback, 10)
        self.create_timer(0.1, self.follow)

    def new_boxes(self):
        self.trip += 1
        self.boxes = [f'water_{self.trip}', f'first_aid_{self.trip}']
        for name, colour, y in zip(self.boxes, ['0 0 1', '1 0 0'], [-6.9, -7.1]):
            req = SpawnEntity.Request()
            req.entity_factory.sdf = BOX.format(name, colour)
            req.entity_factory.pose.position.x = -7.8
            req.entity_factory.pose.position.y = y
            req.entity_factory.pose.position.z = 0.07
            self.spawn.call_async(req)

    def robot(self):
        try:
            t = self.tf.lookup_transform('world', 'base_link', Time()).transform
        except Exception:
            return None
        return t.translation.x, t.translation.y, 2 * math.atan2(t.rotation.z, t.rotation.w)

    def place(self, x, y, yaw, z):
        for name, side in zip(self.boxes, [0.1, -0.1]):
            req = SetEntityPose.Request()
            req.entity.name = name
            req.entity.type = 2
            req.pose.position.x = x - side * math.sin(yaw)
            req.pose.position.y = y + side * math.cos(yaw)
            req.pose.position.z = z
            req.pose.orientation.z = math.sin(yaw / 2)
            req.pose.orientation.w = math.cos(yaw / 2)
            self.move.call_async(req)

    def follow(self):
        r = self.robot()
        if self.carrying and r:
            self.place(*r, 0.38)

    def status_callback(self, msg):
        if msg.cargo and not self.carrying:
            self.carrying = True
        elif not msg.cargo and self.carrying:
            self.carrying = False
            r = self.robot()
            if r:
                x, y, _ = r
                d = math.hypot(x, y)
                self.place(x - 0.7 * x / d, y - 0.7 * y / d, math.atan2(-y, -x), 0.07)
            self.new_boxes()


def main():
    rclpy.init()
    rclpy.spin(CargoDisplay())
    rclpy.try_shutdown()
