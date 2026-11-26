import math

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose, SpawnEntity
from festival_interface.msg import RobotStatus

SUPPLY_X = -7.8
SUPPLY_Y = -7.0
BOX_HEIGHT_ON_ROBOT = 0.38

BOX_SDF = """<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{name}">
    <static>true</static>
    <link name="link">
      <visual name="visual">
        <geometry><box><size>0.14 0.14 0.14</size></box></geometry>
        <material>
          <ambient>{colour} 1</ambient>
          <diffuse>{colour} 1</diffuse>
        </material>
      </visual>
    </link>
  </model>
</sdf>"""

WATER_COLOUR = '0.1 0.3 1.0'
FIRST_AID_COLOUR = '1.0 0.1 0.1'


class CargoDisplay(Node):

    def __init__(self):
        super().__init__('cargo_display')
        self.spawn_client = self.create_client(SpawnEntity, '/world/festival/create')
        self.pose_client = self.create_client(SetEntityPose, '/world/festival/set_pose')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.carrying = False
        self.trip = 0
        self.water = None
        self.first_aid = None

        print('Waiting for Gazebo services...')
        self.spawn_client.wait_for_service()
        self.pose_client.wait_for_service()
        self.spawn_supplies()

        self.create_subscription(RobotStatus, '/robot/status', self.status_callback, 10)
        self.create_timer(0.1, self.follow_robot)

    def spawn_supplies(self):
        self.trip += 1
        self.water = f'water_{self.trip}'
        self.first_aid = f'first_aid_{self.trip}'
        self.spawn_box(self.water, WATER_COLOUR, SUPPLY_X, SUPPLY_Y + 0.1)
        self.spawn_box(self.first_aid, FIRST_AID_COLOUR, SUPPLY_X, SUPPLY_Y - 0.1)
        print(f'New supplies ready at ({SUPPLY_X}, {SUPPLY_Y})')

    def spawn_box(self, name, colour, x, y):
        req = SpawnEntity.Request()
        req.entity_factory.name = name
        req.entity_factory.sdf = BOX_SDF.format(name=name, colour=colour)
        req.entity_factory.pose.position.x = x
        req.entity_factory.pose.position.y = y
        req.entity_factory.pose.position.z = 0.07
        self.spawn_client.call_async(req)

    def move_box(self, name, x, y, z, yaw):
        req = SetEntityPose.Request()
        req.entity.name = name
        req.entity.type = Entity.MODEL
        req.pose.position.x = x
        req.pose.position.y = y
        req.pose.position.z = z
        req.pose.orientation.z = math.sin(yaw / 2)
        req.pose.orientation.w = math.cos(yaw / 2)
        self.pose_client.call_async(req)

    def robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        except Exception:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw

    def place_next_to_robot(self, forward, z):
        pose = self.robot_pose()
        if pose is None:
            return
        x, y, yaw = pose
        # boxes side by side, 0.1 m left and right of the robot centre line
        for name, side in [(self.water, 0.1), (self.first_aid, -0.1)]:
            bx = x + forward * math.cos(yaw) - side * math.sin(yaw)
            by = y + forward * math.sin(yaw) + side * math.cos(yaw)
            self.move_box(name, bx, by, z, yaw)

    def follow_robot(self):
        if self.carrying:
            self.place_next_to_robot(0.0, BOX_HEIGHT_ON_ROBOT)

    def status_callback(self, msg):
        has_cargo = len(msg.cargo) > 0

        if has_cargo and not self.carrying:
            self.carrying = True
            print('Supplies loaded on the robot')

        elif not has_cargo and self.carrying:
            self.carrying = False
            self.place_next_to_robot(0.6, 0.07)
            print('Supplies dropped at the incident')
            self.spawn_supplies()


def main():
    rclpy.init()
    node = CargoDisplay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
