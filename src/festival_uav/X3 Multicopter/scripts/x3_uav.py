#!/usr/bin/env python3
import math

from geometry_msgs.msg import PointStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool


def clamp(value, limit):
    """Limit value to the range [-limit, limit]."""
    return max(-limit, min(limit, value))


class X3Uav(Node):

    # ------------------------------------------------------------------ setup

    def __init__(self):
        super().__init__('x3_uav')

        # Parameters (can be overridden with --ros-args -p name:=value or a params file)
        p = self.declare_parameter
        self.cruise_height = p('cruise_height', 6.0).value      # m, clears stage/stalls/fence
        self.hover_height = p('hover_height', 4.0).value        # m, over the incident
        self.incident_x = p('incident_x', 0.0).value            # m, world: the actor's spot
        self.incident_y = p('incident_y', 5.0).value            # m, world: the actor's spot
        self.pos_tol = p('position_tolerance', 0.3).value       # m, "arrived" radius
        self.max_xy = p('max_horizontal_speed', 2.0).value      # m/s, per axis
        self.max_z = p('max_vertical_speed', 1.0).value         # m/s
        self.kp_xy = p('kp_horizontal', 0.8).value
        self.kp_z = p('kp_vertical', 1.0).value
        self.land_speed = p('land_speed', 0.5).value              # m/s, normal descent
        self.land_slow_speed = p('land_slow_speed', 0.2).value    # m/s, last metre
        self.land_slow_height = p('land_slow_height', 1.0).value  # m, slow down below this
        self.touchdown_height = p('touchdown_height', 0.15).value  # m, "on the ground"

        # Publishers and subscribers
        self.cmd_pub = self.create_publisher(Twist, '/X3/gazebo/command/twist', 10)
        self.enable_pub = self.create_publisher(Bool, '/X3/enable', 10)
        # Latched: sent once, and the UGV side still gets it if it subscribes later
        # (its subscriber must also use TRANSIENT_LOCAL durability).
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.incident_pub = self.create_publisher(PointStamped, '/X3/incident_location', latched)
        self.create_subscription(Odometry, '/model/X3/odometry', self.odom_callback, 10)

        # State
        self.x = self.y = self.z = None     # drone position (world), None until odometry
        self.yaw = 0.0                      # drone heading (rad)
        self.home = None                    # (x, y) where the drone started
        self.stage = 'WAIT_ODOM'
        self.incident = (self.incident_x, self.incident_y)

        self.create_timer(0.05, self.control_loop)  # 20 Hz
        self.get_logger().info('X3 UAV node started, waiting for odometry')

    # ------------------------------------------------------------------ inputs

    def odom_callback(self, msg):
        p = msg.pose.pose.position
        self.x, self.y, self.z = p.x, p.y, p.z
        self.yaw = self.quaternion_to_yaw(msg.pose.pose.orientation)

    @staticmethod
    def quaternion_to_yaw(q):
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    # ------------------------------------------------------------------ output

    def publish_incident(self, x, y):
        msg = PointStamped()
        msg.header.frame_id = 'world'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.point.x, msg.point.y = x, y
        self.incident_pub.publish(msg)
        self.get_logger().info(f'Incident at ({x:.1f}, {y:.1f}) sent to the UGV')

    # ------------------------------------------------------------------ flight

    def send_velocity(self, vx, vy, vz, yaw_rate):
        cmd = Twist()
        cmd.linear.x, cmd.linear.y, cmd.linear.z = vx, vy, vz
        cmd.angular.z = yaw_rate
        self.cmd_pub.publish(cmd)

    def fly_to(self, x, y, z):
        ex, ey, ez = x - self.x, y - self.y, z - self.z
        vx = clamp(self.kp_xy * ex, self.max_xy)
        vy = clamp(self.kp_xy * ey, self.max_xy)
        vz = clamp(self.kp_z * ez, self.max_z)
        self.send_velocity(vx, vy, vz, -self.yaw)  # turn back to yaw 0 if knocked off it
        return math.hypot(ex, ey, ez) < self.pos_tol

    def takeoff(self):
        self.enable_pub.publish(Bool(data=True))

        reached = self.fly_to(self.home[0], self.home[1], self.cruise_height)
        if reached:
            self.send_velocity(0.0, 0.0, 0.0, 0.0)
            self.get_logger().info(f'Reached cruise height ({self.z:.1f} m)')
        return reached

    def land(self):
        self.enable_pub.publish(Bool(data=True))

        if self.z < self.touchdown_height:
            self.send_velocity(0.0, 0.0, 0.0, 0.0)
            self.enable_pub.publish(Bool(data=False))
            self.get_logger().info(f'Landed (z = {self.z:.2f} m)')
            return True

        vz = -self.land_speed if self.z > self.land_slow_height else -self.land_slow_speed
        self.send_velocity(0.0, 0.0, vz, 0.0)
        return False

    def control_loop(self):
        """Run the stage machine (20 Hz)."""
        if self.stage == 'WAIT_ODOM':
            if self.z is not None:
                self.home = (self.x, self.y)
                self.get_logger().info(
                    f'Home at ({self.x:.1f}, {self.y:.1f}), taking off for the incident at '
                    f'({self.incident[0]:.1f}, {self.incident[1]:.1f})')
                self.stage = 'IDLE'

        elif self.stage == 'IDLE':
            self.enable_pub.publish(Bool(data=False))
            self.stage = 'TAKEOFF'

        elif self.stage == 'TAKEOFF':
            if self.takeoff():
                self.stage = 'GO_TO_INCIDENT'

        elif self.stage == 'GO_TO_INCIDENT':
            if self.fly_to(self.incident[0], self.incident[1], self.cruise_height):
                self.stage = 'OVER_INCIDENT'

        elif self.stage == 'OVER_INCIDENT':
            if self.fly_to(self.incident[0], self.incident[1], self.hover_height):
                self.publish_incident(*self.incident)
                self.stage = 'RETURN_HOME'

        elif self.stage == 'RETURN_HOME':
            if self.fly_to(self.home[0], self.home[1], self.cruise_height):
                self.stage = 'LAND'

        elif self.stage == 'LAND':
            if self.land():
                self.stage = 'DONE'

        elif self.stage == 'DONE':
            # Not IDLE: IDLE would take off again straight away.
            self.enable_pub.publish(Bool(data=False))


def main():
    rclpy.init()
    node = X3Uav()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
