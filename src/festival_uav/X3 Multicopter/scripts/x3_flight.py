#!/usr/bin/env python3
"""Fly the Gazebo X3 UAV through a list of waypoints using odometry feedback."""
import math

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool


def clamp(v, limit):
    return max(-limit, min(limit, v))


class X3Flight(Node):

    def __init__(self):
        super().__init__('x3_flight')
        p = self.declare_parameter
        self.cmd_topic = p('cmd_topic', '/X3/cmd_vel').value
        self.enable_topic = p('enable_topic', '/X3/enable').value
        self.odom_topic = p('odom_topic', '/X3/odometry').value
        self.tol = p('position_tolerance', 0.5).value
        self.max_xy = p('max_speed', 2.0).value
        self.max_z = p('max_climb_speed', 1.5).value
        self.kp_xy = p('kp_xy', 0.8).value
        self.kp_z = p('kp_z', 1.0).value
        self.hold_time = p('hold_time', 3.0).value
        self.leg_timeout = p('waypoint_timeout', 60.0).value
        self.land = p('land_at_end', True).value
        self.kp_yaw = p('kp_yaw', 1.0).value
        self.land_timeout = p('land_timeout', 30.0).value
        flat = list(p('waypoints', [0.0, 0.0, 5.0]).value)
        if not flat or len(flat) % 3 != 0:
            raise ValueError('waypoints must be a flat list of x, y, z triples')
        self.waypoints = [tuple(flat[i:i + 3]) for i in range(0, len(flat), 3)]
        self.land_start = None
        self.yaw = 0.0

        self.cmd_pub = self.create_publisher(Twist, self.cmd_topic, 10)
        self.enable_pub = self.create_publisher(Bool, self.enable_topic, 10)
        self.create_subscription(Odometry, self.odom_topic, self.on_odom, 10)

        self.pos = None
        self.idx = 0
        self.leg_start = None
        self.hold_start = None
        self.landing = False
        self.done = False
        self.create_timer(0.05, self.step)  # 20 Hz
        self.get_logger().info(f'Loaded {len(self.waypoints)} waypoints')

    def on_odom(self, msg):
        p = msg.pose.pose.position
        o = msg.pose.pose.orientation
        self.pos = (p.x, p.y, p.z)
        self.yaw = math.atan2(2.0 * (o.w * o.z + o.x * o.y),
                              1.0 - 2.0 * (o.y * o.y + o.z * o.z))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def send(self, vx, vy, vz):
        """Send a WORLD-frame velocity; converted to the body frame the controller expects."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        t = Twist()
        t.linear.x = c * vx + s * vy
        t.linear.y = -s * vx + c * vy
        t.linear.z = vz
        # Hold heading at 0 rad so the body frame stays aligned with the world.
        t.angular.z = clamp(-self.kp_yaw * self.yaw, 1.0)
        self.cmd_pub.publish(t)

    def step(self):
        if self.done:
            return
        self.enable_pub.publish(Bool(data=True))  # keep motors enabled
        if self.pos is None:
            return  # waiting for odometry

        if self.landing:
            self.do_land()
            return

        target = self.waypoints[self.idx]
        if self.leg_start is None:
            self.leg_start = self.now()
            self.get_logger().info(
                f'Waypoint {self.idx + 1}/{len(self.waypoints)}: {target}')

        ex, ey, ez = (target[i] - self.pos[i] for i in range(3))
        dist = math.sqrt(ex * ex + ey * ey + ez * ez)

        if dist < self.tol:
            self.send(0.0, 0.0, 0.0)
            if self.hold_start is None:
                self.hold_start = self.now()
                self.get_logger().info('Reached, hovering')
            if self.now() - self.hold_start >= self.hold_time:
                self.next_waypoint()
            return

        self.hold_start = None
        if self.now() - self.leg_start > self.leg_timeout:
            self.get_logger().warn('Waypoint timed out, skipping')
            self.next_waypoint()
            return

        vx, vy = self.kp_xy * ex, self.kp_xy * ey
        h = math.hypot(vx, vy)
        if h > self.max_xy:
            vx, vy = vx * self.max_xy / h, vy * self.max_xy / h
        self.send(vx, vy, clamp(self.kp_z * ez, self.max_z))

    def next_waypoint(self):
        self.idx += 1
        self.leg_start = None
        self.hold_start = None
        if self.idx >= len(self.waypoints):
            if self.land:
                self.landing = True
                self.get_logger().info('Mission complete, landing')
            else:
                self.finish()

    def do_land(self):
        if self.land_start is None:
            self.land_start = self.now()
        timed_out = self.now() - self.land_start > self.land_timeout
        if timed_out:
            self.get_logger().warn('Landing timed out, disabling motors')
        if self.pos[2] < 0.3 or timed_out:
            self.send(0.0, 0.0, 0.0)
            self.enable_pub.publish(Bool(data=False))
            self.finish()
        else:
            self.send(0.0, 0.0, -0.5)

    def finish(self):
        self.done = True
        self.send(0.0, 0.0, 0.0)
        self.get_logger().info('Flight finished')


def main():
    rclpy.init()
    node = X3Flight()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
