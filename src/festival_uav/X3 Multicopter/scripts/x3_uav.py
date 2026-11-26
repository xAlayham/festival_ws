#!/usr/bin/env python3
import math

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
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
        self.pos_tol = p('position_tolerance', 0.3).value       # m, "arrived" radius
        self.max_xy = p('max_horizontal_speed', 2.0).value      # m/s, per axis
        self.max_z = p('max_vertical_speed', 1.0).value         # m/s
        self.kp_xy = p('kp_horizontal', 0.8).value
        self.kp_z = p('kp_vertical', 1.0).value
        self.land_speed = p('land_speed', 0.5).value              # m/s, normal descent
        self.land_slow_speed = p('land_slow_speed', 0.2).value    # m/s, last metre
        self.land_slow_height = p('land_slow_height', 1.0).value  # m, slow down below this
        self.touchdown_height = p('touchdown_height', 0.15).value  # m, "on the ground"
        # TODO: incident parameters (incident_topic, output topic, hover height, hold_time,
        #   duplicate_radius, hold_after_report), see the class plan in the module docstring.

        # Publishers and subscribers
        self.cmd_pub = self.create_publisher(Twist, '/X3/gazebo/command/twist', 10)
        self.enable_pub = self.create_publisher(Bool, '/X3/enable', 10)
        self.create_subscription(Odometry, '/model/X3/odometry', self.odom_callback, 10)
        # TODO: incident subscriber -> incident_callback, and the output publisher
        #   (reliable, TRANSIENT_LOCAL, depth 10) for /X3/incident_location.

        # State
        self.x = self.y = self.z = None     # drone position (world), None until odometry
        self.yaw = 0.0                      # drone heading (rad)
        self.home = None                    # (x, y) where the drone started
        self.stage = 'WAIT_ODOM'
        self.incident_queue = []            # (x, y) incidents waiting to be visited
        self.current_incident = None        # (x, y) being visited
        self.reported = []                  # (x, y) incidents already published

        self.create_timer(0.05, self.control_loop)  # 20 Hz
        self.get_logger().info('X3 UAV node started, waiting for odometry')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------------ inputs

    def odom_callback(self, msg):
        p = msg.pose.pose.position
        self.x, self.y, self.z = p.x, p.y, p.z
        self.yaw = self.quaternion_to_yaw(msg.pose.pose.orientation)

    @staticmethod
    def quaternion_to_yaw(q):
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def incident_callback(self, msg):
        # TODO:
        #
        pass

    def is_duplicate(self, x, y):
        # TODO:
        # - Return True if (x, y) is within duplicate_radius of the current incident, any
        #   queued incident or any already reported incident.
        pass

    # ------------------------------------------------------------------ output

    def publish_incident(self, x, y):
        # TODO:
        # - Publish a PointStamped on the output topic: header.frame_id 'world',
        #   header.stamp = now, point = (x, y, 0).
        # - Use the actor's location (exact). Optional: also log the drone's own x, y, which
        #   should match within the position tolerance.
        # - Add (x, y) to self.reported and log it.
        pass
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
                    f'Home at ({self.x:.1f}, {self.y:.1f}), waiting for an incident')
                self.stage = 'IDLE'

        elif self.stage == 'IDLE':
            self.enable_pub.publish(Bool(data=False))
            if self.incident_queue:
                self.stage = 'TAKEOFF'

        elif self.stage == 'TAKEOFF':
            if self.takeoff():
                self.current_incident = self.incident_queue.pop(0)
                self.stage = 'GO_TO_INCIDENT'

        else:
            # Stage not written yet: hover in place. Remove this once all stages exist.
            self.send_velocity(0.0, 0.0, 0.0, 0.0)

        # TODO, remaining stages (each one an elif above the else):
        # - GO_TO_INCIDENT: fly_to(incident x, incident y, cruise height); when True go
        #   OVER_INCIDENT and start the stage timer.
        # - OVER_INCIDENT: fly_to(incident x, incident y, hover height); once
        #   arrived AND hold_time has passed, go REPORT.
        # - REPORT: publish_incident(incident x, incident y), restart the stage timer, and
        #   after hold_after_report: if the queue has another incident, make it current and
        #   go GO_TO_INCIDENT (climb back to cruise height first); otherwise go RETURN_HOME.
        # - RETURN_HOME: fly_to(home x, home y, cruise height); when True go
        #   LAND. If a new incident is queued on the way, go GO_TO_INCIDENT instead.
        # - LAND: call land(); when it returns True go IDLE.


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
