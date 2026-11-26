#!/usr/bin/env python3
"""
X3 UAV node: when an actor signals its location, fly over it and publish it for the UGV.

Behaviour:
    1. Wait on the ground at home (the spawn point) until an actor's signal arrives.
    2. Take off, fly at cruise height to above the incident, descend to hover height.
    3. Hold over the incident for a moment, then publish its location ONCE for the ground
       robot.
    4. If more incidents arrived meanwhile, go to the next one. Otherwise fly home and land.

The actors send their location themselves, so the camera is not used to find them.
(The camera in models/x3_uav.sdf and its bridge lines in the launch file are now unused by
this node; they can be removed later to save CPU in the VM.)

Inputs:
    /festival/incident        geometry_msgs/PointStamped  actor's location, frame 'world'
                                                          (topic and type are a placeholder
                                                          until the actor side is written)
    /model/X3/odometry        nav_msgs/Odometry           drone position + orientation (world)

Outputs:
    /X3/incident_location     geometry_msgs/PointStamped  incident x, y, frame 'world', once
                                                          per incident, after the drone is
                                                          over it
    /X3/gazebo/command/twist  geometry_msgs/Twist         velocity, drone BODY frame
    /X3/enable                std_msgs/Bool               controller on/off

Flight, 20 Hz timer (control_loop):
    WAIT_ODOM -> IDLE -> TAKEOFF -> GO_TO_INCIDENT -> OVER_INCIDENT -> REPORT
              -> (next incident: GO_TO_INCIDENT) or RETURN_HOME -> LAND -> IDLE

Ground robot note: locations are in Gazebo 'world' coordinates. The UGV's go_to_goal uses
the slam_toolbox 'map' frame, which starts where the UGV was spawned, so the coordination code
must convert world -> map (subtract the UGV spawn position, undo its spawn yaw) before sending
the goal.

Run with sim time so timers follow Gazebo's /clock:
    python3 x3_uav.py --ros-args -p use_sim_time:=true
"""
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
        self.yaw_tol = p('yaw_tolerance', 0.1).value            # rad
        self.max_xy = p('max_horizontal_speed', 2.0).value      # m/s
        self.max_z = p('max_vertical_speed', 1.0).value         # m/s
        self.kp_xy = p('kp_horizontal', 0.8).value
        self.kp_z = p('kp_vertical', 1.0).value
        self.kp_yaw = p('kp_yaw', 1.0).value
        self.max_yaw_rate = p('max_yaw_rate', 1.0).value        # rad/s
        self.takeoff_check_time = p('takeoff_check_time', 10.0).value  # s
        self.takeoff_min_climb = p('takeoff_min_climb', 0.5).value     # m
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
        self.takeoff_start_time = None      # set on the first takeoff() call
        self.takeoff_start_z = None
        self.takeoff_yaw = None             # heading held during the climb
        self.takeoff_warned = False

        self.create_timer(0.05, self.control_loop)  # 20 Hz
        self.get_logger().info('X3 UAV node started, waiting for odometry')

    def now(self):
        """Return the node clock time in seconds (sim time when use_sim_time is true)."""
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
        # - Read x, y from msg.point. Check msg.header.frame_id is 'world' (warn and ignore
        #   otherwise, or convert if the actor side uses another frame).
        # - If is_duplicate(x, y): ignore (actors may repeat their signal).
        # - Otherwise append (x, y) to self.incident_queue and log "incident at x, y queued".
        # - Do not fly from here: control_loop picks it up from the queue.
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
        """Send a WORLD-frame velocity; the X3 controller expects the drone's BODY frame."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        cmd = Twist()
        cmd.linear.x = c * vx + s * vy
        cmd.linear.y = -s * vx + c * vy
        cmd.linear.z = vz
        cmd.angular.z = yaw_rate
        self.cmd_pub.publish(cmd)

    def fly_to(self, x, y, z, yaw):
        """
        Do one control step towards (x, y, z) facing yaw; return True once there.

        Keep calling it after arriving: it also holds the position, because the velocity
        controller on its own slowly drifts.
        """
        ex, ey, ez = x - self.x, y - self.y, z - self.z
        eyaw = math.atan2(math.sin(yaw - self.yaw), math.cos(yaw - self.yaw))  # wrap to +-pi

        vx, vy = self.kp_xy * ex, self.kp_xy * ey
        speed = math.hypot(vx, vy)
        if speed > self.max_xy:  # cap horizontal speed, keep the direction
            vx, vy = vx * self.max_xy / speed, vy * self.max_xy / speed
        vz = clamp(self.kp_z * ez, self.max_z)
        yaw_rate = clamp(self.kp_yaw * eyaw, self.max_yaw_rate)
        self.send_velocity(vx, vy, vz, yaw_rate)

        distance = math.sqrt(ex * ex + ey * ey + ez * ez)
        return distance < self.pos_tol and abs(eyaw) < self.yaw_tol

    def takeoff(self):
        """
        Do one step of climbing straight up over home to cruise height.

        Return True once cruise height is reached. Call it every timer tick.
        """
        # Sent every tick, not once: the first messages after start-up can be lost while the
        # publisher connects to the bridge, and then the drone would never lift off.
        self.enable_pub.publish(Bool(data=True))

        if self.takeoff_start_time is None:  # first call of this takeoff
            self.takeoff_start_time = self.now()
            self.takeoff_start_z = self.z
            self.takeoff_yaw = self.yaw
            self.takeoff_warned = False
            self.get_logger().info(f'Taking off to {self.cruise_height:.1f} m')

        reached = self.fly_to(self.home[0], self.home[1], self.cruise_height, self.takeoff_yaw)

        climbed = self.z - self.takeoff_start_z
        waited = self.now() - self.takeoff_start_time
        stuck = waited > self.takeoff_check_time and climbed < self.takeoff_min_climb
        if stuck and not self.takeoff_warned:
            self.get_logger().warn(
                f'Not climbing after {waited:.0f} s (climbed {climbed:.2f} m): check the '
                'bridge is running and /X3/gazebo/command/twist and /X3/enable reach Gazebo')
            self.takeoff_warned = True

        if reached:
            # The X3 controller keeps the LAST velocity it received, so end on a hover
            # command; otherwise it keeps climbing if nothing else is sent.
            self.send_velocity(0.0, 0.0, 0.0, 0.0)
            self.get_logger().info(f'Reached cruise height ({self.z:.1f} m)')
            self.takeoff_start_time = None  # ready for the next takeoff
        return reached

    def land(self):
        # TODO:
        # - One step of landing: send_velocity(0, 0, -0.5, 0) to descend at about 0.5 m/s.
        # - Return True when z < 0.3 m, or after a 30 s timeout (e.g. landed on a stall roof);
        #   then send zero velocity and publish Bool(data=False) on /X3/enable to stop the
        #   motors.
        # - Needs to be called repeatedly (from the timer), not just once.
        pass

    def control_loop(self):
        """Run the stage machine (20 Hz)."""
        if self.stage == 'WAIT_ODOM':
            if self.z is not None:
                self.home = (self.x, self.y)
                self.get_logger().info(
                    f'Home at ({self.x:.1f}, {self.y:.1f}), waiting for an incident')
                self.stage = 'IDLE'

        elif self.stage == 'IDLE':
            # On the ground with motors off. Sent every tick: the controller starts enabled,
            # and one message right after start-up can be lost.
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
        # - GO_TO_INCIDENT: fly_to(incident x, incident y, cruise height, yaw facing the
        #   incident); when True go OVER_INCIDENT and start the stage timer.
        # - OVER_INCIDENT: fly_to(incident x, incident y, hover height, current yaw); once
        #   arrived AND hold_time has passed, go REPORT.
        # - REPORT: publish_incident(incident x, incident y), restart the stage timer, and
        #   after hold_after_report: if the queue has another incident, make it current and
        #   go GO_TO_INCIDENT (climb back to cruise height first); otherwise go RETURN_HOME.
        # - RETURN_HOME: fly_to(home x, home y, cruise height, current yaw); when True go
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
        # The drone keeps its last command in Gazebo; landing on exit would need the node to
        # keep spinning while land() runs.
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
