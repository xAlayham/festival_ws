from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
import rclpy
from festival_ugv.go_to_goal import navigate, NAMESPACE
from rclpy.duration import Duration
from festival_interface.msg import RobotStatus

incidents = []
state = "IDLE"
cargo = []
status_publisher = None

SUPPLY_X = -7.0
SUPPLY_Y = -7.0
WAIT_SECS = 5.0

def wait(navigator, seconds):
    start_time = navigator.get_clock().now()
    while((navigator.get_clock().now() - start_time) < Duration(seconds=seconds)):
        rclpy.spin_once(navigator, timeout_sec=0.1)

def incident_callback(msg):
    incidents.append(msg)
    print(
        f'Incident received at ({msg.pose.position.x:.2f}, {msg.pose.position.y:.2f}), '
        f'{len(incidents)} in queue'
    )

def publish_status():
    msg = RobotStatus()
    msg.state = state
    msg.cargo = cargo
    msg.battery = 1.0
    status_publisher.publish(msg)

def main():
    global status_publisher, state, cargo
    rclpy.init()
    navigator = BasicNavigator(namespace=NAMESPACE)
    navigator.waitUntilNav2Active(localizer='slam_toolbox')

    navigator.create_subscription(PoseStamped, '/robot/goal', incident_callback, 10)
    print('Listening for incidents...')

    status_publisher = navigator.create_publisher(RobotStatus, '/robot/status', 10)
    navigator.create_timer(1.0, publish_status)

    try:
        while rclpy.ok():
            rclpy.spin_once(navigator, timeout_sec=0.1)
            if incidents:
                incident = incidents.pop(0)
                state = "EMERGENCY"
                print(f"Responding to incident at ({incident.pose.position.x}, {incident.pose.position.y}), {len(incidents)} still waiting")
                print("Going to supply point")
                navigate(navigator, SUPPLY_X, SUPPLY_Y, 0.0)
                print("Collecting supplies")
                wait(navigator, WAIT_SECS)
                cargo = ["Water", "first_aid_kit"]
                result = navigate(navigator, incident.pose.position.x, incident.pose.position.y, 0.0)

                if result == TaskResult.SUCCEEDED:
                    print("Delivering")
                    wait(navigator, WAIT_SECS)
                    print(f"Delivered to ({incident.pose.position.x}, {incident.pose.position.y})")
                    cargo = []
                else:
                    print(f"Could not reach incident at ({incident.pose.position.x}, {incident.pose.position.y}), skipping")

                if not incidents:
                    print("No more incidents, returning to supply point")
                    state = "IDLE"
                    navigate(navigator, SUPPLY_X, SUPPLY_Y, 0.0)
    except KeyboardInterrupt:
        pass

    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
