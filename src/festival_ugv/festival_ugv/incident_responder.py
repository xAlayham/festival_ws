from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator
import rclpy
from festival_ugv.go_to_goal import navigate

incidents = []

def incident_callback(msg):

    incidents.append(msg)
    print(
        f'Incident received at ({msg.pose.position.x:.2f}, {msg.pose.position.y:.2f}), '
        f'{len(incidents)} in queue'
    )

def main():

    rclpy.init()
    navigator = BasicNavigator()
    navigator.waitUntilNav2Active(localizer='slam_toolbox')

    navigator.create_subscription(PoseStamped, '/robot/goal', incident_callback, 10)
    print('Listening for incidents...')

    try:
        while rclpy.ok():
            rclpy.spin_once(navigator, timeout_sec=0.1)
            if incidents:
                incident = incidents.pop(0)
                print(f"Responding to incident at ({incident.pose.position.x}, {incident.pose.position.y}), {len(incidents)} still waiting")
                navigate(navigator, incident.pose.position.x, incident.pose.position.y, 0.0)
    except KeyboardInterrupt:
        pass

    rclpy.shutdown()


if __name__ == '__main__':
    main()
