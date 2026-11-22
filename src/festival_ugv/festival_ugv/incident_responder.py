from geometry_msgs.msg import PointStamped
from nav2_simple_commander.robot_navigator import BasicNavigator
import rclpy

incidents = []

def incident_callback(msg):

    incidents.append(msg)
    print(
        f'Incident received at ({msg.point.x:.2f}, {msg.point.y:.2f}), '
        f'{len(incidents)} in queue'
    )

def main():

    rclpy.init()
    navigator = BasicNavigator()
    navigator.waitUntilNav2Active(localizer='slam_toolbox')

    navigator.create_subscription(PointStamped, 'incidents', incident_callback, 10)
    print('Listening for incidents...')

    try:
        rclpy.spin(navigator)
    except KeyboardInterrupt:
        pass

    rclpy.shutdown()


if __name__ == '__main__':
    main()
