import math
import sys
import time

from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
import rclpy
from rclpy.duration import Duration
from rclpy.utilities import remove_ros_args

TIMEOUT_SECS = 120.0
NAMESPACE = 'j100_0000'

def navigate(navigator, x, y, yaw_deg):
    theta = math.radians(yaw_deg)
    qz = math.sin(theta / 2)
    qw = math.cos(theta / 2)

    goal_pose = PoseStamped()
    goal_pose.header.frame_id = 'world'
    goal_pose.header.stamp = navigator.get_clock().now().to_msg()
    goal_pose.pose.position.x = x
    goal_pose.pose.position.y = y
    goal_pose.pose.orientation.z = qz
    goal_pose.pose.orientation.w = qw

    print(f'Sending goal: x={x}, y={y}, yaw={yaw_deg} deg')
    navigator.goToPose(goal_pose)
    last_print_time = 0.0
    timed_out = False

    while not navigator.isTaskComplete():

        feedback = navigator.getFeedback()

        if feedback:
            navigation_time = Duration.from_msg(feedback.navigation_time)

            if navigation_time > Duration(seconds=TIMEOUT_SECS) and not timed_out:
                print(
                    f'Goal ({x:.2f}, {y:.2f}, {yaw_deg:.2f}°) TIMED OUT '
                    f'after {TIMEOUT_SECS} seconds, task CANCELLED.'
                )
                navigator.cancelTask()
                timed_out = True

            current_print_time = time.time()
            if current_print_time - last_print_time >= 1.0:
                print(f'Distance remaining: {feedback.distance_remaining:.2f} m')
                last_print_time = current_print_time

    result = navigator.getResult()

    if result == TaskResult.SUCCEEDED:
        print(f'Goal ({x:.2f}, {y:.2f}, {yaw_deg:.1f}°) SUCCEEDED')
    elif result == TaskResult.FAILED:
        print(f'Goal ({x:.2f}, {y:.2f}, {yaw_deg:.1f}°) FAILED')
    elif result == TaskResult.CANCELED:
        if timed_out:
            print(f'Goal ({x:.2f}, {y:.2f}, {yaw_deg:.1f}°) CANCELED (timeout)')
        else:
            print(f'Goal ({x:.2f}, {y:.2f}, {yaw_deg:.1f}°) CANCELED')
    else:
        print(f'Goal ({x:.2f}, {y:.2f}, {yaw_deg:.1f}°) RETURNED AN UNKNOWN STATUS')

    return result

def main():
    args = remove_ros_args(sys.argv)[1:]

    if len(args) != 3:
        print('Usage: go_to_goal <x> <y> <yaw_degrees>')
        sys.exit(1)

    try:
        x = float(args[0])
        y = float(args[1])
        yaw_deg = float(args[2])
    except ValueError:
        print('x, y and yaw must be numbers')
        print('Usage: go_to_goal <x> <y> <yaw_degrees>')
        sys.exit(1)

    rclpy.init()
    navigator = BasicNavigator(namespace=NAMESPACE)

    navigator.waitUntilNav2Active(localizer='slam_toolbox')

    result = navigate(navigator, x, y, yaw_deg)

    rclpy.try_shutdown()

    if result == TaskResult.SUCCEEDED:
        sys.exit(0)
    elif result == TaskResult.FAILED:
        sys.exit(1)
    elif result == TaskResult.CANCELED:
        sys.exit(1)
    elif result == TaskResult.UNKNOWN:
        sys.exit(1)
    else:
        sys.exit(1)


if __name__ == '__main__':
    main()