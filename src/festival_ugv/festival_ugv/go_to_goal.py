import sys
import math

import rclpy
from rclpy.utilities import remove_ros_args
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator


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

    theta = math.radians(yaw_deg)
    qz = math.sin(theta / 2)
    qw = math.cos(theta / 2)

    rclpy.init()
    navigator = BasicNavigator()

    navigator.waitUntilNav2Active(localizer='slam_toolbox')

    goal_pose = PoseStamped()
    goal_pose.header.frame_id = 'map'
    goal_pose.header.stamp = navigator.get_clock().now().to_msg()
    goal_pose.pose.position.x = x
    goal_pose.pose.position.y = y
    goal_pose.pose.orientation.z = qz
    goal_pose.pose.orientation.w = qw

    print(f'Sending goal: x={x}, y={y}, yaw={yaw_deg} deg')
    navigator.goToPose(goal_pose)

    while not navigator.isTaskComplete():
        pass

    rclpy.shutdown()


if __name__ == '__main__':
    main()