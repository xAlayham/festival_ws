import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('festival_comms'),
                       'config', 'fake.yaml')
    return LaunchDescription([
        Node(package='festival_comms', executable='fake_drone', output='screen'),
        Node(package='festival_comms', executable='fake_robot', output='screen'),
        Node(package='festival_comms', executable='bridge',
             parameters=[cfg], output='screen'),
    ])
