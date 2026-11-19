"""Spawn the Gazebo X3 UAV in the festival world, bridge its topics and fly the waypoints.

Assumes the festival world is already running in Gazebo (world name 'festival'):
    gz sim festival_world/festival.sdf
Then:
    ros2 launch "X3 Multicopter/launch/x3_uav.launch.py"
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
# Local model file: Fuel X3 UAV + motor, velocity-control and odometry plugins
X3_SDF = os.path.join(ROOT, 'models', 'x3_uav.sdf')


def generate_launch_description():
    world = LaunchConfiguration('world')
    x = LaunchConfiguration('x')
    y = LaunchConfiguration('y')
    z = LaunchConfiguration('z')
    start_delay = LaunchConfiguration('start_delay')

    spawn = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-world', world, '-file', X3_SDF, '-name', 'X3',
                   '-x', x, '-y', y, '-z', z],
    )

    # Arguments use the GAZEBO topic names ([ gz->ros, ] ros->gz).
    # Remappings only rename the ROS side, giving the flight node short names.
    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        arguments=[
            '/X3/gazebo/command/twist@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/X3/enable@std_msgs/msg/Bool]gz.msgs.Boolean',
            '/model/X3/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        ],
        remappings=[
            ('/X3/gazebo/command/twist', '/X3/cmd_vel'),
            ('/model/X3/odometry', '/X3/odometry'),
        ],
    )

    flight = ExecuteProcess(
        cmd=['python3', os.path.join(ROOT, 'scripts', 'x3_flight.py'),
             '--ros-args', '--params-file',
             os.path.join(ROOT, 'config', 'waypoints.yaml'),
             '-p', 'use_sim_time:=true'],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='festival'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='-8.0'),
        DeclareLaunchArgument('z', default_value='0.2'),
        DeclareLaunchArgument('start_delay', default_value='8.0',
                              description='Seconds to wait for the model to spawn'),
        spawn,
        bridge,
        TimerAction(period=start_delay, actions=[flight]),
    ])
