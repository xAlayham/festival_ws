"""
Start the festival world, spawn the X3 multicopter and bridge its topics to ROS 2.

Run from the workspace root:
    ros2 launch "src/festival_uav/X3 Multicopter/launch/x3_uav.launch.py"
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    """Gazebo with the festival world + X3 spawn + ros_gz_bridge."""
    ros_gz_sim_pkg_path = get_package_share_directory('ros_gz_sim')
    # FindPackageShare('festival_uav') can't be used: festival_uav's setup.py does not
    # install the "X3 Multicopter" folder. Paths are taken from this file's location instead.
    x3_path = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    workspace_path = os.path.dirname(os.path.dirname(os.path.dirname(x3_path)))
    gz_launch_path = PathJoinSubstitution([ros_gz_sim_pkg_path, 'launch', 'gz_sim.launch.py'])
    world_sdf = os.path.join(workspace_path, 'festival_world', 'festival.sdf')
    x3_sdf = os.path.join(x3_path, 'models', 'x3_uav.sdf')

    return LaunchDescription([
        # Let Gazebo find the X3 model and the festival world by name
        AppendEnvironmentVariable(
            'GZ_SIM_RESOURCE_PATH',
            os.path.join(x3_path, 'models')
        ),
        AppendEnvironmentVariable(
            'GZ_SIM_RESOURCE_PATH',
            os.path.join(workspace_path, 'festival_world')
        ),


        
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gz_launch_path),
            launch_arguments={
                'gz_args': ['-r ', world_sdf],
                'on_exit_shutdown': 'True'
            }.items(),
        ),


       
        Node(
            package='ros_gz_sim',
            executable='create',
            output='screen',
            arguments=[
                '-world', 'festival',
                '-file', x3_sdf,
                '-name', 'X3',
                '-x', '0.0', '-y', '-8.0', '-z', '0.1',
            ],
        ),


        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            output='screen',
            arguments=[
                '/X3/gazebo/command/twist@geometry_msgs/msg/Twist]gz.msgs.Twist',
                '/X3/enable@std_msgs/msg/Bool]gz.msgs.Boolean',
                '/model/X3/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                '/X3/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
                '/X3/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
                '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            ],
        ),
    ])
