import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushROSNamespace


def generate_launch_description():
    clearpath_gz = os.path.join(get_package_share_directory('clearpath_gz'), 'launch')
    clearpath_nav2 = os.path.join(get_package_share_directory('clearpath_nav2_demos'), 'launch')
    bridge_cfg = os.path.join(get_package_share_directory('festival_comms'), 'config', 'fake.yaml')
    setup_path = os.path.expanduser('~/clearpath/')

    world_arg = DeclareLaunchArgument('world_path',
        default_value=os.path.expanduser('~/projects/festival_ws/festival_world/festival'))

    world = GroupAction([
        IncludeLaunchDescription(os.path.join(clearpath_gz, 'gz_sim.launch.py'),
            launch_arguments={'world': LaunchConfiguration('world_path')}.items())
    ])

    jackal = IncludeLaunchDescription(os.path.join(clearpath_gz, 'robot_spawn.launch.py'),
        launch_arguments={'setup_path': setup_path, 'world': 'festival',
                          'x': '-7.0', 'y': '-7.0', 'yaw': '0.0', 'use_sim_time': 'true'}.items())

    slam = IncludeLaunchDescription(os.path.join(clearpath_nav2, 'slam.launch.py'),
        launch_arguments={'setup_path': setup_path, 'use_sim_time': 'true'}.items())

    nav2 = GroupAction([PushROSNamespace('j100_0000'), IncludeLaunchDescription(os.path.join(get_package_share_directory('nav2_bringup'), 'launch', 'navigation_launch.py'),
        launch_arguments={'namespace': 'j100_0000', 'use_sim_time': 'true', 'autostart': 'true',
                          'params_file': os.path.join(get_package_share_directory('festival_bringup'), 'config', 'nav2.yaml')}.items())])

    return LaunchDescription([
        world_arg,
        world,
        jackal,
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--x', '-7.0', '--y', '-7.0', '--frame-id', 'world', '--child-frame-id', 'map'],
             remappings=[('/tf_static', '/j100_0000/tf_static')]),
        TimerAction(period=40.0, actions=[slam]),
        TimerAction(period=70.0, actions=[nav2]),
        TimerAction(period=85.0, actions=[
            Node(package='festival_comms', executable='bridge',
                 parameters=[bridge_cfg, {'use_sim_time': True}], output='screen'),
            Node(package='festival_ugv', executable='incident_responder',
                 parameters=[{'use_sim_time': True}], output='screen', emulate_tty=True),
            Node(package='ros_gz_bridge', executable='parameter_bridge',
                 arguments=['/world/festival/set_pose@ros_gz_interfaces/srv/SetEntityPose',
                            '/world/festival/create@ros_gz_interfaces/srv/SpawnEntity']),
            Node(package='festival_comms', executable='sos_beacon', parameters=[{'use_sim_time': True}],
                 output='screen', emulate_tty=True, remappings=[('/festival/sos', '/drone/incident')]),
            Node(package='festival_ugv', executable='cargo_display',
                 parameters=[{'use_sim_time': True}], output='screen', emulate_tty=True,
                 remappings=[('/tf', '/j100_0000/tf'), ('/tf_static', '/j100_0000/tf_static')]),
        ]),
    ])
