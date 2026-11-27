Festival Robots

A Clearpath Jackal and an X3 drone cooperate in a Gazebo festival 

Requirements
Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic

Install
sudo apt update
sudo apt install ros-jazzy-clearpath-simulator ros-jazzy-clearpath-viz
mkdir -p ~/clearpath
cp ~/festival_ws/src/festival-ugv/config/robot.yaml ~/clearpath/robot.yaml

Also needed: Nav2, slam_toolbox, ros_gz
sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox ros-jazzy-ros-gz

Build
cd ~/festival_ws
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash 

Run
ros2 launch festival_bringup festival.launch.py world_path:=$HOME/festival_ws/festival_world/festival

Give the world path without '.sdf'. Everything starts from this one command, in stages, so wait about 90 seconds. 
Press play in Gazebo if it is paused.

quick command brief: 
sudo apt-get update
sudo apt-get install ros-jazzy-clearpath-simulator ros-jazzy-clearpath-nav2-demos
mkdir -p ~/clearpath && cp ~/festival_ws/src/festival_ugv/config/robot.yaml ~/clearpath/robot.yaml
cd ~/festival_ws && colcon build && source install/setup.bash
ros2 launch festival_bringup festival.launch.py world_path:=$HOME/festival_ws/festival_world/festival

