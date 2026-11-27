# Festival Robots

A Clearpath Jackal and an X3 drone work together at a Gazebo festival. When someone in the crowd sends an SOS, the drone flies over to check on them, then the Jackal collects water and a first aid kit from the medical tent and delivers them.

## Requirements
Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic

## Install
```
sudo apt update
sudo apt install ros-jazzy-clearpath-simulator ros-jazzy-clearpath-nav2-demos ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox ros-jazzy-ros-gz
```
Unzip project_code.zip and open a terminal in the unzipped folder (the one with `src` in it). All commands below are run from there.
```
mkdir -p ~/clearpath
cp src/festival_ugv/config/robot.yaml ~/clearpath/robot.yaml
```

## Build
```
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

## Run
```
ros2 launch festival_bringup festival.launch.py
```
Everything starts from this one command in stages, so wait about 90 seconds. Press play in Gazebo if it is paused. The first SOS is sent about a minute later, then one every minute. A water icon appears above the person who needs help.

If the simulation runs slowly on a laptop with an NVIDIA GPU, start it with:
```
__NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia ros2 launch festival_bringup festival.launch.py
```
