# X3 Multicopter (UAV)

| File | Purpose |
|---|---|
| `models/x3_uav.sdf` | Fuel X3 UAV + motor models, velocity controller, front camera, odometry publisher |
| `launch/x3_uav.launch.py` | Starts Gazebo with the festival world, spawns the X3 at (0, -8), starts the bridge |
| `scripts/x3_fly.py` | Fly node: send velocity commands to move the X3 around (empty for now; see Example 3) |

## Run
From the workspace root (Gazebo is started by the launch file):
```bash
ros2 launch "src/festival_uav/X3 Multicopter/launch/x3_uav.launch.py"
```
Quick flight test (another terminal): climb, then hover:
```bash
ros2 topic pub --once /X3/gazebo/command/twist geometry_msgs/msg/Twist "{linear: {z: 0.5}}"
```
```bash
ros2 topic pub --once /X3/gazebo/command/twist geometry_msgs/msg/Twist "{}"
```
View the camera:
```bash
ros2 run rqt_image_view rqt_image_view /X3/camera/image
```

ROS 2 topics after launch:

| Topic | Type | Direction |
|---|---|---|
| `/X3/gazebo/command/twist` | `geometry_msgs/Twist` | ROS -> Gazebo, velocity in the drone's body frame |
| `/X3/enable` | `std_msgs/Bool` | ROS -> Gazebo, controller on/off (on by default) |
| `/model/X3/odometry` | `nav_msgs/Odometry` | Gazebo -> ROS, position and velocity |
| `/X3/camera/image` | `sensor_msgs/Image` | Gazebo -> ROS, 640x480 at 15 Hz, front, tilted 45 deg down |
| `/X3/camera/camera_info` | `sensor_msgs/CameraInfo` | Gazebo -> ROS |
| `/clock` | `rosgraph_msgs/Clock` | Gazebo -> ROS, sim time |

The camera's Sensors system lives in `x3_uav.sdf` because `festival.sdf` doesn't load one. If
`gz-sim-sensors-system` is ever added to the world file, remove it from `x3_uav.sdf`.

Below are official examples, with references, for launching the X3 and flying it around.

> `models/x3_uav.sdf` uses the plugin settings from the official example world [1]. The part
> names carry the `X3/` prefix the Fuel model uses (`X3/base_link`, `X3/rotor_0`,
> `X3/rotor_0_joint`, ...) [3].

---

## Example 1 - Official Gazebo X3 demo (no ROS)

Gazebo ships a world with the X3 already set up: `multicopter_velocity_control.sdf` [1].
It includes the Fuel X3 UAV (version 4) and adds 4 `MulticopterMotorModel` plugins, one
`MulticopterVelocityControl` plugin (namespace `X3`, command topic `gazebo/command/twist`)
and an `OdometryPublisher`. Use it as the reference for the plugin settings.

```bash
gz sim multicopter_velocity_control.sdf      # if not found, download it from [1]
```
Fly it (in another terminal):
```bash
gz topic -t /X3/gazebo/command/twist -m gz.msgs.Twist -p "linear: {z: 0.5}"   # climb
gz topic -t /X3/gazebo/command/twist -m gz.msgs.Twist -p "linear: {x: 1.0}"   # forward
gz topic -t /X3/gazebo/command/twist -m gz.msgs.Twist -p " "                  # hover
gz topic -e -t /model/x3/odometry                                             # position
```
Notes from the controller docs and source [2]:
- Velocities are in the drone's **body frame** (x = forward), not the world frame.
- The controller is **enabled by default**. `/X3/enable` (`gz.msgs.Boolean`) turns it on/off.

## Example 2 - Spawn the X3 into the festival world from ROS 2

Official Gazebo guide: *Spawn a Gazebo model from ROS 2* [4]. Run from the workspace root:
```bash
gz sim festival_world/festival.sdf
```
```bash
ros2 run ros_gz_sim create --world festival --file "src/festival_uav/X3 Multicopter/models/x3_uav.sdf" --name X3 -x 0 -y -8 -z 0.2
```
Jazzy and later also have a ready-made launch file [4]:
```bash
ros2 launch ros_gz_sim gz_spawn_model.launch.py world:=festival file:="$PWD/src/festival_uav/X3 Multicopter/models/x3_uav.sdf" entity_name:=X3 x:=0.0 y:=-8.0 z:=0.2
```
`ros_gz_spawn_model.launch.py` does the same and starts `ros_gz_bridge` too [4].

## Example 3 - Fly it from ROS 2

Bridge the Gazebo command topic to ROS 2 with `parameter_bridge` [5]. `]` means ROS -> Gazebo:
```bash
ros2 run ros_gz_bridge parameter_bridge "/X3/gazebo/command/twist@geometry_msgs/msg/Twist]gz.msgs.Twist"
```
Then publish velocities:
```bash
ros2 topic pub --once /X3/gazebo/command/twist geometry_msgs/msg/Twist "{linear: {z: 0.5}}"
```
For position feedback, bridge the odometry the other way (`[` means Gazebo -> ROS):
`"/model/X3/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry"`.

## Example 4 - Putting it in a launch file

- *Launch Gazebo from ROS 2* (official guide): starting Gazebo, spawning and the bridge from one
  launch file [6].
- `ros_gz_sim_demos`: official example launch files for spawning models and bridging topics [7].

## Example 5 - Full waypoint missions (other flight stacks)

These fly through waypoints from ROS 2, but use PX4 or ArduPilot autopilots instead of the
Gazebo X3 velocity controller, so they need a lot more setup:
- PX4 ROS 2 waypoint missions [8]
- ArduPilot ROS 2 waypoint goal interface [9]

---

## References

1. gz-sim example world `multicopter_velocity_control.sdf` (Harmonic = gz-sim8):
   https://github.com/gazebosim/gz-sim/blob/gz-sim8/examples/worlds/multicopter_velocity_control.sdf
2. `MulticopterVelocityControl` API docs: https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1MulticopterVelocityControl.html
   and source (default `controllerActive{true}`): https://github.com/gazebosim/gz-sim/blob/gz-sim8/src/systems/multicopter_control/MulticopterVelocityControl.hh
3. Fuel model X3 UAV v4: https://app.gazebosim.org/OpenRobotics/fuel/models/X3%20UAV
4. Spawn a Gazebo model from ROS 2: https://gazebosim.org/docs/harmonic/ros2_spawn_model/
5. `ros_gz_bridge` (Jazzy): https://docs.ros.org/en/jazzy/p/ros_gz_bridge/
6. Launch Gazebo from ROS 2: https://gazebosim.org/docs/all/ros2_launch_gazebo/
7. `ros_gz_sim_demos`: https://index.ros.org/p/ros_gz_sim_demos/
8. PX4 ROS 2 waypoint missions: https://docs.px4.io/main/en/ros2/px4_ros2_waypoint_missions
9. ArduPilot ROS 2 waypoint goal interface: https://ardupilot.org/dev/docs/ros2-waypoint-goal-interface.html
