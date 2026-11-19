# X3 Multicopter (UAV)

Spawns the Gazebo **X3 UAV** (Fuel: `OpenRobotics/models/X3 UAV`) into the `festival` world and flies it through waypoints
(spawn -> over food stall 1 -> over the main stage -> over food stall 2 -> back -> land).

Everything lives in this folder; no other package is modified.

| File | Purpose |
|---|---|
| `launch/x3_uav.launch.py` | Spawns the model, starts `ros_gz_bridge`, then starts the flight node |
| `models/x3_uav.sdf` | Fuel X3 UAV + motor models, velocity controller and odometry publisher |
| `config/waypoints.yaml` | Waypoints `[x,y,z,...]`, topics, speeds, tolerances |
| `scripts/x3_flight.py` | Odometry-feedback P-controller publishing velocity commands |

## Run
```bash
gz sim festival_world/festival.sdf          # terminal 1 (world must be named "festival")
ros2 launch "X3 Multicopter/launch/x3_uav.launch.py"   # terminal 2
```
Launch args: `x y z` (spawn pose), `world`, `start_delay`. Edit `config/waypoints.yaml` to change positions.

Requires ROS 2 with `ros_gz_sim` / `ros_gz_bridge`, and internet (or a cached Fuel model) for the X3 UAV.

## Topics
Gazebo side (set in `models/x3_uav.sdf`): `/X3/gazebo/command/twist`, `/X3/enable`, `/model/X3/odometry`.
ROS side (used by the flight node): `/X3/cmd_vel`, `/X3/enable`, `/X3/odometry`.
Check with `gz topic -l` and `ros2 topic list` once it is running.

## If it doesn't fly
- Drone sits still: run `gz topic -e -t /X3/gazebo/command/twist` to see if commands arrive.
- Drone spawns twice-controlled or spins wildly: the cached Fuel model may already contain the
  multicopter plugins (`grep -c Multicopter ~/.gz/fuel/fuel.gazebosim.org/openrobotics/models/x3\ uav/4/model.sdf`).
  If so, delete the plugin blocks from `models/x3_uav.sdf`.
- `merge` error on spawn: Gazebo is older than Garden; this needs Garden/Harmonic.
