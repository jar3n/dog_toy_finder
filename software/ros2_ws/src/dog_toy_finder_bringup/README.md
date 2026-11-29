# Dog Toy Finder bringup

Launch files and shared YAML for the computer-side real-robot stack.

| File | Purpose |
|---|---|
| `launch/robot.launch.py` | odometry, IMU/camera/IR mounting transforms, EKF, `cmd_vel_mux`, sensor heartbeat health monitor |
| `config/robot.yaml` | wheel radius, wheel separation, joint names, odometry tuning |
| `config/ekf.yaml` | `robot_localization` inputs and frame names |

## Topics

| Topic | Type | Direction | Source |
|---|---|---|---|
| `/joint_states` | `sensor_msgs/msg/JointState` | in | Pico wheel encoders |
| `/imu/data` | `sensor_msgs/msg/Imu` | in | Pico BNO055 |
| `/wheel/odom` | `nav_msgs/msg/Odometry` | internal | `dog_toy_finder_odometry` |
| `/odometry/filtered` | `nav_msgs/msg/Odometry` | out | `robot_localization` EKF |
| `/cmd_vel_auto` | `geometry_msgs/msg/Twist` | in | ROSA / autonomous search / test scripts |
| `/cmd_vel_manual` | `geometry_msgs/msg/Twist` | in | keyboard `manual_drive` |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | out | `cmd_vel_mux` (the only Pico publisher) |
| `/cmd_vel_source` | `std_msgs/msg/String` | out | `cmd_vel_mux` (`manual`/`auto`/`released`/`no_odometry`/`none`) |

## Frames and sensor mounts

`base_link` is the robot frame: `+x` forward, `+y` left, and `+z` up. The EKF
publishes `odom -> base_link`. This launch file publishes the static sensor
mounts below; there is still no URDF or wheel-joint transform tree.

| Frame | Position in `base_link` (defaults) | Orientation |
|---|---|---|
| `imu_link` | `(0, 0, 0.0085)` m | IMU roll/yaw args; pitch fixed at zero |
| `left_camera_optical_frame` | `(0.12, +baseline/2, imu_z + 0.045)` m | ROS optical: `x` image-right, `y` image-down, `z` forward |
| `right_camera_optical_frame` | `(0.12, -baseline/2, imu_z + 0.045)` m | same optical orientation |
| `ir_sensor_frame` | `(0.12, 0, imu_z - 0.0075)` m | same optical orientation |

With the default `imu_z=0.0085` m and `baseline=0.0496` m from
`vision_detectors.yaml`, the camera optical centres are at `(0.12, ±0.0248,
0.0535)` m and the IR sensor is at `(0.12, 0, 0.001)` m. `camera_baseline` must
match `camera.baseline_m` in the vision YAML; `scripts/launch_all.sh` forwards
that value automatically. The /ir_obstacle/detected message is a headerless
`Bool`, so its TF frame is informational only and is not used by current
consumers. The sensor reaches about 0.05 m beyond its face, so an IR hit is
about 0.17 m ahead of `base_link` with the default mount; `mapping.launch.py`
uses that value as `obstacle_range`. The live vision node still treats distance
as robot-forward and bearing as robot-left (`+y`), which matches the mounts
above.

`cmd_vel_mux` prevents two controllers from publishing over each other: manual
commands win while fresh, and autonomous commands resume only after a short
hands-off release window. It also blocks every non-zero command when
`/odometry/filtered` is missing or stale, so both autonomous and manual motion
require the EKF. Pass `cmd_vel_mux:=false` only if an external mux owns
`/cmd_vel`. The timeout parameters are listed in the motion package README.

## Run

Start the micro-ROS agent on the host (it is a separate container):

```bash
docker compose -f docker/docker-compose.yml up -d micro_ros_agent
```

Then, inside the ROS 2 container:

```bash
cd /workspace/software/ros2_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch dog_toy_finder_bringup robot.launch.py
```

Check that data is flowing:

```bash
ros2 topic hz /joint_states
ros2 topic hz /imu/data
ros2 topic echo /wheel/odom --once
ros2 topic echo /odometry/filtered --once
ros2 run tf2_ros tf2_echo odom base_link
ros2 run tf2_ros tf2_echo base_link imu_link
ros2 run tf2_ros tf2_echo base_link left_camera_optical_frame
ros2 run tf2_ros tf2_echo base_link right_camera_optical_frame
ros2 run tf2_ros tf2_echo base_link ir_sensor_frame
```

The health monitor (`dog_toy_finder_diagnostics`) watches every sensor
heartbeat and logs an ERROR on `/rosout` when one goes silent — check with
`ros2 topic echo /rosout`. Pass `health_monitor:=false` to skip it. See that
package's README for timeouts.

## Tuning

- `wheel_radius` and `wheel_separation` must match
  `firmware/pico_microros/config/encoder_config.h` and
  `config/cmd_vel_config.h`.
- If a wheel counts backwards while the robot drives forward, flip
  `invert_left` or `invert_right` in `config/robot.yaml` (or the matching
  firmware invert flag) instead of changing the wiring.
- The EKF trusts the gyroscope for turn rate and the wheels for forward speed.
  Adjust `linear_speed_std` / `turn_rate_std` in `robot.yaml` if the fused pose
  lags or oscillates.
- Sensor mount offsets are launch arguments (`imu_*`, `camera_*`, `ir_*`) and
  are also collected in `scripts/full_system_eval.conf`. Camera and IR height
  follow `imu_z`, so changing the IMU mount preserves the measured vertical
  relationships.
