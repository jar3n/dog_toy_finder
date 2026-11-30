# Motion primitives

`dog_toy_finder_motion/mover.py` provides the closed-loop moves used by both
the command-line tests and the ROSA agent. It is deliberately separate from
ROSA: the ROS 2 graph owns motion, and the agent only decides which move to
request.

## Topics

| Topic | Type | Direction |
|---|---|---|
| `/odometry/filtered` | `nav_msgs/msg/Odometry` | subscribe (EKF feedback) |
| `/ir_obstacle/detected` | `std_msgs/msg/Bool` | subscribe (Pico failsafe) |
| `/cmd_vel_auto` | `geometry_msgs/msg/Twist` | publish (mux input) |

Every move stops when the fused estimate says the requested distance or angle
is complete. Raw `/wheel/odom` is an EKF input only: `Mover` never subscribes to
it, refuses a non-EKF feedback topic, and refuses non-zero commands when the
EKF estimate is missing or older than `feedback_timeout`. The Pico's 500 ms
`/cmd_vel` watchdog is a second safety net if the computer or Wi-Fi link stops.

`Mover` never publishes straight to the Pico. Its commands go to
`/cmd_vel_auto`, and `cmd_vel_mux` forwards one source at a time to `/cmd_vel`.

## Pico failsafe (IR reflex)

The Pico vetoes positive linear `/cmd_vel` commands while its forward-facing IR
sensor sees an obstacle. It never generates a motor command: turns and reverse
pass through unchanged, so ROSA can escape with `turn_left`, `turn_right`, and
`reverse`. ROS knows the sensor state because:

- The Pico publishes the debounced sensor state on `/ir_obstacle/detected`
  (10 Hz), and `Mover` subscribes to it.
- The Pico mirrors the reflex engage/clear messages (and the watchdog stop) to
  `/pico/log` as `rcl_interfaces/msg/Log`; check with
  `ros2 topic echo /pico/log`.

When `/ir_obstacle/detected` is true during a forward `straight()` move, the
move aborts promptly, logs a warning, and latches the flag read with
`failsafe_hit()`. Turns and reverse moves continue while blocked, so ROSA can
use `turn_left`, `turn_right`, and `reverse` to escape. `obstacle_ahead()`
returns the latest IR value, and `clear_failsafe()` resets the flag (every move
clears it at the start). Until the first IR message arrives,
`obstacle_ahead()` is false, so a missing sensor does not block moves.

| Method | Meaning |
|---|---|
| `obstacle_ahead()` | latest `/ir_obstacle/detected` value |
| `failsafe_hit()` | true when the IR veto interrupted the last forward move |
| `clear_failsafe()` | reset the failsafe flag |

## Moves

| Method | Meaning |
|---|---|
| `straight(m)` | drive forward by `m` metres (negative = backward) |
| `turn(rad)` | turn in place (positive = left) |
| `goto(x, y)` | drive to a world-frame point |
| `square(side)` | four sides with 90 degree turns |
| `stop()` | publish zero Twist commands |

`COAST_TIME` compensates for Wi-Fi and motor spin-down by stopping slightly
early. Tune it after measuring the real robot.

## Test moves

```bash
ros2 run dog_toy_finder_motion mover_test straight 1.0
ros2 run dog_toy_finder_motion mover_test turn 90
ros2 run dog_toy_finder_motion mover_test square 0.5 --cw
ros2 run dog_toy_finder_motion mover_test goto 1.0 0.5
```

## Command mux (no /cmd_vel publish conflicts)

Several nodes can produce drive commands: the autonomous search planner,
ROSA's `Mover`, test moves, and keyboard manual drive. If they all published
to `/cmd_vel` directly, the last writer would win. `cmd_vel_mux` prevents that
by being the only publisher on the Pico's topic:

```text
/cmd_vel_manual  --\
                    >-- cmd_vel_mux --> /cmd_vel --> Pico
/cmd_vel_auto    --/
```

- Manual commands always win while they are fresh.
- All non-zero commands, manual or autonomous, are gated on fresh EKF data
  from `/odometry/filtered`. If it is missing or stale, `/cmd_vel` stays zero
  and `/cmd_vel_source` reports `no_odometry`.
- When manual input stops, the mux holds zero for `release_timeout` before
  autonomous commands can resume, so control does not jump back mid-motion.
- If neither source is publishing, the mux keeps sending zero at
  `publish_rate`, keeping the Pico watchdog satisfied.
- `/cmd_vel_source` reports the current winner: `manual`, `auto`, `released`,
  `no_odometry`, or `none`.

`robot.launch.py` starts one `cmd_vel_mux` by default. Its parameters come from
the bringup launch and `scripts/full_system_eval.conf`:

| Parameter | Default | Meaning |
|---|---|---|
| `manual_timeout` | 0.5 | seconds without a manual command before it expires |
| `auto_timeout` | 0.5 | seconds without an auto command before it expires |
| `release_timeout` | 0.5 | seconds of zero after manual control ends |
| `odometry_timeout` | 1.0 | seconds without EKF odometry before motion is blocked |
| `publish_rate` | 20.0 | command publish rate to the Pico (Hz) |

```bash
ros2 run dog_toy_finder_motion cmd_vel_mux
ros2 topic echo /cmd_vel_source
```

## Manual keyboard drive

`manual_drive` publishes `/cmd_vel_manual` from keyboard input, for moving the
robot by hand while the bringup stack is running. The mux gives these commands
priority over every autonomous source. The easiest launch is the full-stack
launcher with `--manual`, which starts every component and selects a `manual`
tmux window:

```bash
./scripts/launch_all.sh --manual
```

The node can also be started on its own:

```bash
ros2 run dog_toy_finder_motion manual_drive
# slower:
ros2 run dog_toy_finder_motion manual_drive --ros-args \
    -p linear_speed:=0.10 -p angular_speed:=0.4
```

On the host, `./scripts/manual_drive.sh` opens the ROS 2 container with a TTY
and runs the same node. When started through `launch_all.sh`, the speeds and
timeout come from the `MANUAL_*` values in `scripts/full_system_eval.conf`.

| Key | Action |
|---|---|
| `W` / Up | drive forward |
| `S` / Down | drive backward |
| `A` / Left | turn left |
| `D` / Right | turn right |
| Space | stop now |
| `Q` | stop and quit |

The robot never drives and turns at the same time. Every key sets exactly one
axis and clears the other, so a published `Twist` never has both a linear and
an angular component; pressing a turn key cancels a drive and vice versa.

A terminal has no key-release event, so the node relies on keyboard auto-repeat:
hold a key to keep moving, and `key_timeout` seconds (default 0.6 s) without a
drive key publishes a stop. This makes releasing the key a dead-man stop rather
than leaving the robot driving. If your keyboard repeat delay is longer than
the timeout, raise it with `-p key_timeout:=0.8`.

| Parameter | Default | Meaning |
|---|---|---|
| `linear_speed` | 0.12 | forward/backward speed (m/s) |
| `angular_speed` | 0.5 | turn rate (rad/s) |
| `key_timeout` | 0.6 | stop after this long without a key (s) |
| `publish_rate` | 20.0 | command publish rate (Hz) |
| `cmd_topic` | `/cmd_vel_manual` | mux input topic |

The command mux also gates manual motion on fresh EKF odometry, so manual keys
cannot move the robot while `/odometry/filtered` is unavailable. The Pico's IR
reflex and 500 ms `/cmd_vel` watchdog still apply: the Pico brakes locally in
front of an obstacle and stops the motors if the node or the Wi-Fi link stops
publishing.

The unit tests in `software/rosa_agent/tests/` cover the pure transforms.

## Hardware bench test

`hardware_bench_test` exercises the Pico hardware through ROS 2 and prints a
pass/fail summary:

```bash
ros2 run dog_toy_finder_motion hardware_bench_test
```

It requires the robot stack to be running (micro-ROS agent + `robot.launch.py`)
and checks that the IMU, wheel encoders, and IR obstacle sensor are publishing,
then drives the motors forward, turns in place, and drives in reverse, verifying
that the encoders move. The last step asks you to place an obstacle in front of
the robot to confirm the Pico's IR reflex blocks a forward move, then to remove
it. Type `s` at the prompt to skip the IR reflex step. Motor moves are small
(0.10 m / 30 deg) and the robot is stopped after every step and on Ctrl+C.
