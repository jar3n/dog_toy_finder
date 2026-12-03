# Install and bring-up guide

End-to-end setup for the Dog Toy Finder: toolchains, Docker image, firmware
builds, flashing, and first run. For the full test/evaluation flow see
[full_system_test.md](full_system_test.md).

## 1. Host prerequisites

- Git
- Docker + Docker Compose
- PlatformIO (`pio`) for the ESP32-CAM (optional but recommended)
- Pico SDK toolchain for the Pico firmware (handled by the build script)
- Python development headers matching the host Python (`python3-devel` on Fedora/RHEL,
  `python3-dev` on Debian/Ubuntu), needed when `fast_foundation_stereo` compiles
  its `@torch.compile` kernels through TorchInductor

Clone the repo:

```bash
git clone git@github.com:jar3n/dog_toy_finder.git
cd dog_toy_finder
```

## 2. Build the ROS 2 Docker image

```bash
cd docker
docker compose build
```

This builds `docker-ros2:latest` with ROS 2 Humble, the vision/mapping
dependencies, the ROSA Python packages, and Pillow for JPEG conversion. The
`ros2` container runs your command as `HOST_UID:HOST_GID` (default
`1000:1000`), so files it writes to the mounted repository are owned by the
host user; export those variables first if your account uses different IDs.
The `triangulation` pipeline runs detection on the computer, not in the container:
run `./scripts/start_yolo_service.sh` once to create a host venv with CPU torch,
ultralytics, and transformers and download the supported weights to
`software/host_vision/models/`. The service runs in the background and starts
with no model selected; the vision client sends `open_vocab.detector` from the
vision YAML with `POST /configure` (`yolo_world`, `yoloe_26`, or
`grounding_dino`). The container reaches the service at `YOLO_SERVICE_URL`
(default `http://localhost:5006`). The `stereo-net` pipeline also runs dense
stereo on the host: `./scripts/start_stereo_service.sh` serves depth at
`STEREO_SERVICE_URL` (default `http://localhost:5007`), with the backend sent
from `stereo-net.model` (`lite_any_stereo`, `fast_foundation_stereo`, or
`rt_igevpp`). No model variable is needed at startup; stop both services with
`./scripts/stop_host_vision_services.sh`. No vision Ollama server or model pull
is needed (ROSA planning uses Ollama separately).

## 3. Build the micro-ROS library (Pico)

Only needed if you change `docker/microros_builder/microros/colcon.meta`
(e.g. to raise `RMW_UXRCE_MAX_PUBLISHERS`):

```bash
cd docker
docker compose build microros_builder
docker compose run --rm microros_builder bash /workspace/docker/microros_builder/microros/build-library.sh
# copy docker/microros_builder/microros/artifacts/* into firmware/pico_microros/lib/libmicroros/
```

The repo already ships a prebuilt `lib/libmicroros/libmicroros.a`, so this step
is optional for a first build.

## 4. Build the Pico firmware

```bash
cd firmware/pico_microros
# Create the local Wi-Fi config (git-ignored) from its template:
../../scripts/setup_firmware_config.sh
# Set the SSID/password in config/wifi_config.h. Then edit the committed
# configs in place: ros_config.h (agent IP/port), encoder_config.h,
# motor_config.h, cmd_vel_config.h, imu_config.h, ir_obstacle_config.h,
# status_led_config.h, and pinout.h.
cd ../..
firmware/scripts/pico_build/build.sh
```

The UF2 is staged at
`firmware/pico_microros/build/artifacts/dtf_pico_fw.uf2`.

## 5. Flash the Pico

1. Hold BOOTSEL on the Pico 2 W and plug it in (or reset into bootloader).
2. Copy `dtf_pico_fw.uf2` to the mounted `RPI-RP2` drive.
3. The Pico reboots and connects to Wi-Fi + the micro-ROS agent.

The built-in Pico LED shows the boot state: it **blinks** while the firmware
brings up Wi-Fi, micro-ROS, and the sensors, then stays **solid on** when every
required device came up. If any initialization step failed it turns **off**;
the firmware keeps running, so check `/pico/log` for the failing device.
Blink timing (and disabling the LED) lives in
`firmware/pico_microros/config/status_led_config.h`.

## 6. Build and flash the ESP32-CAM (stereo eyes)

```bash
cd firmware/esp_cam
cp wifi_config.example.h wifi_config.h   # fill in 2.4 GHz SSID/password
pio run -e esp32cam_left  -t upload
pio run -e esp32cam_right -t upload
```

Note the printed IPs / mDNS names (`esp32cam-left.local`, `esp32cam-right.local`).
Before collecting evaluation data, measure the intrinsics and stereo baseline
with [camera_calibration.md](camera_calibration.md) and record the printed
rectified values in `vision_detectors.yaml`; `scripts/full_system_eval.conf`
reads them from there. The calibration script also writes a JSON file with both
eyes' `K` matrices and the solved rotation; pass it as
`STEREO_CALIBRATION_FILE` (or `calibration_file:=` on a direct launch) so
`image_proc` rectifies with the real per-eye geometry instead of using the
identity-rectification fallback from the separate YAML intrinsics.

## 7. Start the ROS 2 stack

On the host:

```bash
cd docker
docker compose up -d micro_ros_agent ros2
```
When you open a new terminal window, run the following commands:

(Only run colcon build in the first terminal)

```bash
docker exec -it -u dockeruser ros2 bash
cd software/ros2_ws/
colcon build --symlink-install
source install/setup.bash
```

The vision models run on the host machine not in the docker. The data from them is served over HTTP to the docker image using the services in the host vision directory. Run the following command before starting the vision node on the host.

```bash
cd scripts/
./start_host_vision_services.sh
```

(the following commands are all run in the ros2 docker container)

Open a terminal and run the bring up to load odometry and system health tracking:

```bash
ros2 launch dog_toy_finder_bringup robot.launch.py
```

Open a terminal and launch the stereo vision to capture and process stereo pairs:

```bash
ros2 launch dog_toy_finder_vision stereo_vision.launch.py
```

Open a terminal and launch the mapping to enable robot state tracking:

```bash
ros2 launch dog_toy_finder_mapping mapping.launch.py
```

Open a terminal and run the map webserver to visualize the occupancy map:

(the map is persistent so to clear the map on reruns append ```reset_map:=true``` to the following command)

```bash
ros2 run dog_toy_finder_mapping map_webserver
```

Open a terminal and run the ROSA agent to command the robot with natural language. The model uses Ollama to run it so make sure that is installed along with the model you want to use:

(default model is qwen3.5:4b)

```bash
cd software/
python3 -m rosa_agent
```


## 8. First-run checks

```bash
ros2 topic hz /joint_states
ros2 topic hz /imu/data
ros2 topic hz /stereo/disparity
ros2 topic echo /odometry/filtered --once
ros2 run tf2_ros tf2_echo odom base_link
ros2 run tf2_ros tf2_echo base_link imu_link
ros2 run tf2_ros tf2_echo base_link left_camera_optical_frame
ros2 run tf2_ros tf2_echo base_link right_camera_optical_frame
ros2 run tf2_ros tf2_echo base_link ir_sensor_frame
```

## 9. Common issues

- **No `/joint_states`**: check the micro-ROS agent is running on UDP 8888 and
  the Pico's `ros_config.h` points at the computer's IP.
- **EKF warnings about QoS**: the firmware publishes best-effort; the
  computer side uses `SensorDataQoS` (best effort). Do not change one side to
  reliable without the other.
- **Encoder counts backwards**: flip `ENCODER_LEFT_INVERT` / `ENCODER_RIGHT_INVERT`
  in `encoder_config.h` (or the matching firmware invert flag).
- **Motor spins the wrong way**: set `MOTOR_LEFT_INVERT` / `MOTOR_RIGHT_INVERT`.
- **IR sensor conflicts with an encoder**: move one device to free GPIOs
  (0-3, 10-13, 26-28) and update `config/pinout.h`.

## 10. Geometry defaults

Module 8 course robot values (refine on your chassis):

| Parameter | Default |
|---|---|
| Wheel diameter | 0.065 m (radius 0.0325) |
| Wheel separation | 0.133 m |
| Counts per revolution | 4320 |
| `/cmd_vel` timeout | 500 ms |
