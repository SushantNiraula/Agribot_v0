# Agribot — six-wheel agricultural rover on ROS 2 Jazzy

Agribot is a skid-steer field rover that follows crop rows with a camera, stops at fixed intervals, and uses a 5-joint arm to photograph the crop and probe the soil. It started as my undergraduate major project in Electronics, Communication and Information Engineering and is now a ROS 2 Jazzy workspace I use for research on perception speed versus closed-loop navigation.

| The rover | Following a crop row | Lowering the soil probe |
| :---: | :---: | :---: |
| <img src="docs/media/agribot.jpg" width="260" alt="Agribot, a six-wheel rover with a PVC frame and a 5-joint arm"> | <img src="docs/media/row-following.gif" width="260" alt="Agribot driving along an artificial crop row"> | <img src="docs/media/arm-probe.gif" width="260" alt="Agribot's arm lowering a soil probe next to a plant"> |

*Clips are from a night test on artificial crop rows, shown at 2x speed.*

**Hardware:** Raspberry Pi 4 (ROS 2) · Raspberry Pi Pico 2 with micro-ROS (wheel PI control, encoders, MPU6050) · Pi Camera v1.3 · ESP32-CAM on the arm · PCA9685 servo driver · soil-moisture sensor and pump · RPLidar A1 (optional, first iteration only)

## Status

"In launch" means a launch file starts it. It does not mean it has been re-tested after the latest changes.

| Subsystem | State |
| --- | --- |
| Pico 2 firmware: `/cmd_vel` → wheel PI loop, encoder ticks, IMU | Source in repo; build file not yet tested from a clean checkout |
| Wheel odometry + IMU + EKF | In `pi_autonomy.launch.py` |
| HSV crop-row navigator with end-of-row turn and inspection stops | In `pi_autonomy.launch.py` (default) |
| Green-blob follower (simpler baseline) | In `pi_autonomy.launch.py` (`nav_type:=green_follower`) |
| Arm inspection action (image capture, soil probe, watering) | In `pi_autonomy.launch.py` |
| Flask bridges: monitoring, mode and arm commands | Run separately; web driving is disabled |
| U-Net crop-row detector (LiteRT) | Standalone node for experiments, not wired into navigation |
| Gazebo simulation: drive, IMU, LiDAR, SLAM | In `gazebo.launch.py`; no camera in sim yet |
| Nav2, learned-perception navigation, sim crop field | Planned |

## Repository layout

| Path | Purpose |
| --- | --- |
| `agribot_description/` | URDF/xacro model, meshes, RViz config |
| `agribot_bringup/` | Launch files and config (EKF, SLAM, Gazebo bridge) |
| `agribot_controller/` | ros2_control config for simulation |
| `agribot_base/` | `tick_to_odom`: encoder ticks → `/wheel/odometry` |
| `crop_row_nav/` | Crop-row navigator, green follower, image throttler, U-Net detector |
| `arm_control/` | `CropInspection` action server, arm teleop, image saver |
| `agribot_interfaces/` | `CropInspection.action` |
| `esp_cam_work/` | ESP32-CAM HTTP stream → ROS image topics |
| `agribot_flask_bridge/` | Telemetry and camera to the Flask server; mode and arm commands from it |
| `agribot_control_bridge/` | Inspection events and arm feedback to and from the Flask server |
| `firmware/pico2/` | Pico 2 micro-ROS firmware ([README](firmware/pico2/README.md)) |
| `hardware/arm_pi/` | Standalone arm calibration and record/replay scripts ([README](hardware/arm_pi/README.md)) |
| `docs/architecture.md` | Data flow, odometry, TF tree, navigator algorithm and state machine |

## Build

Target: Ubuntu 24.04, ROS 2 Jazzy.

```bash
mkdir -p ~/agribot_ws/src && cd ~/agribot_ws/src
git clone https://github.com/SushantNiraula/Agribot_v0.git
cd ~/agribot_ws
rosdep install --from-paths src --ignore-src -y
pip install -r src/Agribot_v0/requirements.txt --break-system-packages
colcon build --symlink-install
source install/setup.bash
```

On the robot you also need two packages that rosdep cannot install:

- **micro-ROS agent:** follow [micro_ros_setup](https://github.com/micro-ROS/micro_ros_setup) (`jazzy` branch, then `create_agent_ws.sh` and `build_agent.sh`).
- **RPLidar driver** (only for `use_lidar:=true`): clone [sllidar_ros2](https://github.com/Slamtec/sllidar_ros2) into `src/`.

## Run

**Simulation**

```bash
ros2 launch agribot_bringup gazebo.launch.py
ros2 run teleop_twist_keyboard teleop_twist_keyboard   # apt: ros-jazzy-teleop-twist-keyboard
```

**Robot model only**

```bash
ros2 launch agribot_description visualize.launch.py
```

**Real robot** (Pico 2 on `/dev/ttyACM0`, ESP32-CAM on the same network)

```bash
ros2 launch agribot_bringup pi_autonomy.launch.py esp32_ip:=<esp32-cam-ip>
ros2 launch agribot_bringup pi_autonomy.launch.py nav_type:=green_follower   # baseline
```

`pi_autonomy.launch.py` includes `hardware.launch.py` (micro-ROS agent, IMU filter, odometry, camera, robot description). For manual driving without autonomy, run `hardware.launch.py` on its own.

**Monitoring bridges** (need the Flask server running)

```bash
export FLASK_URL=http://<server-ip>:5000
ros2 run agribot_flask_bridge bridge_node
ros2 run agribot_control_bridge agribot_control_bridge
```

## Main topics

| Topic | Type | Publisher → subscriber |
| --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/Twist` | navigator → Pico 2 firmware |
| `/left_ticks`, `/right_ticks` | `std_msgs/Int32` | firmware → `tick_to_odom` |
| `/imu/data_raw` → `/imu/data` | `sensor_msgs/Imu` | firmware → Madgwick filter → EKF |
| `/wheel/odometry` | `nav_msgs/Odometry` | `tick_to_odom` → EKF, navigator |
| `/odom` | `nav_msgs/Odometry` | EKF |
| `/camera/image_raw` | `sensor_msgs/Image` | `camera_ros` → navigator, throttler |
| `/control/mode` | `std_msgs/String` | Flask bridges → navigator (`manual`/`stop` halts it) |
| `/arm/inspect_crop` | `CropInspection` action | navigator → arm controller |

## Safety

The firmware stops the wheels if `/cmd_vel` stops arriving for 500 ms, but this has not been tested on hardware. Test with the wheels off the ground and keep a power cut-off within reach. The arm and monitoring servers have no authentication; use them only on a trusted network.

## Known limitations

- **The software emergency stop is not connected.** The Flask bridges publish `/control/emergency_stop`, but no node subscribes to it. Use a physical power cut-off.
- **Driving from the web app is disabled.** `agribot_flask_bridge` receives `cmd_vel` but does not publish it. Version `v1.0-demo` still has the separate `cmd_vel_bridge` package.
- **Soil sensing is wet or dry only.** The code reads the sensor's digital output, and the Raspberry Pi 4 has no analog inputs. Measuring a moisture level needs the sensor's analog output, an external ADC and calibration.
- **Watering is not precise.** Water leaves through an open tube instead of a spray nozzle, so it does not land accurately on the plant.
- Simulation and real-robot geometry differ slightly (sim: 0.51 m track, 0.052 m wheel radius; firmware: 0.50 m, 0.055 m).
- HSV thresholds and controller gains are hard-coded in the nodes and were tuned for one field and lighting condition.
- No automated tests beyond the default ament linters.

## License

[Apache-2.0](LICENSE)
