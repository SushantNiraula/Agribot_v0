# Agribot architecture

Technical detail behind the [README](../README.md). Values below are taken from the code in this repository.

## System

```mermaid
flowchart TD
    subgraph Pi["Raspberry Pi 4 · ROS 2 Jazzy"]
        CAM[camera_ros<br>/camera/image_raw] --> NAV[crop_row_navigator]
        CAM --> THR[image_throttler<br>/vision/image_throttled/compressed]
        THR --> GF[green_follower]
        T2O[tick_to_odom<br>/wheel/odometry] --> EKF[robot_localization EKF<br>/odom]
        IMUF[imu_filter_madgwick<br>/imu/data] --> EKF
        T2O --> NAV
        NAV -- CropInspection action --> ARM[arm_action_controller]
        ESP[esp32_cam_node<br>/esp32cam/image_raw] --> ARM
        FB[agribot_flask_bridge] -- /control/mode --> NAV
    end
    NAV -- /cmd_vel --> AGENT[micro-ROS agent]
    GF -- /cmd_vel --> AGENT
    AGENT <-- USB serial --> PICO[Pico 2 firmware<br>PI wheel control, encoders, MPU6050]
    PICO -- /left_ticks /right_ticks --> T2O
    PICO -- /imu/data_raw --> IMUF
    ARM -- PCA9685 I2C --> SERVOS[5-joint arm]
    ESPCAM[ESP32-CAM, HTTP stream] --> ESP
    FB <-- Socket.IO --> FLASK[Flask monitoring server]
```

Only one navigator runs at a time (`nav_type:=crop_row` or `nav_type:=green_follower`).

## Drive base and odometry

The six wheels are driven as a left and a right group (skid steer), modelled as differential drive. The Pico 2 firmware subscribes to `/cmd_vel` and converts it to wheel speeds:

$$v_L = v - \frac{\omega L}{2}, \qquad v_R = v + \frac{\omega L}{2}$$

with wheel base $L = 0.50$ m. A 25 Hz feed-forward PI loop tracks each side. Details: [`firmware/pico2/README.md`](../firmware/pico2/README.md).

`tick_to_odom` integrates encoder ticks (radius $r = 0.055$ m, $N = 280$ ticks/rev) at 20 Hz:

$$d = \Delta\text{ticks}\cdot\frac{2\pi r}{N}, \qquad \Delta s = \frac{d_L + d_R}{2}, \qquad \Delta\theta = \frac{d_R - d_L}{L}$$

The EKF (`agribot_bringup/config/ekf.yaml`, 2D mode) fuses forward velocity and yaw rate from wheel odometry with yaw rate from the filtered IMU.

## TF tree

```text
odom ── base_footprint ── base_link ─┬─ imu_link
                                     ├─ camera_link ── camera_optical_frame
                                     ├─ base_laser
                                     └─ wheel links
```

| Run | Publisher of `odom → base_footprint` |
| --- | --- |
| `pi_autonomy.launch.py` | EKF (`tick_to_odom` TF off) |
| `hardware.launch.py` alone | `tick_to_odom` |
| `gazebo.launch.py` | `diff_drive_controller` |

## Crop-row navigator (`crop_row_nav/crop_row_navigator.py`)

Runs a 10 Hz control loop on frames resized to 320 × 240 (and rotated 180° to match the camera mounting):

1. HSV threshold for green (`[39, 63, 21]` to `[119, 255, 255]`), then morphological opening.
2. Split the lower half of the image into 4 horizontal strips; take the centroid of the largest contour in each.
3. Fit a line through the centroids and extrapolate it to the image bottom.
4. Steering: $\omega = K_p\,(x_\text{center} - x_\text{row})$ with $K_p = 0.005$; forward speed 0.1 m/s.

```mermaid
stateDiagram-v2
    [*] --> NAVIGATING
    NAVIGATING --> INSPECTING: travelled 1.5 m
    INSPECTING --> NAVIGATING: CropInspection result
    NAVIGATING --> EOL_TURN: no row for 30 consecutive frames
    EOL_TURN --> NAVIGATING: row found
```

Publishing `manual` or `stop` on `/control/mode` stops the robot and pauses the loop.

## Crop inspection (`agribot_interfaces/action/CropInspection.action`)

The navigator stops and sends a goal to `/arm/inspect_crop`. `arm_action_controller` then:

1. Moves to a look pose and centres on the largest green blob in the ESP32-CAM image. If none is found it returns home and reports "Skipped".
2. Lowers the camera and calls the `/save_crop_image` service (`std_srvs/Trigger`, provided by `image_saver`, which must be started separately).
3. Inserts the soil probe, reads the digital soil-moisture output and runs the pump if the soil is dry.
4. Returns home and reports `success` and `message`. Feedback carries the current step as a string and is mirrored on `/arm/status`.

## Learned detector (`crop_row_detector`)

A quantized U-Net (`crop_row_nav/models/unet_quantized.tflite`, LiteRT, 4 threads) publishes a crop mask on `/vision/crop_mask`. It is a standalone node used for perception experiments and is not started by the launch files.

## Simulation

`gazebo.launch.py` spawns the URDF in an empty Gazebo world with `gz_ros2_control`, an IMU and a GPU LiDAR on `/scan`, and runs `slam_toolbox`. Velocity commands go `/cmd_vel` (Twist) → `twist_stamper` → `/diff_drive_controller/cmd_vel` (TwistStamped). The simulated robot has no camera, so crop-row navigation cannot run in simulation yet.
