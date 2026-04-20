# VIO_T265 — PX4 RealSense T265 Bridge (ROS 2 / uXRCE-DDS)

ROS 2 package that bridges odometry from an Intel RealSense **T265** tracking camera to a PX4 flight controller using the **uXRCE-DDS** client (PX4 v1.14+), publishing directly to `/fmu/in/vehicle_visual_odometry`.

This repository was ported from the original [Auterion/VIO](https://github.com/Auterion/VIO) ROS 1 / MAVROS package. The old MAVROS pipeline and `mavros_msgs/Odometry` plumbing have been replaced with native PX4 topics, and the build system was migrated from `catkin` to `ament_cmake`.

---

## What changed vs. the ROS 1 / MAVROS version

| Area | Before (ROS 1) | Now (ROS 2) |
|---|---|---|
| Middleware | ROS 1 Kinetic / Melodic | ROS 2 (Humble / Jazzy) |
| Build system | `catkin` + `catkin build` | `ament_cmake` + `colcon build` |
| PX4 link | MAVROS (`/mavros/odometry/out`) | uXRCE-DDS agent + `px4_msgs` |
| Output topic | `mavros_msgs` odometry | `px4_msgs/msg/VehicleOdometry` on `/fmu/in/vehicle_visual_odometry` |
| Launch files | `.launch` (XML): `bridge.launch`, `bridge_mavros.launch`, `bridge_mavros_sitl.launch` | `bridge.launch.py` (Python) with declarable args |
| Node class | `ros::NodeHandle`-based | `rclcpp::Node` subclass `bridge::PX4RealsenseBridge` |
| Repo layout | Sources under `VIO/` subdirectory | Package files at repo root |
| Frame convention | FLU pose forwarded as-is | FLU → FRD conversion applied in-node (matches PX4 expectation) |
| Stream throttling | `topic_tools throttle` node (ROS 1) | `topic_tools throttle` node (ROS 2), configurable Hz |
| Watchdog | ROS 1 timer | `rclcpp` wall timer, logs warnings on T265 dropouts |

Additional clean-ups performed during the port:
- Removed the SITL-specific launch file and the unused `trajectory_simulator` utility.
- Removed `px4_config.yaml` (MAVROS plugin tuning) and the custom `rosconsole.conf`.
- Reduced `package.xml` to the real runtime deps (`rclcpp`, `nav_msgs`, `geometry_msgs`, `sensor_msgs`, `tf2*`, `px4_msgs`).
- License is retained (`BSD-3-Clause` / `LICENSE.txt`).

---

## How it works

```
RealSense T265 driver ──► /camera/odom/sample  (≈200 Hz, FLU)
                               │
                 topic_tools throttle  (default 25 Hz)
                               │
                               ▼
              px4_realsense_bridge_node
                (FLU → FRD, fills VehicleOdometry)
                               │
                               ▼
           /fmu/in/vehicle_visual_odometry  ──► uXRCE-DDS agent ──► PX4
```

Key bridge behavior (see `src/nodes/px4_realsense_bridge.cpp`):
- Subscribes to `/camera/odom/sample_throttled` (`nav_msgs/msg/Odometry`) with `SensorDataQoS`.
- Publishes `px4_msgs/msg/VehicleOdometry` on `/fmu/in/vehicle_visual_odometry` with `QoS(1).best_effort()`.
- Sets `pose_frame = POSE_FRAME_FRD` and `velocity_frame = VELOCITY_FRAME_BODY_FRD`.
- Converts the T265 FLU pose, orientation, linear and angular velocities into FRD by negating the `y` and `z` components (the quaternion is expressed as `[w, x, -y, -z]`).
- Populates `position_variance`, `orientation_variance` and `velocity_variance` from the diagonal of the 6×6 covariance matrices.
- Fills `timestamp_sample` from the sensor header and `timestamp` from the node clock (both in microseconds, as PX4 requires).
- Maps the T265 `pose.covariance[0]` confidence proxy into a `quality` score (100 / 50 / 0).
- A 500 ms wall-timer watchdog logs a warning if no T265 sample has arrived in the last 0.5 s, and an info message once the stream recovers.

Static TF tree published by the launch file:
- `base_link → camera_pose_frame` at `(0.10, 0.01, -0.032)` m — adjust for your airframe's T265 mounting.
- `odom → camera_odom_frame` identity.

---

## Requirements

- **ROS 2** Humble or Jazzy (Ubuntu 22.04 / 24.04).
- **PX4** v1.14+ with the uXRCE-DDS client enabled (`uxrce_dds_client` module). See [PX4 uXRCE-DDS docs](https://docs.px4.io/main/en/middleware/uxrce_dds.html).
- A running **uXRCE-DDS agent** (`MicroXRCEAgent`) on the companion computer.
- [`librealsense2`](https://github.com/IntelRealSense/librealsense) (Intel RealSense SDK 2.0, T265 support — use a 2.53.x release, since T265 support was removed after that).
- ROS 2 packages:
  - [`realsense2_camera`](https://github.com/IntelRealSense/realsense-ros) (ROS 2 branch)
  - [`px4_msgs`](https://github.com/PX4/px4_msgs)
  - `topic_tools` (`sudo apt install ros-${ROS_DISTRO}-topic-tools`)

---

## Build

```bash
# 1. Create a ROS 2 workspace
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src

# 2. Clone px4_msgs (must match your PX4 firmware version) and this repo
git clone https://github.com/PX4/px4_msgs.git
git clone -b ros2-uxrce https://github.com/DiegoHerrera1890/VIO_T265.git

# 3. Install ROS dependencies
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y

# 4. Build
source /opt/ros/${ROS_DISTRO}/setup.bash
colcon build --packages-select px4_msgs px4_realsense_bridge --symlink-install
```

---

## Run

1. Start the uXRCE-DDS agent (adapt to your transport):

   ```bash
   MicroXRCEAgent udp4 -p 8888
   ```

2. Make sure PX4 is running with the uXRCE-DDS client and confirm `/fmu/out/*` topics are visible:

   ```bash
   ros2 topic list | grep fmu
   ```

3. Launch the bridge (this also starts the RealSense T265 driver and the throttler):

   ```bash
   source ~/ros2_ws/install/setup.bash
   ros2 launch px4_realsense_bridge bridge.launch.py
   ```

4. Verify `VehicleOdometry` is flowing to PX4:

   ```bash
   ros2 topic hz /fmu/in/vehicle_visual_odometry
   ros2 topic echo /fmu/in/vehicle_visual_odometry --once
   ```

### Launch arguments

Defined in `launch/bridge.launch.py`:

| Argument | Default | Description |
|---|---|---|
| `odom_input_topic` | `/camera/odom/sample` | Raw T265 odometry topic from `realsense2_camera`. |
| `odom_throttled_topic` | `/camera/odom/sample_throttled` | Throttled topic the bridge subscribes to. |
| `odom_rate_hz` | `25.0` | Throttled publish rate fed to the bridge. |

Example:

```bash
ros2 launch px4_realsense_bridge bridge.launch.py odom_rate_hz:=30.0
```

---

## PX4-side configuration

For the T265 to actually be used by EKF2, on the PX4 side set:

- `EKF2_EV_CTRL` — enable horizontal position, vertical position, velocity, and yaw fusion from external vision.
- `EKF2_HGT_REF` — set to Vision if flying indoors without GPS/baro.
- `EKF2_EV_DELAY` — start around 175 ms and tune.
- `EKF2_EV_POS_X/Y/Z` — T265 lever arm (should match the `base_link → camera_pose_frame` static TF above).

Confirm fusion with `listener estimator_aid_src_ev_pos` / `listener estimator_aid_src_ev_vel` in the PX4 shell.

---

## Repository layout

```
VIO_T265/
├── CMakeLists.txt                             # ament_cmake
├── package.xml                                # ROS 2 package manifest
├── include/PX4_realsense_bridge/
│   └── PX4_realsense_bridge.h                 # rclcpp::Node subclass
├── src/nodes/
│   ├── px4_realsense_bridge.cpp               # bridge implementation
│   └── px4_realsense_bridge_node.cpp          # main()
├── launch/
│   └── bridge.launch.py                       # T265 driver + throttler + bridge + TF
├── resource/                                  # RViz configs, calibration, helper script
└── LICENSE.txt
```

---

## License

BSD-3-Clause. See `LICENSE.txt`. Original work © Auterion AG; ROS 2 / uXRCE-DDS port © Diego Herrera.
