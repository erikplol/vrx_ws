# ROS interface

Everything here is bridged by `config/rbb_bridge.yaml`, the only bridge
`rbb.launch.xml` runs. The Gazebo topic names assume the spawn name `rbb`.

## Commands (ROS → Gazebo)

All commands are `std_msgs/msg/Float64` and are **latched in Gazebo**: the
last value stays in effect until a new one arrives. A controller that stops
publishing leaves the boat running at its last thrust and steering.

| Topic | Unit, range | Sign | Response |
|---|---|---|---|
| `/rbb/thrusters/main/thrust` | N, −2500…6000 (clamped) | + = ahead | Immediate; no engine dynamics |
| `/rbb/thrusters/main/steer` | rad, ±1.0472 (±60°) | **+ = turn to port** | Slews at ~60°/s, lock to lock in ~2 s |
| `/rbb/ptz/pan/cmd` | rad, absolute, unlimited | **+ = look left** (counter-clockwise from above) | Slews at up to 100°/s |
| `/rbb/ptz/tilt/cmd` | rad, −π/2…+π/2 | **+ = look up** | Slews at up to 60°/s |

**Steering sign.** Positive follows REP-103 positive yaw: the boat turns
counter-clockwise seen from above, to port. The engine itself rotates the
other way: positive swings the propeller to starboard, which pushes the
stern to starboard and the bow to port.

**Pan is not wrapped.** The pan joint is continuous and the command is an
absolute angle. 2π is one full turn left of 0, and going from 6.28 back to
0 turns a full turn right. To take the short way round, wrap the target
near the current angle from `/rbb/joint_states` yourself.

| ROS topic | Gazebo topic |
|---|---|
| `/rbb/thrusters/main/thrust` | `/model/rbb/joint/propeller_joint/cmd_thrust` |
| `/rbb/thrusters/main/steer` | `/model/rbb/joint/engine_steer_joint/0/cmd_pos` |
| `/rbb/ptz/pan/cmd` | `/model/rbb/joint/ptz_pan_joint/0/cmd_pos` |
| `/rbb/ptz/tilt/cmd` | `/model/rbb/joint/ptz_tilt_joint/0/cmd_pos` |

## State and sensors (Gazebo → ROS)

| Topic | Type | Rate | Frame | Notes |
|---|---|---|---|---|
| `/clock` | `rosgraph_msgs/Clock` | continuous | — | Sim time; every launched node uses it |
| `/rbb/joint_states` | `sensor_msgs/JointState` | continuous | — | Actual `engine_steer_joint`, `propeller_joint` (velocity = prop speed), `ptz_pan_joint`, `ptz_tilt_joint` |
| `/rbb/sensors/position/ground_truth_odometry` | `nav_msgs/Odometry` | 50 Hz | `rbb/odom` → `rbb/base_link` | Ground truth, no noise. Twist is in the body frame |
| `/tf` | `tf2_msgs/TFMessage` | 50 Hz | `rbb/odom` → `rbb/base_link` | From the same odometry plugin |
| `/rbb/sensors/imu/imu/data` | `sensor_msgs/Imu` | 100 Hz | `rbb/imu_link` | WAM-V noise model |
| `/rbb/magnetic_field` | `sensor_msgs/MagneticField` | 50 Hz | `rbb/imu_link` | World Magnetic Model at the world's lat/lon |
| `/rbb/sensors/gps/gps/fix` | `sensor_msgs/NavSatFix` | 20 Hz | `rbb/gps_link` | No noise |
| `/rbb/sensors/lidars/lidar_sensor/points` | `sensor_msgs/PointCloud2` | 10 Hz | `rbb/lidar_link` | VLP-16 3D cloud |
| `/rbb/sensors/lidars/lidar_sensor/scan` | `sensor_msgs/LaserScan` | 10 Hz | `rbb/lidar_link` | Same lidar as a LaserScan |
| `/rbb/sensors/cameras/ptz_rgb/image_raw` | `sensor_msgs/Image` | 25 Hz | `rbb/ptz_rgb_optical_frame` | rgb8, 1280×720 by default |
| `/rbb/sensors/cameras/ptz_rgb/camera_info` | `sensor_msgs/CameraInfo` | 25 Hz | `rbb/ptz_rgb_optical_frame` | Intrinsics; fx = 1164.2 at 720p |
| `/robot_description` | `std_msgs/String` | latched | — | `urdf/rbb.urdf`, from `robot_state_publisher` |

Rates are in sim time. The sensor topics use best-effort QoS, so subscribe
with `qos_profile_sensor_data` (or best effort) to receive them.

The camera image and the lidar cloud are 1–3 MB per message. Subscribe from
a terminal with `FASTDDS_DEFAULT_PROFILES_FILE` set (see the
[README](../README.md#quick-start)), or most of them are dropped.

## Frames

All frames carry the `rbb/` prefix. `base_link` follows REP-103:

- **+X** toward the bow, **+Y** to port, **+Z** up.
- **Origin** on the centreline at the centre of gravity, which is also the
  centre of buoyancy, at the full-load waterline.
- **Landmarks:** keel z = −0.4, transom x = −2.2, collar nose x = +3.6.
  At dry weight (1350 kg) the boat floats with the origin 0.10 m above the
  water.

```
rbb/odom
└── rbb/base_link                     (Gazebo odometry, via the bridge)
    ├── rbb/imu_link                  0, 0, 0.3
    ├── rbb/gps_link                  0.28, -0.5, 2.18
    ├── rbb/lidar_link                0.75, 0, 2.010
    ├── rbb/engine_link               -2.5, 0, 0.25    engine_steer_joint (revolute, axis -Z)
    │   └── rbb/propeller_link        -0.25, 0, -0.85  propeller_joint (continuous, axis +X)
    └── rbb/ptz_pan_link              0.441, 0.015, 2.299  ptz_pan_joint (continuous, axis +Z)
        └── rbb/ptz_tilt_link         0, 0, 0.091          ptz_tilt_joint (revolute, axis -Y)
            └── rbb/ptz_rgb_link      0.104, -0.1515, 0
                └── rbb/ptz_rgb_optical_frame    rpy -90°, 0, -90° (z forward, x right, y down)
```

Positions are parent-relative, in metres. `robot_state_publisher` publishes
everything below `base_link` from `urdf/rbb.urdf` and the joint angles on
`/rbb/joint_states`. As the PTZ moves, the image's frame moves with it.

`rbb/odom` is fixed at the spawn point; its axes are the world's ENU axes.
A yaw of 0 means the bow points east. The control panel shows heading as a
compass bearing, `90° − yaw`.

## Examples

```bash
# Drive: half thrust, gentle turn to starboard, then stop
ros2 topic pub -1 /rbb/thrusters/main/thrust std_msgs/msg/Float64 '{data: 3000}'
ros2 topic pub -1 /rbb/thrusters/main/steer  std_msgs/msg/Float64 '{data: -0.3}'
ros2 topic pub -1 /rbb/thrusters/main/thrust std_msgs/msg/Float64 '{data: 0}'

# Point the camera 90° left and 20° down
ros2 topic pub -1 /rbb/ptz/pan/cmd  std_msgs/msg/Float64 '{data: 1.5708}'
ros2 topic pub -1 /rbb/ptz/tilt/cmd std_msgs/msg/Float64 '{data: -0.349}'

# Watch the image (export FASTDDS_DEFAULT_PROFILES_FILE first)
ros2 run rqt_image_view rqt_image_view /rbb/sensors/cameras/ptz_rgb/image_raw

# Where the camera is looking, in the odom frame
ros2 run tf2_ros tf2_echo rbb/odom rbb/ptz_rgb_optical_frame
```
