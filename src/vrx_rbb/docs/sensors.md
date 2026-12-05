# Sensors

All sensors are defined in `config/rbb.sdf`. Their rates and noise follow
the BlueBoat in `vrx_bringup/config/blueboat.sdf`, which follows the osrf/vrx
WAM-V, unless the real hardware's spec sheet says otherwise. Positions are
in `base_link` (+X bow, +Y port, +Z up, origin at the CG on the waterline).

| Sensor | Position [m] | Rate | Topic |
|---|---|---|---|
| Velodyne VLP-16 lidar | 0.75, 0, 2.010 | 10 Hz | `/rbb/sensors/lidars/lidar_sensor/points`, `.../scan` |
| PTZ RGB camera | on the PTZ, 0.441, 0.015, 2.299 at rest | 25 Hz | `/rbb/sensors/cameras/ptz_rgb/image_raw`, `.../camera_info` |
| IMU | 0, 0, 0.3 | 100 Hz | `/rbb/sensors/imu/imu/data` |
| Magnetometer | 0, 0, 0.3 (IMU link) | 50 Hz | `/rbb/magnetic_field` |
| GPS | 0.28, −0.5, 2.18 | 20 Hz | `/rbb/sensors/gps/gps/fix` |
| Ground-truth odometry | base_link | 50 Hz | `/rbb/sensors/position/ground_truth_odometry` |

## Lidar: Velodyne VLP-16

| Property | Value |
|---|---|
| Beams | 16, from −15° to +15° vertically |
| Horizontal | 360°, 1875 samples per revolution (0.19°) |
| Range | 0.1–130 m, 1 cm Gaussian noise |
| Rate | 10 Hz |
| Sensor type | `gpu_lidar` (rendered on the GPU) |

**Mount.** It hangs under the front edge of the T-top roof on the
centreline, so it doesn't sit where the designer's CAD file put it. The
forward half (±90° from the bow) is clear. Aft, the roof underside, the
console and the T-top legs block part of the view; those returns are the
boat itself, the closest at about 0.2 m. About 22% of the points hit the
boat. Filter them by range, or with a box around the hull, before using the
cloud.

The CAD model's puck is removed from the hull mesh (`--drop velodyne`, see
[hull mesh](hull_mesh.md)), and the SDF draws the puck and its bracket at
the new position.

**What it doesn't see.** The lidar's `visibility_mask` is 7, so it ignores:

- the water surface (visibility flag 8), as on the VRX WAM-V, so waves don't
  produce returns
- its own puck and bracket (flag 16)

## PTZ camera: GSH-T300C-HK225-RC

A dual-spectrum pan-tilt camera on the T-top roof. The base stays fixed,
the yoke pans, and both pods tilt together. The **right pod is the RGB
camera**, which is simulated. The **left pod is the thermal camera**, which
moves with the yoke but has no sensor yet.

| Property | Spec sheet | Simulated |
|---|---|---|
| Pan range | 360° continuous | Continuous, not wrapped (see [ROS interface](ros_interface.md#commands-ros--gazebo)) |
| Pan speed | up to 100°/s | up to 100°/s |
| Tilt range | −90° to +90° | −90° (down) to +90° (up) |
| Tilt speed | up to 60°/s | up to 60°/s |
| RGB sensor | 2 MP 1/2.8" CMOS, 1920×1080 | **1280×720** by default; 1920×1080 with `camera_width:=1920 camera_height:=1080` |
| RGB field of view | 57.6° to 2.5° (25× zoom) | 57.6° horizontal, fixed at the wide end (no zoom) |
| Frame rate | not given | 25 Hz (its slowest shutter is 1/25 s) |
| Image noise | — | Gaussian, σ = 0.007 |
| Clip range | — | 0.05–1000 m |
| Mass | 10 kg with packaging | Yoke 4.5 kg (pans), pods 2.5 kg (pan and tilt); the base is part of the hull. Estimated from ~8 kg for the unit |

The field of view stays at 57.6° at any resolution, so changing the
resolution only changes the pixel count. At 720p fx = fy = 1164.2 px; at
1080p, 1746.3 px.

**Why 720p.** At 1080p each raw frame is 6.2 MB. In testing that slowed the
whole sim to about 0.2× real time and delivered about 2 frames/s, before
the shared-memory transport was added. Use full resolution only when you
need the pixels. See [performance](performance.md).

**Frames.** The image's `frame_id` is `rbb/ptz_rgb_optical_frame` (z
forward, x right, y down). `robot_state_publisher` moves it with the pan and
tilt joints, so TF always gives the direction the camera is looking. The
lens sits 0.104 m ahead of and 0.1515 m to starboard of the tilt axis.

**Control.** Each joint has a velocity-mode position controller
(`JointPositionController`, P gain 5). Speed is capped at the spec's preset
maximum: 1.745 rad/s pan, 1.047 rad/s tilt. Big moves therefore run at
full speed and slow down near the target.

## IMU

At the CG, 0.3 m up (a placeholder: move it to the real mount when known).
The noise is the WAM-V model:

| | Noise σ | Bias mean | Bias σ |
|---|---|---|---|
| Angular velocity [rad/s] | 0.009 | 0.00075 | 0.005 |
| Linear acceleration [m/s²] | 0.021 | 0.05 | 0.0075 |

## Magnetometer

Shares the IMU link, 50 Hz, σ = 1e-7 T per axis. The field comes from the
World Magnetic Model at the world's coordinates (Portuguese Ledge, Monterey
Bay, in `rbb_ocean.sdf` and `open_water.sdf`).

## GPS

On the antenna puck on the port side of the T-top roof, where the hull
mesh draws it. 20 Hz, **no noise**. For a realistic receiver add
`<navsat><position_sensing>` noise to the sensor in `config/rbb.sdf`.

The boat loads the `NavSat` system itself because `open_water.sdf` doesn't.
If a world or another spawned vehicle already loads it, remove the
`gz-sim-navsat-system` plugin from `config/rbb.sdf` to avoid running it
twice.

## Adding a sensor

1. Add the link, joint and sensor to `config/rbb.sdf`, with a `<topic>` and
   a `<frame_id>` of the form `rbb/<link>`.
2. Add the topic to `config/rbb_bridge.yaml`.
3. Add the same link and joint to `urdf/rbb.urdf` so it appears in TF.
4. Rebuild.
