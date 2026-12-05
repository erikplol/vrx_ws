# Performance

The default launch runs the sim at **1.00× real time** with every camera
frame (25/s) and lidar cloud (10/s) reaching ROS. It took three changes to
get there.

| | Before | Now |
|---|---|---|
| Sim speed | ~0.5× | 1.00× |
| Camera frames reaching ROS | 2–5 /s | 25 /s |
| Lidar clouds reaching ROS | ~3 /s | 10 /s |

All measurements are from the full `rbb.launch.xml` at sea state 4, run
headless (`gazebo_gui:=false rviz:=false`), in the dev container on the
development laptop (16 cores, NVIDIA GPU). The camera and lidar were
subscribed over ROS.

## 1. The light world: `worlds/rbb_ocean.sdf`

A copy of `vrx_gazebo`'s `open_water.sdf` with two changes:

- **`<real_time_factor>1</real_time_factor>`**: run at real time, never
  faster. `open_water.sdf` uses 0, meaning as fast as the CPU allows.
- **FFT wave `<grid_size>` 64 instead of 256**: 1.56 m cells instead of
  0.39 m.

The wave grid was the main cost, and it is paid twice. The FFT that drives
buoyancy runs on it, and the water surface that every camera and lidar frame
renders is built from it. Measured by switching one thing at a time:

| Variant (Gazebo only, camera 720p + lidar rendering, uncapped) | Sim speed |
|---|---|
| `open_water.sdf`, grid 256 | 0.51× |
| No lidar | 0.58× |
| No camera | 0.82× |
| No water surface visual | 1.02× |
| Grid 128 | 1.51× |
| Grid 64 | 3.16× |
| Physics step 4 ms → 10 ms | 0.53× (no help) |

With the ROS side added (bridge, sea state, subscribers), grid 128 reached
only 0.84×. Grid 64 holds 1.00× capped.

**Is grid 64 accurate enough?** Sea-state waves are tens of metres long, so
1.56 m cells still resolve them for a 6.5 m hull, whose buoyancy points are
1.6 m apart. Top speed in waves was unchanged (30.2 kn). Small vessels,
around 1 m, need finer cells. For the finer sea, use `world:=open_water.sdf`
and accept about 0.5×.

`rbb_ocean.sdf` copies `open_water.sdf` by hand. If that file changes
upstream, copy the change across.

## 2. Camera at 720p

The real camera is 1920×1080, but the sim renders 1280×720 by default, with
the same 57.6° field of view. A 1080p raw frame is 6.2 MB, and 25 of them a
second pass through the GPU readback, the bridge and DDS. Before the
shared-memory fix below, that slowed the sim to about 0.2× and delivered
about 2 frames/s. At 720p (2.8 MB) the camera barely affects sim speed.

```bash
ros2 launch vrx_rbb rbb.launch.xml camera_width:=1920 camera_height:=1080
```

The launch passes the SDF to the spawner as a parameter, after replacing
the `1280`/`720` in `config/rbb.sdf` with the arguments' values.

## 3. Big messages: camera and lidar

ROS 2 here uses Fast DDS. Its default shared-memory segment is about
0.5 MB. Anything bigger, such as a 2.8 MB image or a ~1 MB lidar cloud, was
split into UDP fragments. The sensor topics are best effort, so one lost
fragment loses the whole message. Subscribers got about 1 in 3 to 1 in 5
frames, and the fragmenting burned CPU inside the Gazebo process, where the
bridge runs.

`config/fastdds_shm.xml` gives each process a **32 MB shared-memory
segment** (UDP stays on for other machines). The launch sets
`FASTDDS_DEFAULT_PROFILES_FILE` to it for every node it starts. Other
terminals need it too:

```bash
export FASTDDS_DEFAULT_PROFILES_FILE=$(ros2 pkg prefix vrx_rbb)/share/vrx_rbb/config/fastdds_shm.xml
```

A node without it still connects, but its camera and lidar messages arrive
over fragmented UDP, and most are lost. 32 MB holds five 1080p frames; the
container shares the host's `/dev/shm`.

## On your desktop

The numbers above are headless. With windows open:

- **The Gazebo GUI** runs its own copy of the wave simulation and draws the
  scene again. It's a separate process, so it doesn't stall the physics
  directly, but it shares the GPU.
- **RViz** draws the robot, the cloud and the image.

If the sim falls behind (check the real-time factor in the Gazebo window's
bottom-right corner), close whichever window you don't need. You can always
reopen RViz on its own:

```bash
rviz2 -d $(ros2 pkg prefix vrx_rbb)/share/vrx_rbb/rviz/rbb.rviz --ros-args -p use_sim_time:=true
```

## Measuring it yourself

Sim speed is sim-time elapsed divided by wall time:

```bash
gz topic -e -t /stats -n 1 | grep -A2 sim_time     # note sec, wait, repeat
```

How many frames Gazebo produces (wall clock):

```bash
gz topic -f -t /rbb/sensors/cameras/ptz_rgb/image_raw
```

How many reach ROS (with the export above):

```bash
ros2 topic hz /rbb/sensors/cameras/ptz_rgb/image_raw
```

If Gazebo produces 25/s × the sim speed but ROS receives fewer, the
problem is the transport, not the sim.
