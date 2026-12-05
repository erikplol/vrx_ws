# Control panel and RViz

`rbb.launch.xml` opens both. Turn them off with `control_gui:=false` and
`rviz:=false`.

## Control panel

A small window for driving the boat and pointing the camera by hand, with
the boat's actual response read back from the sim. Run it on its own with:

```bash
ros2 run vrx_rbb rbb_control_gui
```

The source is `scripts/rbb_control_gui.py`. It uses plain Tk with no OpenGL,
so closing it can't trigger the NVIDIA desktop crash that Gazebo and RViz
can (see the [README](../README.md#troubleshooting)).

### Controls

Every slider moves the way the boat does: drag left to turn or look left,
up for more thrust or to look up.

| Section | Control | Range | Publishes |
|---|---|---|---|
| Boat | Thrust slider (vertical), **Thrust 0** | −2500…6000 N, steps of 100 | `/rbb/thrusters/main/thrust` |
| Boat | Steering slider, **Centre** | 60° port … 60° starboard | `/rbb/thrusters/main/steer` (in rad) |
| Boat | **STOP** | thrust 0 and steering 0 | both |
| PTZ | Tilt slider (vertical) | −90…+90° | `/rbb/ptz/tilt/cmd` (in rad) |
| PTZ | Pan slider | 180° left … 180° right | `/rbb/ptz/pan/cmd` (in rad) |
| PTZ | Presets | Front, Left, Right, Back, Down (−45°), Horizon (tilt 0, pan unchanged), **Home** | pan and tilt |

| Key | Does |
|---|---|
| W / S | Thrust +500 / −500 N |
| A / D | Steer 10° to port / starboard |
| Space | STOP |
| ← / → | Pan 10° left / right |
| ↑ / ↓ | Tilt 5° up / down |
| H | PTZ home (0, 0) |

### Feedback

The bottom row shows what the boat is actually doing, updated 4 times a
second:

| Field | Source |
|---|---|
| Speed [kn] | Ground-truth odometry, horizontal speed |
| Heading [° true] | Odometry yaw as a compass bearing (0 = north, clockwise) |
| Steer, Pan, Tilt [°] | `/rbb/joint_states`: the joint angles, which lag the commands while they slew |
| Propeller [rpm] | `/rbb/joint_states`, the propeller joint's velocity |

### Behaviour to know about

- **Repeat at 5 Hz.** The panel publishes on every change and re-sends all
  four commands 5 times a second. A sim started after the panel therefore
  still gets them. While it repeats, it **overrides commands from any other
  node**. Untick "Repeat commands at 5 Hz", or close the panel, when your
  own controller drives the boat.
- **Closing stops the boat.** Gazebo keeps the last command, so closing the
  panel (or Ctrl-C) sends thrust 0 and steering 0 first. The PTZ stays
  where it is.
- **Pan is limited to ±180° on the slider.** The joint itself turns without
  limit; publish to `/rbb/ptz/pan/cmd` directly to go further.

## RViz

`rviz/rbb.rviz`, started with `use_sim_time`. Fixed frame `rbb/odom`; the
orbit view follows `rbb/base_link`.

| Display | Shows | Default |
|---|---|---|
| Grid (10 m) | 200 m × 200 m reference grid in `rbb/odom` | on |
| RBB | The boat from `/robot_description`: the same hull and PTZ meshes as Gazebo, with the outboard steering and the PTZ moving | on |
| TF | Every frame's axes and name | off; tick it to see the frames |
| Track (ground truth) | Orange arrows along the path, from the odometry | on |
| Lidar (VLP-16) | The point cloud, coloured by height | on |
| PTZ RGB | The camera image, in a panel on the left | on |

The model comes from `urdf/rbb.urdf`, a visual-only copy of the boat: no
mass, no collision. `robot_state_publisher` turns the joint angles into TF
and serves the URDF. If you move a link in `config/rbb.sdf` or
`models/rbb_6m5/model.sdf`, move it in the URDF too.

**Mesh orientation differs from the SDF.** RViz's mesh loader already turns
glTF's Y-up into Z-up and Gazebo's doesn't. The URDF mesh poses therefore
have no 90° roll, while the SDF ones do. Don't "fix" one to match the other.

Change the layout in RViz and save it with **File → Save Config As** over
`src/vrx_rbb/rviz/rbb.rviz`, then rebuild.
