# Vessel model

The physics lives in `models/rbb_6m5/model.sdf`. It is driven entirely by
numbers: the hull mesh changes only what you see, and mass, buoyancy and
drag don't come from it. `config/rbb.sdf` includes this model and adds the
sensors, the PTZ and the ROS-facing plugins.

## Particulars

From the GA-RA6 general arrangement drawing:

| | Value |
|---|---|
| Length overall | 6.5 m |
| Length at waterline | 4.9 m |
| Breadth | 2.9 m |
| Hull height / design draft | 0.6 m / 0.4 m |
| Dry weight / full-load displacement | 1350 kg / 2275 kg |
| Speed, max / cruise | 30 kn / 25 kn |
| Engine | 1 × 200 HP outboard, steering ±60° |

## Frame and origin

`base_link` is +X bow, +Y port, +Z up (REP-103). Its origin is on the
centreline at the centre of gravity, which is also the centre of buoyancy,
at the full-load waterline. The keel is at z = −0.4, the transom at
x = −2.2 (the origin is 39% of the hull length forward of it), the bow at
x = +3.4 and the collar nose at x = +3.6.

## Mass

The model weighs the 1350 kg dry weight:

| Link | Mass | Notes |
|---|---|---|
| `base_link` (hull) | 1325 kg | **Includes the ~230 kg outboard**, lumped in. Centre of mass at (0, 0, −0.05) |
| `engine_link` | 20 kg | Steering inertia only |
| `propeller_link` | 5 kg | |

The hull inertia is a box (6.5 × 2.9 × 0.9 m) plus the outboard as a point
mass 2.6 m aft: ixx 1018, iyy 6175, izz 7014 kg·m². Replace these with CAD
values when you have them.

**Loaded boat:** raise the hull `<mass>` (up to ~2250 kg for full load) and
scale the three inertia values by the same factor. The buoyancy is already
sized for full load.

## Buoyancy

`vrx::Surface` models a hull as a horizontal half-cylinder. A monohull on
one centreline cylinder has almost no roll stiffness, so the V-hull is
represented by **two virtual hulls at y = ±0.6 m**. Each has 3 points, at
x = −1.633, 0 and +1.633 (the centres of three equal segments of the
waterline), at z = −0.317.

| Parameter | Value |
|---|---|
| Hull length / radius | 4.9 m / 0.55 m |
| Water density | 1025 kg/m³ |
| Full load (2275 kg) | Floats at the 0.4 m design draft (origin at the waterline) |
| Dry (1350 kg) | Floats 0.10 m higher |
| Reserve | 4773 kg fully immersed, about 2× full load |

The water height comes from the world's wave field, so the boat rides the
waves.

## Hydrodynamics

`vrx::SimpleHydrodynamics` applies Fossen displacement-hull damping. It
does **not** model planing lift or trim. Speed, heading and turning are tuned
to match the real boat; pitch and heave at speed aren't realistic.

| Axis | Linear | Quadratic | Tuned for |
|---|---|---|---|
| Surge | `xU` 100 | `xUU` 18.4 | 5920 N of drag at 30 kn; full thrust settles at ~30 kn |
| Sway | `yV` 500 | `yVV` 1000 | Sideslip in turns |
| Heave | `zW` 6000 | — | ~0.3 of critical damping |
| Roll | `kP` 4000 | `kPP` 2000 | ~0.3 of critical damping |
| Pitch | `mQ` 15000 | `mQQ` 5000 | ~0.3 of critical damping |
| Yaw | `nR` 4000 | `nRR` 20000 | Turn rate |

Added mass is 0, as on the WAM-V and the BlueBoat. The added-mass Coriolis
terms made the yaw unstable at speed.

**Lateral lift.** SimpleHydrodynamics has no speed-dependent side force, so
on its own the hull skids instead of tracking. Two `LiftDrag` foils, using
water density, supply it:

- **Outboard gearcase.** A vertical 0.15 m² foil on the engine link,
  ~2.75 m aft of the CG. It turns with the engine, so it is also the rudder.
  This is what keeps the boat running straight.
- **Keel.** A 1.5 m² low-aspect-ratio foil at the CG for the V-bottom's side
  force. It resists sideslip without adding a yaw moment.

Both have zero drag coefficient, so they don't change the top speed.

## Propulsion and steering

**Thruster** (`gz::sim::systems::Thruster` on `propeller_joint`):

- **Command:** thrust in newtons, clamped to −2500…6000 N. Reverse is limited
  to about 40%.
- **Delivery:** the plugin delivers the commanded thrust at any speed; it
  has no engine power curve.
- **Why 6000 N:** it's the thrust that balances drag at 30 kn. 200 HP is
  149 kW; at ~0.6 propulsive efficiency and 15.4 m/s that's about 6 kN.
- **Geometry:** the propeller sits 0.2 m below the keel (z = −0.6 in
  `base_link`), 0.25 m aft of the steering pivot.

**Steering** (`JointPositionController` on `engine_steer_joint`):

- **Range:** ±60°; positive turns the boat to port.
- **Pivot:** on the transom bracket at (−2.5, 0, 0.25).
- **Slew:** the controller runs in velocity mode, capped at 1.05 rad/s.
  That gives a ~60°/s slew, like hydraulic steering: lock to lock in about
  2 s.
- **Thrust vector:** the propeller hangs off the engine link, so the thrust
  turns with the engine.

## Tested behaviour

Measured headless on flat water, at the 1350 kg dry weight:

| Manoeuvre | Result |
|---|---|
| At rest | Level (pitch −0.25°), floats 0.10 m above the full-load waterline |
| Full thrust (6000 N), straight | 29.97 kn, 1.7° bow-up, holds heading |
| Full thrust, ±60° | ~46°/s turn, slows to ~8 kn, heels ~7° into the turn |
| 2000 N, 30° | ~11 kn, ~25°/s turn |

At sea state 4 in `rbb_ocean.sdf`, full thrust reached 30.2 kn.

## Tuning

| To change | Edit in `model.sdf` |
|---|---|
| Loaded weight | Hull `<mass>` (up to ~2250 kg); scale its inertia by the same factor. Keep its inertial pose at x = y = 0 |
| Top speed | `xUU` in SimpleHydrodynamics, or the Thruster's `max_thrust_cmd` |
| Reverse thrust | The Thruster's `min_thrust_cmd` |
| Turn rate | `nR` / `nRR`, or the gearcase LiftDrag `area` |
| Sideslip in turns | `yV` / `yVV`, or the keel LiftDrag `area` / `cla` |
| Roll, pitch, heave response | `kP`/`kPP`, `mQ`/`mQQ`, `zW`; the buoyancy points' spacing |
| Steering speed | The steering controller's `cmd_max` / `cmd_min` [rad/s] |
| Steering range | `engine_steer_joint` `<lower>` / `<upper>` (and the URDF, and the control panel's `STEER_MAX`) |

Re-run a straight full-thrust test and a full-lock turn on flat water
(`sea_state:=0`) after any change, and compare against the table above.

## Pitfalls

- **Keep the hull link's centre of mass at x = y = 0.** `vrx::Surface`
  applies buoyancy at offsets from the link's centre of mass, not its
  origin, and the drag acts there too. An offset CoM trims the boat: 0.55 m
  forward gave 2.8° bow-up at rest. This is also why the outboard's weight
  is lumped into the hull. A heavy engine link would pull the overall CG
  aft of the buoyancy.
- **Keep the origin at the CG.** The drag acts at the link origin. With the
  origin 0.8 m ahead of the CG, the sway drag acted like a forward
  weathervane, and the boat went into a 27°/s turn by itself at full speed.
- **Planing is not modelled.** These are displacement-hull equations, so
  don't trust pitch and heave at high speed.
- **The collision box is for contact only.** It encloses the hull and collar
  (x −2.6…+3.6, z −0.4…+0.87) for hitting other objects. Buoyancy doesn't
  use it.
