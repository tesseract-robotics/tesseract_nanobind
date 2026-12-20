# Mobile manipulation

A KUKA LBR iiwa 14 on a differential-drive base, planned by TrajOpt as one ten-joint robot,
seeded with an initial guess, then retimed by
TOPP-RA to run 30% faster within the same limits.

--8<-- "docs/demos/players/diff_drive_mobile_manipulator_example.html"

```bash
tesseract_diff_drive_mobile_manipulator_example               # the base drives
tesseract_diff_drive_mobile_manipulator_example --holonomic   # without the base rules: it slides
```

## What you are watching

The robot starts parked with its arm tucked over the chassis. It drives between two shelves,
turns a quarter circle to a table, and reaches its tool down over the table's centre, 12 cm
above it. Base and arm move together: the arm unfolds while the base is still turning.

The goal is the tool's pose alone. Where the base stops, and how it is turned, is the
optimizer's choice.

Two paths are drawn. The low one is the base's, a triad per waypoint, and the high one is the
tool's. On the base's path each triad's x axis (red) is tangent to the path: the base moves
where its wheels point. Run it with `--holonomic` and the triads turn away from the path
wherever the base slides.

## A wheeled base is not three joints

A planner sees a mobile base as three joints: `base_x` and `base_y` (prismatic) and
`base_theta` (revolute). On their own they let the base slide sideways, which wheels cannot
do. A differential drive's velocity is always along its heading,

```text
dx/dt · sin θ − dy/dt · cos θ = 0
```

a constraint on velocities, not positions, so no joint limit can express it. Kinodynamic
planning keeps it, and keeps the speeds and accelerations within what the motors can do.

TrajOpt optimizes waypoints, not velocities. With the waypoints a fixed `dt` apart, the
velocity constraint becomes one between neighbouring waypoints, and the limits become
constraints on their differences. Three rules from
[`trajopt_ifopt.python_constraints`](../user-guide/low-level-sqp.md#pytrajectoryconstraint-a-rule-over-the-whole-trajectory)
do it, each measuring a step along the mean heading `θm = (θi + θi+1) / 2`:

| Rule | Per step | Here |
|---|---|---|
| `DiffDriveNoSlip` | sideways slip `dx sin θm − dy cos θm = 0` | equality |
| `DiffDriveWheelSpeed` | each wheel's rim speed, `(arc ± dθ · track / 2) / dt` | ±1.0 m/s |
| `DiffDriveAcceleration` | change of forward speed and of yaw rate, from and to rest | ±0.6 m/s², ±1.5 rad/s² |

The no-slip row is exact for every arc of constant curvature, the path a differential drive
takes at constant wheel speeds: the chord of an arc points along its mean heading. Between
waypoints the plan is such an arc. The wheel speeds use its length,
`arc = forward · (dθ / 2) / sin(dθ / 2)`, rather than the chord's `forward`, which reads a
turning step short (by 4% at 1 rad per step).

Because the time step is fixed, the plan comes out of the solver timed: waypoint `i` is at
`i · dt`. That `dt` is a guess, chosen from the seed's length at a cruising speed of 0.5 m/s,
so the example [retimes the plan](#retiming-with-topp-ra) afterwards.

## Where the rules go in

`DiffDriveCompositeProfile` is a Python
[`TrajOptIfoptCompositeProfile`](../user-guide/low-level-sqp.md#what-the-trajopt-ifopt-planner-builds).
The planner calls its `create` with the waypoints' nodes. It builds the default profile's terms
(the collision constraint and the smoothing costs) and appends the rules, with the arm's
per-step speed and acceleration limits. The solve runs in C++ and calls back into Python only
to evaluate the rules.

```python title="diff_drive_mobile_manipulator_example.py (profile)"
--8<-- "src/tesseract_robotics/examples/diff_drive_mobile_manipulator_example.py:profile"
```

The program is built by hand: the start, fixed, then unconstrained joint waypoints that carry
the seed, then the tool's Cartesian goal, seeded with the seed's last row. The example calls
`TrajOptIfoptMotionPlanner` directly rather than a task-composer pipeline: a pipeline would seed
the waypoints itself and re-time the result.

## The seed is a flat output

A unicycle is
[differentially flat](https://claytonwramsey.com/blog/flat-planning/): its position `(x, y)`
over time fixes everything else. Its heading is `θ = atan2(dy/dt, dx/dt)`. Any smooth curve in
`(x, y)` is therefore a motion the base can drive, as long as it does not stop on the way.

The default seed is such a curve: a cubic Hermite curve from the start to an approach pose in
front of the table, tangent to both headings, with the heading read off its derivative. The seed
already almost drives, so TrajOpt only has to bend it around the shelves.

```python title="diff_drive_mobile_manipulator_example.py (seed)"
--8<-- "src/tesseract_robotics/examples/diff_drive_mobile_manipulator_example.py:seed"
```

## With and without the rules

The plan as TrajOpt times it, before retiming. Measured on an Intel i7-10750H (`print_report`'s
"planned" column, one run each):

| | Solve | Sideways slip | Wheel speed | Acceleration | Yaw acceleration |
|---|---|---|---|---|---|
| default | 2.62 s | 1.2e-7 m/s | 0.53 m/s | 0.60 m/s² | 1.50 rad/s² |
| `--holonomic` | 0.66 s | 0.25 m/s | 0.44 m/s | 1.66 m/s² | 0.62 rad/s² |
| limit | | 0 | 1.0 m/s | 0.6 m/s² | 1.5 rad/s² |

Both reach the tool goal without contact. Without the rules TrajOpt treats the base as
three independent joints, with only per-joint speed limits. It starts from the same drivable
seed and still slides the base sideways, and accelerates it past the limit, wherever that
lowers its smoothing cost.

The accelerations that sit on their limit are the start and the stop: the plan speeds up and
slows down as hard as it is allowed to.

## Retiming with TOPP-RA

TrajOpt's waypoints are a fixed `dt` apart, and that `dt` came from a guessed cruising speed.
After the solve, `ToppraParameterization` keeps the waypoints and finds the fastest timing along
them. The path does not change, so neither does anything that depends only on the path: the
base still does not slip, the plan still clears the shelves, and the tool still reaches its
goal.

TOPP-RA limits each joint, and one frame's speed and acceleration. A wheel's speed is neither:
it couples the base's forward speed `v` and yaw rate `ω`, `|v| + |ω| · track / 2 ≤ vmax` at the
faster wheel. In the `(v, ω)` plane that is a diamond, and TOPP-RA can only take a rectangle
inside it. `BASE_SPEED_SHARE` (0.8) places the corner: the speed of `base_footprint`, the point
midway between the wheels, stays within 0.8 m/s, and its yaw rate within the rest of the budget,
0.2 · vmax · 2 / track = 0.70 rad/s. The two add up to the wheel limit, so both wheels stay
within it. Its acceleration, the centripetal part included, stays within the forward limit,
and its yaw acceleration within the yaw limit. The arm keeps the TrajOpt profile's joint
limits.

```python title="diff_drive_mobile_manipulator_example.py (retime)"
--8<-- "src/tesseract_robotics/examples/diff_drive_mobile_manipulator_example.py:retime"
```

| | Duration | Sideways slip | Wheel speed | Acceleration | Yaw acceleration |
|---|---|---|---|---|---|
| as planned, `dt` apart | 8.40 s | 1.2e-7 m/s | 0.53 m/s | 0.60 m/s² | 1.50 rad/s² |
| retimed by TOPP-RA | 5.86 s | 2.0e-7 m/s | 0.90 m/s | 0.59 m/s² | 0.55 rad/s² |
| limit | | 0 | 1.0 m/s | 0.6 m/s² | 1.5 rad/s² |

The retimed plan is 30% shorter. The arm's elbow (`joint_a4`) is at its speed limit during the
reach, and the base is at its speed limit along the arc. The base never reaches 1.0 m/s: on
straight stretches the speed share keeps it to 0.8. A higher share is faster here, 5.65 s at 0.9.
Slip grows with speed, since the same sideways step takes less time, but it stays far below the
tolerance. The retiming takes about 0.4 s.

With `--holonomic` the retimed plan keeps within the acceleration limit, but it still slides:
retiming changes how fast the base moves along the path, not where the path goes.

## The robot

The iiwa's URDF from tesseract_support is read whole, and the base's links and joints are
appended to it: the planar joints, a chassis, two drive wheels and two casters, and a fixed
joint from the chassis to the arm's `base_link`. The SRDF keeps the arm's disabled collision
pairs, adds the pairs of links bolted to the chassis, and defines one group from `world` to
`tool0`.

```python title="diff_drive_mobile_manipulator_example.py (robot)"
--8<-- "src/tesseract_robotics/examples/diff_drive_mobile_manipulator_example.py:robot"
```

TrajOpt-Ifopt plans with a joint group (forward kinematics and Jacobians), so the robot needs
no inverse kinematics plugin, even for the Cartesian goal.

## What it does not do

- **It is local.** TrajOpt improves the seed it is given. A seed on the wrong side of an
  obstacle stays there.
- **The retiming is fastest along this path only, and within stricter limits.** TrajOpt-Ifopt
  has no time variable to minimize, so the path is chosen at a guessed `dt`. TOPP-RA then times
  that path and cannot move it. The speed share and the centripetal acceleration make its limits
  stricter than the wheels'. Putting the wheel limit itself into TOPP-RA would need a constraint
  that the built-in `ToppraParameterization` cannot take.
- **The rules hold between waypoints.** The viewer interpolates joint values linearly between
  waypoints: along a straight chord while the heading turns. Within a step that drifts the
  base sideways by under a millimetre in this plan.
- **The rules are Python.** Each evaluation is vectorized over the trajectory, one call per
  rule. A C++ `ConstraintSet` would remove the round trip.

## Further reading

- Clayton Ramsey, [*Kinodynamic planning shouldn't scare you*](https://claytonwramsey.com/blog/flat-planning/):
  planning in flat outputs with polynomial steering, in sampling-based planners.
- [Low-level SQP](../user-guide/low-level-sqp.md#constraints-in-python): constraints written in
  Python.
- [Python constraints](python-constraints.md): seven single-waypoint rules in a live loop.
