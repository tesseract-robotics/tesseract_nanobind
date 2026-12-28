# Mobile manipulation

A KUKA LBR iiwa 14 on a differential-drive base. OMPL finds the seed trajectory, then
TrajOpt-Ifopt refines the path. Finally, TOPP-RA retimes the plan for a nearly-optimal duration.

--8<-- "docs/demos/players/diff_drive_mobile_manipulator_example.html"

```bash
tesseract_diff_drive_mobile_manipulator_example
```

The robot drives around a crate to a table and reaches its tool over it.

## A differential drive, planned as three joints

The URDF gives the base three joints, `base_x`, `base_y` (prismatic) and `base_theta`
(revolute). On their own they let the base slide sideways, which wheels cannot do. Three
trajectory rules from
[`trajopt_ifopt.python_constraints`](../user-guide/low-level-sqp.md#pytrajectoryconstraint-a-rule-over-the-whole-trajectory)
constrain successive waypoints.

- `DiffDriveNoSlip` constrains the chord between neighbouring base positions to lie along
  their mean heading, `dx sin θm − dy cos θm = 0`. Every constant-curvature arc satisfies
  it exactly.
- `DiffDriveWheelSpeed`: each wheel's rim speed, `(arc ± dθ · track / 2) / dt` with `arc` the
  length of the step's arc, stays under the motors' limit.
- `DiffDriveAcceleration`: forward and yaw accelerations stay bounded, starting and ending at
  rest.

The rules are written at a fixed time step `dt`, chosen from the seed's length at a cruising
speed: the plan's duration is a guess. A Python composite profile adds them to the planner:

```python title="diff_drive_mobile_manipulator_example.py (profile)"
--8<-- "src/tesseract_robotics/examples/diff_drive_mobile_manipulator_example.py:profile"
```

## OMPL seeds TrajOpt

OMPL plans the base's path around the obstacles, but that path may slide the base sideways, so
only its `(x, y)` is kept. A differential drive has a unicycle's kinematics, since its two wheel
speeds set its forward speed and yaw rate one-to-one, and these kinematics are
[differentially flat](https://claytonwramsey.com/blog/flat-planning/): a smooth curve through
those points, with the heading read off its tangent, is a motion the base can drive. That curve
seeds TrajOpt.

## TOPP-RA retimes the plan

After the solve, TOPP-RA (`ToppraParameterization`) keeps the waypoints and finds the fastest
timing along them. This is not quite optimal because a manually defined parameter,
`BASE_SPEED_SHARE`, allocates the speed limit between translation and rotation in a way TOPP-RA
understands.

## Limitations

- **Playback can move sideways.** Before and after retiming, `DriveMetrics` checks wheel
  speeds, forward and yaw accelerations, and lateral speed relative to each step's mean
  heading. The lateral speed limit for this check is 0.001 m/s. The viewer interpolates
  `x`, `y` and yaw linearly. For example, move from
  `(0 m, 0 m, −π/4 rad)` to `(1 m, 0 m, π/4 rad)` in 4 s. The mean heading is zero,
  so the step passes the slip check. At 1 s the base faces −π/8 rad while moving along
  the x axis at 0.25 m/s. Its lateral speed is `0.25 sin(π/8) ≈ 0.096 m/s`.
- **Clearance depends on the path between waypoints.** The zero-margin `LVS_CONTINUOUS`
  check casts between interpolated joint states. A differential-drive base following a
  constant-curvature arc can sweep a different region. Zero reported contacts cannot
  establish clearance along that arc.
- **TrajOpt keeps OMPL's route.** It is local, so if the OMPL seed picks a long way round, the final plan goes
  the long way too.
