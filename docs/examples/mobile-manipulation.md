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
make it drive:

- `DiffDriveNoSlip`: between neighbouring waypoints the base moves along its mean heading,
  `dx sin θm − dy cos θm = 0`. Every constant-curvature arc satisfies it exactly.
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

- **TrajOpt keeps OMPL's route.** It is local, so if the OMPL seed picks a long way round, the final plan goes
  the long way too.
