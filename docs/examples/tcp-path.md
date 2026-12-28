# Inspect the laser path in the pipe frame

Watch the chuck rock back and forth as the ABB arm travels along the pipe.
Orbit the cell to look down the beam. The laser pierces the steel, goes dark,
then traces the rim until the cutout drops away.

--8<-- "docs/demos/players/pipe_cut_example.html"

At the top of each circle, the arm reverses direction. For an instant the focus
stands still in the cell and moves at **80 mm/s** relative to the steel.
[See how the seven axes work together](kinematics.md#laser-cutting-a-rotating-pipe).

## Measure the rim

In the pipe frame the laser traces a circle when viewed along each hole's axis. Use
`robot.tcp_path(program, result.trajectory)` to measure a plan in its working
frame. The query returns one pose per input state, in order, with the original
time in seconds or `None`.

This headless example adapts the pipe example's joint samples to
`TrajectoryPoint` and places the laser focus along the tool's local Z axis.
It checks both the projected hole radius and the distance to the pipe axis.

```python
import numpy as np

from tesseract_robotics.examples.pipe_cut_example import build_cell, plan
from tesseract_robotics.examples.pipe_cut_geometry import (
    CENTRES, FOCAL_LENGTH, HOLE_RADIUS, TUBE_RADIUS,
)
from tesseract_robotics.planning import MotionProgram, Pose, Robot, TrajectoryPoint

robot = Robot(build_cell())
motion, cuts = plan(robot.env)
program = MotionProgram(
    "cut", "tool0", "pipe", tcp_offset=Pose.from_xyz(0, 0, FOCAL_LENGTH)
)
states = [
    TrajectoryPoint(list(motion.joint_names), q, time=float(t))
    for q, t in zip(motion.positions, motion.times_s, strict=True)
]
path = robot.tcp_path(program, states)

# One micrometre covers the pipe example's inverse/forward kinematics round trip.
POSITION_TOL_M = 1e-6
for centre, cut in zip(CENTRES, cuts, strict=True):
    rim = path.points[cut.rim : cut.end + 1]
    x, y, z = np.stack([point.pose.translation for point in rim]).T
    np.testing.assert_allclose(np.hypot(x, y - centre), HOLE_RADIUS, rtol=0, atol=POSITION_TOL_M)
    np.testing.assert_allclose(np.hypot(x, z), TUBE_RADIUS, rtol=0, atol=POSITION_TOL_M)
    print(path.working_frame.name(), centre, "m", len(rim), "samples")
```

Each state must name every joint of the program's group exactly once. Column
order can vary. Positions use radians for revolute joints and metres for
prismatic joints. The query captures axes outside the group at their current
values once per call. Keep the environment unchanged during the call and
query again after moving a parked axis.

`path.tcp_offset` is the resolved transform from `path.tcp_frame` to the tool.
For a named offset, `path.tcp_offset_name` also records the requested name.
For timed samples, [check joint and TCP rates](check-timing.md) on the
original trajectory with the same working frame and tool.
