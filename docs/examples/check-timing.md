# Check a timed trajectory

`Robot.check_timing` returns `None` on success and leaves the trajectory and scene
unchanged. This imported move covers one radian from rest to rest. With these
limits the two ramps and cruise need at least 1.4 seconds.

```python
from dataclasses import replace

import numpy as np

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.common import GeneralResourceLocator
from tesseract_robotics.planning import (
    JointRateLimits, Robot, TCPLimits, TimingViolation, TrajectoryPoint,
)

locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])
robot = Robot.from_tesseract_support("abb_irb2400", locator)
limits = {"joint_1": JointRateLimits("rad", velocity=1, acceleration=2.5)}
start = TrajectoryPoint(["joint_1"], np.zeros(1), velocities=np.zeros(1), time=0)
end = replace(start, positions=np.ones(1), time=1.4)
robot.check_timing([start, end], limits)
frame = robot.get_manipulator_info("manipulator", "tool0", "base_link")
robot.check_timing([start, end], limits, tcp=TCPLimits(frame, angular_speed_rad_s=1))
try:
    robot.check_timing([start, replace(end, time=1.2)], limits)
except TimingViolation as error:
    print(error)
```

## What a successful check means

Times are nonnegative seconds and must never decrease. Supply at least two
distinct instants and positive speed and acceleration limits on every named axis.
Use `"rad"` for rotary axes and `"m"` for slides. The checker aligns positions and
any supplied velocities and accelerations by joint name at each sample. It uses
the limits you passed. It does not impose extra limits from the robot model.

- **Segment boundaries.** Two segments can share a moving state at the same
  instant. For times `[0, 1, 1, 2]` the two samples at 1 s must agree exactly
  on named positions, velocities and accelerations. A missing derivative differs
  from a supplied zero. The checker uses one instant for the bounds across the
  boundary and keeps the original sample indices in diagnostics.
- **Samples.** Supplied velocities and accelerations must respect the caps.
  Equal joint configurations over a positive interval denote a stationary dwell with
  zero endpoint velocities and accelerations. Those samples also establish
  rest for the TCP checks. The time available to move excludes the wait.
  Elsewhere, omitted derivatives are unknown.
- **Intervals.** Displacement divided by elapsed time bounds the required
  peak speed from below. For three consecutive positions, the difference
  between the two mean velocities divided by the time between interval
  midpoints bounds the required peak acceleration. Both tests run even
  when the reported derivatives are zero.
- **Known endpoint velocities.** A speed cap alone cannot tell whether there
  is enough time to accelerate and brake. The checker integrates the fastest
  permitted ramps in each direction. For the example above, the two ramps
  cover 0.4 rad in 0.8 s. The remaining 0.6 rad takes at least 0.6 s.

These are necessary conditions. Passing does not establish that a particular
interpolant respects every limit between samples or that hardware can execute
the motion. Requesting `continuous=True` raises `UnsupportedTimingError`.

## Relative TCP motion

Use `tcp_offset=` on `get_manipulator_info` to specify a named tool or a
transform. The checker computes the offset point relative to the working
frame, holding omitted axes at their current positions. Keep the environment
unchanged during the check. To inspect the poses, use
[`Robot.tcp_path`](tcp-path.md) with the same frames, tool and joint group.

Translation chords bound travel from below. With one active rotary joint on
the relative chain, the angular bound uses its unwrapped displacement. A turn
from −2.9 to +2.9 rad therefore needs at least 5.8 s at 1 rad/s. The angular
acceleration check keeps the direction of both endpoint velocities. For example,
starting and ending at −0.4 rad/s with a 2 rad/s² cap, the fastest possible
reversal reaches +0.6 rad/s halfway through a one-second interval. The net
turn can be at most +0.1 rad. With multiple rotary joints, rotations can
cancel. The shortest angle between orientations gives a weaker bound and
can miss whole turns.

`acceleration_m_s2` limits the full linear acceleration, including normal
acceleration. It needs three positions or an endpoint velocity. Given both
endpoint velocities, the checker projects them onto the chord and bounds
progress and braking in that direction. A sideways velocity contributes no
progress. When the endpoints coincide, the checker bounds braking along
the mean of the two velocities. If you supply an acceleration sample,
also supply its velocity for the changing Jacobian.

`feed_acceleration_m_s2` limits the change in speed along the path. At rest
the checker uses the one-sided magnitude. For example, a TCP circling at
0.5 m/s on a 0.25 m radius has zero feed acceleration and 1 m/s² of normal
acceleration. Feed and angular acceleration checks require both derivatives
at every sample outside a stationary dwell and also check the available ramp time.
