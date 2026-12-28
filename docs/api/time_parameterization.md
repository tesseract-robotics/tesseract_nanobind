# tesseract_robotics.time_parameterization

Time parameterization: the algorithms (time-optimal trajectory generation, iterative spline parameterization, constant TCP speed, Ruckig smoothing) and the profiles that configure them in the `TimeParameterization` task composer nodes. `InstructionsTrajectory` is the view of a `CompositeInstruction` the algorithms consume; it raises `StaleTrajectoryError` when the program changed under it. The [Task Composer User Guide](../user-guide/task-composer.md) covers the pipelines that run them.

## Motion relative to the workpiece

`ConstantTCPSpeedParameterization` measures the offset tool centre point (TCP)
in `ManipulatorInfo.working_frame`. Set that frame to a link on the part when
a positioner moves the part under the tool.

Give the timer state waypoints with every group joint exactly once, in the same
order throughout. Any consistent permutation works. A missing joint, changed
order or invalid position makes `compute()` return `False` before writing times.
Velocity and acceleration limits must be finite and positive.

The timer measures translation along the chord between consecutive TCP poses.
When one rotary joint moves on the working-frame to TCP chain, its full turn
counts. For example, a wrist moving from −2.9 to +2.9 rad travels 5.8 rad even
when the two endpoint orientations look close. Slides and joints outside the
chain do not contribute to the turn. When several rotary joints move, the timer
uses the shortest rotation between the two poses. If the sum of their absolute
joint changes exceeds π radians, `compute()` returns `False`. Supply intermediate
joint positions to specify that motion.

Each segment takes at least the longer of its translation time and rotation
time at the scaled speed limits. The tightest linear or angular
acceleration bound over all segments sets the ramps of one rest-to-rest profile.
For example, a 1 rad turn at 1 rad/s and 2.5 rad/s² takes 1.4 s, including the
two ramps. Changing only the linear limits cannot shorten that pure turn.

Repeating a waypoint preserves its time, velocity and acceleration. A repeated
final waypoint shares the exact profile duration. To command a dwell, specify
the hold separately.

These bounds apply along the modeled segments. Check the actual interpolation
separately for curved TCP motion, changes of direction at corners and joint
limits. A joint move with a stationary relative TCP has no TCP length to time.
That case, nonfinite joint dynamics and a moving segment whose timestamp fails
to advance all return `False` before any times or derivatives are written.

`RelativeTCPKinematics.build(env, joint_ids, working_frame, tcp_frame, tcp_offset)`
uses the same chain. The offset is a pose in `tcp_frame`. Supply the joint vectors
in `joint_ids` order. Joints outside the chain have zero Jacobian columns. A chain
joint omitted from the list stays at its current value. Rebuild after moving a
parked axis. Keep the environment unchanged during construction and use one
instance per thread.

`calcPose(q)` returns the TCP pose in the working frame. The first three rows of
`calcJacobian(q)` give linear velocity at that point when multiplied by joint
rates. The last three give angular velocity. For acceleration add
`calcJacobianDotQDot(q, q_dot)` to `calcJacobian(q) @ q_ddot`. A wrong vector
length raises `JointVectorSizeError`, a `ValueError` shared with
`RigidBodyDynamics`. A duplicate or missing joint raises `DuplicateGroupJointError`
or `UnknownGroupJointError`. These and the native chain and solver errors derive
from `RelativeTCPKinematicsError`.

[Laser cutting a rotating pipe](../examples/kinematics.md#laser-cutting-a-rotating-pipe)
uses one set of timed joint positions to compare the feed in both frames.

## Rigid-body dynamics

`RigidBodyDynamics` is the Pinocchio model behind the torque limits of `ToppraParameterization`. It gives the joint torques of a planned motion, and what a payload adds to them. Friction is not included.

```python
import numpy as np
from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.common import GeneralResourceLocator
from tesseract_robotics.planning import Robot
from tesseract_robotics.time_parameterization import Payload, RigidBodyDynamics

locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])
env = Robot.from_tesseract_support("abb_irb2400", locator).env
group = env.getJointGroup("manipulator")
load = Payload(link="tool0", mass=5.0, center_of_mass=[0.0, 0.0, 0.1])
dynamics = RigidBodyDynamics(
    env.getSceneGraph(), env.getState(), group.getJointIds(), group.getBaseLinkId(), [load]
)
q, v, a = np.zeros(6), np.full(6, 0.5), np.full(6, 1.0)
holding = dynamics.gravity(q)                # torques that hold the pose [Nm]
moving = dynamics.inverseDynamics(q, v, a)   # torques that produce the motion [Nm]
dtau_dq, dtau_dv, dtau_da = dynamics.inverseDynamicsDerivatives(q, v, a)
```

The link inertias come from the URDF; a link without an `<inertial>` element has no mass. `q`, `v` and `a` follow the order of `joint_ids`; a vector of another length raises `JointVectorSizeError`, a `ValueError`.

Each derivative has one row per joint effort and one column per input joint, both in
`dynamics.getJointIds()` order. `dtau_da` is the full symmetric joint inertia matrix.
The matrices remain valid across subsequent calls. [JointTorque](../user-guide/low-level-sqp.md#joint-torque-limits-at-fixed-time-steps)
uses them to bound effort while TrajOpt changes the path.

## Reference

::: tesseract_robotics.time_parameterization
