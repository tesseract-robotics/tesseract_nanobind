# tesseract_robotics.time_parameterization

Time parameterization: the algorithms (time-optimal trajectory generation, iterative spline parameterization, constant TCP speed, Ruckig smoothing) and the profiles that configure them in the `TimeParameterization` task composer nodes. `InstructionsTrajectory` is the view of a `CompositeInstruction` the algorithms consume; it raises `StaleTrajectoryError` when the program changed under it. The [Task Composer User Guide](../user-guide/task-composer.md) covers the pipelines that run them.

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
