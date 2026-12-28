# Tesseract Robotics for Python

[![A rail-mounted robot places a car seat through a car's door opening. Click to play the demo in your browser.](https://tesseract-robotics.github.io/tesseract_nanobind/demos/posters/car_seat_example.png)](https://tesseract-robotics.github.io/tesseract_nanobind/#play)

[![PyPI](https://img.shields.io/pypi/v/tesseract-robotics-nanobind.svg)](https://pypi.org/project/tesseract-robotics-nanobind/)
[![Python](https://img.shields.io/badge/python-3.12%20|%203.13%20|%203.14%20|%203.15-blue.svg)](https://github.com/tesseract-robotics/tesseract_nanobind)
[![Wheels](https://github.com/tesseract-robotics/tesseract_nanobind/actions/workflows/wheels.yml/badge.svg)](https://github.com/tesseract-robotics/tesseract_nanobind/actions/workflows/wheels.yml)
[![Documentation](https://img.shields.io/badge/docs-online-brightgreen.svg)](https://tesseract-robotics.github.io/tesseract_nanobind/)
[![license - Apache 2.0](https://img.shields.io/:license-Apache%202.0-yellowgreen.svg)](https://opensource.org/licenses/Apache-2.0)

Plan robot motion in Python with [Tesseract](https://github.com/tesseract-robotics/tesseract).
Pass an entire trajectory to its C++ solvers in one NumPy call.

| Batched API | Work per call | Python batch | Direct C++ |
| --- | --- | ---: | ---: |
| `calcFwdKin_each` | 1 million tool poses | **0.625 s** | 0.587 s |
| `calcJacobian_each` | 1 million 6 × 6 Jacobians | **0.820 s** | 0.802 s |
| `calcInvKin_each` | 1 million poses → 2,815,486 solutions | **1.627 s** | 1.385 s |
| `apply_points` | 1 million 3D points | **0.0033 s** | 0.0028 s |
| `contactTest_each` | 256 discrete states, 8 moving objects | **0.000715 s** | 0.000699 s |
| `contactTest_each` | 256 continuous sweeps, 8 moving objects | **0.00478 s** | 0.00474 s |

Medians of 24 calls on one Apple M1 Max thread, with ABB IRB 2400 kinematics and Bullet collision checks.
[All 52 benchmarks, including planning and distance fields, with raw timings](https://tesseract-robotics.github.io/tesseract_nanobind/user-guide/batch-benchmarks/).

Combine KDL, OPW or UR kinematics with Bullet, FCL or Coal collision checking.
Plan with OMPL, Descartes or TrajOpt, including TrajOpt-Ifopt with PIQP. Time the path
with TOTG, ISP, constant tool speed, Ruckig or TOPP-RA with joint torque limits.

## Installation

The [PyPI package](https://pypi.org/project/tesseract-robotics-nanobind/) installs the C++ libraries,
example robots and meshes. Start a [Pixi](https://pixi.sh/) workspace and run a complete planning check.

```bash
pixi init robot-demo
cd robot-demo
pixi add "python=3.12"
pixi add --pypi tesseract-robotics-nanobind
pixi run tesseract_nanobind_selftest
```

[Prebuilt wheels](https://tesseract-robotics.github.io/tesseract_nanobind/getting-started/installation/) cover CPython 3.12–3.15 on
Linux (x86-64 and Arm64, glibc 2.39+), macOS 12+ on Apple silicon and Windows x86-64.

## Examples

[Play the car seat demo](https://tesseract-robotics.github.io/tesseract_nanobind/#play) or run `pixi run tesseract_car_seat_example`.
A seven-axis arm on a rail picks up a seat. At the grasp, the seat becomes part of the robot's
collision geometry. Now the planner has to fit **both the arm and the seat** through the door.

**How can a laser stand still and cut at 80 mm/s?** The arm reverses direction while a chuck
turns the pipe. At that instant the laser spot is stationary in the cell and still moving
across the steel. [Inspect the path in the pipe frame](https://tesseract-robotics.github.io/tesseract_nanobind/examples/tcp-path/).

[![ABB laser cutting seen in the cell frame at 0 mm/s and the rotating pipe frame at 80 mm/s](https://tesseract-robotics.github.io/tesseract_nanobind/assets/tube-cutting.png)](https://tesseract-robotics.github.io/tesseract_nanobind/examples/kinematics/#laser-cutting-a-rotating-pipe)

[Write constraints in Python](https://tesseract-robotics.github.io/tesseract_nanobind/examples/python-constraints/) · [Replan around a moving obstacle](https://tesseract-robotics.github.io/tesseract_nanobind/examples/online-planning/) · [Coordinate nine axes](https://tesseract-robotics.github.io/tesseract_nanobind/examples/planning/#9-dof-with-external-axis-puzzle-piece) · [Browse the gallery](https://tesseract-robotics.github.io/tesseract_nanobind/examples/)

## Quick Start

Move an ABB IRB 2400 from zero joint angles to a tool-down pose. Open the printed URL
to play the trajectory and orbit the robot.

```python
from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.common import GeneralResourceLocator
from tesseract_robotics.planning import (
    CartesianTarget, JointTarget, MotionProgram, Pose, Robot, plan_freespace,
)
from tesseract_robotics.viewer import TesseractViewer

locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])
robot = Robot.from_tesseract_support("abb_irb2400", locator)

# All-zero joints (rad) to a tool-down pose of tool0 in base_link: metres, [qx, qy, qz, qw]
program = (
    MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link")
    .move_to(JointTarget([0.0] * 6))
    .move_to(CartesianTarget(Pose.from_xyz_quat(0.8, -0.2, 0.8, 0.0, -1.0, 0.0, 0.0)))
)
result = plan_freespace(robot, program)
assert result.successful, result.message

with TesseractViewer() as viewer:
    viewer.update_environment(robot.env)
    viewer.update_trajectory(result.raw_results)
    print(f"{len(result.trajectory)} states over {result.trajectory[-1].time:.2f} seconds")
    input(f"Open {viewer.url} in your browser. Press Enter here to quit.")
```

### Inspect every waypoint in three calls

How many joint configurations can put the tool at each pose along the path? Use the
trajectory above as a NumPy array. Each call releases the GIL while C++ processes the array.

```python
import numpy as np

arm = robot.env.getKinematicGroup("manipulator")
q = result.to_numpy()
assert result.trajectory[0].joint_names == [joint.name() for joint in arm.getJointIds()]

poses = arm.calcFwdKin_each(q, ["tool0"])[:, 0]
jacobians = arm.calcJacobian_each(q, "tool0")
solutions, offsets = arm.calcInvKin_each(poses, "base_link", "tool0", q)

print(poses[-1, :3, 3].round(3))  # Final tool position in base_link, metres
print(np.diff(offsets))           # IK solution count at each pose
```

The tool ends at `[0.8, -0.2, 0.8]` metres. On this run, the IK solution count dropped
from four to two along the path. Read the joint configurations for pose `i` with
`solutions[offsets[i]:offsets[i + 1]]`. Unreachable poses get an empty slice. [Explore the batched API](https://tesseract-robotics.github.io/tesseract_nanobind/user-guide/batched/).

`plan_freespace` checks collisions at the sampled states. Motion between samples remains
unchecked. Even a continuous cast can miss a rotating link's arc.
[Choose a collision evaluator](https://tesseract-robotics.github.io/tesseract_nanobind/user-guide/collision/#discrete-continuous-and-lvs-checks).

## From one move to a workcell

- [Compare candidate programs](https://tesseract-robotics.github.io/tesseract_nanobind/user-guide/task-composer/#plan-independent-candidates) with `TaskComposer.plan_each()`. Each program keeps its trajectory and diagnostics in input order.
- [Find contacts](https://tesseract-robotics.github.io/tesseract_nanobind/user-guide/collision/#check-independent-joint-states) with `Robot.contacts_each()` for joint configurations or `contactTest_each()` for discrete poses and independent sweeps.
- [Check joint and tool speeds](https://tesseract-robotics.github.io/tesseract_nanobind/examples/check-timing/) and [write controller programs](https://tesseract-robotics.github.io/tesseract_nanobind/user-guide/emitters/) in ABB RAPID, KUKA KRL, Fanuc LS, Yaskawa INFORM or URScript. The emitters translate authored targets. They cannot reproduce a planner's sampled path, timing or blending.

The pipe demo, batch planning, batch contacts and timing checks require a [source build](https://tesseract-robotics.github.io/tesseract_nanobind/developer/)
until the next release after `0.36.0.1`. The Quick Start runs on `0.36.0.1`.

## Documentation

[User guide](https://tesseract-robotics.github.io/tesseract_nanobind/user-guide/planning/) · [API reference](https://tesseract-robotics.github.io/tesseract_nanobind/api/) · [Migration guide](https://tesseract-robotics.github.io/tesseract_nanobind/changes-0.36/) · [Breaking changes](https://tesseract-robotics.github.io/tesseract_nanobind/breaking-changes/)

CI tests installed wheels on Linux, macOS and Windows. The [binding audit](https://tesseract-robotics.github.io/tesseract_nanobind/developer/binding-api-audit/)
compares Python coverage with the C++ headers. In `0.A.B.C`, `A.B` identifies the Tesseract series and
`C` the Python patch. The [0.36 series](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/CHANGELOG.md) includes upstream changes still under review.

## Development

[Build from source, run tests and package wheels](https://tesseract-robotics.github.io/tesseract_nanobind/developer/) · [Browse the benchmarks](https://github.com/tesseract-robotics/tesseract_nanobind/tree/main/tests/benchmarks)

## Acknowledgments

These nanobind bindings build on the [original SWIG bindings](https://github.com/tesseract-robotics/tesseract_python)
by [John Wason](https://github.com/johnwason) and the [Tesseract Robotics team](https://github.com/tesseract-robotics).

## License

[Apache 2.0](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/LICENSE) · [Attribution notices](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/NOTICE)

## ROS 2

Run `pixi run rviz pick_and_place` in a checkout or [download the ABB MCAP demo](https://tesseract-robotics.github.io/tesseract_nanobind/assets/rviz/abb-demo.zip)
and [replay it in stock RViz](https://tesseract-robotics.github.io/tesseract_nanobind/examples/rviz/#share-a-recording) without installing Tesseract.
Export your own portable recording with `pixi run rviz pick_and_place --export pick-demo`.
Send the whole folder, including meshes and camera settings.

[34 RViz views and interactive replanning](https://tesseract-robotics.github.io/tesseract_nanobind/examples/rviz/) · [Jazzy action example with a C++ client](https://github.com/tesseract-robotics/tesseract_nanobind/tree/main/examples/ros2_preview).
ROS 2 lives in a separate Pixi environment. The Python package has no ROS dependency.
