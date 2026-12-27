"""Plan one problem on each collision backend: Bullet, FCL and Coal.

The wheel ships three collision backends, and the plugin config of the shipped robots names
their contact managers. A planner takes the environment's active managers, so a backend is
chosen with two calls on the environment:

```python
env.setActiveDiscreteContactManager("CoalDiscreteBVHManager")
env.setActiveContinuousContactManager("CoalCastBVHManager")
```

The example plans the glass-upright problem (glass_upright_example.py: a KUKA iiwa swings its
tool past a sphere, orientation held, with TrajOpt) once per backend, then has every backend
check every path.

1. Activate the backend's managers on a fresh environment. FCL has no continuous manager, so
   Bullet's stays active beside FCL's discrete one.
2. Plan with `TrajOptPipeline`. The UPRIGHT profile's collision terms use the `DISCRETE`
   evaluator, which reads the active discrete manager.
3. Compare each path with Bullet's, and check each path on the managers of every backend.

The paths differ slightly with each backend's distance arithmetic. At a 0.01 rad joint-space
step, neither the interpolated states nor the endpoint casts report contact. A rotating link
can leave a cast, so clearance between the checked states remains unresolved.

Related Examples:
    - glass_upright_example.py - the same problem on the default managers, with the viewer
    - contact_managers_example.py - the managers and their plugin config, without a planner
    - trajectory_collision_example.py - `checkTrajectory` and its results
"""

from __future__ import annotations

import sys
from typing import Any

import numpy as np

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.collision import (
    CollisionCheckConfig,
    CollisionEvaluatorType,
    ContactRequest,
    ContactTestType,
)
from tesseract_robotics.common import GeneralResourceLocator
from tesseract_robotics.environment import checkTrajectory
from tesseract_robotics.examples.failures import require_success
from tesseract_robotics.examples.glass_upright_example import (
    END_JOINTS_RAD,
    SPHERE_RADIUS_M,
    SPHERE_XYZ_M,
    START_JOINTS_RAD,
)
from tesseract_robotics.planning import (
    MotionProgram,
    PlanningResult,
    Pose,
    Robot,
    StateTarget,
    TaskComposer,
    create_obstacle,
    sphere,
)
from tesseract_robotics.planning.profiles import create_trajopt_upright_profiles

GROUP = "manipulator"
PROFILE = "UPRIGHT"
PIPELINE = "TrajOptPipeline"
# Each backend's managers in the shipped plugin config, (discrete, continuous). FCL has no
# continuous manager.
BACKENDS: dict[str, tuple[str, str | None]] = {
    "Bullet": ("BulletDiscreteBVHManager", "BulletCastBVHManager"),
    "FCL": ("FCLDiscreteBVHManager", None),
    "Coal": ("CoalDiscreteBVHManager", "CoalCastBVHManager"),
}
# The backend the other paths are compared with: its managers are the config's defaults.
REFERENCE_BACKEND = "Bullet"
# Joint-space step shared with tests/planning_validity.py. Tool travel also depends on the
# active axes and lever arms.
CHECK_RESOLUTION_RAD = 0.01


class ContactManagerNotRegisteredError(LookupError):
    """The environment's plugin config does not name the contact manager."""


def _robot() -> Robot:
    robot = Robot.from_tesseract_support(
        "lbr_iiwa_14_r820", GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    )
    create_obstacle(
        robot,
        name="sphere_attached",
        geometry=sphere(SPHERE_RADIUS_M),
        transform=Pose.from_xyz(*SPHERE_XYZ_M),
    )
    return robot


def _activate(robot: Robot, backend: str) -> tuple[str, str]:
    """Activate a backend's managers; return the names the environment then hands out."""
    # --8<-- [start:activate]
    discrete, continuous = BACKENDS[backend]
    if not robot.env.setActiveDiscreteContactManager(discrete):
        raise ContactManagerNotRegisteredError(discrete)
    if continuous is not None and not robot.env.setActiveContinuousContactManager(continuous):
        raise ContactManagerNotRegisteredError(continuous)
    # --8<-- [end:activate]
    return (
        robot.env.getDiscreteContactManager().getName(),
        robot.env.getContinuousContactManager().getName(),
    )


def _plan(robot: Robot, composer: TaskComposer) -> PlanningResult:
    joint_names = robot.get_joint_names(GROUP)
    start, end = np.array(START_JOINTS_RAD), np.array(END_JOINTS_RAD)
    robot.set_joints(start, joint_names=joint_names)
    program = (
        MotionProgram(GROUP, tcp_frame="tool0", working_frame="base_link", profile=PROFILE)
        .set_joint_names(joint_names)
        .linear_to(StateTarget(start, names=joint_names, profile=PROFILE))
        .linear_to(StateTarget(end, names=joint_names, profile=PROFILE))
    )
    result = composer.plan(
        robot, program, pipeline=PIPELINE, profiles=create_trajopt_upright_profiles()
    )
    return require_success(result, "glass upright")


def _collides(robot: Robot, manager_name: str, path: np.ndarray) -> bool:
    """Whether the interpolated states or casts checked by `manager_name` report contact."""
    # --8<-- [start:check]
    config = CollisionCheckConfig()
    config.longest_valid_segment_length = CHECK_RESOLUTION_RAD
    config.contact_request = ContactRequest(ContactTestType.FIRST)
    group = robot.env.getJointGroup(GROUP)
    if manager_name in {discrete for discrete, _ in BACKENDS.values()}:
        config.type = CollisionEvaluatorType.LVS_DISCRETE
        manager = robot.env.getDiscreteContactManager(manager_name)
    else:
        config.type = CollisionEvaluatorType.LVS_CONTINUOUS
        manager = robot.env.getContinuousContactManager(manager_name)
    contacts, _ = checkTrajectory(manager, group, path, config)
    # --8<-- [end:check]
    return bool(contacts)


def run(*, composer: TaskComposer | None = None) -> dict[str, Any]:
    """Plan the glass-upright problem on each backend and cross-check the paths.

    Args:
        composer: Composer to plan with. Without one, the call builds a composer and loads the
            task composer plugins (seconds); pass one to load them once per process.

    Returns:
        dict with keys:
            - robots: backend -> the Robot it was planned on, its managers still active
            - results: backend -> the PlanningResult
            - active: backend -> (discrete, continuous) manager names active during its plan
            - paths: backend -> the planned joint path, one row per waypoint (rad)
            - difference_rad: backend -> largest joint difference to Bullet's path (rad)
            - collides: (backend of the path, checking manager) -> whether a contact was found

    Raises:
        ContactManagerNotRegisteredError: the environment's plugin config lacks a manager.
        PlanningFailedError: a plan did not succeed.
    """
    if composer is None:
        composer = TaskComposer.from_config()

    robots = {}
    results = {}
    active = {}
    for backend in BACKENDS:
        robots[backend] = _robot()
        active[backend] = _activate(robots[backend], backend)
        results[backend] = _plan(robots[backend], composer)
    paths = {
        backend: np.array([point.positions for point in result.trajectory])
        for backend, result in results.items()
    }

    reference = paths[REFERENCE_BACKEND]
    difference_rad = {
        backend: float(np.abs(path - reference).max()) for backend, path in paths.items()
    }

    checker = _robot()
    managers = [name for pair in BACKENDS.values() for name in pair if name is not None]
    collides = {
        (backend, manager): _collides(checker, manager, path)
        for backend, path in paths.items()
        for manager in managers
    }
    return {
        "robots": robots,
        "results": results,
        "active": active,
        "paths": paths,
        "difference_rad": difference_rad,
        "collides": collides,
    }


def main() -> int:
    results = run()
    for backend, (discrete, continuous) in results["active"].items():
        path = results["paths"][backend]
        print(
            f"{backend}: planned on {discrete} / {continuous}, {len(path)} waypoints, "
            f"largest joint difference to {REFERENCE_BACKEND}'s path "
            f"{results['difference_rad'][backend]:.1e} rad"
        )
    print(
        f"Maximum joint step {CHECK_RESOLUTION_RAD:g} rad "
        "(LVS_DISCRETE for discrete managers, LVS_CONTINUOUS for cast managers)"
    )
    for (backend, manager), hit in results["collides"].items():
        print(f"{backend}'s path checked by {manager}: {'CONTACT' if hit else 'no contact'}")
    return 1 if any(results["collides"].values()) else 0


if __name__ == "__main__":
    sys.exit(main())
