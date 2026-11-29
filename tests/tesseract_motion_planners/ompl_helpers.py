"""Scene and request helpers shared by the OMPL binding tests (#362).

Scene: the KUKA IIWA sweep around the sphere of `freespace_hybrid_example.py`.
"""

import json
import subprocess
import sys
from collections.abc import Sequence
from pathlib import Path

import numpy as np
import pytest

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.command_language import (
    CompositeInstruction,
    MoveInstruction,
    MoveInstructionPoly,
    MoveInstructionType,
    ProfileDictionary,
    StateWaypoint,
    StateWaypointPoly,
)
from tesseract_robotics.common import GeneralResourceLocator, ManipulatorInfo
from tesseract_robotics.motion_planners import PlannerRequest
from tesseract_robotics.motion_planners_ompl import (
    OMPLRealVectorMoveProfile,
    RRTConnectConfigurator,
)
from tesseract_robotics.planning import Pose, Robot, create_obstacle, sphere

OMPL_NAMESPACE = "OMPLMotionPlannerTask"
PROFILE = "FREESPACE"

# freespace_hybrid_example.py (from the C++ example): joint_a1 -0.4 -> 0.4 rad around a
# 0.15 m sphere at (0.5, 0, 0.55).
JOINT_START = np.array([-0.4, 0.2762, 0.0, -1.3348, 0.0, 1.4959, 0.0])
JOINT_END = np.array([0.4, 0.2762, 0.0, -1.3348, 0.0, 1.4959, 0.0])
SPHERE_RADIUS_M = 0.15
SPHERE_CENTER = (0.5, 0.0, 0.55)
PLANNER_RANGE = 0.01  # the C++ example's RRTConnect range (rad)

# No solution-count exit: only the objective or the time cap ends the optimize loop.
UNREACHABLE_MAX_SOLUTIONS = 1_000_000

# The checkout's root: a child process imports `tests.…` from here.
REPO_ROOT = Path(__file__).resolve().parents[2]
# s; hang guard, not a timing assertion. 20x the longest planning_time a child is given (the
# 30 s of test_ompl_termination.GENEROUS_PLANNING_TIME_S), so load and setup can't reach it.
CHILD_WATCHDOG_S = 600.0


class ChildProcessHungError(RuntimeError):
    """A `run_child` process outlived its watchdog. Holds what it wrote before it was killed.

    Attributes:
        stdout: The child's stdout so far.
        stderr: The child's stderr so far.
    """

    def __init__(self, timeout_s: float, stdout: str, stderr: str):
        super().__init__(
            f"child still running after {timeout_s} s\nstdout: {stdout}\nstderr: {stderr}"
        )
        self.stdout = stdout
        self.stderr = stderr


def _captured_text(output: bytes | str | None) -> str:
    """Partial output of a timed-out child: `TimeoutExpired` holds bytes even in text mode."""
    if output is None:
        return ""
    return output.decode(errors="replace") if isinstance(output, bytes) else output


def sphere_scene() -> tuple[Robot, list[str]]:
    """The IIWA at `JOINT_START` with the sphere, and the manipulator's joint names."""
    robot = Robot.from_tesseract_support(
        "lbr_iiwa_14_r820", GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    )
    create_obstacle(
        robot, "sphere_attached", sphere(SPHERE_RADIUS_M), Pose.from_xyz(*SPHERE_CENTER)
    )
    joint_names = robot.get_joint_names("manipulator")
    robot.set_joints(JOINT_START, joint_names=joint_names)
    return robot, joint_names


@pytest.fixture(scope="module")
def iiwa_sphere_env():
    robot, joint_names = sphere_scene()
    return robot.env, joint_names


def _request(
    env,
    joint_names,
    profile: OMPLRealVectorMoveProfile,
    waypoints: Sequence[np.ndarray] = (JOINT_START, JOINT_END),
) -> PlannerRequest:
    manip_info = ManipulatorInfo()
    manip_info.manipulator = "manipulator"
    manip_info.tcp_frame = "tool0"
    manip_info.working_frame = "base_link"
    program = CompositeInstruction(PROFILE)
    program.setManipulatorInfo(manip_info)
    for joints in waypoints:
        wp = StateWaypointPoly(StateWaypoint(joint_names, joints))
        program.push_back(
            MoveInstructionPoly(MoveInstruction(wp, MoveInstructionType.FREESPACE, PROFILE))
        )
    profiles = ProfileDictionary()
    profiles.addProfile(OMPL_NAMESPACE, PROFILE, profile)
    request = PlannerRequest()
    request.instructions = program
    request.env = env
    request.profiles = profiles
    return request


def _configure(profile: OMPLRealVectorMoveProfile, planning_time_s: float) -> None:
    rrt = RRTConnectConfigurator()
    rrt.range = PLANNER_RANGE
    profile.solver_config.planners = [rrt, RRTConnectConfigurator()]
    profile.solver_config.planning_time = planning_time_s
    profile.solver_config.optimize = True
    profile.solver_config.max_solutions = UNREACHABLE_MAX_SOLUTIONS


def run_child(
    module: str, function: str, *args: object, timeout_s: float = CHILD_WATCHDOG_S
) -> dict:
    """Call `module.function(*args)` in a fresh process and return the dict it returns.

    `RNG_setSeed` must run before planning starts in a process, and xdist workers reuse
    theirs, so a seeded plan runs here.

    Args:
        module: Dotted name of the module holding the function, importable from `REPO_ROOT`.
        function: The function's name; it takes `args` and returns a JSON-serializable dict.
        *args: Its arguments; their reprs must evaluate back to them.
        timeout_s: The hang guard (s).

    Returns:
        What the function returned. Its JSON is the child's last stdout line, since the C++
        loggers write to stdout as well.

    Raises:
        ChildProcessHungError: The child outlived `timeout_s`; it has been killed.
    """
    code = (
        f"import json; from {module} import {function}; "
        f"print(); print(json.dumps({function}(*{args!r})))"
    )
    try:
        proc = subprocess.run(
            [sys.executable, "-c", code],
            cwd=REPO_ROOT,
            capture_output=True,
            text=True,
            check=False,
            timeout=timeout_s,
        )
    except subprocess.TimeoutExpired as expired:
        raise ChildProcessHungError(
            timeout_s, _captured_text(expired.stdout), _captured_text(expired.stderr)
        ) from expired
    assert proc.returncode == 0, f"stdout: {proc.stdout}\nstderr: {proc.stderr}"
    return json.loads(proc.stdout.strip().splitlines()[-1])
