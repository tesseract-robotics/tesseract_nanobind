"""Cut five round openings in a tube by synchronising an ABB IRB 2400 and a chuck.

The arm feeds along the tube. The positioner supplies the transverse motion.
Viewed along each hole's axis, the laser traces a circle on the curved wall.
"""

from __future__ import annotations

import argparse
import math
import sys
from typing import NewType, get_args

import numpy as np
from numpy.typing import NDArray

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
from tesseract_robotics.common import GeneralResourceLocator, Isometry3d, LinkId, ManipulatorInfo
from tesseract_robotics.environment import AddKinematicsInformationCommand, Environment
from tesseract_robotics.examples.failures import TimeParameterizationFailedError
from tesseract_robotics.examples.pipe_cut_geometry import (
    CENTRES,
    FOCAL_LENGTH,
    HOLE_RADIUS,
    PITCH,
    TUBE_RADIUS,
    Metres,
)
from tesseract_robotics.examples.pipe_cut_viewer import Cut, CutViewer, View
from tesseract_robotics.kinematics import KinGroupIKInput
from tesseract_robotics.planning import Robot
from tesseract_robotics.planning.errors import EnvironmentCommandError, IKNoSolutionError
from tesseract_robotics.scene_graph import Joint, JointLimits, JointType, Link
from tesseract_robotics.srdf import KinematicsInformation
from tesseract_robotics.time_parameterization import (
    ConstantTCPSpeedParameterization,
    ConstantTCPSpeedParameterizationCompositeProfile,
    InstructionsTrajectory,
)
from tesseract_robotics.viewer import Trajectory

Seconds = NewType("Seconds", float)
MetresPerSecond = NewType("MetresPerSecond", float)
MetresPerSecondSquared = NewType("MetresPerSecondSquared", float)
FEED = MetresPerSecond(0.080)
RAMP = MetresPerSecondSquared(0.40)
# 2.5 degree steps keep chord sag below 10 micrometres on the 38 mm circle.
SEGMENTS = 144
LEAD_RADIUS = Metres(0.012)
# A half-turn on a 12 mm radius starts 24 mm inside the rim.
INSET = Metres(2 * LEAD_RADIUS)
# Slow enough to see the two ignitions. These are illustrative playback times.
PULSE = Seconds(0.30)
DARK = Seconds(0.30)
CHUCK_SPEED = 1.0
CHUCK_ACCELERATION = 5.0
TRANSFER = Seconds(1.25)
RETURN = Seconds(2.50)
LIFT = Metres(0.06)
TRANSFER_STEPS = 48
CELL, PIPE, FOCUS = LinkId("base_link"), LinkId("pipe"), LinkId("focus")
# Shoulder and elbow pitch plus the wrist pitch turn tool0's Z straight down.
PARK_RAD = [0.0, 0.30, 0.10, 0.0, math.pi / 2 - 0.40, 0.0]


def build_cell() -> Environment:
    """Locate a horizontal chuck one tube radius below the initial laser focus."""
    locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    robot = Robot.from_tesseract_support("abb_irb2400", locator)
    env = robot.env
    arm_ids = env.getJointGroup("manipulator").getJointIds()
    env.setState(arm_ids, PARK_RAD)
    mount = Joint("optics")
    mount.type = JointType.FIXED
    mount.parent_link_id, mount.child_link_id = "tool0", FOCUS
    mount.parent_to_joint_origin_transform = Isometry3d.Identity().translate([0, 0, FOCAL_LENGTH])
    robot.add_link(Link(FOCUS.name()), mount)

    tip = env.getState().link_transforms[FOCUS.name()].translation
    chuck = Joint("chuck")
    chuck.type = JointType.REVOLUTE
    chuck.parent_link_id, chuck.child_link_id = CELL, PIPE
    chuck.axis = [0, 1, 0]
    chuck.parent_to_joint_origin_transform = Isometry3d.Identity().translate(
        tip - [0, 0, TUBE_RADIUS]
    )
    # Kinematic model only, with one radian/s available on the positioner.
    chuck.limits = JointLimits(-math.pi, math.pi, 0.0, CHUCK_SPEED, CHUCK_ACCELERATION, 0.0)
    robot.add_link(Link(PIPE.name()), chuck)
    groups = KinematicsInformation()
    groups.addJointGroup("cut", [*arm_ids, chuck.getId()])
    if not env.applyCommand(AddKinematicsInformationCommand(groups)):
        raise EnvironmentCommandError("Could not register the arm and chuck")
    return env


def cut_times(env: Environment, positions: NDArray[np.float64]) -> NDArray[np.float64]:
    """Time the lead-in and full circle as a single pass in the rotating frame."""
    # --8<-- [start:timer]
    ids = env.getJointGroup("cut").getJointIds()
    program = CompositeInstruction("DEFAULT")
    program.setManipulatorInfo(ManipulatorInfo("cut", PIPE, FOCUS))
    for q in positions:
        state = StateWaypointPoly(StateWaypoint(ids, np.asarray(q)))
        move = MoveInstruction(state, MoveInstructionType.FREESPACE, "DEFAULT")
        program.push_back(MoveInstructionPoly(move))

    timer = ConstantTCPSpeedParameterization()
    # Angular limits exceed the rates needed for this feed at the tube radius.
    limits = ConstantTCPSpeedParameterizationCompositeProfile(
        FEED, CHUCK_SPEED, RAMP, CHUCK_ACCELERATION
    )
    profiles = ProfileDictionary()
    profiles.addProfile(timer.getName(), "DEFAULT", limits)
    if not timer.compute(program, env, profiles):
        raise TimeParameterizationFailedError("Could not time the laser contour")
    timed = InstructionsTrajectory(program)
    return np.array([timed.getTimeFromStart(i) for i in range(timed.size())])
    # --8<-- [end:timer]


def plan(env: Environment) -> tuple[Trajectory, tuple[Cut, ...]]:
    """Return the seven-axis path and the event indices for each hole."""
    arm = env.getKinematicGroup("manipulator")
    tool = arm.calcFwdKin(PARK_RAD)["tool0"]
    seed = np.array(PARK_RAD)
    ids = [joint.name() for joint in env.getJointGroup("cut").getJointIds()]
    columns = [joint.name() for joint in arm.getJointIds()] + ["chuck"]
    order = [columns.index(name) for name in ids]

    def solve(y: float, z: float, angle: float) -> NDArray[np.float64]:
        nonlocal seed
        target = Isometry3d(tool).pretranslate([0, y, z])
        solutions = arm.calcInvKin(KinGroupIKInput(target, CELL, "tool0"), seed)
        if not solutions:
            raise IKNoSolutionError(f"Unreachable laser position at y={y} m and lift={z} m")
        seed = min(solutions, key=lambda q: float(np.linalg.norm(q - seed)))
        return np.append(seed, angle)[order]

    positions: list[NDArray[np.float64]] = []
    times: list[float] = []
    cuts = []
    # --8<-- [start:circle]
    # Coordinates projected along the hole axis. Both arcs meet at (0, -r)
    # with a +X tangent. Store that point once so the timer never stops there.
    lead = np.linspace(-math.pi, 0, SEGMENTS // 2, endpoint=False)
    rim = np.linspace(0, math.tau, SEGMENTS + 1)
    x = np.concatenate((LEAD_RADIUS * np.sin(lead), HOLE_RADIUS * np.sin(rim)))
    y_offset = np.concatenate(
        (-HOLE_RADIUS + LEAD_RADIUS * (1 - np.cos(lead)), -HOLE_RADIUS * np.cos(rim))
    )
    chuck = -np.arcsin(x / TUBE_RADIUS)
    # --8<-- [end:circle]
    for centre in CENTRES:
        pierce_y = centre - HOLE_RADIUS + INSET
        if times:
            # From the last rim to the next pierce. The laser stays off.
            start = times[-1]
            for u in np.linspace(0, 1, TRANSFER_STEPS + 1)[1:-1]:
                y = pierce_y - (PITCH + INSET) * (1 + math.cos(math.pi * u)) / 2
                positions.append(solve(y, LIFT * math.sin(math.pi * u) ** 2, 0.0))
                times.append(start + TRANSFER * u)
            start += TRANSFER
        else:
            for u in np.linspace(0, 1, TRANSFER_STEPS + 1)[:-1]:
                positions.append(solve(pierce_y, LIFT * (1 + math.cos(math.pi * u)), 0.0))
                times.append(TRANSFER * u)
            start = float(TRANSFER)

        track = np.stack([solve(y, 0.0, a) for y, a in zip(centre + y_offset, chuck, strict=True)])
        # Piercing and cutting are separate laser events. Keep the focus on
        # the same spot during the intervening dark dwell, outside the timer.
        pierce = len(times)
        positions.extend([track[0], track[0]])
        times.extend([start, start + PULSE])
        ignition = len(times)
        positions.extend(track)
        times.extend(start + PULSE + DARK + cut_times(env, track))
        cuts.append(Cut(pierce, pierce + 1, ignition, ignition + len(lead), len(times) - 1))
    # Lift clear so the last opening is visible before the animation loops.
    start = times[-1]
    for u in np.linspace(0, 1, TRANSFER_STEPS + 1)[1:]:
        rise = LIFT * (1 - math.cos(math.pi * u))
        positions.append(solve(CENTRES[-1] - HOLE_RADIUS, rise, 0.0))
        times.append(start + TRANSFER * u)
    start = times[-1]
    for u in np.linspace(0, 1, 2 * TRANSFER_STEPS + 1)[1:]:
        y = (
            CENTRES[-1]
            - HOLE_RADIUS
            - (CENTRES[-1] - CENTRES[0] - INSET) * (1 - math.cos(math.pi * u)) / 2
        )
        positions.append(solve(y, 2 * LIFT, 0.0))
        times.append(start + RETURN * u)
    return Trajectory.build(ids, np.stack(positions), times), tuple(cuts)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--headless", action="store_true", help="Time the path without starting Viser."
    )
    parser.add_argument("--port", type=int, default=0, help="Viser port (0 selects a free port).")
    parser.add_argument("--view", choices=get_args(View), default="Follow", help="Initial camera.")
    args = parser.parse_args(argv)
    env = build_cell()
    path, cuts = plan(env)
    print(f"{len(cuts)} holes in {path.duration_s:.3f} s including approach, transfers and return")
    if args.headless:
        return 0
    viewer = CutViewer(port=args.port)
    with viewer:
        viewer.load(env, path, cuts, initial_view=args.view)
        viewer.update_trajectory(path)
        print(f"View the laser cut at {viewer.url}", flush=True)
        viewer.serve_forever()
    return 0


if __name__ == "__main__":
    sys.exit(main())
