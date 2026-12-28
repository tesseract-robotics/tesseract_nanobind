"""Follow the same ABB waist turn from request to each supported consumer (#593)."""

import re
from functools import partial

import numpy as np
import pytest

from tesseract_robotics.command_language import CompositeInstruction, toJointTrajectory
from tesseract_robotics.emitters.core import UnsupportedInstructionError
from tesseract_robotics.planning import (
    GoalValidationError,
    JointRateLimits,
    JointTarget,
    MotionProgram,
    PlanningResult,
    Robot,
    TaskComposer,
)
from tesseract_robotics.planning.collision import Metres
from tesseract_robotics.planning.path_contacts import Radians
from tesseract_robotics.planning.timing import Seconds, UnsupportedTimingError
from tesseract_robotics.serialization import (
    composite_instruction_from_binary,
    composite_instruction_to_binary,
)
from tesseract_robotics.viewer import Trajectory
from tesseract_robotics.viewer.errors import UntimedTrajectoryError
from tests.benchmarks.planning_measurements import PlanningBenchmarkError, SolveTotals
from tests.emitters.controllers import EMIT
from tests.emitters.jbi.spike import PULSES_PER_DEG, ZERO_PULSES
from tests.emitters.programs import JOINT_NAMES, irb2400, irb2400_fk
from tests.planning_validity import (
    COLLISION_CHECK_RESOLUTION_RAD,
    JOINT_GOAL_TOL_RAD,
    JointGoal,
    assert_trajectory_valid,
)

# Distinct parked angles expose any lost axis label. Both endpoints are identical.
HOME_DEG = (0, 6, -8, 12, -14, 18)
TURN_DEG = (30, *HOME_DEG[1:])
TARGETS_DEG = np.array([HOME_DEG, TURN_DEG, HOME_DEG])
TARGETS_RAD = np.deg2rad(TARGETS_DEG)
START = dict(zip(JOINT_NAMES, map(float, TARGETS_RAD[0]), strict=True))
UNREACHABLE_WAIST = Radians(3.8)  # ABB joint_1 ends at 3.1416 rad.
URSCRIPT_HALF_STEP = Radians(0.5e-6)  # URScript prints six decimal places in radians.
# Allow double precision accumulation across six rigid transforms (metres and rotation entries).
FK_ROUNDOFF = 1e-12
CLOCK_TOL = Seconds(1e-9)  # Allow one nanosecond between solves. Archive times must match exactly.


def _request(names: list[str], waist: Radians) -> MotionProgram:
    turn = START | {"joint_1": waist}
    program = MotionProgram("manipulator", "tool0", "base_link").set_joint_names(names)
    for target in (START, turn, START):
        program.move_to(JointTarget([target[name] for name in names]))
    return program


def _axes(row: str, prefix: str) -> list[float]:
    fields = re.findall(rf"{prefix}(\d+)\s*=?\s*([-\d.]+)", row)
    assert len(fields) == len(JOINT_NAMES)
    by_number = dict(fields)
    return [float(by_number[str(i)]) for i in range(1, len(JOINT_NAMES) + 1)]


def _check_controller_targets(
    authored: CompositeInstruction, planned: CompositeInstruction
) -> None:
    """Read authored targets in command order. No emitter may silently discard planner timing."""
    for emit in EMIT.values():
        with pytest.raises(
            UnsupportedInstructionError, match=r"move #1\b.*StateWaypoint.*timing.*blending"
        ):
            emit(planned)

    rapid = re.findall(r"MoveAbsJ \[\[([^]]+)\]", EMIT["rapid"](authored).text)
    np.testing.assert_array_equal([list(map(float, row.split(","))) for row in rapid], TARGETS_DEG)
    krl = re.findall(r"PTP \{([^}]+)\}", EMIT["krl"](authored).text)
    np.testing.assert_array_equal([_axes(row, "A") for row in krl], TARGETS_DEG)

    ls = EMIT["ls"](authored).text
    points = dict(re.findall(r"P\[(\d+)\]\{([^}]+)\}", ls))
    refs = re.findall(r":J P\[(\d+)\]", ls)
    np.testing.assert_array_equal([_axes(points[i], "J") for i in refs], TARGETS_DEG)

    jbi = EMIT["jbi"](authored).text
    pulses = dict(re.findall(r"^(C\d+)=(.+)$", jbi, re.MULTILINE))
    rows = [list(map(int, pulses[i].split(","))) for i in re.findall(r"MOVJ (C\d+)", jbi)]
    np.testing.assert_array_equal(rows, ZERO_PULSES + np.rint(TARGETS_DEG * PULSES_PER_DEG))
    ur = re.findall(r"movej\(\[([^]]+)\]", EMIT["urscript"](authored).text)
    np.testing.assert_allclose(
        [list(map(float, row.split(","))) for row in ur],
        TARGETS_RAD,
        rtol=0,
        atol=URSCRIPT_HALF_STEP,
    )


def _check_motion(robot: Robot, program: MotionProgram, result: PlanningResult) -> None:
    robot.check_goals(program, result)
    assert_trajectory_valid(robot, result, JointGoal.build(TARGETS_RAD[-1]), start=START)
    q = result.to_numpy()
    turn = int(np.argmax(q[:, 0]))
    assert 0 < turn < len(q) - 1
    assert np.all(np.diff(q[: turn + 1, 0]) > 0) and np.all(np.diff(q[turn:, 0]) < 0)
    np.testing.assert_allclose(q[[0, turn, -1]], TARGETS_RAD, rtol=0, atol=JOINT_GOAL_TOL_RAD)
    parked = np.broadcast_to(TARGETS_RAD[0, 1:], q[:, 1:].shape)
    np.testing.assert_allclose(q[:, 1:], parked, rtol=0, atol=JOINT_GOAL_TOL_RAD)

    limits = {
        name: JointRateLimits("rad", cap["velocity"], cap["acceleration"])
        for name, cap in robot.get_joint_limits("manipulator").items()
    }
    robot.check_timing(result.trajectory, limits)
    with pytest.raises(UnsupportedTimingError, match="interpolant"):
        robot.check_timing(result.trajectory, limits, continuous=True)
    assert robot.contacts_each(q, joint_names=JOINT_NAMES) == ((),) * len(q)
    casts = robot.contacts_along(
        result.trajectory,
        max_revolute_step=Radians(COLLISION_CHECK_RESOLUTION_RAD),
        max_prismatic_step=Metres(0.001),  # Unused on this all-revolute fixture.
        margin=Metres(0),
    )
    assert not casts.contacts and len(casts.subdivisions) == len(q) - 1
    assert min(casts.subdivisions) > 0

    planned = result.raw_results
    assert planned is not None
    archived = composite_instruction_from_binary(composite_instruction_to_binary(planned))
    playback = Trajectory.from_composite(archived)
    assert list(playback.joint_names) == JOINT_NAMES
    np.testing.assert_array_equal(playback.positions, q)
    np.testing.assert_array_equal(playback.times_s, [row.time for row in result])
    np.testing.assert_array_equal(playback.sample(playback.times_s[turn]), q[turn])

    tcp = robot.tcp_path(program, result.trajectory)
    for point, state, sample in zip(
        result, toJointTrajectory(archived).states, tcp.points, strict=True
    ):
        assert [axis.name() for axis in state.joint_ids] == JOINT_NAMES
        assert state.time == point.time == sample.time
        np.testing.assert_array_equal(state.position, point.positions)
        np.testing.assert_array_equal(state.velocity, point.velocities)
        np.testing.assert_array_equal(state.acceleration, point.accelerations)
        np.testing.assert_allclose(
            sample.pose.matrix,
            irb2400_fk(point.positions.tolist(), "tool0"),
            rtol=0,
            atol=FK_ROUNDOFF,
        )

    authored = program.to_composite_instruction()
    with pytest.raises(UntimedTrajectoryError):
        Trajectory.from_composite(authored)
    _check_controller_targets(authored, planned)


@pytest.mark.planning
def test_same_named_motion_across_consumers() -> None:
    robot = irb2400()
    before = robot.get_state().joint_positions.copy()
    composer = TaskComposer.from_config(num_threads=2)
    cycle = JOINT_NAMES[1:] + JOINT_NAMES[:1]
    waist = Radians(float(TARGETS_RAD[1, 0]))
    requests = [
        _request(JOINT_NAMES, waist),
        _request(cycle, UNREACHABLE_WAIST),
        _request(cycle, waist),
    ]
    results: list[PlanningResult] = []

    def solve() -> list[PlanningResult]:
        results.extend(composer.plan_each(robot, requests))
        return results

    totals = SolveTotals()
    checks = [partial(_check_motion, robot, request) for request in requests]
    totals.measure("ABB round trip", lambda run: run.solve_batch(solve, checks))
    first, failed, last = results
    assert first.successful and last.successful, totals.errors
    assert not failed and not failed.successful and not failed.trajectory
    assert (
        failed.raw_results is None and failed.data_storage is None and failed.to_numpy().size == 0
    )
    assert "move 2 joint_1 requested 3.8 rad" in failed.message
    with pytest.raises(GoalValidationError, match="Failed or empty plan"):
        robot.check_goals(requests[1], failed)
    assert (totals.attempts, totals.valid_plans, totals.failures, totals.timeouts) == (
        3,
        2,
        1,
        0,
    ), totals.errors
    assert totals.elapsed_ns > 0 and not totals.unchecked
    with pytest.raises(PlanningBenchmarkError, match=r"request 2: planning failed: move 2 joint_1"):
        totals.require_valid()
    np.testing.assert_allclose(first.to_numpy(), last.to_numpy(), rtol=0, atol=JOINT_GOAL_TOL_RAD)
    for left, right in zip(first, last, strict=True):
        assert left.time is not None and right.time is not None
        assert abs(left.time - right.time) <= CLOCK_TOL
    np.testing.assert_array_equal(robot.get_state().joint_positions, before)

    # Equal requests still own separate results. Erase the cyclic turn in both views so
    # neither an endpoint check nor a raw/reported consistency check can detect the loss.
    assert first is not last and first.data_storage is not last.data_storage
    assert first.raw_results is not None and last.raw_results is not None
    assert first.raw_results is not last.raw_results
    original = first.to_numpy()
    endpoints = last.to_numpy()[[0, -1]]
    moves = last.raw_results.flatten()
    for point, move in zip(last.trajectory[1:-1], moves[1:-1], strict=True):
        state = move.asMoveInstruction().getWaypoint().asStateWaypoint()
        assert point.joint_names == [joint.name() for joint in state.getJointIds()]
        point.positions[point.joint_names.index("joint_1")] = START["joint_1"]
        state.setPosition(point.positions)
    assert last.successful
    np.testing.assert_array_equal(last.to_numpy()[[0, -1]], endpoints)
    with pytest.raises(GoalValidationError, match=r"move 2 joint_1 .*reached 0 rad, residual"):
        robot.check_goals(requests[2], last)
    np.testing.assert_array_equal(first.to_numpy(), original)
    np.testing.assert_array_equal(
        [state.position for state in toJointTrajectory(first.raw_results).states], original
    )


@pytest.mark.planning
def test_cyclic_columns_preserve_a_distinct_reachable_turn() -> None:
    robot = irb2400()
    cycle = JOINT_NAMES[1:] + JOINT_NAMES[:1]
    waist = Radians(float(TARGETS_RAD[1, 0]))
    requests = [_request(JOINT_NAMES, waist), _request(cycle, Radians(-waist))]
    results = TaskComposer.from_config(num_threads=2).plan_each(robot, requests)

    for program, result, angle in zip(requests, results, (waist, -waist), strict=True):
        assert result.successful, result.message
        columns = [result[0].joint_names.index(name) for name in JOINT_NAMES]
        q = result.to_numpy()[:, columns]
        peak = int(np.argmax(np.abs(q[:, 0])))
        assert 0 < peak < len(q) - 1
        expected = TARGETS_RAD.copy()
        expected[1, 0] = angle
        np.testing.assert_allclose(q[[0, peak, -1]], expected, rtol=0, atol=JOINT_GOAL_TOL_RAD)
        robot.check_goals(program, result)
