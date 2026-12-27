"""Compare the validator's cast reports with analytical sphere clearance (#603)."""

import re
from math import cos, hypot

import numpy as np
import pytest

from tesseract_robotics.collision import (
    CollisionCheckConfig,
    CollisionEvaluatorType,
    ContactRequest,
    ContactTestType,
)
from tesseract_robotics.common import CollisionMarginPairData
from tesseract_robotics.environment import ChangeCollisionMarginsCommand, checkTrajectory
from tesseract_robotics.planning.collision import Metres
from tesseract_robotics.planning.composer import PlanningResult, TrajectoryPoint

from .. import planning_validity
from ..contact_manager_backends import activate_manager
from ..planning_validity import TrajectoryInvalidError, assert_trajectory_valid
from .test_revolute_arc import DISTANCE_TOL, RADIUS, Radians, _arm

GROUP = "swing"
LEVER = Metres(1.0)
ZERO_MARGIN = Metres(0.0)


@pytest.mark.parametrize(
    (
        "stop_x",
        "half_swing",
        "coarse_step",
        "fine_step",
        "arc_overlaps",
        "chord_overlaps",
        "margin",
    ),
    [
        pytest.param(
            Metres(0.9595),
            Radians(0.045),
            Radians(0.1),
            Radians(0.005),
            False,
            True,
            ZERO_MARGIN,
            id="inner-clear-half-millimetre",
        ),
        pytest.param(
            Metres(0.959995),
            Radians(0.0045),
            Radians(0.01),
            Radians(0.0005),
            False,
            True,
            ZERO_MARGIN,
            id="inner-clear-five-micrometres",
        ),
        pytest.param(
            Metres(1.0395),
            Radians(0.045),
            Radians(0.1),
            Radians(0.005),
            True,
            False,
            ZERO_MARGIN,
            id="outer-overlap",
        ),
        pytest.param(
            Metres(1.038),
            Radians(0.045),
            Radians(0.1),
            Radians(0.01),
            True,
            True,
            Metres(0.00025),
            id="arc-and-chord-overlap",
        ),
    ],
)
def test_validator_reports_cast_evidence(
    stop_x: Metres,
    half_swing: Radians,
    coarse_step: Radians,
    fine_step: Radians,
    arc_overlaps: bool,
    chord_overlaps: bool,
    margin: Metres,
    continuous_manager_name: str,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    # The closest point on the arc is at zero angle. The whole-interval chord is vertical.
    arc_gap = abs(LEVER - stop_x) - 2 * RADIUS
    chord_gap = abs(LEVER * cos(half_swing) - stop_x) - 2 * RADIUS
    endpoint_gap = hypot(LEVER * cos(half_swing) - stop_x, LEVER * np.sin(half_swing)) - 2 * RADIUS
    assert (arc_gap < 0) == arc_overlaps
    assert (chord_gap < 0) == chord_overlaps
    assert endpoint_gap > margin

    robot = _arm(LEVER, Metres(stop_x - LEVER - 2 * RADIUS))
    env = robot.env
    if margin:
        pair_margins = CollisionMarginPairData({("ball", "stop"): margin})
        assert env.applyCommand(ChangeCollisionMarginsCommand(ZERO_MARGIN, pair_margins))
    manager = activate_manager(env, continuous_manager_name)
    # Precede the swing with a clear segment to exercise an original segment index above zero.
    path = np.array([[-half_swing - fine_step], [-half_swing], [half_swing]])
    names = robot.get_joint_names(GROUP)
    plan = PlanningResult(successful=True, trajectory=[TrajectoryPoint(names, row) for row in path])
    config = CollisionCheckConfig()
    config.type = CollisionEvaluatorType.LVS_CONTINUOUS
    config.contact_request = ContactRequest(ContactTestType.FIRST)

    for step in (coarse_step, fine_step):
        config.longest_valid_segment_length = step
        monkeypatch.setattr(planning_validity, "COLLISION_CHECK_RESOLUTION_RAD", step)
        results, _ = checkTrajectory(manager, env.getJointGroup(GROUP), path, config)
        if step == fine_step:
            assert bool(results) == arc_overlaps
        elif arc_overlaps and chord_overlaps:
            assert results

        # When arc and chord disagree, the coarse cast is allowed either result.
        if not results:
            assert_trajectory_valid(robot, plan, group=GROUP)
            continue

        segment = results.worstStep()
        substep = segment.worstSubstep()
        contact = substep.worstCollision()[0]
        assert segment.step == 1
        assert {link.name() for link in contact.link_ids} == {"ball", "stop"}
        start, end, count = substep.substep, substep.substep + 1, segment.total_substeps
        checked_step = float(np.linalg.norm(substep.state1 - substep.state0))

        with pytest.raises(TrajectoryInvalidError, match="cast reported contact") as failure:
            assert_trajectory_valid(robot, plan, group=GROUP)
        report = str(failure.value)
        assert continuous_manager_name in report
        assert config.type.name in report
        assert "segment 1 (zero-based)" in report
        assert f"subinterval [{start}/{count}, {end}/{count}]" in report
        assert f"step limit {step:.12g} rad" in report
        assert f"checked step {checked_step:.12g} rad" in report
        assert f"pair margin {margin:.12g} m" in report
        assert "ball" in report and "stop" in report
        distance = re.search(r"reported signed distance ([+-]\S+) m", report)
        assert distance is not None
        assert float(distance[1]) == pytest.approx(contact.distance, rel=0, abs=DISTANCE_TOL)
        assert "Intersection along the joint path remains unresolved." in report
