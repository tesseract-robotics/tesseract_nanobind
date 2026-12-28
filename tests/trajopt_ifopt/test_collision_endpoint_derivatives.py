"""Each endpoint of a segment contributes its own numerical derivative (trajopt#654)."""

import numpy as np
import pytest

from tesseract_robotics import trajopt_ifopt as ti
from tesseract_robotics.collision import CollisionEvaluatorType

from ..contact_manager_backends import activate_manager, evaluator_cases
from .scenes import BOX_SIZE, OVERLAP_X, two_boxes_at

# Keep both boxes overlapping with the maximum strictly at a single endpoint.
SHALLOW_X = (OVERLAP_X + BOX_SIZE) / 2
# The slope of margin minus signed distance is dimensionless. One percent of the
# unit slope allows finite-difference noise while distinguishing it from zero.
SLOPE_TOLERANCE = 0.01


@pytest.mark.parametrize(
    ("evaluator", "manager_name"),
    evaluator_cases(
        CollisionEvaluatorType.LVS_DISCRETE,
        CollisionEvaluatorType.LVS_CONTINUOUS,
    ),
)
@pytest.mark.parametrize("reverse", [False, True])
def test_numerical_collision_endpoint_derivatives(
    evaluator: CollisionEvaluatorType, manager_name: str, reverse: bool
) -> None:
    start, end = (SHALLOW_X, OVERLAP_X) if reverse else (OVERLAP_X, SHALLOW_X)
    scene = two_boxes_at(start, end)
    activate_manager(scene.env, manager_name)
    config = scene.config()
    config.collision_check_config.type = evaluator
    evaluator_cls = (
        ti.LVSDiscreteCollisionEvaluator
        if evaluator == CollisionEvaluatorType.LVS_DISCRETE
        else ti.LVSContinuousCollisionEvaluator
    )
    checker = evaluator_cls(scene.manip, scene.env, config)
    first, last = (node.getVar("joints") for node in scene.nodes.getNodes())
    constraint = ti.ContinuousCollisionNumericalConstraint(checker, first, last)
    constraint.linkWithVariables(scene.nodes)
    constraint.update()
    # Increasing x reduces penetration. Moving the shallower endpoint changes no maximum.
    expected = [[0.0, -1.0]] if reverse else [[-1.0, 0.0]]
    np.testing.assert_allclose(
        constraint.getJacobian().toarray(), expected, rtol=0, atol=SLOPE_TOLERANCE
    )
