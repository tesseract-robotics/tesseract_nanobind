"""Collision evaluator queries and the trajopt_common result types (#292).

The two evaluator bases bind their query methods, so Python sees which contacts and gradients
a collision constraint works from. calcCollisions / calcCollisionData fill a C++ out-param; in
Python they return a fresh CollisionCacheData. 0.36 moved the per-contact gradient off the
evaluators to the free function trajopt_common::getGradient, which returns GradientResults.
"""

from __future__ import annotations

import numpy as np
import pytest

from tesseract_robotics import trajopt_ifopt as ti
from tesseract_robotics.collision import CollisionEvaluatorType, ContactTestType
from tesseract_robotics.common import LinkIdPair

from .scenes import COLLISION_MARGIN, OVERLAP_X, TwoBoxes, two_boxes_at

PAIR = LinkIdPair("base_link", "slider_link")
# max contacts per link pair the evaluator keeps
MAX_ALLOWED = 3
# m: second slider position of the continuous pair, still overlapping the fixed box
SECOND_X = 0.15


def _pair_results(data: ti.CollisionCacheData):
    container = data.contact_results_map.getContainer()
    return container[PAIR]


def test_calc_collisions_reports_the_pair(two_boxes: TwoBoxes):
    data = two_boxes.discrete_evaluator().calcCollisions(np.array([OVERLAP_X]), MAX_ALLOWED)
    assert isinstance(data, ti.CollisionCacheData)
    assert len(_pair_results(data)) >= 1
    assert len(data.gradient_results_sets) >= 1
    (results_set,) = data.gradient_results_sets
    assert results_set.key == PAIR
    assert results_set.getMaxError() > 0.0


def test_get_gradient_is_non_zero(two_boxes: TwoBoxes):
    evaluator = two_boxes.discrete_evaluator()
    dof = np.array([OVERLAP_X])
    contact = _pair_results(evaluator.calcCollisions(dof, MAX_ALLOWED))[0]
    margin = evaluator.getCollisionMarginData().getCollisionMargin(PAIR)
    gradient = ti.getGradient(
        dof, contact, margin, evaluator.getCollisionMarginBuffer(), evaluator.getJointGroup()
    )
    assert isinstance(gradient, ti.GradientResults)
    assert gradient.error > 0.0
    moving = [g for g in gradient.gradients if g.has_gradient]
    assert moving, "the slider link has a gradient"
    assert np.any(np.asarray(moving[0].gradient) != 0.0)


def test_get_joint_group_names_the_joints(two_boxes: TwoBoxes):
    evaluator = two_boxes.discrete_evaluator()
    assert [str(j) for j in evaluator.getJointGroup().getJointIds()] == ["slider_joint"]


def test_continuous_queries():
    boxes = two_boxes_at(OVERLAP_X, SECOND_X)
    evaluator = boxes.lvs_discrete_evaluator()
    dof0, dof1 = np.array([OVERLAP_X]), np.array([SECOND_X])
    data = evaluator.calcCollisionData(dof0, dof1, False, False, MAX_ALLOWED)
    assert isinstance(data, ti.CollisionCacheData)
    contact = _pair_results(data)[0]
    margin = evaluator.getCollisionMarginData().getCollisionMargin(PAIR)
    gradient = ti.getGradient(
        dof0, dof1, contact, margin, evaluator.getCollisionMarginBuffer(), evaluator.getJointGroup()
    )
    assert isinstance(gradient, ti.GradientResults)
    assert [str(j) for j in evaluator.getJointGroup().getJointIds()] == ["slider_joint"]


def test_result_types_are_value_types():
    link = ti.LinkGradientResults()
    assert link.has_gradient is False
    link.gradient = np.array([1.0, 2.0])
    np.testing.assert_array_equal(link.gradient, [1.0, 2.0])
    link.clear()
    assert link.has_gradient is False

    results = ti.GradientResults()
    assert len(results.gradients) == 2
    assert len(results.cc_gradients) == 2
    results.error = 0.5
    assert results.error == 0.5

    max_error = ti.LinkMaxError()
    assert max_error.has_error == [False, False]
    max_error.has_error = [True, False]
    max_error.error = [0.25, -1.0]
    max_error.error_with_buffer = [0.5, -1.0]
    assert max_error.getMaxError() == 0.25
    assert max_error.getMaxErrorWithBuffer() == 0.5

    results_set = ti.GradientResultsSet()
    results_set.key = PAIR
    assert results_set.key == PAIR
    assert results_set.results == []
    assert len(results_set.max_error) == 2

    data = ti.CollisionCacheData()
    assert data.gradient_results_sets == []
    assert data.contact_results_map.count() == 0


def test_subdivision_count_for_contact_gradient(two_boxes: TwoBoxes):
    """Four equal casts on a 125 mm slide. Discrete samples use their own pose."""
    config = two_boxes.config()
    config.collision_check_config.type = CollisionEvaluatorType.LVS_CONTINUOUS
    config.collision_check_config.longest_valid_segment_length = 0.03125
    evaluator = ti.LVSContinuousCollisionEvaluator(two_boxes.manip, two_boxes.env, config)
    q0, q1 = np.array([OVERLAP_X]), np.array([OVERLAP_X + 0.125])
    assert evaluator.getCastCount(q0, q1) == 4
    assert two_boxes.lvs_discrete_evaluator().getCastCount(q0, q1) == 0
    data = evaluator.calcCollisionData(q0, q1, False, False, MAX_ALLOWED)
    contact = _pair_results(data)[0]
    args = (
        q0,
        q1,
        contact,
        evaluator.getCollisionMarginData().getCollisionMargin(PAIR),
        evaluator.getCollisionMarginBuffer(),
        two_boxes.manip,
    )
    actual = ti.getGradient(*args, cast_count=evaluator.getCastCount(q0, q1))
    assert actual.error == data.gradient_results_sets[0].results[0].error
    with pytest.raises(ti.InvalidCastCountError):
        ti.getGradient(*args, cast_count=-1)


@pytest.mark.parametrize("value", [np.nan, np.inf, -np.inf])
def test_nonfinite_collision_states_raise(two_boxes: TwoBoxes, value: float) -> None:
    q = np.array([OVERLAP_X])
    invalid = np.array([value])
    with pytest.raises(ti.NonFiniteCollisionStateError):
        two_boxes.discrete_evaluator().calcCollisions(invalid, MAX_ALLOWED)
    evaluator = two_boxes.lvs_discrete_evaluator()
    with pytest.raises(ti.NonFiniteCollisionStateError):
        evaluator.getCastCount(q, invalid)
    with pytest.raises(ti.NonFiniteCollisionStateError):
        evaluator.calcCollisionData(invalid, q, False, False, MAX_ALLOWED)


def test_too_many_continuous_casts_raise_before_allocation(two_boxes: TwoBoxes) -> None:
    config = two_boxes.config()
    config.collision_check_config.type = CollisionEvaluatorType.LVS_CONTINUOUS
    # More than INT_MAX substeps cannot be indexed by the native contact accumulator.
    config.collision_check_config.longest_valid_segment_length = 1.0 / (2**32)
    evaluator = ti.LVSContinuousCollisionEvaluator(two_boxes.manip, two_boxes.env, config)
    with pytest.raises(OverflowError, match="subdivision"):
        evaluator.getCastCount(np.array([0.0]), np.array([1.0]))


def test_winning_gradient_identifies_the_contact_at_a_free_endpoint(two_boxes: TwoBoxes) -> None:
    config = two_boxes.config()
    config.collision_check_config.type = CollisionEvaluatorType.LVS_DISCRETE
    config.collision_check_config.contact_request.type = ContactTestType.CLOSEST
    # Three exact slider positions, in m. Overlap increases at each sample.
    x_m = np.array([3 / 16, 5 / 32, 1 / 8])
    config.collision_check_config.longest_valid_segment_length = x_m[0] - x_m[1]
    evaluator = ti.LVSDiscreteCollisionEvaluator(two_boxes.manip, two_boxes.env, config)
    data = evaluator.calcCollisionData(x_m[:1], x_m[-1:], False, False, MAX_ALLOWED)
    contacts = _pair_results(data)
    assert len(contacts) == len(x_m)
    (group,) = data.gradient_results_sets
    last = group.getMaxErrorResult(False, False)
    middle = group.getMaxErrorResult(False, True)
    assert last is not None and middle is not None
    assert last.contributes(False, False) and not last.contributes(False, True)
    assert middle.contributes(False, True)
    assert group.getMaxErrorResult(True, True) is None
    # The returned gradients must outlive the vector from which they were selected.
    group.results = []
    assert group.getMaxErrorResult(False, False) is None
    for result, fraction in [(last, 1.0), (middle, 0.5)]:
        contact = contacts[result.contact_index]
        slot = list(contact.link_ids).index("slider_link")
        assert contact.cc_time[slot] == fraction
        assert result.error == pytest.approx(COLLISION_MARGIN - contact.distance)
