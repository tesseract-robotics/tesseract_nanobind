"""SplineFunction and interpolateCubicSpline (tesseract/common/interpolators.h).

The expected values are the closed forms upstream's interpolators_unit.cpp checks: a B-spline of
degree n reproduces a polynomial of degree n exactly, so its values and derivatives are known.
"""

import math

import numpy as np
import numpy.testing as nptest
import pytest

from tesseract_robotics.common import SplineFunction, SplineInputError, interpolateCubicSpline

# Knot residual (unitless, y of order 1..1e3): interpolation solves a banded system in float64;
# upstream's gtest bounds it at 1e-8.
KNOT_ATOL = 1e-8
# Derivative of a reproduced polynomial at orders 1, 2, 3: each order divides by (x_max - x_min)
# once more and loses about a digit; upstream's gtest bounds them at 1e-8, 1e-7, 1e-6.
DERIVATIVE_ATOL = (1e-8, 1e-7, 1e-6)
# Relative bound on the degree-5 derivatives of x^5 (upstream's gtest).
QUINTIC_DERIVATIVE_RTOL = 1e-5
# Central-difference step (units of x) and the agreement it allows: truncation O(h^2 f''') ~ 1e-8,
# rounding O(eps / h) ~ 1e-12, bounded at 1e-6 as upstream's gtest does.
FD_STEP = 1e-4
FD_ATOL = 1e-6


def _cubic_spline() -> tuple[np.ndarray, SplineFunction]:
    x = np.linspace(2.0, 9.5, 12)
    return x, SplineFunction(x, x**3)


def test_spline_hits_knots_and_reproduces_cubic():
    x, spline = _cubic_spline()
    assert spline.degree() == 3
    for xi in x:
        assert spline(xi) == pytest.approx(xi**3, abs=KNOT_ATOL)
    for xq in (2.0, 3.3, 5.75, 9.5):
        assert spline.derivative(xq, 0) == pytest.approx(xq**3, abs=KNOT_ATOL)
        assert spline.derivative(xq, 1) == pytest.approx(3.0 * xq**2, abs=DERIVATIVE_ATOL[0])
        assert spline.derivative(xq, 2) == pytest.approx(6.0 * xq, abs=DERIVATIVE_ATOL[1])
        assert spline.derivative(xq, 3) == pytest.approx(6.0, abs=DERIVATIVE_ATOL[2])
        assert spline.derivative(xq, 4) == 0.0


def test_spline_degree_five_reproduces_quintic():
    x = np.linspace(2.0, 9.5, 12)
    spline = SplineFunction(x, x**5, 5)
    assert spline.degree() == 5
    for xq in (2.0, 3.3, 5.75, 9.5):
        assert spline.derivative(xq, 1) == pytest.approx(5.0 * xq**4, rel=QUINTIC_DERIVATIVE_RTOL)
        assert spline.derivative(xq, 2) == pytest.approx(20.0 * xq**3, rel=QUINTIC_DERIVATIVE_RTOL)
        assert spline.derivative(xq, 3) == pytest.approx(60.0 * xq**2, rel=QUINTIC_DERIVATIVE_RTOL)


def test_spline_vector_overloads_match_scalar():
    x, spline = _cubic_spline()
    xq = np.array([2.0, 3.3, 5.75, 9.5])
    values = spline(xq)
    slopes = spline.derivative(xq, 1)
    assert values.shape == slopes.shape == (4,)
    for i, xi in enumerate(xq):
        assert values[i] == spline(float(xi))
        assert slopes[i] == spline.derivative(float(xi), 1)


def test_spline_accepts_lists():
    spline = SplineFunction([0.0, 1.0, 3.0], [1.0, -1.0, 2.0], 1)
    assert spline(0.5) == pytest.approx(0.0, abs=KNOT_ATOL)
    nptest.assert_allclose(spline([0.5, 2.0]), [0.0, 0.5], atol=KNOT_ATOL)


def test_spline_degree_lowered_for_short_input():
    x, y = np.array([0.0, 1.0, 3.0]), np.array([1.0, -1.0, 2.0])
    lowered = SplineFunction(x, y, 5)
    assert lowered.degree() == 2
    for xi, yi in zip(x, y, strict=True):
        assert lowered(xi) == pytest.approx(yi, abs=KNOT_ATOL)
    assert lowered.derivative(1.5, 3) == 0.0

    linear = SplineFunction(x, y, 1)
    assert linear.degree() == 1
    assert linear(0.5) == pytest.approx(0.0, abs=KNOT_ATOL)
    assert linear.derivative(0.5, 1) == pytest.approx(-2.0, abs=KNOT_ATOL)
    assert linear.derivative(2.0, 1) == pytest.approx(1.5, abs=KNOT_ATOL)


def test_spline_derivatives_match_finite_differences():
    x = np.array([-3.0, -2.4, -1.1, -0.5, 0.2, 1.0, 1.3, 2.6, 3.1, 4.4, 5.0])
    spline = SplineFunction(x, np.sin(0.7 * x))
    for xq in (-2.0, 0.6, 3.7):
        d1 = (spline(xq + FD_STEP) - spline(xq - FD_STEP)) / (2.0 * FD_STEP)
        d2 = (spline.derivative(xq + FD_STEP, 1) - spline.derivative(xq - FD_STEP, 1)) / (
            2.0 * FD_STEP
        )
        assert spline.derivative(xq, 1) == pytest.approx(d1, abs=FD_ATOL)
        assert spline.derivative(xq, 2) == pytest.approx(d2, abs=FD_ATOL)


def test_spline_with_derivative_constraints():
    """End slopes of y = x^3 imposed in the caller's x units, not the normalized ones."""
    x = np.linspace(0.0, 9.0, 10)
    slopes = np.array([0.0, 3.0 * 9.0**2])
    spline = SplineFunction(x, x**3, slopes, np.array([0, 9]))
    for xi in x:
        assert spline(xi) == pytest.approx(xi**3, abs=KNOT_ATOL)
    assert spline.derivative(0.0, 1) == pytest.approx(slopes[0], abs=DERIVATIVE_ATOL[0])
    assert spline.derivative(9.0, 1) == pytest.approx(slopes[1], abs=DERIVATIVE_ATOL[0])


def test_spline_derivative_indices_accept_int64_lists():
    x = np.linspace(0.0, 9.0, 10)
    spline = SplineFunction(x, x**3, [0.0, 0.0], [0, 9])
    assert spline.derivative(0.0, 1) == pytest.approx(0.0, abs=DERIVATIVE_ATOL[0])


def test_spline_input_error_is_value_error():
    assert issubclass(SplineInputError, ValueError)


@pytest.mark.parametrize(
    ("x", "y"),
    [
        ([0.0], [1.0]),  # one point: zero-width x range
        ([0.0, 1.0, 2.0], [0.0, 1.0]),  # sizes differ
        ([0.0, 1.0, 1.0], [0.0, 1.0, 4.0]),  # duplicate x
        ([0.0, 2.0, 1.0], [0.0, 1.0, 4.0]),  # decreasing x
        ([0.0, math.nan, 2.0], [0.0, 1.0, 4.0]),
        ([0.0, 1.0, 2.0], [0.0, 1.0, math.inf]),
    ],
)
def test_spline_rejects_invalid_points(x, y):
    with pytest.raises(SplineInputError):
        SplineFunction(x, y)


@pytest.mark.parametrize(
    ("derivatives", "indices"),
    [
        ([0.0], [0, 2]),  # sizes differ
        ([0.0], [3]),  # index past the end
        ([0.0], [-1]),  # negative index
        ([math.nan], [0]),
    ],
)
def test_spline_rejects_invalid_derivative_constraints(derivatives, indices):
    with pytest.raises(SplineInputError):
        SplineFunction([0.0, 1.0, 2.0], [0.0, 1.0, 4.0], derivatives, indices)


def test_spline_rejects_degree_zero_and_negative_order():
    with pytest.raises(SplineInputError, match="degree"):
        SplineFunction([0.0, 1.0, 2.0], [0.0, 1.0, 4.0], 0)
    spline = SplineFunction([0.0, 1.0, 2.0], [0.0, 1.0, 4.0])
    with pytest.raises(SplineInputError, match="order"):
        spline.derivative(1.0, -1)
    with pytest.raises(SplineInputError, match="order"):
        spline.derivative([1.0], -1)


def test_interpolate_cubic_spline_hits_knots():
    t = np.arange(10.0)
    traj = np.column_stack([t**2, t**3, np.sin(t), np.cos(t), np.exp(t)])
    result_length = 46  # 5 * (rows - 1) + 1: every 5th output row is an input row
    results = interpolateCubicSpline(traj, result_length)
    assert results.shape == (result_length, traj.shape[1])
    nptest.assert_allclose(results[::5], traj, rtol=0.0, atol=KNOT_ATOL)
    # Each column is SplineFunction over t = 0, 1, ..., rows - 1, sampled at even spacing (Eigen's
    # LinSpaced and numpy's linspace may round the samples differently, hence not bit-equal).
    t_out = np.linspace(0.0, 9.0, result_length)
    for col in range(traj.shape[1]):
        expected = SplineFunction(t, traj[:, col])(t_out)
        nptest.assert_allclose(results[:, col], expected, rtol=0.0, atol=KNOT_ATOL)
    # A cubic spline reproduces t^2 and t^3 exactly.
    nptest.assert_allclose(results[:, 0], t_out**2, rtol=0.0, atol=KNOT_ATOL)
    nptest.assert_allclose(results[:, 1], t_out**3, rtol=0.0, atol=KNOT_ATOL)


def test_interpolate_cubic_spline_does_not_modify_input():
    traj = np.column_stack([np.arange(4.0), np.arange(4.0) ** 2])
    before = traj.copy()
    interpolateCubicSpline(traj, 7)
    nptest.assert_array_equal(traj, before)


def test_interpolate_cubic_spline_rejects_single_waypoint():
    with pytest.raises(SplineInputError):
        interpolateCubicSpline(np.array([[1.0, 2.0, 3.0]]), 5)


def test_interpolate_cubic_spline_rejects_negative_length():
    with pytest.raises(SplineInputError, match="result_length"):
        interpolateCubicSpline(np.zeros((3, 2)), -1)
