"""Planning rules written in Python, solved by TrajOpt's SQP in C++.

`PyConstraint` is a thin base on the `ConstraintSet` trampoline: a subclass writes
`f(q)`, the values of the rule at one waypoint's joint values `q`, and gets bounds,
coefficients and a Jacobian for free. The default Jacobian is a forward difference over that
waypoint's joints only (`calcForwardNumJac`, n_dof + 1 calls to `f`), placed in the
waypoint's columns of the problem; override `jacobian(q)` where an analytic one is cheap.

The rules below use only what Tesseract already computes: forward kinematics, the Jacobian,
manipulability and the discrete contact manager. Two of them have a C++ counterpart, which is
the one to use in production: `CartAxisConeConstraint` for `PointsDown` and
`CartAxisAlignConstraint` for `HoldAxis` at zero tolerance. They stay here as the worked
examples of a rule with an analytic Jacobian, and the tests check them against the C++ ones.

`PyTrajectoryConstraint` is the same idea over a whole trajectory: `f(Q)` sees every
waypoint's joint values at once, stacked as rows of `Q`, so one rule can couple neighbouring
waypoints. The differential-drive rules are built on it: `DiffDriveNoSlip` keeps a wheeled
base from sliding sideways between waypoints, `DiffDriveWheelSpeed` and
`DiffDriveAcceleration` bound its wheel speeds and its accelerations at a fixed time step.
`JointTorque` bounds the inverse dynamics at each interior waypoint of a loaded arm.

Example:
    ```python
    from tesseract_robotics.trajopt_ifopt.python_constraints import PointsDown

    for var in vars_list:
        problem.addConstraintSet(PointsDown(var, manip, "tool0", max_tilt=np.radians(20)))
    ```
"""

from __future__ import annotations

from collections.abc import Callable, Iterable, Iterator, Sequence
from math import isfinite
from typing import TYPE_CHECKING, Annotated, NewType, TypedDict, Unpack, override

import numpy as np
import numpy.typing as npt
import scipy.sparse

from tesseract_robotics.common import Isometry3d
from tesseract_robotics.kinematics import calcManipulability
from tesseract_robotics.time_parameterization import RigidBodyDynamics
from tesseract_robotics.trajopt_ifopt._trajopt_ifopt import (
    Bounds,
    ConstraintNotLinkedError,
    ConstraintSet,
    calcForwardNumJac,
)

if TYPE_CHECKING:
    from tesseract_robotics.environment import Environment
    from tesseract_robotics.kinematics import JointGroup
    from tesseract_robotics.trajopt_ifopt._trajopt_ifopt import Var

# [joint units: rad or m] forward-difference step of the default Jacobian: rounding error
# ~1e-16 / step, truncation error ~step, balanced near sqrt(1e-16) ~ 1e-8; 1e-6 keeps the
# rounding term small for f values of order 1.
DEFAULT_EPSILON = 1e-6

# [dimensionless] Clearance's default contact margin, as a multiple of d_max. The contact
# manager reports nothing beyond the margin, so the margin must exceed d_max for the upper bound
# to be seen; twice d_max leaves the whole band [0, d_max] plus as much again of measured
# distance for the SQP's line search to step through.
CLEARANCE_MARGIN_PER_D_MAX = 2.0

# [m] WorldHold's default tolerance per axis: 1 mm, the repeatability class of an industrial arm.
WORLD_HOLD_TOL_M = 1e-3


class BoundsShapeError(ValueError):
    """`lower` and `upper` have different numbers of rows."""


class InvertedBoundsError(ValueError):
    """A row's lower bound is above its upper bound."""


class ValueShapeError(ValueError):
    """`f` does not return one value per row of `lower` / `upper`, shape (rows,)."""


class JacobianShapeError(ValueError):
    """`jacobian` does not return one row per row of `lower` / `upper` over the rule's joints.

    `PyConstraint`'s is (rows, n_dof); `PyTrajectoryConstraint`'s is (rows, n_waypoints * n_dof)
    or (rows, n_waypoints, n_dof).
    """


class ClearanceMarginError(ValueError):
    """`Clearance`'s `d_max` is not below its contact margin, so the upper bound is never seen."""


class ConstraintOptions(TypedDict, total=False):
    """The `PyConstraint` options every rule passes through.

    Attributes:
        epsilon: Forward-difference step of the default Jacobian [joint units].
        coeff: Merit coefficient per row (scalar or one per row).
    """

    epsilon: float
    coeff: float | Sequence[float]


class BaseJointNotFoundError(KeyError):
    """A differential-drive rule's base joint is not among the waypoints' joints."""


class WaypointCountError(ValueError):
    """A trajectory rule needs more waypoints than it was given."""


class InvalidTimeStepError(ValueError):
    """The time between waypoints cannot define a finite positive difference step."""


class JointOrderError(ValueError):
    """A waypoint's joint names differ from the dynamics model's ordered joint names."""


class JointTorqueLimitError(ValueError):
    """The limits must give one finite, non-negative effort per joint."""


class TrajectoryShapeError(ValueError):
    """The trajectory must have one row per waypoint and one column per joint."""


class NonFiniteDynamicsError(FloatingPointError):
    """A state, effort or derivative cannot be represented by finite numbers."""


def _one_sided_rows(
    lower: npt.ArrayLike, upper: npt.ArrayLike
) -> tuple[npt.NDArray[np.intp], list[Bounds]]:
    """Map each row of `lower <= f <= upper` to the one-sided rows `TrajOptQPProblem` takes.

    A row bounded on both sides with lower < upper (a range) becomes a lower-bound row and an
    upper-bound row on the same value, as trajopt's `RangeBoundHandling.SPLIT_TO_TWO_INEQUALITIES`
    does. Equalities and one-sided rows stay as they are.

    Returns:
        The value row behind each output row, and each output row's bounds.

    Raises:
        BoundsShapeError: `lower` and `upper` have different numbers of rows.
        InvertedBoundsError: a row's lower bound is above its upper bound.
    """
    lows = np.asarray(lower, dtype=float).ravel()
    highs = np.asarray(upper, dtype=float).ravel()
    if lows.shape != highs.shape:
        raise BoundsShapeError(f"lower has {lows.size} rows, upper {highs.size}")
    inverted = np.flatnonzero(lows > highs)
    if inverted.size:
        row = int(inverted[0])
        raise InvertedBoundsError(
            f"row {row}: lower bound {lows[row]} is above upper bound {highs[row]}"
        )
    row_map: list[int] = []
    bounds: list[Bounds] = []
    for i, (lo, hi) in enumerate(zip(lows, highs)):
        if np.isfinite(lo) and np.isfinite(hi) and lo < hi:
            row_map += [i, i]
            bounds += [Bounds(lo, np.inf), Bounds(-np.inf, hi)]
        else:
            row_map.append(i)
            bounds.append(Bounds(lo, hi))
    return np.asarray(row_map, dtype=np.intp), bounds


def _linked_width(constraint: ConstraintSet) -> int:
    """Number of decision variables in a linked constraint's Jacobian."""
    variables = constraint.getVariables()
    if variables is None:
        raise ConstraintNotLinkedError(
            f"{constraint.getName()}: link the constraint before getJacobian()"
        )
    return variables.getRows()


class PyConstraint(ConstraintSet):
    """A constraint `lower <= f(q) <= upper` on one waypoint's joint values `q`.

    A row bounded on both sides with lower < upper (a range) is split into two one-sided rows,
    as trajopt's `RangeBoundHandling.SPLIT_TO_TWO_INEQUALITIES` does: `TrajOptQPProblem`
    takes equality and one-sided rows only, and `addConstraintSet` / `addCostSet` raise on
    a range row.

    Args:
        name: name of the constraint set (shown in the solver's output)
        var: the waypoint's `Var` (`node.getVar("joints")`)
        lower: lower bound per row; `-np.inf` for none
        upper: upper bound per row; `np.inf` for none
        epsilon: forward-difference step of the default Jacobian
        coeff: merit coefficient per row (scalar or one per row): how hard the SQP pushes on a
            violation relative to the other sets (the online example weights collision at 10)
    """

    def __init__(
        self,
        name: str,
        var: Var,
        lower: npt.ArrayLike,
        upper: npt.ArrayLike,
        epsilon: float = DEFAULT_EPSILON,
        coeff: float | Sequence[float] = 1.0,
    ) -> None:
        row_map, bounds = _one_sided_rows(lower, upper)
        super().__init__(name, len(row_map), (var,))
        self._var = var
        self.epsilon = epsilon
        self._row_map = row_map
        n_values = np.asarray(lower, dtype=float).size
        self._coeff: np.ndarray = np.broadcast_to(np.asarray(coeff, dtype=float), (n_values,))[
            self._row_map
        ]
        self._bounds = bounds
        # rows of f before range rows are split; the solver sees _rows
        self._n_values = n_values
        self._rows = len(row_map)

    @property
    def var(self) -> Var:
        """The waypoint registered with the native constraint at construction."""
        return self._var

    # -- what a subclass writes ------------------------------------------------------------

    def f(self, q: np.ndarray) -> npt.ArrayLike:
        """The rule's values at joint values `q` (one waypoint), one per row of `lower` / `upper`.

        `getValues` raises `ValueShapeError` unless the result has shape (rows,).
        """
        raise NotImplementedError

    def jacobian(self, q: np.ndarray) -> np.ndarray:
        """d f / d q, shape (rows, n_dof). Default: forward difference over `q`.

        Rows: one per constraint value.
        Columns: one per decision variable, which is every joint of every waypoint.

        `getJacobian` raises `JacobianShapeError` for any other shape, a transposed one included.
        """
        return calcForwardNumJac(
            lambda x: np.asarray(self.f(x), dtype=float), q, self.epsilon
        ).toarray()

    # -- the ConstraintSet interface -------------------------------------------------------

    @override
    def getValues(self) -> np.ndarray:
        values = np.asarray(self.f(np.asarray(self.var.value())), dtype=float)
        if values.shape != (self._n_values,):
            raise ValueShapeError(
                f"{self.getName()}: f(q) must return shape ({self._n_values},), got {values.shape}"
            )
        return values[self._row_map]

    @override
    def getBounds(self) -> list[Bounds]:
        return self._bounds

    @override
    def getJacobian(self) -> scipy.sparse.csr_matrix:
        n_vars = _linked_width(self)
        q = np.asarray(self.var.value())
        n_dof = q.size
        block = np.asarray(self.jacobian(q), dtype=float)
        if block.shape != (self._n_values, n_dof):
            raise JacobianShapeError(
                f"{self.getName()}: jacobian(q) must return shape ({self._n_values}, {n_dof}),"
                f" got {block.shape}"
            )
        block = block[self._row_map]
        # a dense block in this waypoint's columns, built straight in CSR form
        indices = np.tile(np.arange(self.var.getIndex(), self.var.getIndex() + n_dof), self._rows)
        indptr = np.arange(0, self._rows * n_dof + 1, n_dof)
        return scipy.sparse.csr_matrix((block.ravel(), indices, indptr), shape=(self._rows, n_vars))

    @override
    def update(self) -> int:
        return self._rows

    @override
    def getCoefficients(self) -> np.ndarray:
        return np.array(self._coeff)


def _skew_cross_rows(a: np.ndarray, angular_jacobian: np.ndarray) -> npt.NDArray[np.float64]:
    """Rows of d(R e)/dq for a body-fixed unit vector currently at `a`: omega_i x a."""
    return np.cross(angular_jacobian.T, a).T


class PointsDown(PyConstraint):
    """The tool axis (`axis` of `tcp`) stays within `max_tilt` of `down`.

    Value: cos of the angle between the tool axis and `down`, at least cos(max_tilt). There
    is no upper bound: a cosine cannot pass 1, and a row that sits on its bound where its
    gradient vanishes (the axis aligned) only costs the QP its conditioning.
    Analytic Jacobian from Tesseract's: d(a . down)/dq = down . (omega x a).
    `CartAxisConeConstraint` is the C++ form of this rule, on the angle itself.
    """

    def __init__(
        self,
        var: Var,
        manip: JointGroup,
        tcp: str,
        max_tilt: float,
        down: npt.ArrayLike = (0.0, 0.0, -1.0),
        axis: int = 2,
        analytic: bool = True,
        name: str = "points_down",
        **options: Unpack[ConstraintOptions],
    ) -> None:
        super().__init__(name, var, [np.cos(max_tilt)], [np.inf], **options)
        self.manip, self.tcp, self.axis, self.analytic = manip, tcp, axis, analytic
        self.down: npt.NDArray[np.float64] = np.asarray(down, dtype=float) / np.linalg.norm(down)

    def f(self, q: np.ndarray) -> np.ndarray | Sequence[float]:
        return [float(self.manip.calcFwdKin(q)[self.tcp].rotation[:, self.axis] @ self.down)]

    def jacobian(self, q: np.ndarray) -> np.ndarray:
        if not self.analytic:
            return super().jacobian(q)
        a = self.manip.calcFwdKin(q)[self.tcp].rotation[:, self.axis]
        omega = self.manip.calcJacobian(q, self.tcp)[3:6]
        return (self.down @ _skew_cross_rows(a, omega)).reshape(1, -1)


def _perpendicular_pair(direction: np.ndarray) -> np.ndarray:
    """Two unit vectors spanning the plane perpendicular to `direction`, as rows."""
    seed = np.eye(3)[np.argmin(np.abs(direction))]
    u = np.cross(direction, seed)
    u /= np.linalg.norm(u)
    return np.vstack([u, np.cross(direction, u)])


class HoldAxis(PyConstraint):
    """The tool axis (`axis` of `tcp`) stays within `tol` of `direction`, for small `tol`.

    `PointsDown` bounds cos(angle), whose gradient vanishes at zero angle: fine for a tilt limit
    of tens of degrees, too flat to hold a fraction of a degree. This rule bounds the two
    components of the axis perpendicular to `direction` (each +-sin(tol), linear in the angle),
    plus axis . direction >= 0 so the opposite direction is not a solution. The cone is the
    square one: up to sqrt(2) * tol on the diagonal.
    Analytic Jacobian from Tesseract's: d(P a)/dq = P (omega x a).
    `CartAxisAlignConstraint` is the C++ rule for the equality (no tolerance band).
    """

    def __init__(
        self,
        var: Var,
        manip: JointGroup,
        tcp: str,
        direction: npt.ArrayLike,
        tol: float,
        axis: int = 2,
        analytic: bool = True,
        name: str = "hold_axis",
        **options: Unpack[ConstraintOptions],
    ) -> None:
        side = np.sin(tol)
        super().__init__(name, var, [-side, -side, 0.0], [side, side, np.inf], **options)
        self.manip, self.tcp, self.axis, self.analytic = manip, tcp, axis, analytic
        direction = np.asarray(direction, dtype=float) / np.linalg.norm(direction)
        self._basis: npt.NDArray[np.float64] = np.vstack(
            [_perpendicular_pair(direction), direction]
        )

    def f(self, q: np.ndarray) -> np.ndarray | Sequence[float]:
        return self._basis @ self.manip.calcFwdKin(q)[self.tcp].rotation[:, self.axis]

    def jacobian(self, q: np.ndarray) -> np.ndarray:
        if not self.analytic:
            return super().jacobian(q)
        a = self.manip.calcFwdKin(q)[self.tcp].rotation[:, self.axis]
        omega = self.manip.calcJacobian(q, self.tcp)[3:6]
        return self._basis @ _skew_cross_rows(a, omega)


class StayDexterous(PyConstraint):
    """Manipulability of `tcp` at least `w_min`: keeps every waypoint off singularities.

    Value: Yoshikawa's measure sqrt(det(J J^T)), the volume of Tesseract's manipulability
    ellipsoid (`calcManipulability(J).m.volume`).
    """

    def __init__(
        self,
        var: Var,
        manip: JointGroup,
        tcp: str,
        w_min: float,
        name: str = "stay_dexterous",
        **options: Unpack[ConstraintOptions],
    ) -> None:
        super().__init__(name, var, [w_min], [np.inf], **options)
        self.manip, self.tcp = manip, tcp

    def f(self, q: np.ndarray) -> np.ndarray | Sequence[float]:
        return [calcManipulability(self.manip.calcJacobian(q, self.tcp)).m.volume]


class ElbowUp(PyConstraint):
    """`upper_link` stays at least `delta` above `lower_link` (one IK branch)."""

    def __init__(
        self,
        var: Var,
        manip: JointGroup,
        upper_link: str,
        lower_link: str,
        delta: float = 0.0,
        axis: int = 2,
        name: str = "elbow_up",
        **options: Unpack[ConstraintOptions],
    ) -> None:
        super().__init__(name, var, [delta], [np.inf], **options)
        self.manip, self.upper_link, self.lower_link, self.axis = (
            manip,
            upper_link,
            lower_link,
            axis,
        )

    def f(self, q: np.ndarray) -> np.ndarray | Sequence[float]:
        tf = self.manip.calcFwdKin(q)
        return [
            tf[self.upper_link].translation[self.axis] - tf[self.lower_link].translation[self.axis]
        ]


class WatchTheTool(PyConstraint):
    """`tcp` stays in `camera`'s cone of view, half-angle `alpha`, both links in one group.

    Value: cos of the angle between the optical axis and the line to `tcp`, at least
    cos(alpha); no upper bound, as for `PointsDown`.
    """

    def __init__(
        self,
        var: Var,
        manip: JointGroup,
        camera: str,
        tcp: str,
        alpha: float,
        optical_axis: int = 2,
        name: str = "watch_the_tool",
        **options: Unpack[ConstraintOptions],
    ) -> None:
        super().__init__(name, var, [np.cos(alpha)], [np.inf], **options)
        self.manip, self.camera, self.tcp = manip, camera, tcp
        self.optical_axis = optical_axis

    def f(self, q: np.ndarray) -> np.ndarray | Sequence[float]:
        tf = self.manip.calcFwdKin(q)
        cam = tf[self.camera]
        v = tf[self.tcp].translation - cam.translation
        return [float(cam.rotation[:, self.optical_axis] @ v / np.linalg.norm(v))]


class Clearance(PyConstraint):
    """Closest distance from `links` to the rest of the scene stays in [d_min, d_max].

    Uses a clone of the environment's discrete contact manager, so the planner's collision
    engine answers. Distances beyond `margin` are reported as `margin`; keep d_max below it.
    """

    def __init__(
        self,
        var: Var,
        env: Environment,
        joint_ids: Sequence[str],
        links: Sequence[str],
        d_min: float,
        d_max: float,
        margin: float | None = None,
        name: str = "clearance",
        **options: Unpack[ConstraintOptions],
    ) -> None:
        from tesseract_robotics.collision import (
            ContactRequest,
            ContactResultMap,
            ContactResultVector,
            ContactTestType,
        )
        from tesseract_robotics.common import CollisionMarginData

        super().__init__(name, var, [d_min], [d_max], **options)
        self.env, self.joint_ids = env, list(joint_ids)
        self.margin = margin if margin is not None else CLEARANCE_MARGIN_PER_D_MAX * d_max
        if d_max >= self.margin:
            raise ClearanceMarginError(f"d_max {d_max} must be below the margin {self.margin}")
        self.mgr = env.getDiscreteContactManager().clone()
        self.mgr.setActiveCollisionObjects(list(links))
        self.mgr.setCollisionMarginData(CollisionMarginData(self.margin))
        self._map, self._vec = ContactResultMap, ContactResultVector
        self._request = ContactRequest(ContactTestType.CLOSEST)

    def f(self, q: np.ndarray) -> np.ndarray | Sequence[float]:
        self.mgr.setCollisionObjectsTransform(self.env.getState(self.joint_ids, q).link_transforms)
        hits, flat = self._map(), self._vec()
        self.mgr.contactTest(hits, self._request)
        hits.flattenMoveResults(flat)
        return [min((flat[i].distance for i in range(len(flat))), default=self.margin)]


class WorldHold(PyConstraint):
    """`tcp` holds `target` in the world while the base moves, within `tol` per axis.

    `base_pose` is the base's world pose for this waypoint: an `Isometry3d`, or a callable
    returning one (e.g. a localisation reader evaluated at the waypoint's time).
    Analytic Jacobian: R_base @ J_linear.
    """

    def __init__(
        self,
        var: Var,
        manip: JointGroup,
        tcp: str,
        target: npt.ArrayLike,
        base_pose: Callable[[], Isometry3d] | Isometry3d,
        tol: npt.ArrayLike = WORLD_HOLD_TOL_M,
        analytic: bool = True,
        name: str = "world_hold",
        **options: Unpack[ConstraintOptions],
    ) -> None:
        band = np.broadcast_to(np.asarray(tol, dtype=float), (3,))
        super().__init__(name, var, -band, band, **options)
        self.manip, self.tcp, self.analytic = manip, tcp, analytic
        self.target: npt.NDArray[np.float64] = np.asarray(target, dtype=float)
        self._base: Callable[[], Isometry3d] = (
            (lambda: base_pose) if isinstance(base_pose, Isometry3d) else base_pose
        )

    def f(self, q: np.ndarray) -> np.ndarray | Sequence[float]:
        base = self._base()
        p = self.manip.calcFwdKin(q)[self.tcp].translation
        return base.rotation @ p + base.translation - self.target

    def jacobian(self, q: np.ndarray) -> np.ndarray:
        if not self.analytic:
            return super().jacobian(q)
        return self._base().rotation @ self.manip.calcJacobian(q, self.tcp)[0:3]


class StencilShapeError(ValueError):
    """A trajectory rule's stencil is not (value rows, waypoints * joints)."""


class VarSizeMismatchError(ValueError):
    """A trajectory rule's waypoints do not all hold the same number of joints."""


class PyTrajectoryConstraint(ConstraintSet):
    """A constraint `lower <= f(Q) <= upper` over a whole trajectory.

    `Q` stacks the waypoints' joint values, one row per `Var` of `vars`, so a rule can couple
    neighbouring waypoints (a speed, a no-slip condition) where `PyConstraint` sees only one.
    `jacobian(Q)` is dense over `Q`, shape (rows, n_waypoints * n_dof) or (rows, n_waypoints,
    n_dof); only the entries in `stencil` reach the problem, zeros included, so the QP keeps one
    sparsity pattern and the solver updates it in place. Ranges are split into one-sided rows as
    `PyConstraint` does. Linking to a problem that does not own every waypoint raises
    `VarNotInVariableSetError`.

    Args:
        name: name of the constraint set (shown in the solver's output)
        vars: the waypoints' `Var`s in trajectory order (at least one), each over the same joints
        lower: lower bound per row; `-np.inf` for none
        upper: upper bound per row; `np.inf` for none
        stencil: Dense or CSR mask of possible non-zeros in `jacobian(Q)`, shape
            (rows, n_waypoints * n_dof). `None` for all of them.
        epsilon: forward-difference step of the default Jacobian
        coeff: merit coefficient per row (scalar or one per row)

    Raises:
        WaypointCountError: `vars` is empty.
        VarSizeMismatchError: the `Var`s hold different numbers of joints.
        StencilShapeError: `stencil` has the wrong shape.
    """

    def __init__(
        self,
        name: str,
        vars: Iterable[Var],
        lower: npt.ArrayLike,
        upper: npt.ArrayLike,
        stencil: npt.ArrayLike | scipy.sparse.csr_matrix | None = None,
        epsilon: float = DEFAULT_EPSILON,
        coeff: float | Sequence[float] = 1.0,
    ) -> None:
        row_map, bounds = _one_sided_rows(lower, upper)
        waypoints = tuple(vars)
        super().__init__(name, len(row_map), waypoints)
        self.vars = waypoints
        if not self.vars:
            raise WaypointCountError(f"{name}: a trajectory rule needs at least one waypoint")
        sizes = {var.size() for var in self.vars}
        if len(sizes) > 1:
            raise VarSizeMismatchError(f"waypoints hold {sorted(sizes)} joints; expected one size")
        n_values = np.asarray(lower, dtype=float).size
        n_dof = self.vars[0].size()
        width = len(self.vars) * n_dof
        mask: npt.NDArray[np.bool_] | scipy.sparse.csr_matrix
        if isinstance(stencil, scipy.sparse.csr_matrix):
            mask = stencil
            # A mask denotes membership. CSR assembly would sum a derivative at a repeated index.
            if not mask.has_canonical_format:
                mask = mask.copy()
                mask.sum_duplicates()
        elif stencil is None:
            mask = np.ones((n_values, width), dtype=bool)
        else:
            mask = np.asarray(stencil, dtype=bool)
        if mask.shape != (n_values, width):
            raise StencilShapeError(f"stencil is {mask.shape}, expected {(n_values, width)}")
        self.epsilon = epsilon
        self._row_map = row_map
        self._n_values = n_values
        # the shapes jacobian(Q) may return: flat over Q, or one axis per waypoint and joint
        self._jacobian_shape = (n_values, width)
        self._jacobian_shape_per_waypoint = (n_values, len(self.vars), n_dof)
        self._coeff: np.ndarray = np.broadcast_to(np.asarray(coeff, dtype=float), (n_values,))[
            row_map
        ]
        self._bounds = bounds
        self._rows = len(row_map)
        # (output row, column of Q) of every entry the problem sees
        self._entry_rows: npt.NDArray[np.int32 | np.int64]
        self._entry_cols: npt.NDArray[np.int32 | np.int64]
        self._entry_rows, self._entry_cols = mask[row_map].nonzero()

    # -- what a subclass writes ------------------------------------------------------------

    def f(self, Q: np.ndarray) -> npt.ArrayLike:
        """The rule's values over the trajectory `Q`, one per row of `lower` / `upper`.

        `Q` holds one row per waypoint. `getValues` raises `ValueShapeError` unless the result
        has shape (rows,).
        """
        raise NotImplementedError

    def jacobian(self, Q: np.ndarray) -> np.ndarray:
        """d f / d Q, shape (rows, n_waypoints * n_dof) or (rows, n_waypoints, n_dof).

        Rows: one per constraint value.
        Columns: one per decision variable, which is every joint of every waypoint.

        Default: a forward difference over all of `Q`, in the first shape. `getJacobian` raises
        `JacobianShapeError` for any other shape, a transposed one included.
        """
        shape = Q.shape
        return calcForwardNumJac(
            lambda x: np.asarray(self.f(x.reshape(shape)), dtype=float).ravel(),
            Q.ravel(),
            self.epsilon,
        ).toarray()

    # -- the ConstraintSet interface -------------------------------------------------------

    def trajectory(self) -> np.ndarray:
        """The waypoints' current joint values, one row per waypoint."""
        return np.vstack([np.asarray(var.value()) for var in self.vars])

    @override
    def getValues(self) -> np.ndarray:
        values = np.asarray(self.f(self.trajectory()), dtype=float)
        if values.shape != (self._n_values,):
            raise ValueShapeError(
                f"{self.getName()}: f(Q) must return shape ({self._n_values},), got {values.shape}"
            )
        return values[self._row_map]

    @override
    def getBounds(self) -> list[Bounds]:
        return self._bounds

    def _jacobian_entries(self, Q: np.ndarray) -> npt.NDArray[np.float64]:
        """Values at the fixed (output row, local column) entries, including structural zeros."""
        dense = np.asarray(self.jacobian(Q), dtype=float)
        if dense.shape not in (self._jacobian_shape, self._jacobian_shape_per_waypoint):
            raise JacobianShapeError(
                f"{self.getName()}: jacobian(Q) must return shape {self._jacobian_shape}"
                f" or {self._jacobian_shape_per_waypoint}, got {dense.shape}"
            )
        rows = self._row_map[self._entry_rows]
        return dense.reshape(self._jacobian_shape)[rows, self._entry_cols]

    @override
    def getJacobian(self) -> scipy.sparse.csr_matrix:
        n_vars = _linked_width(self)
        entries = self._jacobian_entries(self.trajectory())
        # a waypoint's columns start at its Var's index in the decision vector
        problem_cols = np.concatenate([var.getIndex() + np.arange(var.size()) for var in self.vars])
        return scipy.sparse.csr_matrix(
            (
                entries,
                (self._entry_rows, problem_cols[self._entry_cols]),
            ),
            shape=(self._rows, n_vars),
        )

    @override
    def update(self) -> int:
        return self._rows

    @override
    def getCoefficients(self) -> np.ndarray:
        return np.array(self._coeff)


# Joint names of a planar base as a URDF writes it out: x and y prismatic, yaw revolute.
DEFAULT_BASE_JOINTS = ("base_x", "base_y", "base_theta")


def _base_columns(var: Var, base_joints: Sequence[str]) -> tuple[int, int, int]:
    """Positions of the base's x, y and yaw joints in `var`'s joints."""
    names = list(var.name())
    missing = [joint for joint in base_joints if joint not in names]
    if missing:
        raise BaseJointNotFoundError(f"base joints {missing} are not among {names}")
    ix, iy, ith = (names.index(joint) for joint in base_joints)
    return ix, iy, ith


# Below this half-turn [rad], d/dh (h / sin h) is taken from its series: the closed form
# cancels to 0 / 0. Both agree to 1e-9 here.
_SMALL_HALF_TURN = 1e-3


def _arc_scale(half_turn: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """h / sin h, the arc length over the chord of an arc turning 2h, and its derivative in h.

    Exact at h = 0 (1 and 0), finite for |h| < pi, so for turns under a full revolution.
    """
    scale = 1.0 / np.sinc(half_turn / np.pi)
    small = np.abs(half_turn) < _SMALL_HALF_TURN
    safe = np.where(small, 1.0, half_turn)
    sin = np.sin(safe)
    d_scale = np.where(
        small,
        half_turn / 3 + 7 * half_turn**3 / 90,
        (sin - safe * np.cos(safe)) / sin**2,
    )
    return scale, d_scale


class _DiffDriveSteps:
    """Each step's forward travel, sideways slip, turn and arc length, with their Jacobians.

    Step i runs from waypoint i to waypoint i + 1, and is measured along the mean heading
    th_m = (th_i + th_{i+1}) / 2, the direction of a constant-curvature arc's chord:
    forward = dx cos th_m + dy sin th_m, slip = dx sin th_m - dy cos th_m, turn = dth.
    forward is the chord; the arc through it is longer on a turning step,
    arc = forward * (dth / 2) / sin(dth / 2), which holds for |dth| < 2 pi.
    Each Jacobian is dense over the trajectory, shape (steps, n_waypoints * n_dof).

    Differential drive only: the step model assumes the base's x, y joints sit on the axle's
    midpoint and that it moves along its heading. For another kind of base (car-like,
    omnidirectional, legged), derive a step model from that base's kinematics instead.
    """

    def __init__(self, Q: npt.NDArray[np.float64], cols: tuple[int, int, int]) -> None:
        ix, iy, ith = cols
        n, dof = Q.shape
        th = Q[:, ith]
        dx, dy, dth = np.diff(Q[:, ix]), np.diff(Q[:, iy]), np.diff(th)
        mid = 0.5 * (th[:-1] + th[1:])
        s, c = np.sin(mid), np.cos(mid)
        self.forward = dx * c + dy * s
        self.slip = dx * s - dy * c
        self.turn: npt.NDArray[np.float64] = dth
        steps = np.arange(n - 1)

        def pair(
            on_x: np.ndarray, on_y: np.ndarray, on_th: np.ndarray, d_th: float = 0.0
        ) -> npt.NDArray[np.float64]:
            # on_x, on_y: d/d(next waypoint's x, y), the current waypoint's are their negatives;
            # on_th: d/d(either yaw) through th_m, plus d_th times d(dth)/d(yaw)
            jac = np.zeros((n - 1, n, dof))
            jac[steps, steps, ix], jac[steps, steps + 1, ix] = -on_x, on_x
            jac[steps, steps, iy], jac[steps, steps + 1, iy] = -on_y, on_y
            jac[steps, steps, ith] = on_th - d_th
            jac[steps, steps + 1, ith] = on_th + d_th
            return jac.reshape(n - 1, n * dof)

        zeros = np.zeros(n - 1)
        self.d_forward = pair(c, s, -0.5 * self.slip)
        self.d_slip = pair(s, -c, 0.5 * self.forward)
        self.d_turn = pair(zeros, zeros, zeros, 1.0)

        scale, d_scale = _arc_scale(0.5 * dth)
        self.arc: npt.NDArray[np.float64] = self.forward * scale
        # product rule, with d(dth / 2) = d_turn / 2
        self.d_arc: npt.NDArray[np.float64] = (
            scale[:, None] * self.d_forward + (0.5 * self.forward * d_scale)[:, None] * self.d_turn
        )


def _step_stencil(n: int, dof: int, cols: tuple[int, int, int]) -> np.ndarray:
    """Per step, the base joints of its two waypoints: shape (n - 1, n * dof)."""
    mask = np.zeros((n - 1, n, dof), dtype=bool)
    steps = np.arange(n - 1)
    for col in cols:
        mask[steps, steps, col] = True
        mask[steps, steps + 1, col] = True
    return mask.reshape(n - 1, n * dof)


def _require_waypoints(vars: Sequence[Var], needed: int, rule: str) -> None:
    if len(vars) < needed:
        raise WaypointCountError(f"{rule} needs at least {needed} waypoints, got {len(vars)}")


Seconds = NewType("Seconds", float)
"""Elapsed time between adjacent waypoints in seconds."""

type _JointValues = Annotated[npt.NDArray[np.float64], "model joint order, rad or m"]
type _JointSpeeds = Annotated[npt.NDArray[np.float64], "model joint order, rad/s or m/s"]
type _JointAccelerations = Annotated[npt.NDArray[np.float64], "model joint order, rad/s² or m/s²"]
type _JointEfforts = Annotated[npt.NDArray[np.float64], "model joint order, Nm or N"]


def _checked_time_step(dt: object, name: str) -> Seconds:
    """Validate a Python scalar before using it as a centred difference step."""
    if isinstance(dt, bool) or not isinstance(dt, (int, float, np.integer, np.floating)):
        raise InvalidTimeStepError(f"{name}: dt must be a real scalar in seconds")
    try:
        step = Seconds(float(dt))
    except OverflowError as exc:
        raise InvalidTimeStepError(f"{name}: dt is outside the range of a double") from exc
    squared = step * step
    # The largest finite-difference coefficient is 2 / dt² at the centre.
    if not (step > 0 and squared > 0 and isfinite(squared) and isfinite(2 / squared)):
        raise InvalidTimeStepError(f"{name}: expected a finite positive dt in seconds, got {dt}")
    return step


class JointTorque(PyTrajectoryConstraint):
    """Bound joint efforts at interior waypoints of a uniformly timed trajectory.

    At waypoint i, evaluate inverse dynamics with centred velocity and acceleration.
    Rows run over waypoints first, then joints. Each row touches all the joints of
    waypoints i-1, i and i+1. Friction, endpoints and motion between samples are excluded.

    Args:
        vars: At least three position variables in time order. Unwrap continuous joints.
        dynamics: Model of the same ordered joints, with any payloads already attached.
        limit: Non-negative symmetric limits in joint order (Nm for revolute, N for prismatic).
        dt: Fixed time between adjacent waypoints, in seconds.
        name: Constraint set name in the solver.
        coeff: Merit coefficient, scalar or one per effort before splitting range rows.

    Raises:
        WaypointCountError: Fewer than three waypoints.
        VarSizeMismatchError: A waypoint and the model have different joint counts.
        JointOrderError: Joint names or their order differ from the model.
        InvalidTimeStepError: The time step is non-positive or unusable for differencing.
        JointTorqueLimitError: The limits are invalid or have the wrong shape.
    """

    def __init__(
        self,
        vars: Sequence[Var],
        dynamics: RigidBodyDynamics,
        limit: Annotated[npt.ArrayLike, "model joint order, Nm or N"],
        dt: Seconds,
        name: str = "joint_torque",
        coeff: float | Sequence[float] = 1.0,
    ) -> None:
        _require_waypoints(vars, 3, "JointTorque")
        step = _checked_time_step(dt, name)
        joint_names = [joint.name() for joint in dynamics.getJointIds()]
        dof = len(joint_names)
        for i, var in enumerate(vars):
            if var.size() != dof:
                raise VarSizeMismatchError(
                    f"{name}: waypoint {i} has {var.size()} joints, dynamics has {dof}"
                )
            names = var.name()
            if names != joint_names:
                raise JointOrderError(f"{name}: waypoint {i} has {names}, expected {joint_names}")

        try:
            limits = np.asarray(limit)
        except (TypeError, ValueError) as exc:
            raise JointTorqueLimitError(f"{name}: expected {dof} real joint limits") from exc
        if not dof or limits.shape != (dof,) or limits.dtype.kind not in "fiu":
            raise JointTorqueLimitError(f"{name}: expected {dof} real joint limits, got {limits!r}")
        limits = np.asarray(limits, dtype=float)
        if not np.isfinite(limits).all() or (limits < 0).any():
            raise JointTorqueLimitError(
                f"{name}: limits must be finite and non-negative, got {limits}"
            )

        n = len(vars)
        upper = np.tile(limits, n - 2)
        # Three consecutive waypoints per output, with all joint pairs coupled at each one.
        neighbours = scipy.sparse.diags([1, 1, 1], [0, 1, 2], shape=(n - 2, n), dtype=bool)
        stencil = scipy.sparse.kron(neighbours, np.ones((dof, dof), dtype=bool), format="csr")
        super().__init__(name, vars, -upper, upper, stencil, coeff=coeff)
        self._dynamics = dynamics
        self._dt = step

    def _states(
        self, Q: _JointValues
    ) -> Iterator[tuple[_JointValues, _JointSpeeds, _JointAccelerations]]:
        """One state per interior waypoint, identical for evaluation and linearisation."""
        expected = self._jacobian_shape_per_waypoint[1:]
        if Q.shape != expected:
            raise TrajectoryShapeError(
                f"{self.getName()}: trajectory is {Q.shape}, expected {expected}"
            )
        if not np.isfinite(Q).all():
            raise NonFiniteDynamicsError(f"{self.getName()}: expected finite joint positions")
        velocity = (Q[2:] - Q[:-2]) / (2 * self._dt)
        acceleration = np.diff(Q, n=2, axis=0) / self._dt**2
        if not np.isfinite(velocity).all() or not np.isfinite(acceleration).all():
            raise NonFiniteDynamicsError(f"{self.getName()}: non-finite speed or acceleration")
        return zip(Q[1:-1], velocity, acceleration, strict=True)

    @override
    def f(self, Q: _JointValues) -> _JointEfforts:
        """Return the effort of each interior waypoint, in joint order."""
        efforts = np.concatenate(
            [self._dynamics.inverseDynamics(q, v, a) for q, v, a in self._states(Q)]
        )
        if not np.isfinite(efforts).all():
            raise NonFiniteDynamicsError(f"{self.getName()}: non-finite joint effort")
        return efforts

    def _blocks(self, Q: _JointValues) -> npt.NDArray[np.float64]:
        """Per effort, the derivatives w.r.t. previous, current and next joint positions."""
        partials = [
            self._dynamics.inverseDynamicsDerivatives(q, v, a) for q, v, a in self._states(Q)
        ]
        derivatives = np.stack(partials, axis=1)
        if not np.isfinite(derivatives).all():
            raise NonFiniteDynamicsError(
                f"{self.getName()}: non-finite inverse dynamics derivative"
            )
        dq, dv, da = derivatives
        speed = dv / (2 * self._dt)
        inertia = da / self._dt**2
        blocks = np.stack((inertia - speed, dq - 2 * inertia, inertia + speed), axis=2)
        if not np.isfinite(blocks).all():
            raise NonFiniteDynamicsError(f"{self.getName()}: non-finite trajectory derivative")
        return blocks

    @override
    def _jacobian_entries(self, Q: _JointValues) -> npt.NDArray[np.float64]:
        # CSR order is waypoint, output joint, neighbour, input joint. Split only the rows.
        blocks = self._blocks(Q).reshape(self._n_values, -1)
        return blocks[self._row_map].ravel()

    @override
    def jacobian(self, Q: _JointValues) -> npt.NDArray[np.float64]:
        """Expand the local derivatives for inspection. The solver reads the blocks directly."""
        blocks = self._blocks(Q)
        n, dof = Q.shape
        jac = np.zeros((n - 2, dof, n, dof))
        for i, block in enumerate(blocks):
            jac[i, :, i : i + 3] = block
        return jac.reshape((n - 2) * dof, n, dof)


class DiffDriveNoSlip(PyTrajectoryConstraint):
    """A differential-drive base does not slide sideways between waypoints.

    Value per step: the sideways slip dx sin th_m - dy cos th_m [m], held at zero (or within
    `tol`). The chord of a constant-curvature arc points along the mean heading th_m, so
    every motion a differential drive can make at constant wheel speeds between two waypoints
    satisfies it exactly, and a sideways shuffle does not.
    Analytic Jacobian: d(slip)/d(x, y) = +-(sin th_m, -cos th_m), d(slip)/d(th) = forward / 2.

    Args:
        vars: the waypoints' `Var`s in trajectory order (at least two)
        base_joints: names of the base's x, y and yaw joints
        tol: allowed slip per step [m]; 0 makes each row an equality
    """

    def __init__(
        self,
        vars: Sequence[Var],
        base_joints: Sequence[str] = DEFAULT_BASE_JOINTS,
        tol: float = 0.0,
        name: str = "diff_drive_no_slip",
        coeff: float | Sequence[float] = 1.0,
    ) -> None:
        _require_waypoints(vars, 2, "DiffDriveNoSlip")
        self.cols = _base_columns(vars[0], base_joints)
        steps = len(vars) - 1
        stencil = _step_stencil(len(vars), vars[0].size(), self.cols)
        super().__init__(
            name, vars, np.full(steps, -tol), np.full(steps, tol), stencil, coeff=coeff
        )

    def f(self, Q: np.ndarray) -> np.ndarray:
        return _DiffDriveSteps(Q, self.cols).slip

    def jacobian(self, Q: np.ndarray) -> np.ndarray:
        return _DiffDriveSteps(Q, self.cols).d_slip


class DiffDriveWheelSpeed(PyTrajectoryConstraint):
    """Each drive wheel's rim speed stays within `max_wheel_speed`, at time step `dt`.

    Values: the right wheels' speeds (arc + turn * track / 2) / dt for every step, then the
    left wheels' (arc - turn * track / 2) / dt [m/s], each in [-max, max]. arc is the length of
    the constant-curvature arc through the step, forward * (dth / 2) / sin(dth / 2), so each
    value is that wheel's exact travel at constant wheel speeds. The chord, forward, would read
    a turning step short, by 4% at 1 rad per step. Bounding the wheels rather than x, y and yaw
    separately is what a differential drive's motors impose: turning on the spot costs as much
    wheel speed as driving straight.

    Args:
        vars: the waypoints' `Var`s in trajectory order (at least two)
        track_width: distance between the drive wheels [m]
        max_wheel_speed: highest rim speed of either wheel [m/s]
        dt: time between waypoints [s]
        base_joints: names of the base's x, y and yaw joints
    """

    def __init__(
        self,
        vars: Sequence[Var],
        track_width: float,
        max_wheel_speed: float,
        dt: float,
        base_joints: Sequence[str] = DEFAULT_BASE_JOINTS,
        name: str = "diff_drive_wheel_speed",
        coeff: float | Sequence[float] = 1.0,
    ) -> None:
        _require_waypoints(vars, 2, "DiffDriveWheelSpeed")
        self.cols = _base_columns(vars[0], base_joints)
        self.half_track, self.dt = 0.5 * track_width, dt
        steps = len(vars) - 1
        stencil = _step_stencil(len(vars), vars[0].size(), self.cols)
        bound = np.full(2 * steps, max_wheel_speed)
        super().__init__(name, vars, -bound, bound, np.vstack([stencil, stencil]), coeff=coeff)

    def f(self, Q: np.ndarray) -> np.ndarray:
        d = _DiffDriveSteps(Q, self.cols)
        turn = self.half_track * d.turn
        return np.concatenate([d.arc + turn, d.arc - turn]) / self.dt

    def jacobian(self, Q: np.ndarray) -> np.ndarray:
        d = _DiffDriveSteps(Q, self.cols)
        turn = self.half_track * d.d_turn
        return np.vstack([d.d_arc + turn, d.d_arc - turn]) / self.dt


class DiffDriveAcceleration(PyTrajectoryConstraint):
    """The base's forward and yaw accelerations stay within bounds, at time step `dt`.

    Values: the change in forward speed between neighbouring steps, (forward_{i+1} -
    forward_i) / dt^2 [m/s^2], for every pair of steps, then the change in yaw rate,
    (turn_{i+1} - turn_i) / dt^2 [rad/s^2]. With `from_rest` a standing step comes before the
    first one, so the base must speed up from zero within the bound; `to_rest` puts one after
    the last, so it must stop.

    Args:
        vars: the waypoints' `Var`s in trajectory order
        max_accel: highest forward acceleration and deceleration [m/s^2]
        max_yaw_accel: highest yaw acceleration [rad/s^2]
        dt: time between waypoints [s]
        from_rest: the base starts at rest
        to_rest: the base ends at rest
        base_joints: names of the base's x, y and yaw joints
    """

    def __init__(
        self,
        vars: Sequence[Var],
        max_accel: float,
        max_yaw_accel: float,
        dt: float,
        from_rest: bool = True,
        to_rest: bool = True,
        base_joints: Sequence[str] = DEFAULT_BASE_JOINTS,
        name: str = "diff_drive_acceleration",
        coeff: float | Sequence[float] = 1.0,
    ) -> None:
        # one step at least; without a standing step at either end, two to compare
        _require_waypoints(vars, max(2, 3 - int(from_rest) - int(to_rest)), "DiffDriveAcceleration")
        self.cols = _base_columns(vars[0], base_joints)
        self.dt, self.from_rest, self.to_rest = dt, from_rest, to_rest
        steps = _step_stencil(len(vars), vars[0].size(), self.cols)
        padded = self._pad(steps)
        changes = padded[1:] | padded[:-1]
        n_rows = len(changes)
        lower = np.concatenate([np.full(n_rows, -max_accel), np.full(n_rows, -max_yaw_accel)])
        super().__init__(name, vars, lower, -lower, np.vstack([changes, changes]), coeff=coeff)

    def _pad[Scalar: np.generic](self, per_step: npt.NDArray[Scalar]) -> npt.NDArray[Scalar]:
        """`per_step` with a standing step before and after, as `from_rest`/`to_rest` ask."""
        blank = np.zeros((1, *per_step.shape[1:]), dtype=per_step.dtype)
        parts = [blank] if self.from_rest else []
        parts.append(per_step)
        if self.to_rest:
            parts.append(blank)
        return np.concatenate(parts)

    def _change(self, per_step: npt.NDArray[np.float64]) -> npt.NDArray[np.float64]:
        padded = self._pad(per_step)
        return (padded[1:] - padded[:-1]) / self.dt**2

    def f(self, Q: np.ndarray) -> np.ndarray:
        d = _DiffDriveSteps(Q, self.cols)
        return np.concatenate([self._change(d.forward), self._change(d.turn)])

    def jacobian(self, Q: np.ndarray) -> np.ndarray:
        d = _DiffDriveSteps(Q, self.cols)
        return np.vstack([self._change(d.d_forward), self._change(d.d_turn)])
