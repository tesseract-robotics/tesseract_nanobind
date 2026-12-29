"""
trajopt_ifopt Python bindings - variables, constraints, and costs for IFOPT-based trajectory optimization
"""

from collections.abc import Callable, Sequence
import enum
from typing import Annotated, overload

import numpy
from numpy.typing import NDArray
import scipy.sparse

import tesseract_robotics.collision
import tesseract_robotics.common
import tesseract_robotics.environment
import tesseract_robotics.kinematics


class DegenerateAxisError(ValueError):
    """A CartAxis axis argument is zero or not finite."""

class NotTwoStateConstraintError(ValueError):
    """
    CartPosConstraint.calcValues(source_vals, target_vals) on a constraint on one state.
    """

class ConstraintNotLinkedError(RuntimeError):
    """getJacobian() on a constraint set that is not linked to variables yet."""

class BoundsSizeError(ValueError):
    """
    A bounds list whose length is not the number of rows or values it bounds.
    """

class JointValuesSizeError(ValueError):
    """joint_vals whose length is not the constraint's number of joints."""

class VarSizeMismatchError(ValueError):
    """toTrajArray over Vars of different sizes."""

class VarNotInVariableSetError(ValueError):
    """
    A constraint linked to a variable set that does not hold its Vars, or a collision constraint built on a Var that is not in a NodesVariables.
    """

class NodeOwnershipError(ValueError):
    """
    A Node handed to NodesVariables that is in a variable set already, or twice.
    """

class NodeParentUnavailableError(RuntimeError):
    """Node.getParent on a Node of a variable set C++ owns (a planner's)."""

class NumericalJacobianSizeError(ValueError):
    """
    calcForwardNumJac over a function whose output length changes between calls.
    """

class BoundsType(enum.Enum):
    UNBOUNDED = 0

    EQUALITY = 1

    LOWER_BOUND = 2

    UPPER_BOUND = 3

    RANGE_BOUND = 4

class RangeBoundHandling(enum.Enum):
    KEEP_AS_IS = 0

    SPLIT_TO_TWO_INEQUALITIES = 1

class Bounds:
    def __init__(self, lower: float = 0.0, upper: float = 0.0) -> None:
        """Create bounds with lower and upper limits"""

    def set(self, lower: float, upper: float) -> None:
        """Set both lower and upper bounds"""

    def setLower(self, lower: float) -> None:
        """Set the lower bound"""

    def getLower(self) -> float:
        """Get the lower bound value"""

    def setUpper(self, upper: float) -> None:
        """Set the upper bound"""

    def getUpper(self) -> float:
        """Get the upper bound value"""

    def getType(self) -> BoundsType:
        """Get the cached bound classification"""

    def __iadd__(self, scalar: float) -> Bounds:
        """Shift both limits up by scalar and reclassify the bounds type"""

    def __isub__(self, scalar: float) -> Bounds:
        """Shift both limits down by scalar and reclassify the bounds type"""

class Component:
    def getName(self) -> str:
        """Get the component name"""

    def getRows(self) -> int:
        """Get the number of rows"""

    def getValues(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
        """Get the current values (variables, or constraint / cost values)"""

    def getBounds(self) -> list[Bounds]:
        """Get the bounds, one per row"""

class Variables(Component):
    def setVariables(self, x: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float]) -> None:
        """Set the variable values from a flat decision vector"""

    def getHash(self) -> int:
        """Get the variable hash for caching"""

class Differentiable(Component):
    class Mode(enum.Enum):
        STACK_ROWS = 0
        """One row per value"""

        SUM_TO_SCALAR = 1
        """All values summed into one row"""

    def getJacobian(self) -> scipy.sparse.csr_matrix:
        """
        Get the Jacobian (sparse matrix); a constraint set must be linked to variables first
        """

    def isDynamic(self) -> bool:
        """Whether this component can change its number of rows"""

    def isScalar(self) -> bool:
        """Whether this component is scalar or stacked"""

    def getNonZeros(self) -> int:
        """Estimated number of non-zero entries in the Jacobian"""

    def update(self) -> int:
        """Recompute sizing/state for dynamic-sized components"""

    def getCoefficients(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
        """Get the coefficient vector"""

class ConstraintSet(Differentiable):
    @overload
    def __init__(self, name: str, n_constraints: int) -> None:
        """Create a constraint set with name and number of constraints"""

    @overload
    def __init__(self, name: str, n_constraints: int, vars: Sequence[Var]) -> None:
        """
        Create a Python constraint over the given Vars. Linking raises VarNotInVariableSetError if the variable set does not own every Var.
        """

    def linkWithVariables(self, x: Variables) -> None:
        """Connect the constraint with the optimization variables"""

    def getVariables(self) -> Variables | None:
        """
        The linked optimization variables, or None before linking or after a rejected link.
        """

    def getJacobian(self) -> scipy.sparse.csr_matrix:
        """Get the constraint Jacobian (sparse matrix)"""

    def update(self) -> int:
        """Recompute sizing/state for dynamic-sized components"""

    def getCoefficients(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
        """Get the coefficient vector"""

class Var:
    @overload
    def __init__(self, index: int, name: str, value: float, bounds: Bounds = ...) -> None:
        """
        Create a standalone scalar variable at index of the decision vector; a value outside bounds is clamped into them
        """

    @overload
    def __init__(self, index: int, identifier: str, names: Sequence[str], values: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], bounds: Sequence[Bounds]) -> None:
        """
        Create a standalone vector variable starting at index of the decision vector; values outside bounds are clamped into them
        """

    def getIdentifier(self) -> str:
        """Get the identifier for the variable segment"""

    def getParent(self) -> Node | None:
        """The Node holding this variable, or None for a standalone Var"""

    def getIndex(self) -> int:
        """Get the starting index of this variable segment"""

    def size(self) -> int:
        """Get the number of elements in this variable segment"""

    def value(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
        """Get the current variable values"""

    def name(self) -> list[str]:
        """Get the variable names"""

    def bounds(self) -> list[Bounds]:
        """Get the variable bounds"""

    def setVariables(self, x: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float]) -> None:
        """Set the variable values from the full decision vector"""

class Node:
    def __init__(self, node_name: str = 'Node') -> None:
        """Create a node with an optional name"""

    def getName(self) -> str:
        """Get the name of this node"""

    def getParent(self) -> NodesVariables | None:
        """
        The NodesVariables holding this node (kept alive by the result), or None before it is handed to one. Raises NodeParentUnavailableError for a Node of a set C++ owns (a planner's, handed to a profile's create), even during that call
        """

    @overload
    def addVar(self, name: str, value: float, bounds: Bounds = ...) -> Var:
        """Add a scalar variable to this node"""

    @overload
    def addVar(self, name: str, child_names: Sequence[str], values: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], bounds: Sequence[Bounds]) -> Var:
        """Add a vector-valued variable to this node"""

    def setVarBounds(self, name: str, bounds: Sequence[Bounds]) -> None:
        """
        Replace the bounds of a variable, one per element, and clamp its values into them. Raises RuntimeError once the node is in a NodesVariables, and IndexError for an unknown name
        """

    def hasVar(self, name: str) -> bool:
        """Check whether this node has a variable by name"""

    def getVar(self, name: str) -> Var:
        """Get a variable by name"""

    def getValues(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
        """Get all variable values as a single vector"""

    def getBounds(self) -> list[Bounds]:
        """Get all variable bounds"""

    def size(self) -> int:
        """Get total number of scalar decision variables"""

    def setVariables(self, x: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float]) -> None:
        """Update all variable values from the full decision vector"""

class NodesVariables(Variables):
    def __init__(self, variable_name: str, nodes: Sequence[Node]) -> None:
        """
        Create the variable set from its nodes, in order; takes ownership of the nodes, which become unusable through the caller's references (read them back with getNode / getNodes). Raises NodeOwnershipError for a Node given twice or already in a set
        """

    def getNode(self, opt_idx: int) -> Node:
        """Get node based on index"""

    def getNodes(self) -> list[Node]:
        """Get all nodes"""

    def getDim(self) -> int:
        """Get the dimensions of every node"""

def createNodesVariables(variable_name: str, joint_names: Sequence[str], initial_values: Sequence[Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float]], bounds: Sequence[Bounds]) -> NodesVariables:
    """
    Create NodesVariables with one vector Var per node.

    Args:
        variable_name: Name for the variable set
        joint_names: Joint name for each DOF
        initial_values: List of initial joint value vectors (one per waypoint)
        bounds: Joint bounds (shared across all waypoints)
    """

def interpolate(start: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float], end: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float], steps: int) -> list[Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]]:
    """Interpolate between two joint vectors, returning 'steps' waypoints"""

@overload
def toBounds(limits: Annotated[NDArray[numpy.float64], dict(shape=(None, 2), writable=False)] | Sequence[Sequence[float]]) -> list[Bounds]:
    """Convert Nx2 matrix [lower, upper] to vector of Bounds"""

@overload
def toBounds(lower_limits: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float], upper_limits: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float]) -> list[Bounds]:
    """Convert lower/upper limit vectors to vector of Bounds"""

def getClosestValidPoint(input: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float], bounds: Sequence[Bounds]) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
    """input clamped into bounds, entry by entry"""

def calcBoundsErrors(input: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float], bounds: Sequence[Bounds]) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
    """
    Signed bound error per entry: input - lower below the lower bound (negative), input - upper above the upper bound (positive), else 0
    """

def calcBoundsViolations(input: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float], bounds: Sequence[Bounds]) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
    """Bound violation per entry: the magnitude of calcBoundsErrors"""

def calcNumericalConstraintGradient(variables: Variables, constraint_set: ConstraintSet, epsilon: float = 1e-08) -> scipy.sparse.csr_matrix:
    """
    Forward-difference Jacobian of constraint_set's values over variables (sparse matrix). Perturbs each variable in turn through variables.setVariables, calling update() and getValues(), and restores the variables afterwards.
    """

def calcForwardNumJac(f: Callable[[Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)]], Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float]], x: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float], epsilon: float) -> scipy.sparse.csr_matrix:
    """
    Forward-difference Jacobian of f at x (sparse matrix, len(f(x)) x len(x)); raises NumericalJacobianSizeError if f's output length changes
    """

def toTrajArray(joint_positions: Sequence[Var]) -> Annotated[NDArray[numpy.float64], dict(shape=(None, None), order='C')]:
    """The Vars' values as a waypoints x joints matrix, one row per Var"""

def toJointTrajectory(joint_positions: Sequence[Var]) -> tesseract_robotics.common.JointTrajectory:
    """
    A JointTrajectory with one JointState (the Var's names and values) per Var
    """

class CartPosConstraint(ConstraintSet):
    @overload
    def __init__(self, position_var: Var, manip: tesseract_robotics.kinematics.JointGroup, source_frame: tesseract_robotics.common.LinkId | str, target_frame: tesseract_robotics.common.LinkId | str, source_frame_offset: tesseract_robotics.common.Isometry3d, target_frame_offset: tesseract_robotics.common.Isometry3d, name: str = 'CartPos', range_bound_handling: RangeBoundHandling = RangeBoundHandling.SPLIT_TO_TWO_INEQUALITIES) -> None:
        """Create Cartesian position constraint"""

    @overload
    def __init__(self, position_var: Var, coeffs: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], bounds: Sequence[Bounds], manip: tesseract_robotics.kinematics.JointGroup, source_frame: tesseract_robotics.common.LinkId | str, target_frame: tesseract_robotics.common.LinkId | str, source_frame_offset: tesseract_robotics.common.Isometry3d, target_frame_offset: tesseract_robotics.common.Isometry3d, name: str = 'CartPos', range_bound_handling: RangeBoundHandling = RangeBoundHandling.SPLIT_TO_TWO_INEQUALITIES) -> None:
        """
        Create Cartesian position constraint with per-axis coefficients and bounds. coeffs and bounds are both length 6, ordered [x, y, z, rx, ry, rz]; a zero coefficient frees that axis.
        """

    @overload
    def __init__(self, source_var: Var, target_var: Var, manip: tesseract_robotics.kinematics.JointGroup, source_frame: tesseract_robotics.common.LinkId | str, target_frame: tesseract_robotics.common.LinkId | str, source_frame_offset: tesseract_robotics.common.Isometry3d, target_frame_offset: tesseract_robotics.common.Isometry3d, name: str = 'CartPos', range_bound_handling: RangeBoundHandling = RangeBoundHandling.SPLIT_TO_TWO_INEQUALITIES) -> None:
        """
        Create a Cartesian position constraint with the source frame at the state source_var and the target frame at the state target_var; the same Var twice gives the one-state form
        """

    @overload
    def __init__(self, source_var: Var, target_var: Var, coeffs: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], bounds: Sequence[Bounds], manip: tesseract_robotics.kinematics.JointGroup, source_frame: tesseract_robotics.common.LinkId | str, target_frame: tesseract_robotics.common.LinkId | str, source_frame_offset: tesseract_robotics.common.Isometry3d, target_frame_offset: tesseract_robotics.common.Isometry3d, name: str = 'CartPos', range_bound_handling: RangeBoundHandling = RangeBoundHandling.SPLIT_TO_TWO_INEQUALITIES) -> None:
        """
        The two-state form with per-axis coefficients and bounds, both of length 6
        """

    @overload
    def calcValues(self, joint_vals: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float]) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
        """Calculate error values for given joint values"""

    @overload
    def calcValues(self, source_vals: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float], target_vals: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float]) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
        """
        Calculate error values with the source frame at source_vals and the target frame at target_vals, for a constraint on two states
        """

    def calcJacobianBlock(self, joint_vals: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float]) -> scipy.sparse.csr_matrix:
        """
        The constraint Jacobian at joint_vals (sparse matrix, sized like getJacobian()); needs linked variables
        """

    def getValues(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
        """Get current constraint values"""

    def setTargetPose(self, target_frame_offset: tesseract_robotics.common.Isometry3d) -> None:
        """Set the target pose - critical for online planning!"""

    def getTargetPose(self) -> tesseract_robotics.common.Isometry3d:
        """Get the target pose for the constraint"""

    def getCurrentPose(self) -> tesseract_robotics.common.Isometry3d:
        """Get current TCP pose in world frame"""

    @property
    def use_numeric_differentiation(self) -> bool:
        """If true, use numeric differentiation (default: false)"""

    @use_numeric_differentiation.setter
    def use_numeric_differentiation(self, arg: bool, /) -> None: ...

class JointPosConstraint(ConstraintSet):
    @overload
    def __init__(self, target: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], position_var: Var, coeffs: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], name: str = 'JointPos', range_bound_handling: RangeBoundHandling = RangeBoundHandling.SPLIT_TO_TWO_INEQUALITIES) -> None:
        """Create joint position constraint with target values"""

    @overload
    def __init__(self, bounds: Sequence[Bounds], position_var: Var, coeffs: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], name: str = 'JointPos', range_bound_handling: RangeBoundHandling = RangeBoundHandling.SPLIT_TO_TWO_INEQUALITIES) -> None:
        """
        Create joint position constraint with one bound per joint: an equality, a one-sided limit or a range. coeffs has length n_dof, 1 (one weight for every joint) or 0 (weight 1 for every joint). A range becomes two one-sided rows unless range_bound_handling is KEEP_AS_IS.
        """

    def getValues(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
        """Get current constraint values"""

class JointVelConstraint(ConstraintSet):
    @overload
    def __init__(self, targets: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], position_vars: Sequence[Var], coeffs: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], name: str = 'JointVel') -> None:
        """Create joint velocity constraint with target values"""

    @overload
    def __init__(self, bounds: Sequence[Bounds], position_vars: Sequence[Var], coeffs: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], name: str = 'JointVel', range_bound_handling: RangeBoundHandling = RangeBoundHandling.SPLIT_TO_TWO_INEQUALITIES) -> None:
        """
        Create the constraint with one bound per joint, the same for every step: an equality, a one-sided limit or a range. The rows are undivided finite differences, so the bounds are per step. coeffs has length n_dof, 1 (one weight for every joint) or 0 (weight 1 for every joint). A range becomes a lower-bound row followed by an upper-bound row unless range_bound_handling is KEEP_AS_IS, which TrajOptQPProblem refuses.
        """

    def getValues(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
        """Get current constraint values"""

class JointAccelConstraint(ConstraintSet):
    @overload
    def __init__(self, targets: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], position_vars: Sequence[Var], coeffs: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], name: str = 'JointAccel') -> None:
        """Create joint acceleration constraint with target values"""

    @overload
    def __init__(self, bounds: Sequence[Bounds], position_vars: Sequence[Var], coeffs: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], name: str = 'JointAccel', range_bound_handling: RangeBoundHandling = RangeBoundHandling.SPLIT_TO_TWO_INEQUALITIES) -> None:
        """
        Create the constraint with one bound per joint, the same for every step: an equality, a one-sided limit or a range. The rows are undivided finite differences, so the bounds are per step. coeffs has length n_dof, 1 (one weight for every joint) or 0 (weight 1 for every joint). A range becomes a lower-bound row followed by an upper-bound row unless range_bound_handling is KEEP_AS_IS, which TrajOptQPProblem refuses.
        """

    def getValues(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
        """Get current constraint values"""

class NonFiniteCollisionStateError(ValueError):
    """A collision query contains a nonfinite joint value."""

class InvalidCastCountError(ValueError):
    """A collision gradient requires a nonnegative cast count."""

class CollisionCoeffData:
    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, default_collision_coeff: float) -> None: ...

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    __hash__: None = None

    def setDefaultCollisionCoeff(self, arg: float, /) -> None: ...

    def getDefaultCollisionCoeff(self) -> float: ...

    @overload
    def setCollisionCoeff(self, obj1: tesseract_robotics.common.LinkId | str, obj2: tesseract_robotics.common.LinkId | str, collision_coeff: float) -> None: ...

    @overload
    def setCollisionCoeff(self, pair: tesseract_robotics.common.LinkIdPair | tuple[str, str], collision_coeff: float) -> None: ...

    def getCollisionCoeff(self, pair: tesseract_robotics.common.LinkIdPair | tuple[str, str]) -> float: ...

    def getCollisionCoeffPairData(self) -> dict[tesseract_robotics.common.LinkIdPair, float]:
        """Every pair with a coefficient: {LinkIdPair: coeff}"""

    def hasZeroCoeff(self, pair: tesseract_robotics.common.LinkIdPair | tuple[str, str]) -> bool:
        """
        Whether the pair's coefficient is 0 (collision checking switched off for it)
        """

    def getPairsWithZeroCoeff(self) -> set[tesseract_robotics.common.LinkIdPair]:
        """The pairs whose coefficient is 0 (collision checking switched off)"""

class TrajOptCollisionConfig:
    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, margin: float, coeff: float, request: tesseract_robotics.collision.ContactRequest = ..., type: tesseract_robotics.collision.CollisionEvaluatorType = tesseract_robotics.collision.CollisionEvaluatorType.DISCRETE, longest_valid_segment_length: float = 0.005, check_program_mode: tesseract_robotics.collision.CollisionCheckProgramType = tesseract_robotics.collision.CollisionCheckProgramType.ALL) -> None: ...

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    __hash__: None = None

    @property
    def enabled(self) -> bool: ...

    @enabled.setter
    def enabled(self, arg: bool, /) -> None: ...

    @property
    def contact_manager_config(self) -> tesseract_robotics.collision.ContactManagerConfig: ...

    @contact_manager_config.setter
    def contact_manager_config(self, arg: tesseract_robotics.collision.ContactManagerConfig, /) -> None: ...

    @property
    def collision_check_config(self) -> tesseract_robotics.collision.CollisionCheckConfig: ...

    @collision_check_config.setter
    def collision_check_config(self, arg: tesseract_robotics.collision.CollisionCheckConfig, /) -> None: ...

    @property
    def collision_coeff_data(self) -> CollisionCoeffData: ...

    @collision_coeff_data.setter
    def collision_coeff_data(self, arg: CollisionCoeffData, /) -> None: ...

    @property
    def collision_margin_buffer(self) -> float: ...

    @collision_margin_buffer.setter
    def collision_margin_buffer(self, arg: float, /) -> None: ...

    @property
    def max_num_cnt(self) -> int: ...

    @max_num_cnt.setter
    def max_num_cnt(self, arg: int, /) -> None: ...

class LinkGradientResults:
    def __init__(self) -> None: ...

    @property
    def has_gradient(self) -> bool: ...

    @has_gradient.setter
    def has_gradient(self, arg: bool, /) -> None: ...

    @property
    def gradient(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]: ...

    @gradient.setter
    def gradient(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], /) -> None: ...

    @property
    def translation_vector(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]: ...

    @translation_vector.setter
    def translation_vector(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], /) -> None: ...

    @property
    def jacobian(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None, None), order='F')]: ...

    @jacobian.setter
    def jacobian(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(None, None), order='F')] | Sequence[Sequence[float]], /) -> None: ...

    @property
    def scale(self) -> float: ...

    @scale.setter
    def scale(self, arg: float, /) -> None: ...

    @property
    def cc_type(self) -> tesseract_robotics.collision.ContinuousCollisionType: ...

    @cc_type.setter
    def cc_type(self, arg: tesseract_robotics.collision.ContinuousCollisionType, /) -> None: ...

    def clear(self) -> None: ...

class GradientResults:
    def __init__(self) -> None: ...

    @property
    def gradients(self) -> list[LinkGradientResults]: ...

    @gradients.setter
    def gradients(self, arg: Sequence[LinkGradientResults], /) -> None: ...

    @property
    def cc_gradients(self) -> list[LinkGradientResults]: ...

    @cc_gradients.setter
    def cc_gradients(self, arg: Sequence[LinkGradientResults], /) -> None: ...

    @property
    def error(self) -> float: ...

    @error.setter
    def error(self, arg: float, /) -> None: ...

    @property
    def error_with_buffer(self) -> float: ...

    @error_with_buffer.setter
    def error_with_buffer(self, arg: float, /) -> None: ...

    @property
    def contact_index(self) -> int:
        """
        For a grouped result, the index in its link pair's original contact vector.
        """

    def contributes(self, fixed0: bool, fixed1: bool) -> bool:
        """Whether this contact contributes at a free endpoint."""

    def clear(self) -> None: ...

class LinkMaxError:
    def __init__(self) -> None: ...

    @property
    def has_error(self) -> list[bool]: ...

    @has_error.setter
    def has_error(self, arg: Sequence[bool], /) -> None: ...

    @property
    def error(self) -> list[float]: ...

    @error.setter
    def error(self, arg: Sequence[float], /) -> None: ...

    @property
    def error_with_buffer(self) -> list[float]: ...

    @error_with_buffer.setter
    def error_with_buffer(self, arg: Sequence[float], /) -> None: ...

    def getMaxError(self) -> float: ...

    def getMaxErrorWithBuffer(self) -> float: ...

class GradientResultsSet:
    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, reserve: int) -> None: ...

    @property
    def key(self) -> tesseract_robotics.common.LinkIdPair: ...

    @key.setter
    def key(self, arg: tesseract_robotics.common.LinkIdPair | tuple[str, str], /) -> None: ...

    @property
    def shape_key(self) -> tuple[tuple[int, int], tuple[int, int]]: ...

    @shape_key.setter
    def shape_key(self, arg: tuple[tuple[int, int], tuple[int, int]], /) -> None: ...

    @property
    def coeff(self) -> float: ...

    @coeff.setter
    def coeff(self, arg: float, /) -> None: ...

    @property
    def is_continuous(self) -> bool: ...

    @is_continuous.setter
    def is_continuous(self, arg: bool, /) -> None: ...

    @property
    def max_error(self) -> list[LinkMaxError]: ...

    @max_error.setter
    def max_error(self, arg: Sequence[LinkMaxError], /) -> None: ...

    @property
    def results(self) -> list[GradientResults]: ...

    @results.setter
    def results(self, arg: Sequence[GradientResults], /) -> None: ...

    def add(self, gradient_result: GradientResults) -> None: ...

    def getMaxErrorResult(self, fixed0: bool, fixed1: bool) -> GradientResults | None:
        """
        Copy the first largest unbuffered error at a free endpoint, or return None if none contributes.
        """

    def getMaxError(self) -> float: ...

    def getMaxErrorT0(self) -> float: ...

    def getMaxErrorT1(self) -> float: ...

    def getMaxErrorWithBuffer(self) -> float: ...

    def getMaxErrorWithBufferT0(self) -> float: ...

    def getMaxErrorWithBufferT1(self) -> float: ...

class CollisionCacheData:
    def __init__(self) -> None: ...

    @property
    def contact_results_map(self) -> tesseract_robotics.collision.ContactResultMap: ...

    @contact_results_map.setter
    def contact_results_map(self, arg: tesseract_robotics.collision.ContactResultMap, /) -> None: ...

    @property
    def gradient_results_sets(self) -> list[GradientResultsSet]: ...

    @gradient_results_sets.setter
    def gradient_results_sets(self, arg: Sequence[GradientResultsSet], /) -> None: ...

@overload
def getGradient(dof_vals: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], contact_result: tesseract_robotics.collision.ContactResult, margin: float, margin_buffer: float, manip: tesseract_robotics.kinematics.JointGroup) -> GradientResults:
    """Gradient of one discrete contact at `dof_vals`."""

@overload
def getGradient(dof_vals0: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], dof_vals1: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], contact_result: tesseract_robotics.collision.ContactResult, margin: float, margin_buffer: float, manip: tesseract_robotics.kinematics.JointGroup, cast_count: int = 1) -> GradientResults:
    """
    Gradient of one contact on a segment. Pass evaluator.getCastCount(dof_vals0, dof_vals1) for subdivided sweeps or discrete samples. The default is one continuous cast.
    """

class DiscreteCollisionEvaluator:
    def calcCollisions(self, dof_vals: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float], max_allowed: int) -> CollisionCacheData:
        """
        Check collisions at dof_vals, keeping at most max_allowed contacts per link pair; returns the contacts and their gradient result sets
        """

    def getJointGroup(self) -> tesseract_robotics.kinematics.JointGroup: ...

    def getCollisionMarginBuffer(self) -> float: ...

    def getCollisionMarginData(self) -> tesseract_robotics.common.CollisionMarginData: ...

    def getCollisionCoeffData(self) -> CollisionCoeffData: ...

class SingleTimestepCollisionEvaluator(DiscreteCollisionEvaluator):
    def __init__(self, manip: tesseract_robotics.kinematics.JointGroup, env: tesseract_robotics.environment.Environment, collision_config: TrajOptCollisionConfig, dynamic_environment: bool = False) -> None: ...

class DiscreteCollisionConstraint(ConstraintSet):
    def __init__(self, collision_evaluator: DiscreteCollisionEvaluator, position_var: Var, max_num_cnt: int = 1, fixed_sparsity: bool = False, name: str = 'DiscreteCollision') -> None: ...

    def getValues(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]: ...

    def setBounds(self, bounds: Sequence[Bounds]) -> None:
        """Set the bounds, one per row; raises BoundsSizeError otherwise"""

    def getCollisionEvaluator(self) -> DiscreteCollisionEvaluator: ...

class ContinuousCollisionEvaluator:
    def calcCollisionData(self, dof_vals0: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float], dof_vals1: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float], vars0_fixed: bool, vars1_fixed: bool, max_allowed: int) -> CollisionCacheData:
        """
        Check collisions along the segment dof_vals0 -> dof_vals1, keeping at most max_allowed contacts per link pair; returns the contacts and their gradient result sets
        """

    def getCastCount(self, dof_vals0: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float], dof_vals1: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float]) -> int:
        """Number of equal casts for this segment, or zero for discrete samples."""

    def getJointGroup(self) -> tesseract_robotics.kinematics.JointGroup: ...

    def getCollisionMarginBuffer(self) -> float: ...

    def getCollisionMarginData(self) -> tesseract_robotics.common.CollisionMarginData: ...

    def getCollisionCoeffData(self) -> CollisionCoeffData: ...

class LVSDiscreteCollisionEvaluator(ContinuousCollisionEvaluator):
    def __init__(self, manip: tesseract_robotics.kinematics.JointGroup, env: tesseract_robotics.environment.Environment, collision_config: TrajOptCollisionConfig, dynamic_environment: bool = False) -> None: ...

class LVSContinuousCollisionEvaluator(ContinuousCollisionEvaluator):
    def __init__(self, manip: tesseract_robotics.kinematics.JointGroup, env: tesseract_robotics.environment.Environment, collision_config: TrajOptCollisionConfig, dynamic_environment: bool = False) -> None: ...

class ContinuousCollisionConstraint(ConstraintSet):
    def __init__(self, collision_evaluator: ContinuousCollisionEvaluator, position_var0: Var, position_var1: Var, fixed0: bool = False, fixed1: bool = False, max_num_cnt: int = 1, fixed_sparsity: bool = False, name: str = 'LVSCollision') -> None: ...

    def getValues(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]: ...

    def setBounds(self, bounds: Sequence[Bounds]) -> None:
        """Set the bounds, one per row; raises BoundsSizeError otherwise"""

    def getCollisionEvaluator(self) -> ContinuousCollisionEvaluator: ...

class DiscreteCollisionConstraintD(ConstraintSet):
    def __init__(self, collision_evaluator: DiscreteCollisionEvaluator, position_var: Var, name: str = 'DiscreteCollision') -> None:
        """
        Create a discrete collision constraint with one row per contact (rows change on update())
        """

    def getValues(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]: ...

    def setBounds(self, bounds: Sequence[Bounds]) -> None:
        """Set the bounds, one per row; raises BoundsSizeError otherwise"""

    def getCollisionEvaluator(self) -> DiscreteCollisionEvaluator: ...

class ContinuousCollisionConstraintD(ConstraintSet):
    def __init__(self, collision_evaluator: ContinuousCollisionEvaluator, position_var0: Var, position_var1: Var, fixed0: bool = False, fixed1: bool = False, name: str = 'LVSCollision') -> None:
        """
        Create a continuous collision constraint with one row per contact (rows change on update())
        """

    def getValues(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]: ...

    def setBounds(self, bounds: Sequence[Bounds]) -> None:
        """Set the bounds, one per row; raises BoundsSizeError otherwise"""

    def getCollisionEvaluator(self) -> ContinuousCollisionEvaluator: ...

class ContinuousCollisionNumericalConstraint(ConstraintSet):
    def __init__(self, collision_evaluator: ContinuousCollisionEvaluator, position_var0: Var, position_var1: Var, fixed0: bool = False, fixed1: bool = False, max_num_cnt: int = 1, fixed_sparsity: bool = False, name: str = 'LVSCollision') -> None:
        """Create continuous collision constraint with numerical jacobians"""

    def getValues(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]: ...

    def setBounds(self, bounds: Sequence[Bounds]) -> None:
        """Set the bounds, one per row; raises BoundsSizeError otherwise"""

    def getCollisionEvaluator(self) -> ContinuousCollisionEvaluator: ...

class DiscreteCollisionNumericalConstraint(ConstraintSet):
    def __init__(self, collision_evaluator: DiscreteCollisionEvaluator, position_var: Var, max_num_cnt: int = 1, fixed_sparsity: bool = False, name: str = 'DiscreteCollisionNumerical') -> None:
        """Create discrete collision constraint with numerical jacobians"""

    def getValues(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]: ...

    def setBounds(self, bounds: Sequence[Bounds]) -> None:
        """Set the bounds, one per row; raises BoundsSizeError otherwise"""

    def calcValues(self, joint_vals: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float]) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]: ...

    def calcJacobianBlock(self, joint_vals: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float]) -> scipy.sparse.csr_matrix:
        """
        The constraint Jacobian at joint_vals (sparse matrix, sized like getJacobian()); needs linked variables and an update() since the last variable change
        """

    def getCollisionEvaluator(self) -> DiscreteCollisionEvaluator: ...

class JointJerkConstraint(ConstraintSet):
    @overload
    def __init__(self, targets: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], position_vars: Sequence[Var], coeffs: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], name: str = 'JointJerk') -> None:
        """Create joint jerk constraint (requires 4+ consecutive waypoints)"""

    @overload
    def __init__(self, bounds: Sequence[Bounds], position_vars: Sequence[Var], coeffs: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], name: str = 'JointJerk', range_bound_handling: RangeBoundHandling = RangeBoundHandling.SPLIT_TO_TWO_INEQUALITIES) -> None:
        """
        Create the constraint with one bound per joint, the same for every step: an equality, a one-sided limit or a range. The rows are undivided finite differences, so the bounds are per step. coeffs has length n_dof, 1 (one weight for every joint) or 0 (weight 1 for every joint). A range becomes a lower-bound row followed by an upper-bound row unless range_bound_handling is KEEP_AS_IS, which TrajOptQPProblem refuses.
        """

    def getValues(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
        """Get current constraint values"""

class CartLineInfo:
    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, manip: tesseract_robotics.kinematics.JointGroup, source_frame: tesseract_robotics.common.LinkId | str, target_frame: tesseract_robotics.common.LinkId | str, target_frame_offset1: tesseract_robotics.common.Isometry3d, target_frame_offset2: tesseract_robotics.common.Isometry3d, source_frame_offset: tesseract_robotics.common.Isometry3d, indices: Annotated[NDArray[numpy.int32], dict(shape=(None,), order='C')] | Sequence[int]) -> None:
        """
        Create the info of a line from target_frame_offset1 to target_frame_offset2
        """

    @overload
    def __init__(self, manip: tesseract_robotics.kinematics.JointGroup, source_frame: tesseract_robotics.common.LinkId | str, target_frame: tesseract_robotics.common.LinkId | str, target_frame_offset1: tesseract_robotics.common.Isometry3d, target_frame_offset2: tesseract_robotics.common.Isometry3d, source_frame_offset: tesseract_robotics.common.Isometry3d) -> None:
        """Create the info of a line, constraining all 6 indices"""

    @overload
    def __init__(self, manip: tesseract_robotics.kinematics.JointGroup, source_frame: tesseract_robotics.common.LinkId | str, target_frame: tesseract_robotics.common.LinkId | str, target_frame_offset1: tesseract_robotics.common.Isometry3d, target_frame_offset2: tesseract_robotics.common.Isometry3d) -> None:
        """
        Create the info of a line, with an identity source_frame_offset and all 6 indices
        """

    @property
    def manip(self) -> tesseract_robotics.kinematics.JointGroup:
        """The joint group"""

    @manip.setter
    def manip(self, arg: tesseract_robotics.kinematics.JointGroup, /) -> None: ...

    @property
    def source_frame(self) -> tesseract_robotics.common.LinkId:
        """TCP frame"""

    @source_frame.setter
    def source_frame(self, arg: tesseract_robotics.common.LinkId | str, /) -> None: ...

    @property
    def target_frame(self) -> tesseract_robotics.common.LinkId:
        """Reference frame"""

    @target_frame.setter
    def target_frame(self, arg: tesseract_robotics.common.LinkId | str, /) -> None: ...

    @property
    def source_frame_offset(self) -> tesseract_robotics.common.Isometry3d:
        """TCP offset"""

    @source_frame_offset.setter
    def source_frame_offset(self, arg: tesseract_robotics.common.Isometry3d, /) -> None: ...

    @property
    def target_frame_offset1(self) -> tesseract_robotics.common.Isometry3d:
        """Line start pose"""

    @target_frame_offset1.setter
    def target_frame_offset1(self, arg: tesseract_robotics.common.Isometry3d, /) -> None: ...

    @property
    def target_frame_offset2(self) -> tesseract_robotics.common.Isometry3d:
        """Line end pose"""

    @target_frame_offset2.setter
    def target_frame_offset2(self, arg: tesseract_robotics.common.Isometry3d, /) -> None: ...

    @property
    def indices(self) -> Annotated[NDArray[numpy.int32], dict(shape=(None,), order='C')]:
        """DOF indices to constrain: default {0,1,2,3,4,5}"""

    @indices.setter
    def indices(self, arg: Annotated[NDArray[numpy.int32], dict(shape=(None,), order='C')] | Sequence[int], /) -> None: ...

class CartLineConstraint(ConstraintSet):
    def __init__(self, info: CartLineInfo, position_var: Var, coeffs: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], name: str = 'CartLine') -> None:
        """Create Cartesian line constraint"""

    def getValues(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
        """Get current constraint values"""

    def setBounds(self, bounds: Sequence[Bounds]) -> None:
        """Set the bounds, one per row; raises BoundsSizeError otherwise"""

    def getLine(self) -> tuple[tesseract_robotics.common.Isometry3d, tesseract_robotics.common.Isometry3d]:
        """The line's two end poses (target_frame_offset1, target_frame_offset2)"""

    def getInfo(self) -> CartLineInfo:
        """The constraint's CartLineInfo"""

    def getJacobian(self) -> scipy.sparse.csr_matrix:
        """Get the constraint Jacobian (sparse matrix), one row per index"""

    def calcJacobianBlock(self, joint_vals: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float]) -> scipy.sparse.csr_matrix:
        """
        The constraint Jacobian at joint_vals (sparse matrix, sized like getJacobian()); needs linked variables
        """

    def calcValues(self, joint_vals: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float]) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
        """Calculate error values for given joint values"""

    @staticmethod
    def getLinePoint(source_tf: tesseract_robotics.common.Isometry3d, target_tf1: tesseract_robotics.common.Isometry3d, target_tf2: tesseract_robotics.common.Isometry3d) -> tesseract_robotics.common.Isometry3d:
        """Find nearest point on line (uses SLERP for orientation)"""

    @property
    def use_numeric_differentiation(self) -> bool:
        """If true, use numeric differentiation (default: false)"""

    @use_numeric_differentiation.setter
    def use_numeric_differentiation(self, arg: bool, /) -> None: ...

class CartAxisKinematics:
    """
    A source link axis expressed in a target link's coordinates, v(q) = R_target(q)^T R_source(q) a,
    and its 3 x n Jacobian.
    """

    def __init__(self, manip: tesseract_robotics.kinematics.JointGroup, source_frame: tesseract_robotics.common.LinkId | str, source_axis: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float], target_frame: tesseract_robotics.common.LinkId | str) -> None:
        """
        source_axis is in source link coordinates and normalized. Raises on a link that is not in
        manip or an invalid axis.
        """

    def calcAxis(self, joint_vals: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float]) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]:
        """v at joint_vals"""

    def calcAxisAndJacobian(self, joint_vals: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float]) -> tuple[Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')], Annotated[NDArray[numpy.float64], dict(shape=(3, None), order='F')]]:
        """(v, dv/dq) at joint_vals; dv/dq is 3 x numJoints()"""

    def numJoints(self) -> int: ...

    def getSourceAxis(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]:
        """The unit source axis, in source link coordinates"""

    @staticmethod
    def mostReachableDirection(tangent_jacobian: Annotated[NDArray[numpy.float64], dict(shape=(2, None), order='F')] | Sequence[Sequence[float]]) -> Annotated[NDArray[numpy.float64], dict(shape=(2), order='C')]:
        """
        The unit 2D direction the 2 x n tangent Jacobian moves along most per unit joint step
        """

    @staticmethod
    def toUnitAxis(axis: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float], what: str) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]:
        """
        axis normalized; raises DegenerateAxisError (a ValueError) naming `what` if it is zero or not finite
        """

    SIN_ANGLE_FLOOR: float = 1e-12

class CartAxisConeConstraint(ConstraintSet):
    """
    Keeps the angle between a source link axis and a target link axis at most half_angle: one
    one-sided row, phi(q) = atan2(|a_tgt x v|, a_tgt . v) <= half_angle, in radians. Rotation about
    the source axis stays free. For half_angle near 0 use CartAxisAlignConstraint.
    """

    def __init__(self, position_var: Var, manip: tesseract_robotics.kinematics.JointGroup, source_frame: tesseract_robotics.common.LinkId | str, source_axis: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float], target_frame: tesseract_robotics.common.LinkId | str, target_axis: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float], half_angle: float, coeff: float = 1.0, name: str = 'CartAxisCone') -> None:
        """
        Axes are in their links' coordinates and normalized; 0 < half_angle < pi. Raises on an invalid
        link, axis, half angle or coefficient.
        """

    def calcValues(self, joint_vals: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float]) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
        """The angle phi between the axes for the given joint values"""

    def calcJacobianBlock(self, joint_vals: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float]) -> scipy.sparse.csr_matrix:
        """
        The constraint Jacobian at joint_vals (sparse matrix, sized like getJacobian()); needs linked variables
        """

    def setTargetAxis(self, target_axis: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]) -> None:
        """Set the cone axis, in target link coordinates"""

    def getTargetAxis(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]:
        """The cone axis, normalized"""

    def getHalfAngle(self) -> float:
        """The cone half angle, in radians"""

class CartAxisAlignConstraint(ConstraintSet):
    """
    Points a source link axis along a target link axis; rotation about the axis is free. Two
    equality rows, in radians: the tilt angle times the unit tilt direction, zero only when the
    axes coincide.
    """

    def __init__(self, position_var: Var, manip: tesseract_robotics.kinematics.JointGroup, source_frame: tesseract_robotics.common.LinkId | str, source_axis: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float], target_frame: tesseract_robotics.common.LinkId | str, target_axis: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float], coeff: float = 1.0, name: str = 'CartAxisAlign') -> None:
        """
        Axes are in their links' coordinates and normalized. Raises on an invalid link, axis or
        coefficient.
        """

    def calcValues(self, joint_vals: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float]) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
        """The two tilt rows for the given joint values"""

    def calcJacobianBlock(self, joint_vals: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float]) -> scipy.sparse.csr_matrix:
        """
        The constraint Jacobian at joint_vals (sparse matrix, sized like getJacobian()); needs linked variables
        """

    def setTargetAxis(self, target_axis: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]) -> None:
        """Set the axis to align with, in target link coordinates"""

    def getTargetAxis(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]:
        """The axis to align with, normalized"""

class InverseKinematicsInfo:
    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, manip: tesseract_robotics.kinematics.KinematicGroup, working_frame: tesseract_robotics.common.LinkId | str, tcp_frame: tesseract_robotics.common.LinkId | str, tcp_offset: tesseract_robotics.common.Isometry3d) -> None:
        """Create IK info; raises if manip has no link tcp_frame"""

    @overload
    def __init__(self, manip: tesseract_robotics.kinematics.KinematicGroup, working_frame: tesseract_robotics.common.LinkId | str, tcp_frame: tesseract_robotics.common.LinkId | str) -> None:
        """
        Create IK info with an identity tcp_offset; raises if manip has no link tcp_frame
        """

    @property
    def manip(self) -> tesseract_robotics.kinematics.KinematicGroup:
        """The kinematic group (with IK solver)"""

    @manip.setter
    def manip(self, arg: tesseract_robotics.kinematics.KinematicGroup, /) -> None: ...

    @property
    def working_frame(self) -> tesseract_robotics.common.LinkId:
        """Working frame (not currently used)"""

    @working_frame.setter
    def working_frame(self, arg: tesseract_robotics.common.LinkId | str, /) -> None: ...

    @property
    def tcp_frame(self) -> tesseract_robotics.common.LinkId:
        """TCP frame (not currently used)"""

    @tcp_frame.setter
    def tcp_frame(self, arg: tesseract_robotics.common.LinkId | str, /) -> None: ...

    @property
    def tcp_offset(self) -> tesseract_robotics.common.Isometry3d:
        """TCP offset (not currently used)"""

    @tcp_offset.setter
    def tcp_offset(self, arg: tesseract_robotics.common.Isometry3d, /) -> None: ...

class InverseKinematicsConstraint(ConstraintSet):
    def __init__(self, target_pose: tesseract_robotics.common.Isometry3d, kinematic_info: InverseKinematicsInfo, constraint_var: Var, seed_var: Var, name: str = 'InverseKinematics') -> None:
        """
        Create IK constraint (constraint_var constrained to IK solution seeded from seed_var)
        """

    def getValues(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
        """Get current constraint values"""

    def setBounds(self, bounds: Sequence[Bounds]) -> None:
        """Set the bounds, one per row; raises BoundsSizeError otherwise"""

    def calcJacobianBlock(self, joint_vals: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float]) -> scipy.sparse.csr_matrix:
        """
        The constraint Jacobian at joint_vals, the constraint var's values (sparse matrix, sized like getJacobian()); needs linked variables
        """

    def setTargetPose(self, target_pose: tesseract_robotics.common.Isometry3d) -> None:
        """Set the target pose the IK solution is computed for"""

    def getKinematicInfo(self) -> InverseKinematicsInfo:
        """The constraint's InverseKinematicsInfo"""
