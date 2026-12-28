"""Two aligned shapes that overlap by half their width are in contact, across contact managers.

At such poses the support points of the two shapes lie exactly opposite each other. Accelerated
GJK mixes its last search directions, which then cancel, and coal reported no contact for shapes
50 mm deep in each other (coal-library/coal#937). The scenes are those of tesseract's
collision_aligned_shapes_unit.hpp.
"""

import itertools
import math
from typing import NamedTuple, NewType

import numpy as np
from numpy.typing import NDArray

from tesseract_robotics.collision import (
    ContactRequest,
    ContactResultMap,
    ContactTestType,
    ContinuousContactManager,
    DiscreteContactManager,
)
from tesseract_robotics.common import CollisionMarginData, Isometry3d
from tesseract_robotics.geometry import Box, Cone, Geometry

from ..contact_manager_backends import (
    BULLET_DISCRETE_BVH,
    BULLET_DISCRETE_SIMPLE,
    COAL_DISCRETE_BVH,
    FCL_DISCRETE_BVH,
)

Metres = NewType("Metres", float)
WorldPosition = NewType("WorldPosition", NDArray[np.float64])

# Match the 100 mm primitives and 1 mm contact margin of the C++ scene.
WIDTH = Metres(0.1)
MARGIN = Metres(0.001)
# In metres. Away from the origin, rounding in the relative offset exposes more failures.
FIXED_POSITION = WorldPosition(np.array([-1.0, 0.0, 0.0]))

X, Y, Z = np.eye(3)
BOX_DEPTH = Metres(WIDTH / 2)
# The separation control lies inside the margin, so CLOSEST must return a positive distance.
GAP = Metres(MARGIN / 2)
# Side by side, the shortest way apart is square to the flank of a cone.
CONE_DEPTH = Metres(WIDTH / 2 * WIDTH / math.hypot(WIDTH, WIDTH / 2))


class DepthTolerance(NamedTuple):
    """[m] How far a manager's depth may be from the true one."""

    box: Metres
    cone: Metres


# Every manager reports every contact here; only the exactness of the depth differs.
DEPTH_TOLERANCE = {
    # Exact but for rounding on boxes, 4.9e-17 at worst. Cones by iteration, 4.9e-10 at worst.
    BULLET_DISCRETE_BVH: DepthTolerance(Metres(1e-12), Metres(1e-8)),
    BULLET_DISCRETE_SIMPLE: DepthTolerance(Metres(1e-12), Metres(1e-8)),
    # Exact but for rounding on boxes, 4.2e-17 at worst. Cones by iteration, 1.7e-7 at worst.
    FCL_DISCRETE_BVH: DepthTolerance(Metres(1e-12), Metres(1e-6)),
    # Coal makes the side of a box it prefers 1e-10 longer, 1e-11 at worst. Cones by iteration,
    # 1.7e-7 at worst.
    COAL_DISCRETE_BVH: DepthTolerance(Metres(1e-10), Metres(1e-6)),
}


def _rotation(axis: NDArray[np.float64], quarter_turns: int) -> NDArray[np.float64]:
    """`quarter_turns` times 90 degrees about `axis`, with the sine and cosine as they round."""
    angle = quarter_turns * np.pi / 2
    x, y, z = axis
    cross = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    rotation: NDArray[np.float64] = (
        np.eye(3) + math.sin(angle) * cross + (1 - math.cos(angle)) * cross @ cross
    )
    return rotation


def _pose(position: WorldPosition, rotation: NDArray[np.float64]) -> Isometry3d:
    matrix = np.eye(4)
    matrix[:3, :3] = rotation
    matrix[:3, 3] = position
    return Isometry3d(matrix)


def _wrong_depths(
    manager: DiscreteContactManager,
    shape: Geometry,
    directions: list[NDArray[np.float64]],
    turn_axes: list[NDArray[np.float64]],
    depth: Metres,
    tolerance: Metres,
    offset: Metres = BOX_DEPTH,
) -> list[str]:
    """The poses at which `manager` does not report one contact of `depth` between two `shape`s."""
    for name in ("a", "b"):
        assert manager.addCollisionObject(name, 0, [shape], [Isometry3d.Identity()]), name
    manager.setActiveCollisionObjects(["a", "b"])
    manager.setCollisionMarginData(CollisionMarginData(MARGIN))
    fixed_pose = _pose(FIXED_POSITION, np.eye(3))

    wrong = []
    for direction, axis, side, turns, moved in itertools.product(
        directions, turn_axes, (-1, 1), range(4), ("a", "b")
    ):
        position = WorldPosition(FIXED_POSITION + side * offset * direction)
        manager.setCollisionObjectsTransform(moved, _pose(position, _rotation(axis, turns)))
        manager.setCollisionObjectsTransform("a" if moved == "b" else "b", fixed_pose)
        result = ContactResultMap()
        manager.contactTest(result, ContactRequest(ContactTestType.CLOSEST))
        contacts = result.flattenCopyResults()
        depths = [-contacts[i].distance for i in range(len(contacts))]
        if len(depths) != 1 or not math.isclose(depths[0], depth, abs_tol=tolerance, rel_tol=0.0):
            wrong.append(
                f"{moved} moved by {side * offset} m along {direction}, "
                f"{turns} quarter turns about {axis}, expected {depth} m, got {depths or 'no contact'}"
            )
    return wrong


def test_boxes_that_overlap_by_half_their_width(
    discrete_manager: DiscreteContactManager, discrete_manager_name: str
) -> None:
    wrong = _wrong_depths(
        discrete_manager,
        Box(WIDTH, WIDTH, WIDTH),
        [X, X + Y, X + Y + Z],
        [X, Y, Z],
        BOX_DEPTH,
        DEPTH_TOLERANCE[discrete_manager_name].box,
    )
    assert wrong == []


def test_separated_boxes_inside_the_margin(
    discrete_manager: DiscreteContactManager, discrete_manager_name: str
) -> None:
    wrong = _wrong_depths(
        discrete_manager,
        Box(WIDTH, WIDTH, WIDTH),
        [X],
        [X, Y, Z],
        Metres(-GAP),
        DEPTH_TOLERANCE[discrete_manager_name].box,
        offset=Metres(WIDTH + GAP),
    )
    assert wrong == []


def test_cones_side_by_side(
    discrete_manager: DiscreteContactManager, discrete_manager_name: str
) -> None:
    wrong = _wrong_depths(
        discrete_manager,
        Cone(WIDTH / 2, WIDTH),
        [X],
        [Z],
        CONE_DEPTH,
        DEPTH_TOLERANCE[discrete_manager_name].cone,
    )
    assert wrong == []


def test_quarter_turn_box_during_a_dwell(continuous_manager: ContinuousContactManager) -> None:
    """A stationary sweep and a point query must see the same overlap."""
    manager = continuous_manager
    for name in ("fixed", "moving"):
        assert manager.addCollisionObject(
            name, 0, [Box(WIDTH, WIDTH, WIDTH)], [Isometry3d.Identity()]
        )
    manager.setActiveCollisionObjects(["moving"])
    fixed = WorldPosition(FIXED_POSITION - BOX_DEPTH * X)
    manager.setCollisionObjectsTransform("fixed", _pose(fixed, np.eye(3)))
    manager.setCollisionMarginData(CollisionMarginData(0.0))
    pose = _pose(FIXED_POSITION, _rotation(Z, 1))
    manager.setCollisionObjectsTransformCast({"moving": pose}, {"moving": pose})
    result = ContactResultMap()
    manager.contactTest(result, ContactRequest(ContactTestType.FIRST))
    (contact,) = result.flattenCopyResults()
    # Use the coarsest box accuracy admitted for the discrete queries above.
    assert math.isclose(
        -contact.distance,
        BOX_DEPTH,
        abs_tol=max(t.box for t in DEPTH_TOLERANCE.values()),
        rel_tol=0.0,
    )
