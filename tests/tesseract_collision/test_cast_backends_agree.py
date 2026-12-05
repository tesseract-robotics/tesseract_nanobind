"""What every cast manager must agree on, against closed-form sweeps past a sphere.

A static sphere of radius `OBSTACLE_RADIUS_M` sits at the origin; one shape is swept above it.
Every continuous manager reports the same signed distance, contact type, end transform and, where
the shape's support along the normal is a single point or an exactly level face, the same contact
time and contact point.

They differ where several hull vertices lie within a millimetre of the support but not within a
micrometre: Bullet averages every vertex within `BULLET_EPSILON` = 1 mm of the support
(tesseract `bullet_utils.cpp` `GetAverageSupport`), Coal only those within 1 um (tesseract_collision_coal
`coal_utils.cpp` `getAverageSupportFromConvex`). For a box tilted by half a millimetre Bullet takes
the bottom face's centre for the contact point and Coal the lowest edge, so `cc_time` and
`nearest_points_local` differ by a value each backend's rule gives in closed form
(`TILTED_CC_TIME`, `TILTED_LOCAL_POINT`). Coal's is the exact time of closest approach. TrajOpt
builds its collision gradient from these two fields, which is why the same problem plans to
different paths on the two backends.

For a contact pinned to one end of the sweep, Bullet's `nearest_points_local` is the witness, as
the field's contract asks, and Coal's the supporting face's centre: a defect of the Coal plugin
(#487). `PINNED_LOCAL_POINT` pins each manager's value as reported, in closed form, and
`PAIR_PINNED_LOCAL_POINT` does the same for a pair of two moving links, where Bullet reports
each link's witness too.
"""

import numpy as np
import pytest

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.collision import (
    ContactRequest,
    ContactResultMap,
    ContactTestType,
    ContinuousCollisionType,
)
from tesseract_robotics.common import CollisionMarginData, GeneralResourceLocator, Isometry3d
from tesseract_robotics.examples.glass_upright_example import (
    END_JOINTS_RAD,
    SPHERE_RADIUS_M,
    SPHERE_XYZ_M,
    START_JOINTS_RAD,
)
from tesseract_robotics.geometry import Box, GeometriesConst, Sphere
from tesseract_robotics.planning import Pose, Robot, create_obstacle, sphere

from ..contact_manager_backends import (
    BULLET_CAST_BVH,
    BULLET_CAST_SIMPLE,
    COAL_CAST_BVH,
    activate_manager,
)

OBSTACLE = "obstacle"
MOVING = "moving"
# [m] The static sphere at the origin.
OBSTACLE_RADIUS_M = 0.1
# [m] Contact margin: wider than every gap below, so each sweep reports its one pair.
MARGIN_M = 0.5
# [m] Radius of the swept sphere and edge of the swept cube.
MOVING_SPHERE_RADIUS_M = 0.05
BOX_SIDE_M = 0.2
HALF_SIDE_M = BOX_SIDE_M / 2
# [m] Height of the moving shape's centre above the obstacle's.
HEIGHT_M = 0.4
# [m] Sweep along x: the moving centre passes over the obstacle two thirds of the way through.
X0_M = -1.0
X1_M = 0.5
T_OVER = (0.0 - X0_M) / (X1_M - X0_M)
# [m] Drop of one bottom edge of the tilted cube: between Coal's 1 um and Bullet's 1 mm support
# tie windows, by a factor of 500 and 2 either way.
TILT_DROP_M = 0.5e-3
TILT_RAD = float(np.arcsin(TILT_DROP_M / BOX_SIDE_M))
# [rad] A turn large enough to change which hull vertices support the sweep.
TURN_RAD = 1.0
# [m] Lift of the receding and approaching cube, and how far off its face centre the obstacle is.
LIFT_M = 0.3
OFFSET_M = 0.05

# [m] Distance: GJK on a sphere or box converges to rounding; 1e-11 is the largest error measured
# on macOS arm64, this is 1000 times that.
DISTANCE_TOL_M = 1e-8
# [m] Witness and contact points: GJK fixes a point only to about the square root of its distance
# error, sqrt(1e-12 m^2) = 1e-6 m (Bullet's sphere witness strays 3.4e-7 m on macOS arm64); 10 times
# that.
POINT_TOL_M = 1e-5
# Contact time: the point tolerance over the sweep's length.
CC_TIME_TOL = POINT_TOL_M / (X1_M - X0_M)
# [m] Transforms are passed through, not computed: rounding only.
TRANSFORM_TOL_M = 1e-12
# The glass-upright sweeps: distances agree to 6.6e-6 m on macOS arm64 (EPA in penetration,
# rounding outside it); 0.1 mm keeps 15 times that and stays a hundredth of TrajOpt's 10 mm margin.
ROBOT_DISTANCE_TOL_M = 1e-4
# [m] TrajOpt's query margin for the glass-upright profile: 10 mm margin plus 10 mm buffer.
ROBOT_MARGIN_M = 0.02
# Waypoints of the straight joint interpolation the glass-upright problem is seeded with.
SEED_STATES = 11
GROUP = "manipulator"


def _pose(xyz, rotation=None):
    matrix = np.eye(4)
    if rotation is not None:
        matrix[:3, :3] = rotation
    matrix[:3, 3] = xyz
    return matrix


def _rot_y(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def _rot_z(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _cube():
    return Box(BOX_SIDE_M, BOX_SIDE_M, BOX_SIDE_M)


def _cast(manager, geometry, start, end):
    """Sweep `geometry` from `start` to `end` past the obstacle; the one result, read by link id."""
    for name, shape in ((OBSTACLE, Sphere(OBSTACLE_RADIUS_M)), (MOVING, geometry)):
        shapes = GeometriesConst()
        shapes.append(shape)
        assert manager.addCollisionObject(name, 0, shapes, [Isometry3d(np.eye(4))])
    manager.setActiveCollisionObjects([MOVING])
    manager.setCollisionMarginData(CollisionMarginData(MARGIN_M))
    manager.setCollisionObjectsTransform(MOVING, Isometry3d(start), Isometry3d(end))
    contacts = ContactResultMap()
    manager.contactTest(contacts, ContactRequest(ContactTestType.ALL))
    (result,) = contacts.flattenCopyResults()
    slot = [link.name() for link in result.link_ids].index(MOVING)
    return result, slot


def _cast_pair(manager, sweeps):
    """Sweep the cube and the sphere, both active, through `sweeps`; the one result and each slot."""
    for name, shape in ((CUBE, _cube()), (BALL, Sphere(OBSTACLE_RADIUS_M))):
        shapes = GeometriesConst()
        shapes.append(shape)
        assert manager.addCollisionObject(name, 0, shapes, [Isometry3d(np.eye(4))])
    manager.setActiveCollisionObjects([CUBE, BALL])
    manager.setCollisionMarginData(CollisionMarginData(MARGIN_M))
    for name, (start, end) in sweeps.items():
        manager.setCollisionObjectsTransform(name, Isometry3d(start), Isometry3d(end))
    contacts = ContactResultMap()
    manager.contactTest(contacts, ContactRequest(ContactTestType.ALL))
    (result,) = contacts.flattenCopyResults()
    names = [link.name() for link in result.link_ids]
    return result, {name: names.index(name) for name in sweeps}


# The tilted cube's lowest bottom edge, R_y(TILT_RAD) applied to its local (+h, 0, -h) side.
_EDGE_X_M = HALF_SIDE_M * (np.cos(TILT_RAD) - np.sin(TILT_RAD))
_EDGE_Z_M = HEIGHT_M - HALF_SIDE_M * (np.cos(TILT_RAD) + np.sin(TILT_RAD))


def _contact_time(support_x_m, support_z_m):
    """`cc_time` both backends compute from a support point at local offset (x, z) at the two poses.

    The witness is the hull's point straight above the obstacle, on the lowest edge's swept strip;
    the time is the witness's distance to the start support over its summed distance to both.
    """
    witness = np.array([0.0, _EDGE_Z_M])
    to_start = np.linalg.norm(witness - (X0_M + support_x_m, support_z_m))
    to_end = np.linalg.norm(witness - (X1_M + support_x_m, support_z_m))
    return to_start / (to_start + to_end)


# Bullet's support is the bottom face's centre, R_y(TILT_RAD) (0, 0, -h); Coal's the lowest edge,
# whose time is the exact time it passes over the obstacle.
_FACE_CENTRE_TIME = _contact_time(
    -HALF_SIDE_M * np.sin(TILT_RAD), HEIGHT_M - HALF_SIDE_M * np.cos(TILT_RAD)
)
_EDGE_TIME = _contact_time(_EDGE_X_M, _EDGE_Z_M)
TILTED_CC_TIME = {
    BULLET_CAST_BVH: _FACE_CENTRE_TIME,
    BULLET_CAST_SIMPLE: _FACE_CENTRE_TIME,
    COAL_CAST_BVH: _EDGE_TIME,
}
TILTED_LOCAL_POINT = {
    BULLET_CAST_BVH: (0.0, 0.0, -HALF_SIDE_M),
    BULLET_CAST_SIMPLE: (0.0, 0.0, -HALF_SIDE_M),
    COAL_CAST_BVH: (HALF_SIDE_M, 0.0, -HALF_SIDE_M),
}

BETWEEN = ContinuousCollisionType.CCType_Between
TIME0 = ContinuousCollisionType.CCType_Time0
TIME1 = ContinuousCollisionType.CCType_Time1
SWEPT_SPHERE_DISTANCE_M = HEIGHT_M - MOVING_SPHERE_RADIUS_M - OBSTACLE_RADIUS_M
SWEPT_CUBE_DISTANCE_M = HEIGHT_M - HALF_SIDE_M - OBSTACLE_RADIUS_M

# Sweeps whose support along the normal is one point or an exactly level face: every field agrees.
# (geometry, start, end, distance, cc_type, cc_time, contact point in the link's frame or None
# where the turn leaves it to the backend's choice of a level face's vertices)
AGREED_SWEEPS = {
    "sphere": (
        lambda: Sphere(MOVING_SPHERE_RADIUS_M),
        _pose((X0_M, 0.0, HEIGHT_M)),
        _pose((X1_M, 0.0, HEIGHT_M)),
        SWEPT_SPHERE_DISTANCE_M,
        BETWEEN,
        T_OVER,
        (0.0, 0.0, -MOVING_SPHERE_RADIUS_M),
    ),
    "sphere turning about y": (
        lambda: Sphere(MOVING_SPHERE_RADIUS_M),
        _pose((X0_M, 0.0, HEIGHT_M)),
        _pose((X1_M, 0.0, HEIGHT_M), _rot_y(TURN_RAD)),
        SWEPT_SPHERE_DISTANCE_M,
        BETWEEN,
        T_OVER,
        None,
    ),
    "cube": (
        _cube,
        _pose((X0_M, 0.0, HEIGHT_M)),
        _pose((X1_M, 0.0, HEIGHT_M)),
        SWEPT_CUBE_DISTANCE_M,
        BETWEEN,
        T_OVER,
        (0.0, 0.0, -HALF_SIDE_M),
    ),
    "cube turning about z": (
        _cube,
        _pose((X0_M, 0.0, HEIGHT_M)),
        _pose((X1_M, 0.0, HEIGHT_M), _rot_z(np.pi / 2)),
        SWEPT_CUBE_DISTANCE_M,
        BETWEEN,
        T_OVER,
        (0.0, 0.0, -HALF_SIDE_M),
    ),
}

# A cube moving straight off or onto the obstacle, its face centre OFFSET_M beside it: the contact
# is pinned to one end of the sweep.
PINNED_SWEEPS = {
    "receding": (
        _pose((OFFSET_M, 0.0, HEIGHT_M)),
        _pose((OFFSET_M, 0.0, HEIGHT_M + LIFT_M)),
        TIME0,
        0.0,
    ),
    "approaching": (
        _pose((OFFSET_M, 0.0, HEIGHT_M + LIFT_M)),
        _pose((OFFSET_M, 0.0, HEIGHT_M)),
        TIME1,
        1.0,
    ),
}

# `nearest_points_local` of a pinned contact, in the link's start frame, as each manager reports it.
# The witness is the point of the cube's bottom face straight above the obstacle, OFFSET_M beside
# the face centre; on the approaching sweep it lies on the end pose's face, LIFT_M below the start.
_RECEDING_WITNESS = (-OFFSET_M, 0.0, -HALF_SIDE_M)
_APPROACHING_WITNESS = (-OFFSET_M, 0.0, -HALF_SIDE_M - LIFT_M)
PINNED_LOCAL_POINT = {
    "receding": {
        BULLET_CAST_BVH: _RECEDING_WITNESS,
        BULLET_CAST_SIMPLE: _RECEDING_WITNESS,
        # A defect of the Coal plugin (#487): its `sweepWitnessInLinkFrame` reports the supporting
        # face's centre, where the field's contract asks for the nearest point. Once the plugin is
        # fixed this row is `_RECEDING_WITNESS`, as Bullet's.
        COAL_CAST_BVH: (0.0, 0.0, -HALF_SIDE_M),
    },
    "approaching": {
        BULLET_CAST_BVH: _APPROACHING_WITNESS,
        BULLET_CAST_SIMPLE: _APPROACHING_WITNESS,
        # The same defect (#487), at the end pose's face centre. Once the plugin is fixed this row is
        # `_APPROACHING_WITNESS`, as Bullet's.
        COAL_CAST_BVH: (0.0, 0.0, -HALF_SIDE_M - LIFT_M),
    },
}

# Two moving links: the cube lifts straight off the obstacle sphere while the sphere drops DROP_M
# away below it ("parting"), and the reverse ("closing"). The sphere sits OFFSET_M beside the cube's
# face centre, so the contact is pinned to the start, then to the end, for both links.
CUBE = "cube"
BALL = "ball"
# [m] How far the sphere drops while the cube lifts.
DROP_M = 0.2
# [m] Witness points of two swept hulls: Bullet's strays 1.6e-5 m off the closed form on macOS
# arm64 (the hull-against-hull GJK converges in distance, not in point); six times that. The
# differences pinned below are 50 mm.
PAIR_POINT_TOL_M = 1e-4
PAIR_PINNED_SWEEPS = {
    "parting": (
        {
            CUBE: (_pose((OFFSET_M, 0.0, HEIGHT_M)), _pose((OFFSET_M, 0.0, HEIGHT_M + LIFT_M))),
            BALL: (_pose((0.0, 0.0, 0.0)), _pose((0.0, 0.0, -DROP_M))),
        },
        TIME0,
        0.0,
    ),
    "closing": (
        {
            CUBE: (_pose((OFFSET_M, 0.0, HEIGHT_M + LIFT_M)), _pose((OFFSET_M, 0.0, HEIGHT_M))),
            BALL: (_pose((0.0, 0.0, -DROP_M)), _pose((0.0, 0.0, 0.0))),
        },
        TIME1,
        1.0,
    ),
}

# `nearest_points_local` of each link, in its start frame, as each manager reports it. The witnesses
# are the cube's bottom face straight above the sphere, OFFSET_M beside its centre, and the
# sphere's top; when closing they lie on the end poses, LIFT_M and DROP_M from the start poses.
_PARTING_WITNESS = {CUBE: (-OFFSET_M, 0.0, -HALF_SIDE_M), BALL: (0.0, 0.0, OBSTACLE_RADIUS_M)}
_CLOSING_WITNESS = {
    CUBE: (-OFFSET_M, 0.0, -HALF_SIDE_M - LIFT_M),
    BALL: (0.0, 0.0, OBSTACLE_RADIUS_M + DROP_M),
}
PAIR_PINNED_LOCAL_POINT = {
    "parting": {
        BULLET_CAST_BVH: _PARTING_WITNESS,
        BULLET_CAST_SIMPLE: _PARTING_WITNESS,
        # The defect of #487 on Coal's path for two moving links: the cube reports its supporting
        # face's centre. The sphere's support is its witness, so its value is right already. Once the
        # plugin is fixed this row is `_PARTING_WITNESS`, as Bullet's.
        COAL_CAST_BVH: {CUBE: (0.0, 0.0, -HALF_SIDE_M), BALL: _PARTING_WITNESS[BALL]},
    },
    "closing": {
        BULLET_CAST_BVH: _CLOSING_WITNESS,
        BULLET_CAST_SIMPLE: _CLOSING_WITNESS,
        # The same defect (#487), at the end pose's face centre. Once the plugin is fixed this row is
        # `_CLOSING_WITNESS`, as Bullet's.
        COAL_CAST_BVH: {CUBE: (0.0, 0.0, -HALF_SIDE_M - LIFT_M), BALL: _CLOSING_WITNESS[BALL]},
    },
}


@pytest.mark.parametrize("case", AGREED_SWEEPS)
def test_sweep_with_a_unique_support(continuous_manager, case):
    make, start, end, distance, cc_type, cc_time, local_point = AGREED_SWEEPS[case]
    result, slot = _cast(continuous_manager, make(), start, end)

    assert result.distance == pytest.approx(distance, abs=DISTANCE_TOL_M)
    assert result.cc_type[slot] == cc_type
    assert result.cc_time[slot] == pytest.approx(cc_time, abs=CC_TIME_TOL)
    np.testing.assert_allclose(result.transform[slot].matrix, start, atol=TRANSFORM_TOL_M)
    np.testing.assert_allclose(result.cc_transform[slot].matrix, end, atol=TRANSFORM_TOL_M)
    if local_point is not None:
        np.testing.assert_allclose(result.nearest_points_local[slot], local_point, atol=POINT_TOL_M)
    # The witness on the sweep lies straight above the obstacle, the obstacle's on its top.
    np.testing.assert_allclose(result.nearest_points[slot][:2], (0.0, 0.0), atol=POINT_TOL_M)
    np.testing.assert_allclose(
        result.nearest_points[1 - slot], (0.0, 0.0, OBSTACLE_RADIUS_M), atol=POINT_TOL_M
    )


@pytest.mark.parametrize("case", PINNED_SWEEPS)
def test_contact_pinned_to_one_end(continuous_manager, continuous_manager_name, case):
    """Distance, type, time and end transform agree; `nearest_points_local` is pinned as reported.

    Bullet reports the witness, as the field's contract asks; Coal reports the supporting face's
    centre, a defect of its plugin (#487). `PINNED_LOCAL_POINT` holds each manager's value, so a fix
    of the plugin fails this test until Coal's row is set to the witness.
    """
    start, end, cc_type, cc_time = PINNED_SWEEPS[case]
    result, slot = _cast(continuous_manager, _cube(), start, end)

    assert result.distance == pytest.approx(SWEPT_CUBE_DISTANCE_M, abs=DISTANCE_TOL_M)
    assert result.cc_type[slot] == cc_type
    assert result.cc_time[slot] == cc_time
    np.testing.assert_allclose(result.cc_transform[slot].matrix, end, atol=TRANSFORM_TOL_M)
    np.testing.assert_allclose(
        result.nearest_points_local[slot],
        PINNED_LOCAL_POINT[case][continuous_manager_name],
        atol=POINT_TOL_M,
    )


@pytest.mark.parametrize("case", PAIR_PINNED_SWEEPS)
def test_pair_contact_pinned_to_one_end(continuous_manager, continuous_manager_name, case):
    """Two moving links: distance, type, time and end transforms agree; local points as reported.

    Bullet reports each link's witness through its start pose. Coal reports the cube's supporting
    face centre, the defect of #487 on its path for two moving links; `PAIR_PINNED_LOCAL_POINT`
    holds each manager's values, so a fix of the plugin fails this test until Coal's row is set to
    the witness.
    """
    sweeps, cc_type, cc_time = PAIR_PINNED_SWEEPS[case]
    result, slots = _cast_pair(continuous_manager, sweeps)

    assert result.distance == pytest.approx(SWEPT_CUBE_DISTANCE_M, abs=DISTANCE_TOL_M)
    expected_local = PAIR_PINNED_LOCAL_POINT[case][continuous_manager_name]
    for name, slot in slots.items():
        assert result.cc_type[slot] == cc_type, name
        assert result.cc_time[slot] == cc_time, name
        np.testing.assert_allclose(
            result.cc_transform[slot].matrix, sweeps[name][1], atol=TRANSFORM_TOL_M
        )
        np.testing.assert_allclose(
            result.nearest_points_local[slot],
            expected_local[name],
            atol=PAIR_POINT_TOL_M,
            err_msg=name,
        )


def test_tilted_cube_contact_time_is_each_backends_support_rule(
    continuous_manager, continuous_manager_name
):
    """The difference between the backends, in closed form: see the module docstring."""
    tilt = _rot_y(TILT_RAD)
    start = _pose((X0_M, 0.0, HEIGHT_M), tilt)
    end = _pose((X1_M, 0.0, HEIGHT_M), tilt)
    result, slot = _cast(continuous_manager, _cube(), start, end)

    # The distance does not depend on the rule.
    assert result.distance == pytest.approx(_EDGE_Z_M - OBSTACLE_RADIUS_M, abs=DISTANCE_TOL_M)
    assert result.cc_type[slot] == BETWEEN
    assert result.cc_time[slot] == pytest.approx(
        TILTED_CC_TIME[continuous_manager_name], abs=CC_TIME_TOL
    )
    np.testing.assert_allclose(
        result.nearest_points_local[slot],
        TILTED_LOCAL_POINT[continuous_manager_name],
        atol=POINT_TOL_M,
    )


def _closest_by_pair(manager, links, transforms0, transforms1):
    manager.setCollisionObjectsTransform(
        links, [transforms0[n] for n in links], [transforms1[n] for n in links]
    )
    contacts = ContactResultMap()
    manager.contactTest(contacts, ContactRequest(ContactTestType.ALL))
    closest = {}
    for result in contacts.flattenCopyResults():
        pair = tuple(sorted(link.name() for link in result.link_ids))
        closest[pair] = min(closest.get(pair, np.inf), result.distance)
    return closest


def test_glass_upright_sweeps_report_the_same_pairs_and_distances(continuous_manager_name):
    """The constraint values TrajOpt reads on its seed: every cast manager reports what Bullet's
    default reports, pair for pair, so a difference between the planned paths lies in the gradient
    fields (`cc_time`, `nearest_points_local`), not in the distances."""
    robot = Robot.from_tesseract_support(
        "lbr_iiwa_14_r820", GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    )
    create_obstacle(
        robot,
        name=OBSTACLE,
        geometry=sphere(SPHERE_RADIUS_M),
        transform=Pose.from_xyz(*SPHERE_XYZ_M),
    )
    group = robot.env.getJointGroup(GROUP)
    links = [link.name() for link in group.getActiveLinkIds()]
    managers = {}
    for name in (BULLET_CAST_BVH, continuous_manager_name):
        manager = activate_manager(robot.env, name)
        manager.setActiveCollisionObjects(links)
        manager.setCollisionMarginData(CollisionMarginData(ROBOT_MARGIN_M))
        managers[name] = manager

    seed = np.linspace(START_JOINTS_RAD, END_JOINTS_RAD, SEED_STATES)
    seen = 0
    for q0, q1 in zip(seed[:-1], seed[1:], strict=True):
        transforms0, transforms1 = dict(group.calcFwdKin(q0)), dict(group.calcFwdKin(q1))
        reference, measured = (
            _closest_by_pair(managers[name], links, transforms0, transforms1)
            for name in (BULLET_CAST_BVH, continuous_manager_name)
        )
        assert measured.keys() == reference.keys()
        for pair, distance in reference.items():
            assert measured[pair] == pytest.approx(distance, abs=ROBOT_DISTANCE_TOL_M), pair
        seen += len(reference)
    # The seed passes through the sphere, so the comparison is not vacuous.
    assert seen > 0
