"""Tests for the Pythonic planning API."""

import copy
from pathlib import Path

import numpy as np
import pytest
import yaml

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.common import (
    EIGEN_DEFAULT_PREC,
    GeneralResourceLocator,
    Isometry3d,
    Quaterniond,
)
from tesseract_robotics.planning import (
    CartesianTarget,
    JointTarget,
    MotionProgram,
    MoveType,
    Pose,
    Robot,
    RobotState,
    StateTarget,
    box,
    create_obstacle,
    cylinder,
    rotation_x,
    rotation_y,
    rotation_z,
    sphere,
    translation,
)
from tesseract_robotics.planning.errors import (
    ConflictingProfileArgumentsError,
    JointNotFoundError,
    UnknownPipelineError,
)

from ..planning_validity import CartesianGoal, JointGoal, assert_trajectory_valid

# Tolerance constants for the equality / isApprox tests below. EIGEN_DEFAULT_PREC
# is the project-wide anchor: Eigen's NumTraits<double>::dummy_precision()
# = 1e-12, re-exported from the tesseract_common binding. Drift values are
# calibrated relative to that so the assertions document a meaningful
# relationship rather than ad-hoc numerology.
DRIFT_ABOVE_DEFAULT_PREC = 100 * EIGEN_DEFAULT_PREC  # 1e-10 — defeats default isApprox
LOOSE_TEST_PREC = 100 * DRIFT_ABOVE_DEFAULT_PREC  # 1e-8 — comfortably admits the drift

# Components of the unit quaternion for a 90 degree rotation about Z, scalar-last [qx, qy, qz, qw]:
# sin(45 deg) = cos(45 deg) = 1/sqrt(2), exact to the double.
HALF_TURN_SQRT_HALF = float(np.sqrt(0.5))
QUAT_Z_90 = [0.0, 0.0, HALF_TURN_SQRT_HALF, HALF_TURN_SQRT_HALF]

# Tool pointing down, scalar-last [qx, qy, qz, qw]: reachable at (0.8, +-0.2, 0.8) on the ABB
# IRB 2400 (the poses of tests/tesseract_motion_planners/test_descartes_planner.py).
TOOL_DOWN = [0.0, -1.0, 0.0, 0.0]

# Agreement of quantities computed from exact inputs: a few ulps of double arithmetic.
EXACT_DECIMAL = 12

# Agreement of an IK solution refolded through FK with the pose it solved for: the shipped
# robots use an analytic (OPW) solver, so the error is floating point, far below 1e-6 m / rad.
IK_POSE_DECIMAL = 6


def assert_pose_close(actual, expected, decimal=IK_POSE_DECIMAL):
    """Full pose equality: translation and rotation matrix."""
    np.testing.assert_array_almost_equal(actual.translation, expected.translation, decimal=decimal)
    np.testing.assert_array_almost_equal(actual.linear, expected.linear, decimal=decimal)


@pytest.fixture(scope="module")
def composer():
    """One composer for the module: each `from_config()` reloads the plugins (#137).

    Tests about construction, warmup, custom configs or plugin lifetime build their own.
    """
    from tesseract_robotics.planning import TaskComposer

    return TaskComposer.from_config()


class TestPose:
    """Test Pose class and helpers."""

    def test_pose_accepted_where_isometry_required(self):
        # Regression guard for the to_isometry() removal: every C++ binding
        # that takes Isometry3d must accept Pose directly via subclass
        # inheritance. If this ever fails, the binding has started doing
        # strict type checks and we silently corrupt geometry downstream.
        from tesseract_robotics.scene_graph import Joint, JointType

        pose = Pose.from_xyz_rpy(0.1, 0.2, 0.3, 0.0, 0.0, 1.0)
        assert isinstance(pose, Isometry3d)

        j = Joint("test_joint")
        j.type = JointType.FIXED
        j.parent_to_joint_origin_transform = pose

        out = j.parent_to_joint_origin_transform
        np.testing.assert_array_almost_equal(out.translation, pose.translation)
        np.testing.assert_array_almost_equal(out.linear, pose.linear)

    def test_default_ctor(self):
        t = Pose()
        np.testing.assert_array_almost_equal(t.translation, [0, 0, 0])
        np.testing.assert_array_almost_equal(Quaterniond(t.linear).coeffs(), [0, 0, 0, 1])

    def test_from_xyz(self):
        t = Pose.from_xyz(1, 2, 3)
        assert t.translation[0] == 1
        assert t.translation[1] == 2
        assert t.translation[2] == 3
        np.testing.assert_array_almost_equal(t.translation, [1, 2, 3])

    def test_from_xyz_unpacked(self):
        t = Pose.from_xyz(*[1.5, 2.5, 3.5])
        np.testing.assert_array_almost_equal(t.translation, [1.5, 2.5, 3.5])

    def test_from_xyz_quat_literal(self):
        # 90 degree rotation around Z
        t = Pose.from_xyz_quat([1, 2, 3], QUAT_Z_90)
        np.testing.assert_array_almost_equal(t.translation, [1, 2, 3], decimal=EXACT_DECIMAL)
        np.testing.assert_array_almost_equal(
            Quaterniond(t.linear).coeffs(), QUAT_Z_90, decimal=EXACT_DECIMAL
        )

    def test_from_xyz_rpy(self):
        # 90 degrees around Z
        t = Pose.from_xyz_rpy([1, 2, 3], [0, 0, np.pi / 2])
        np.testing.assert_array_almost_equal(t.translation, [1, 2, 3])
        _yaw, _pitch, _roll = Quaterniond(t.linear).eulerAngles("ZYX")
        np.testing.assert_almost_equal(float(_yaw), np.pi / 2, decimal=EXACT_DECIMAL)

    def test_translation_helper(self):
        t = translation(1, 2, 3)
        np.testing.assert_array_almost_equal(t.translation, [1, 2, 3])

    @pytest.mark.parametrize(
        "rotation_func,input_vec,expected",
        [
            (rotation_x, [0, 1, 0], [0, 0, 1]),  # Y → Z
            (rotation_y, [0, 0, 1], [1, 0, 0]),  # Z → X
            (rotation_z, [1, 0, 0], [0, 1, 0]),  # X → Y
        ],
        ids=["rotation_x", "rotation_y", "rotation_z"],
    )
    def test_rotation_90deg(self, rotation_func, input_vec, expected):
        """Test 90-degree rotation around each axis."""
        t = rotation_func(np.pi / 2)
        rotated = t.rotation @ np.array(input_vec)
        np.testing.assert_array_almost_equal(rotated, expected, decimal=EXACT_DECIMAL)

    def test_pose_chaining(self):
        t1 = translation(1, 0, 0)
        t2 = translation(0, 2, 0)
        combined = t1 @ t2
        np.testing.assert_array_almost_equal(combined.translation, [1, 2, 0])

    def test_pose_inverse(self):
        t = Pose.from_xyz(1, 2, 3)
        inv = t.inverse()
        combined = t @ inv
        np.testing.assert_array_almost_equal(combined.translation, [0, 0, 0], decimal=EXACT_DECIMAL)

    def test_pose_repr(self):
        """Test Pose string representation."""
        t = Pose.from_xyz(1.5, 2.5, 3.5)
        repr_str = repr(t)
        assert "Pose" in repr_str
        assert "1.5" in repr_str or "1.50" in repr_str

    def test_pose_equality_is_identity_based(self):
        # Floating-point types should NOT have value-based __eq__ — drift
        # would silently break it. The binding deliberately does not override
        # __eq__, so structurally-identical poses constructed independently
        # are `!=`. Class docstring documents this contract; this test pins
        # it so future binding additions can't quietly change it.
        a = Pose.from_xyz(1.0, 2.0, 3.0)
        b = Pose.from_xyz(1.0, 2.0, 3.0)
        assert a is not b
        assert a != b

    def test_pose_is_unhashable(self):
        # __hash__ = None — Pose deliberately rejects set / dict membership.
        # Identity-hashing would let `pose in {p1, p2}` mislead by hashing on
        # `id()` rather than value; value-hashing would break under FP drift.
        # The honest answer is "not hashable; use isApprox for comparison."
        p = Pose.from_xyz(1.0, 2.0, 3.0)
        with pytest.raises(TypeError, match="unhashable"):
            hash(p)
        with pytest.raises(TypeError, match="unhashable"):
            {p}  # noqa: B018 — intentionally trying set construction
        with pytest.raises(TypeError, match="unhashable"):
            {p: "value"}  # noqa: B018 — intentionally trying dict key

    def test_pose_isapprox_for_tolerance_equality(self):
        # `isApprox` is the supported tolerance-based comparison. Default
        # precision is tight (~1e-12); callers can loosen via `prec=`.
        a = Pose.from_xyz(1.0, 2.0, 3.0)
        b = Pose.from_xyz(1.0, 2.0, 3.0)
        assert a.isApprox(b)

        # Drift larger than the default isApprox precision defeats it but
        # is admitted by a looser explicit `prec=`. Both branches verify
        # the threshold semantics.
        c = Pose.from_xyz(1.0 + DRIFT_ABOVE_DEFAULT_PREC, 2.0, 3.0)
        assert not a.isApprox(c)
        assert a.isApprox(c, prec=LOOSE_TEST_PREC)

    def test_rotation_from_quaternion(self):
        """Test rotation_from_quaternion factory function."""
        from tesseract_robotics.planning import rotation_from_quaternion

        # 90 degree rotation around Z axis, in both calling conventions
        for t in (rotation_from_quaternion(*QUAT_Z_90), rotation_from_quaternion(QUAT_Z_90)):
            # Should rotate X to Y
            rotated = t.rotation @ np.array([1, 0, 0])
            np.testing.assert_array_almost_equal(rotated, [0, 1, 0], decimal=EXACT_DECIMAL)

    def test_scalar_translation_accessors(self):
        # pose.translation[0] is clunky; pose.x is the ergonomic accessor. These
        # return Python float (not numpy scalar) and keep no numpy state: they are
        # a one-line adapter over the inherited Isometry3d.translation property.
        p = Pose.from_xyz(1.25, -2.5, 3.75)
        assert p.x == 1.25 and isinstance(p.x, float)
        assert p.y == -2.5 and isinstance(p.y, float)
        assert p.z == 3.75 and isinstance(p.z, float)

    def test_scalar_quaternion_accessors(self):
        # Scalar-last [qx, qy, qz, qw] is the project canonical order.
        p = Pose.from_xyz_quat(0, 0, 0, 0.0, 0.0, 0.7071067811865475, 0.7071067811865476)
        np.testing.assert_almost_equal(p.qx, 0.0)
        np.testing.assert_almost_equal(p.qy, 0.0)
        np.testing.assert_almost_equal(p.qz, 0.7071067811865475)
        np.testing.assert_almost_equal(p.qw, 0.7071067811865476)
        for v in (p.qx, p.qy, p.qz, p.qw):
            assert isinstance(v, float)

    def test_scalar_rpy_accessors(self):
        # Intrinsic Z-Y-X Tait-Bryan decomposition (yaw·pitch·roll); roll/pitch/yaw
        # individually accessible as Python floats.
        p = Pose.from_xyz_rpy(0, 0, 0, 0.1, 0.2, 0.3)
        np.testing.assert_almost_equal(p.roll, 0.1)
        np.testing.assert_almost_equal(p.pitch, 0.2)
        np.testing.assert_almost_equal(p.yaw, 0.3)
        for v in (p.roll, p.pitch, p.yaw):
            assert isinstance(v, float)

    def test_rotation_matrix_accessor(self):
        # Returns an independent np.ndarray copy — mutating it must not
        # affect the pose's linear() state.
        p = Pose.from_xyz_rpy(0, 0, 0, 0, 0, np.pi / 2)
        R = p.rotation_matrix
        assert R.shape == (3, 3)
        np.testing.assert_array_almost_equal(R @ np.array([1, 0, 0]), [0, 1, 0])

        # Mutate the returned copy — original pose must be unaffected.
        R[0, 0] = 999.0
        assert p.rotation_matrix[0, 0] != 999.0

    def test_quaternion_accessor_returns_typed_quaterniond(self):
        # pose.quaternion returns Quaterniond (typed), not a numpy array, so the
        # Eigen API (.x property, .coeffs(), slerp, etc.) is available without an
        # extra wrapping step.
        p = Pose.from_xyz_quat(0, 0, 0, 0.0, 0.0, 0.7071067811865475, 0.7071067811865476)
        q = p.quaternion
        assert isinstance(q, Quaterniond)
        np.testing.assert_almost_equal(q.x, 0.0)
        np.testing.assert_almost_equal(q.y, 0.0)
        np.testing.assert_almost_equal(q.z, 0.7071067811865475)
        np.testing.assert_almost_equal(q.w, 0.7071067811865476)

    def test_rotation_from_axis_angle(self):
        """Test rotation_from_axis_angle factory function."""
        from tesseract_robotics.planning import rotation_from_axis_angle

        # 90 degree rotation around Z axis
        for t in (
            rotation_from_axis_angle([0, 0, 1], np.pi / 2),
            rotation_from_axis_angle(0, 0, 1, np.pi / 2),
        ):
            # Should rotate X to Y
            rotated = t.rotation @ np.array([1, 0, 0])
            np.testing.assert_array_almost_equal(rotated, [0, 1, 0], decimal=EXACT_DECIMAL)

    def test_from_xyz_quat(self):
        """Test Pose.from_xyz_quat factory method."""
        pos = [1, 2, 3]
        t = Pose.from_xyz_quat(pos, QUAT_Z_90)  # 90 deg around Z
        np.testing.assert_array_almost_equal(t.translation, [1, 2, 3], decimal=EXACT_DECIMAL)
        np.testing.assert_array_almost_equal(
            Quaterniond(t.linear).coeffs(), QUAT_Z_90, decimal=EXACT_DECIMAL
        )

    def test_from_matrix_ctor(self):
        """Test Pose(matrix) inherited 4x4 matrix ctor."""
        # Identity matrix
        mat = np.eye(4)
        mat[0, 3] = 1.5  # Translation x
        mat[1, 3] = 2.5  # Translation y
        mat[2, 3] = 3.5  # Translation z
        t = Pose(mat)
        np.testing.assert_array_almost_equal(t.translation, [1.5, 2.5, 3.5])

    def test_from_matrix_position(self):
        """Test Pose.from_matrix_position factory method."""
        # Identity rotation
        rot_mat = np.eye(3)
        pos = [1, 2, 3]
        t = Pose.from_matrix_position(rot_mat, pos)
        np.testing.assert_array_almost_equal(t.translation, [1, 2, 3])
        # Check rotation is identity
        np.testing.assert_array_almost_equal(t.rotation, np.eye(3))


class TestRobot:
    """Test Robot loading and state management."""

    @pytest.fixture
    def robot(self):
        """Load test robot."""
        return Robot.from_tesseract_support(
            "abb_irb2400", GeneralResourceLocator(paths=[get_tesseract_resource_path()])
        )

    def test_load_robot(self, robot):
        assert robot is not None
        assert len(robot.get_link_names()) > 0

    def test_get_joint_names(self, robot):
        joints = robot.get_joint_names("manipulator")
        assert len(joints) == 6
        assert "joint_1" in joints

    def test_names_cross_the_planning_boundary_as_str(self, robot):
        """The planning API keeps `str` in its signatures; upstream ids stop at the boundary."""
        assert all(type(n) is str for n in robot.get_link_names())
        assert all(type(n) is str for n in robot.get_joint_names("manipulator"))
        assert all(type(n) is str for n in robot.get_joint_limits("manipulator"))
        assert all(type(n) is str for n in robot.get_state().joint_names)
        info = robot.get_manipulator_info("manipulator", "tool0", "base_link")
        assert type(info.tcp_frame.name()) is str

    def test_get_state(self, robot):
        state = robot.get_state()
        assert isinstance(state, RobotState)
        assert len(state.joint_names) > 0
        assert len(state.joint_positions) == len(state.joint_names)

    def test_robot_state_as_dict(self, robot):
        """Test RobotState.as_dict() conversion."""
        robot.set_joints({"joint_1": 0.5, "joint_2": -0.3})
        state = robot.get_state(["joint_1", "joint_2"])

        d = state.as_dict()
        assert d["joint_1"] == pytest.approx(0.5)
        assert d["joint_2"] == pytest.approx(-0.3)

    def test_robot_state_getitem(self, robot):
        """Test RobotState bracket access."""
        robot.set_joints({"joint_1": 0.7})
        state = robot.get_state(["joint_1"])

        assert state["joint_1"] == pytest.approx(0.7)

    def test_robot_state_getitem_missing(self, robot):
        """Test RobotState bracket access raises KeyError for missing joint."""
        state = robot.get_state(["joint_1"])

        with pytest.raises(JointNotFoundError, match="not found"):
            _ = state["nonexistent_joint"]

    def test_robot_state_repr(self, robot):
        """Test RobotState string representation."""
        robot.set_joints({"joint_1": 0.1234})
        state = robot.get_state(["joint_1"])

        repr_str = repr(state)
        assert "RobotState" in repr_str
        assert "joint_1" in repr_str
        assert "0.1234" in repr_str

    def test_set_joints_dict(self, robot):
        robot.set_joints({"joint_1": 0.5, "joint_2": -0.3})
        state = robot.get_state(["joint_1", "joint_2"])
        np.testing.assert_almost_equal(state["joint_1"], 0.5)
        np.testing.assert_almost_equal(state["joint_2"], -0.3)

    def test_set_joints_array(self, robot):
        joints = robot.get_joint_names("manipulator")
        values = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]
        robot.set_joints(values, joint_names=joints)
        state = robot.get_state(joints)
        np.testing.assert_array_almost_equal(state.joint_positions, values)

    def test_fk(self, robot):
        pose = robot.fk("manipulator", [0, 0, 0, 0, 0, 0], "tool0")
        assert isinstance(pose, Pose)
        # ABB IRB2400 tool0 at zeros should be around x=0.94, z=1.455
        assert pose.translation[0] > 0.9
        assert pose.translation[2] > 1.4

    def test_get_manipulator_info(self, robot):
        info = robot.get_manipulator_info("manipulator", "tool0", "base_link")
        assert info.manipulator == "manipulator"
        assert info.tcp_frame is not None

    def test_get_joint_limits(self, robot):
        """Test retrieving joint limits for manipulator group."""
        limits = robot.get_joint_limits("manipulator")

        # ABB IRB2400 has 6 joints
        assert len(limits) == 6

        # Check that all expected joints are present
        for i in range(1, 7):
            joint_name = f"joint_{i}"
            assert joint_name in limits

            # Each joint should have all limit types
            joint_limits = limits[joint_name]
            assert "lower" in joint_limits
            assert "upper" in joint_limits
            assert "velocity" in joint_limits
            assert "acceleration" in joint_limits

            # Lower should be less than upper
            assert joint_limits["lower"] < joint_limits["upper"]
            # Velocity and acceleration should be positive
            assert joint_limits["velocity"] > 0
            assert joint_limits["acceleration"] > 0

    def test_get_joint_limits_values(self, robot):
        """Test specific joint limit values for ABB IRB2400."""
        limits = robot.get_joint_limits("manipulator")

        # Joint 1 limits for ABB IRB2400 (from URDF)
        # These are typical values, may need adjustment based on actual URDF
        j1 = limits["joint_1"]
        assert j1["lower"] < 0  # negative lower bound
        assert j1["upper"] > 0  # positive upper bound
        # Typical range is about +/- 3 radians (~170 degrees)
        assert j1["lower"] > -4.0
        assert j1["upper"] < 4.0

    def test_fk_and_joint_limits_need_no_ik_solver(self):
        """Neither uses IK, so a group that is only a list of joints has both (#529)."""
        robot = Robot.from_tesseract_support(
            "lbr_iiwa_14_r820", GeneralResourceLocator(paths=[get_tesseract_resource_path()])
        )
        joints = [0.1, -0.2, 0.3, -1.2, 0.5, 0.6, 0.7]
        assert_pose_close(
            robot.fk("manipulator_joint_group", joints, "tool0"),
            robot.fk("manipulator", joints, "tool0"),
        )
        assert robot.get_joint_limits("manipulator_joint_group") == robot.get_joint_limits(
            "manipulator"
        )

    def test_ik_basic(self, robot):
        """Test basic inverse kinematics computation."""
        # First do FK to get a known reachable pose
        zero_joints = [0, 0, 0, 0, 0, 0]
        target_pose = robot.fk("manipulator", zero_joints, "tool0")

        # Now solve IK for that pose
        result = robot.ik("manipulator", target_pose, "tool0", seed=zero_joints)

        assert isinstance(result, np.ndarray)
        assert result.shape == (6,)

        # Verify FK of result matches target
        assert_pose_close(robot.fk("manipulator", result, "tool0"), target_pose)

    def test_ik_with_seed(self, robot):
        """Test IK with different seed configurations."""
        # Get pose at non-zero configuration
        seed_joints = [0.3, -0.5, 0.4, 0.0, 0.5, 0.0]
        target_pose = robot.fk("manipulator", seed_joints, "tool0")

        # Solve IK starting from the known solution
        result = robot.ik("manipulator", target_pose, "tool0", seed=seed_joints)

        # Result should produce same end-effector pose
        assert_pose_close(robot.fk("manipulator", result, "tool0"), target_pose)

    def test_ik_unreachable_pose(self, robot):
        """Test IK raises IKNoSolutionError for unreachable poses."""
        from tesseract_robotics.planning.errors import IKNoSolutionError

        # Create a pose far outside robot workspace
        unreachable_pose = Pose.from_xyz(10.0, 10.0, 10.0)

        with pytest.raises(IKNoSolutionError, match="tool0"):
            robot.ik("manipulator", unreachable_pose, "tool0")
        with pytest.raises(IKNoSolutionError):
            robot.ik("manipulator", unreachable_pose, "tool0", all_solutions=True)

    def test_ik_no_seed_uses_current_state(self, robot):
        """Test IK uses current robot state when no seed provided."""
        # Set robot to known configuration
        test_joints = [0.2, -0.3, 0.4, 0.1, 0.5, -0.2]
        joint_names = robot.get_joint_names("manipulator")
        robot.set_joints(test_joints, joint_names=joint_names)

        # Get pose at this configuration
        target_pose = robot.fk("manipulator", test_joints, "tool0")

        # Solve IK without seed - should use current state
        result = robot.ik("manipulator", target_pose, "tool0")

        # Verify solution is valid
        assert_pose_close(robot.fk("manipulator", result, "tool0"), target_pose)

    def test_ik_all_solutions(self, robot):
        """Test IK returns multiple solutions for OPW solver (ABB IRB2400)."""
        # ABB IRB2400 uses OPW solver which can return up to 8 analytical solutions
        # Get a reachable pose in workspace interior
        test_joints = [0.0, 0.3, -0.3, 0.0, 0.5, 0.0]
        target_pose = robot.fk("manipulator", test_joints, "tool0")

        # Get all IK solutions
        solutions = robot.ik(
            "manipulator", target_pose, "tool0", seed=test_joints, all_solutions=True
        )

        # OPW typically returns multiple solutions for 6-DOF industrial robots
        assert isinstance(solutions, list)
        assert len(solutions) >= 1  # at least one solution

        # Verify each solution produces correct end-effector pose
        for sol in solutions:
            assert_pose_close(robot.fk("manipulator", sol, "tool0"), target_pose)


class TestMotionProgram:
    """Test MotionProgram builder."""

    def test_create_empty(self):
        program = MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link")
        assert len(program) == 0

    def test_add_joint_target(self):
        program = MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link")
        program.move_to(JointTarget([0, 0, 0, 0, 0, 0]))
        assert len(program) == 1

    def test_add_cartesian_target(self):
        program = MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link")
        program.move_to(CartesianTarget(Pose.from_xyz(0.5, 0, 0.5)))
        assert len(program) == 1

    def test_add_targets_batch(self):
        """Test add_targets for adding multiple targets at once."""
        targets = [
            JointTarget([0, 0, 0, 0, 0, 0]),
            CartesianTarget(Pose.from_xyz(0.5, 0, 0.5)),
            JointTarget([0.5, 0, 0, 0, 0, 0]),
        ]
        program = MotionProgram(
            "manipulator", tcp_frame="tool0", working_frame="base_link"
        ).add_targets(targets)
        assert len(program) == 3
        assert program.targets == targets

    def test_repr(self):
        """Test MotionProgram string representation."""
        program = MotionProgram("my_group", tcp_frame="tool0", working_frame="base_link")
        program.move_to(JointTarget([0, 0, 0]))
        program.move_to(JointTarget([1, 1, 1]))

        repr_str = repr(program)
        assert "MotionProgram" in repr_str
        assert "my_group" in repr_str
        assert "2" in repr_str  # targets count

    def test_fluent_api(self):
        program = (
            MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link")
            .move_to(JointTarget([0, 0, 0, 0, 0, 0]))
            .move_to(CartesianTarget(Pose.from_xyz(0.5, 0, 0.5)))
            .linear_to(CartesianTarget(Pose.from_xyz(0.5, 0.2, 0.5)))
            .move_to(JointTarget([0.5, 0, 0, 0, 0, 0]))
        )
        assert len(program) == 4

    def test_to_composite_instruction(self):
        joint_names = ["j1", "j2", "j3", "j4", "j5", "j6"]
        program = (
            MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link")
            .set_joint_names(joint_names)
            .move_to(JointTarget([0, 0, 0, 0, 0, 0]))
            .move_to(JointTarget([0.5, 0, 0, 0, 0, 0]))
        )
        composite = program.to_composite_instruction()
        assert composite is not None
        assert len(composite) == 2


class TestTargets:
    """Test target types."""

    def test_joint_target(self):
        target = JointTarget([0.1, 0.2, 0.3, 0.4, 0.5, 0.6])
        assert target.move_type == MoveType.FREESPACE
        np.testing.assert_array_equal(target.positions, [0.1, 0.2, 0.3, 0.4, 0.5, 0.6])

    def test_joint_target_with_names(self):
        names = ["j1", "j2", "j3"]
        target = JointTarget([0.1, 0.2, 0.3], names=names)
        wp = target.to_waypoint()
        assert wp is not None

    def test_cartesian_target_from_pose(self):
        pose = Pose.from_xyz(1, 2, 3)
        target = CartesianTarget(pose)
        assert target.pose.translation[0] == 1
        assert target.pose.translation[1] == 2
        assert target.pose.translation[2] == 3

    def test_cartesian_target_from_xyz_quat(self):
        for target in (
            CartesianTarget.from_xyz_quat([1, 2, 3], QUAT_Z_90),
            CartesianTarget.from_xyz_quat(1, 2, 3, *QUAT_Z_90),
        ):
            assert isinstance(target.pose, Pose)
            np.testing.assert_array_almost_equal(
                target.pose.translation, [1, 2, 3], decimal=EXACT_DECIMAL
            )
            np.testing.assert_array_almost_equal(
                Quaterniond(target.pose.linear).coeffs(), QUAT_Z_90, decimal=EXACT_DECIMAL
            )

    def test_cartesian_target_requires_a_pose(self):
        from tesseract_robotics.planning.errors import InvalidTargetError

        with pytest.raises(TypeError):
            CartesianTarget()  # pyright: ignore[reportCallIssue]
        with pytest.raises(InvalidTargetError, match="Pose or Isometry3d"):
            CartesianTarget([1, 2, 3])  # pyright: ignore[reportArgumentType]

    def test_cartesian_target_converts_isometry_to_pose(self):
        target = CartesianTarget(Isometry3d.Identity())
        assert isinstance(target.pose, Pose)

    def test_target_profile_inherits_program_profile(self):
        """A target without a profile takes the program's; one with a profile keeps its own."""
        names = ["j1", "j2"]
        program = MotionProgram(
            "manipulator", tcp_frame="tool0", working_frame="base_link", profile="RASTER"
        )
        program.move_to(JointTarget([0, 0], names=names))
        program.move_to(JointTarget([1, 1], names=names, profile="FREESPACE"))
        composite = program.to_composite_instruction()
        profiles = [instr.asMoveInstruction().getProfile() for instr in composite]
        assert profiles == ["RASTER", "FREESPACE"]

    def test_empty_program_raises(self):
        from tesseract_robotics.planning import EmptyProgramError

        program = MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link")
        with pytest.raises(EmptyProgramError):
            program.to_composite_instruction()

    def test_joint_target_without_names_raises(self):
        from tesseract_robotics.planning.errors import JointNamesRequiredError

        program = MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link")
        program.move_to(JointTarget([0, 0]))
        with pytest.raises(JointNamesRequiredError):
            program.to_composite_instruction()

    def test_state_target(self):
        target = StateTarget(
            positions=[0.1, 0.2, 0.3],
            names=["j1", "j2", "j3"],
            velocities=[1.0, 2.0, 3.0],
            accelerations=[0.5, 0.5, 0.5],
            time=0.5,
        )
        wp = target.to_waypoint()
        assert wp is not None
        # Check values are set correctly
        np.testing.assert_array_almost_equal(wp.getPosition(), [0.1, 0.2, 0.3])
        np.testing.assert_array_almost_equal(wp.getVelocity(), [1.0, 2.0, 3.0])
        np.testing.assert_array_almost_equal(wp.getAcceleration(), [0.5, 0.5, 0.5])
        assert wp.getTime() == 0.5


class TestGeometry:
    """Test geometry helpers."""

    def test_box(self):
        b = box(1, 2, 3)
        assert b is not None

    def test_sphere(self):
        s = sphere(0.5)
        assert s is not None

    def test_cylinder(self):
        c = cylinder(0.5, 1.0)
        assert c is not None

    def test_cone(self):
        from tesseract_robotics.planning.geometry import cone

        c = cone(0.5, 1.0)
        assert c is not None

    def test_create_link_with_geometry(self):
        """Test create_link_with_geometry helper."""
        from tesseract_robotics.planning.geometry import create_link_with_geometry

        link = create_link_with_geometry(
            name="test_link",
            geometry=box(0.1, 0.1, 0.1),
            origin=Pose.from_xyz(0.5, 0, 0.3),
            color=(1.0, 0, 0, 1.0),
        )
        assert link is not None
        assert link.getName() == "test_link"
        # Link should have visual and collision
        assert len(link.visual) > 0
        assert len(link.collision) > 0

    def test_mesh_from_file(self):
        """Test mesh_from_file loads STL mesh."""
        from tesseract_robotics.planning.geometry import mesh_from_file

        # Use mesh from tesseract_support package
        mesh = mesh_from_file(
            "package://tesseract/support/meshes/car_seat/visual/end_effector_open.stl",
            locator=GeneralResourceLocator(paths=[get_tesseract_resource_path()]),
        )
        assert mesh is not None

    def test_convex_mesh_from_file(self):
        """Test convex_mesh_from_file loads and converts mesh."""
        from tesseract_robotics.planning.geometry import convex_mesh_from_file

        # Use mesh from tesseract_support package
        mesh = convex_mesh_from_file(
            "package://tesseract/support/meshes/car_seat/visual/end_effector_open.stl",
            locator=GeneralResourceLocator(paths=[get_tesseract_resource_path()]),
        )
        assert mesh is not None


class TestCreateObstacle:
    """Test obstacle creation."""

    @pytest.fixture
    def robot(self):
        return Robot.from_tesseract_support(
            "abb_irb2400", GeneralResourceLocator(paths=[get_tesseract_resource_path()])
        )

    def test_create_box_obstacle(self, robot):
        assert (
            create_obstacle(
                robot,
                name="test_box",
                geometry=box(0.5, 0.5, 0.5),
                transform=Pose.from_xyz(0.5, 0, 0.3),
            )
            is None
        )
        assert "test_box" in robot.get_link_names()

    def test_create_sphere_obstacle(self, robot):
        assert (
            create_obstacle(
                robot,
                name="test_sphere",
                geometry=sphere(0.1),
                transform=Pose.from_xyz(0.3, 0.2, 0.6),
                color=(1.0, 0, 0, 1.0),
            )
            is None
        )
        assert "test_sphere" in robot.get_link_names()


class TestRobotLinkManagement:
    """Test Robot.add_link, remove_link, and allowed collision methods."""

    @pytest.fixture
    def robot(self):
        """Load test robot."""
        return Robot.from_tesseract_support(
            "abb_irb2400", GeneralResourceLocator(paths=[get_tesseract_resource_path()])
        )

    def test_add_link_with_geometry(self, robot):
        """Test adding a link with visual/collision geometry."""
        from tesseract_robotics.geometry import Box
        from tesseract_robotics.scene_graph import (
            Collision,
            Joint,
            JointType,
            Link,
            Visual,
        )

        # Create link with box geometry
        link = Link("test_obstacle")
        geometry = Box(0.1, 0.1, 0.1)
        visual = Visual()
        visual.geometry = geometry
        link.addVisual(visual)
        collision = Collision()
        collision.geometry = geometry
        link.addCollision(collision)

        # Create fixed joint
        joint = Joint("joint_test_obstacle")
        joint.type = JointType.FIXED
        joint.parent_link_id = "base_link"
        joint.child_link_id = "test_obstacle"

        # Verify not present initially
        assert "test_obstacle" not in robot.get_link_names()

        # Add link
        assert robot.add_link(link, joint) is None
        assert "test_obstacle" in robot.get_link_names()

    def test_add_link_using_create_fixed_joint(self, robot):
        """Test adding link using create_fixed_joint helper."""
        from tesseract_robotics.geometry import Sphere
        from tesseract_robotics.planning import create_fixed_joint
        from tesseract_robotics.scene_graph import Collision, Link, Visual

        # Create sphere link
        link = Link("sphere_obstacle")
        geometry = Sphere(0.05)
        visual = Visual()
        visual.geometry = geometry
        link.addVisual(visual)
        collision = Collision()
        collision.geometry = geometry
        link.addCollision(collision)

        # Use helper for joint
        joint = create_fixed_joint(
            "joint_sphere_obstacle",
            parent_link="base_link",
            child_link="sphere_obstacle",
        )

        assert robot.add_link(link, joint) is None
        assert "sphere_obstacle" in robot.get_link_names()

    def test_remove_link(self, robot):
        """Test removing a link from the environment."""
        # First add a link
        create_obstacle(
            robot,
            name="removable_box",
            geometry=box(0.1, 0.1, 0.1),
            transform=Pose.from_xyz(0.5, 0, 0.3),
        )
        assert "removable_box" in robot.get_link_names()

        # Remove it
        assert robot.remove_link("removable_box") is None
        assert "removable_box" not in robot.get_link_names()

    def test_remove_nonexistent_link(self, robot):
        """Removing a link that doesn't exist raises EnvironmentCommandError."""
        from tesseract_robotics.planning.errors import EnvironmentCommandError

        with pytest.raises(EnvironmentCommandError, match="nonexistent_link_xyz"):
            robot.remove_link("nonexistent_link_xyz")

    def test_add_duplicate_link_raises(self, robot):
        """Adding a link whose name exists raises EnvironmentCommandError."""
        from tesseract_robotics.planning.errors import EnvironmentCommandError

        create_obstacle(robot, "dup_box", box(0.1, 0.1, 0.1))
        with pytest.raises(EnvironmentCommandError, match="dup_box"):
            create_obstacle(robot, "dup_box", box(0.1, 0.1, 0.1))

    def test_add_remove_multiple_links(self, robot):
        """Test adding and removing multiple links."""
        # Add multiple obstacles
        for i in range(3):
            create_obstacle(
                robot,
                name=f"multi_box_{i}",
                geometry=box(0.05, 0.05, 0.05),
                transform=Pose.from_xyz(0.3 + i * 0.1, 0, 0.5),
            )

        # Verify all added
        for i in range(3):
            assert f"multi_box_{i}" in robot.get_link_names()

        # Remove in reverse order
        for i in range(2, -1, -1):
            robot.remove_link(f"multi_box_{i}")
            assert f"multi_box_{i}" not in robot.get_link_names()

    def test_add_allowed_collision(self, robot):
        """Test adding an allowed collision pair."""
        # Add obstacle first
        create_obstacle(
            robot,
            name="collision_box",
            geometry=box(0.1, 0.1, 0.1),
            transform=Pose.from_xyz(0.5, 0, 0.3),
        )

        # Add allowed collision between link6 and the new obstacle
        assert robot.add_allowed_collision("link_6", "collision_box", "TestReason") is None

    def test_add_allowed_collision_with_default_reason(self, robot):
        """Test add_allowed_collision uses default 'Adjacent' reason."""
        create_obstacle(
            robot,
            name="acm_test_box",
            geometry=box(0.05, 0.05, 0.05),
            transform=Pose.from_xyz(0.4, 0, 0.4),
        )

        # Should work with default reason
        assert robot.add_allowed_collision("link_5", "acm_test_box") is None

    def test_add_allowed_collision_between_robot_links(self, robot):
        """Test adding allowed collision between existing robot links."""
        # Add allowed collision between two robot links
        assert robot.add_allowed_collision("link_3", "link_6", "UserDefined") is None

    def test_move_link(self, robot):
        """Test relocating a link to different parent."""
        from tesseract_robotics.geometry import Box
        from tesseract_robotics.scene_graph import (
            Collision,
            Joint,
            JointType,
            Link,
            Visual,
        )

        # First add a link attached to base_link
        link = Link("moveable_box")
        geometry = Box(0.1, 0.1, 0.1)
        visual = Visual()
        visual.geometry = geometry
        link.addVisual(visual)
        collision = Collision()
        collision.geometry = geometry
        link.addCollision(collision)

        joint = Joint("moveable_box_joint")
        joint.parent_link_id = "base_link"
        joint.child_link_id = "moveable_box"
        joint.type = JointType.FIXED

        robot.add_link(link, joint)
        assert "moveable_box" in robot.get_link_names()

        # Now move it to a different parent (link_3)
        new_joint = Joint("moveable_box_joint")
        new_joint.parent_link_id = "link_3"
        new_joint.child_link_id = "moveable_box"
        new_joint.type = JointType.FIXED

        assert robot.move_link(new_joint) is None

    def test_scene_graph_property(self, robot):
        """Test direct scene graph access."""
        sg = robot.scene_graph
        assert sg is not None
        # Verify can query links via scene graph
        links = sg.getLinks()
        assert len(links) > 0

    def test_set_collision_margin(self, robot):
        """Test collision margin configuration."""
        assert robot.set_collision_margin(0.01) is None


class TestPlanningIntegration:
    """Integration tests for planning (require task composer)."""

    @pytest.fixture
    def robot(self):
        return Robot.from_tesseract_support(
            "abb_irb2400", GeneralResourceLocator(paths=[get_tesseract_resource_path()])
        )

    def test_plan_freespace(self, robot, composer):
        """Test freespace planning through TaskComposer."""
        from tesseract_robotics.planning import plan_freespace

        joint_names = robot.get_joint_names("manipulator")
        program = (
            MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link")
            .set_joint_names(joint_names)
            .move_to(JointTarget([0, 0, 0, 0, 0, 0]))
            .move_to(JointTarget([0.5, 0, 0, 0, 0, 0]))
        )

        result = plan_freespace(robot, program, composer=composer)

        assert_trajectory_valid(robot, result, JointGoal.build([0.5, 0, 0, 0, 0, 0]))

    def test_plan_freespace_with_pipeline(self, robot, composer):
        """Test freespace planning with explicit pipeline."""
        from tesseract_robotics.planning import plan_freespace

        joint_names = robot.get_joint_names("manipulator")
        program = (
            MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link")
            .set_joint_names(joint_names)
            .move_to(JointTarget([0, 0, 0, 0, 0, 0]))
            .move_to(JointTarget([0.3, 0, 0, 0, 0, 0]))
        )

        result = plan_freespace(robot, program, pipeline="TrajOptPipeline", composer=composer)

        assert_trajectory_valid(robot, result, JointGoal.build([0.3, 0, 0, 0, 0, 0]))

    def test_assign_current_state_as_seed(self, robot):
        """Test assign_current_state_as_seed function."""
        from tesseract_robotics.planning import assign_current_state_as_seed

        joint_names = robot.get_joint_names("manipulator")

        # Set robot to a known state
        test_joints = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]
        robot.set_joints(test_joints, joint_names=joint_names)

        # Build program with Cartesian target (needs seed)
        program = (
            MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link")
            .set_joint_names(joint_names)
            .move_to(CartesianTarget(Pose.from_xyz(0.8, 0, 0.8)))
        )

        composite = program.to_composite_instruction(joint_names=joint_names)

        # Should not raise - just sets seed on Cartesian waypoints
        assign_current_state_as_seed(composite, robot)


def _write_split_config(directory: Path, task_names: list[str], include: bool) -> Path:
    """Write a task composer config holding only `task_names` from the shipped config.

    With `include`, the `tasks:` block lives in `tasks.yaml` and `main.yaml` pulls
    it in with a relative `!include` (resolved against main.yaml's directory by
    tesseract::common::loadYamlFile).
    """
    import tesseract_robotics

    shipped = Path(tesseract_robotics.get_task_composer_config_path())
    root = yaml.safe_load(shipped.read_text())["task_composer_plugins"]
    tasks = {"plugins": {name: root["tasks"]["plugins"][name] for name in task_names}}
    head = {key: value for key, value in root.items() if key != "tasks"}
    main = directory / "main.yaml"
    if include:
        (directory / "tasks.yaml").write_text(yaml.safe_dump(tasks, sort_keys=False))
        text = yaml.safe_dump({"task_composer_plugins": head}, sort_keys=False)
        main.write_text(text + "  tasks: !include tasks.yaml\n")
    else:
        main.write_text(
            yaml.safe_dump({"task_composer_plugins": {**head, "tasks": tasks}}, sort_keys=False)
        )
    return main


class TestTaskComposer:
    """Tests for TaskComposer methods."""

    def test_get_available_pipelines_reads_include_config(self, tmp_path):
        """A config whose tasks come in through `!include` lists its pipeline (gh-185)."""
        from tesseract_robotics.planning import TaskComposer

        main = _write_split_config(tmp_path, ["TrajOptTask"], include=True)
        composer = TaskComposer.from_config(main)

        assert composer.get_available_pipelines() == ["TrajOptTask"]

    def test_get_available_pipelines_without_config_path(self):
        """A composer built from a bare factory lists the factory's pipelines (gh-185)."""
        import tesseract_robotics
        from tesseract_robotics.common import GeneralResourceLocator
        from tesseract_robotics.planning import TaskComposer
        from tesseract_robotics.task_composer import TaskComposerPluginFactory

        config = tesseract_robotics.get_task_composer_config_path()
        factory = TaskComposerPluginFactory(
            config, GeneralResourceLocator(paths=[get_tesseract_resource_path()])
        )

        assert TaskComposer(factory).get_available_pipelines() == (
            TaskComposer.from_config(config).get_available_pipelines()
        )

    def test_get_available_pipelines_excludes_node_that_fails_to_build(self, tmp_path):
        """A configured name whose node cannot be built is not listed (gh-185, gh-203).

        `TrajOptPipeline` alone: its `MotionPlanningTask` refers to `TrajOptTask`,
        which this config lacks, so createTaskComposerNode raises.
        """
        from tesseract_robotics.planning import TaskComposer
        from tesseract_robotics.task_composer import TaskComposerPluginError

        main = _write_split_config(tmp_path, ["TrajOptPipeline"], include=False)
        composer = TaskComposer.from_config(main)

        with pytest.raises(TaskComposerPluginError):
            composer.factory.createTaskComposerNode("TrajOptPipeline")
        assert composer.get_available_pipelines() == []

    @pytest.fixture
    def robot(self):
        return Robot.from_tesseract_support(
            "abb_irb2400", GeneralResourceLocator(paths=[get_tesseract_resource_path()])
        )

    def test_get_available_pipelines(self, composer):
        """Test get_available_pipelines returns all expected pipelines from factory."""
        # Explicit list of all 36 pipelines that must be loadable
        EXPECTED_PIPELINES = [
            # Core pipelines
            "CartesianPipeline",
            "CartesianTask",
            "FreespacePipeline",
            "FreespaceTask",
            "FreespaceIfoptPipeline",
            "FreespaceIfoptTask",
            "OMPLPipeline",
            "OMPLTask",
            "TrajOptPipeline",
            "TrajOptTask",
            "TrajOptIfoptPipeline",
            "TrajOptIfoptTask",
            # Descartes variants
            "DescartesDNPCPipeline",
            "DescartesDNPCTask",
            "DescartesDPipeline",
            "DescartesDTask",
            "DescartesFNPCPipeline",
            "DescartesFNPCTask",
            "DescartesFPipeline",
            "DescartesFTask",
            # Raster variants
            "RasterCtGlobalPipeline",
            "RasterCtGlobalTask",
            "RasterCtOnlyGlobalPipeline",
            "RasterCtOnlyGlobalTask",
            "RasterCtOnlyPipeline",
            "RasterCtOnlyTask",
            "RasterCtPipeline",
            "RasterCtTask",
            "RasterFtGlobalPipeline",
            "RasterFtGlobalTask",
            "RasterFtOnlyGlobalPipeline",
            "RasterFtOnlyGlobalTask",
            "RasterFtOnlyPipeline",
            "RasterFtOnlyTask",
            "RasterFtPipeline",
            "RasterFtTask",
        ]

        pipelines = composer.get_available_pipelines()

        assert isinstance(pipelines, list)
        assert len(pipelines) == 36, f"Expected 36 pipelines, got {len(pipelines)}"

        # Check all expected pipelines are available
        missing = set(EXPECTED_PIPELINES) - set(pipelines)
        assert not missing, f"Missing pipelines: {missing}"

        # Check no unexpected pipelines (would indicate config change)
        unexpected = set(pipelines) - set(EXPECTED_PIPELINES)
        assert not unexpected, f"Unexpected pipelines: {unexpected}"

    def test_warmup_raises_for_unknown_pipeline(self):
        """Warming up a pipeline that does not load is an error, not a shorter result (gh-203)."""
        from tesseract_robotics.planning import TaskComposer
        from tesseract_robotics.planning.errors import PipelineWarmupError

        composer = TaskComposer.from_config()
        with pytest.raises(PipelineWarmupError, match="NoSuchPipeline"):
            composer.warmup(["NoSuchPipeline", "TrajOptTask"])
        assert composer.warmup(["TrajOptTask"]) == ["TrajOptTask"]

    def test_plan_invalid_pipeline_names_configured_pipelines(self, robot, composer):
        """The failure message carries the factory's error, listing the configured names (gh-203)."""
        program = (
            MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link")
            .set_joint_names(robot.get_joint_names("manipulator"))
            .move_to(JointTarget([0, 0, 0, 0, 0, 0]))
            .move_to(JointTarget([0.5, 0, 0, 0, 0, 0]))
        )
        with pytest.raises(UnknownPipelineError) as excinfo:
            composer.plan(robot, program, pipeline="NonexistentPipeline")
        assert "NonexistentPipeline" in str(excinfo.value)
        assert "TrajOptPipeline" in str(excinfo.value)

    def test_plan_invalid_pipeline(self, robot, composer):
        """An unknown pipeline is a configuration error: it raises, it is not an infeasible plan."""
        joint_names = robot.get_joint_names("manipulator")
        program = (
            MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link")
            .set_joint_names(joint_names)
            .move_to(JointTarget([0, 0, 0, 0, 0, 0]))
            .move_to(JointTarget([0.5, 0, 0, 0, 0, 0]))
        )

        with pytest.raises(UnknownPipelineError):
            composer.plan(robot, program, pipeline="NonexistentPipeline")

    @pytest.mark.ompl
    def test_plan_ompl(self, robot, composer):
        """Test plan_ompl convenience method."""
        from tesseract_robotics.planning import plan_ompl

        joint_names = robot.get_joint_names("manipulator")
        program = (
            MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link")
            .set_joint_names(joint_names)
            .move_to(JointTarget([0, 0, 0, 0, 0, 0]))
            .move_to(JointTarget([0.3, 0, 0, 0, 0, 0]))
        )

        result = plan_ompl(robot, program, composer=composer)

        assert_trajectory_valid(robot, result, JointGoal.build([0.3, 0, 0, 0, 0, 0]))
        assert all(type(n) is str for n in result.trajectory[0].joint_names)

    @pytest.mark.ompl
    def test_plan_result_keeps_node_infos_and_data_storage(self, robot, composer):
        """A run's node infos and data storage reach the caller (#362: the per-seed report reads
        the OMPL node's elapsed time and output program from them)."""
        joint_names = robot.get_joint_names("manipulator")
        program = (
            MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link")
            .set_joint_names(joint_names)
            .move_to(JointTarget([0, 0, 0, 0, 0, 0]))
            .move_to(JointTarget([0.3, 0, 0, 0, 0, 0]))
        )

        result = composer.plan(robot, program, pipeline="OMPLPipeline")

        assert result.successful, result.message
        ompl = [info for info in result.task_infos if info.name == "OMPLMotionPlannerTask"]
        assert len(ompl) == 1
        assert ompl[0].elapsed_time > 0.0
        assert ompl[0].status_message
        assert result.data_storage is not None
        assert result.data_storage.hasKey("environment")

    def test_programming_error_in_plan_propagates(self, robot, composer):
        """A malformed program is not an infeasible plan: the error reaches the caller."""
        from tesseract_robotics.planning import EmptyProgramError

        program = MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link")
        with pytest.raises(EmptyProgramError):
            composer.plan(robot, program, pipeline="TrajOptPipeline")

    def test_auto_seed_leaves_the_callers_program_alone(self, robot, composer):
        """auto_seed seeds a copy: the caller's CompositeInstruction is not mutated."""
        joint_names = robot.get_joint_names("manipulator")
        program = (
            MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link")
            .set_joint_names(joint_names)
            .move_to(JointTarget([0, 0, 0, 0, 0, 0]))
            .move_to(CartesianTarget(Pose.from_xyz_quat([0.8, 0.0, 0.8], TOOL_DOWN)))
        )
        composite = program.to_composite_instruction(joint_names)
        before = copy.deepcopy(composite)
        composer.plan(robot, composite, pipeline="TrajOptPipeline")
        assert composite == before

    def test_plan_each_empty_and_one(self, robot, composer):
        program = (
            MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link")
            .move_to(StateTarget(np.zeros(6)))
            .move_to(JointTarget([0.3, 0, 0, 0, 0, 0]))
        )
        assert composer.plan_each(robot, []) == []
        results = composer.plan_each(robot, (program,))
        assert isinstance(results, list)
        (only,) = results
        assert_trajectory_valid(robot, only, JointGoal.build([0.3, 0, 0, 0, 0, 0]))

    def test_plan_each_keeps_failed_slot_and_diagnostics(self, robot, composer):
        from tesseract_robotics.task_composer import AnyPoly_as_CompositeInstruction

        def candidate(target):
            return (
                MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link")
                .move_to(StateTarget(np.zeros(6)))
                .move_to(target)
            )

        names = robot.get_joint_names("manipulator")
        # Three metres is beyond the IRB 2400's reach.
        bad = candidate(CartesianTarget(Pose.from_xyz_quat([3.0, 0.0, 1.0], TOOL_DOWN)))
        first = candidate(JointTarget([0.3, 0, 0, 0, 0, 0]))
        last = candidate(JointTarget([-0.2, 0, 0, 0, 0, 0])).to_composite_instruction(names)
        programs = [first, bad, last, first]
        initial = robot.env.getCurrentJointValues().copy()
        original = copy.deepcopy(last)
        reference = [composer.plan(robot, program) for program in programs]
        results = composer.plan_each(robot, programs)

        assert [r.successful for r in results] == [True, False, True, True]
        assert len({id(r.data_storage) for r in results}) == len(programs)
        assert results[0].raw_results is not results[-1].raw_results
        assert results[0].trajectory is not results[-1].trajectory
        for result, scalar in zip(results, reference, strict=True):
            assert result.successful == scalar.successful
            assert result.data_storage.hasKey("planning_input")
            assert sorted(i.name for i in result.task_infos) == sorted(
                i.name for i in scalar.task_infos
            )
            if result.successful:
                stored = AnyPoly_as_CompositeInstruction(result.data_storage.getData("output_data"))
                assert result.raw_results == stored
                assert_trajectory_valid(robot, result, JointGoal.build(scalar[-1].positions))
            else:
                assert result.raw_results is None and not result.trajectory
                assert result.message.startswith("TrajOptMotionPlannerTask: ")
                assert result.message == scalar.message
        assert last == original
        np.testing.assert_array_equal(robot.env.getCurrentJointValues(), initial)

    @pytest.mark.parametrize("auto_seed", [True, False])
    def test_plan_each_seeds_only_the_private_input(self, robot, composer, auto_seed):
        from tesseract_robotics.task_composer import AnyPoly_as_CompositeInstruction

        program = (
            MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link")
            .move_to(StateTarget(np.zeros(6)))
            .move_to(CartesianTarget(Pose.from_xyz_quat([0.8, 0, 0.8], TOOL_DOWN)))
        )
        composite = program.to_composite_instruction(robot.get_joint_names("manipulator"))
        original = copy.deepcopy(composite)
        results = composer.plan_each(robot, [composite, composite], auto_seed=auto_seed)
        assert composite == original
        for result in results:
            data = result.data_storage.getData("planning_input")
            seeded = AnyPoly_as_CompositeInstruction(data)
            waypoint = seeded[1].asMoveInstruction().getWaypoint()
            assert waypoint.asCartesianWaypoint().hasSeed() is auto_seed

    def test_plan_each_preserves_program_and_configuration_errors(self, robot, composer):
        from tesseract_robotics.planning import EmptyProgramError

        empty = MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link")
        valid = (
            copy.deepcopy(empty).move_to(StateTarget(np.zeros(6))).move_to(JointTarget(np.zeros(6)))
        )
        with pytest.raises(EmptyProgramError, match=r"programs\[1\]"):
            composer.plan_each(robot, [valid, empty])
        with pytest.raises(UnknownPipelineError, match="NoSuchPipeline"):
            composer.plan_each(robot, [valid], pipeline="NoSuchPipeline")

    def test_plan_each_rejects_unordered_or_non_program_inputs(self, robot, composer):
        with pytest.raises(TypeError, match="ordered sequence"):
            composer.plan_each(robot, set())
        with pytest.raises(TypeError, match=r"programs\[0\]"):
            composer.plan_each(robot, [None])

    @pytest.mark.ompl
    def test_ompl_pipeline_with_cartesian_targets(self, robot, composer):
        """Test OMPLPipeline execution with Cartesian targets.

        Coverage for tesseract_qt_py test_ompl_pipeline_execution.
        """
        joint_names = robot.get_joint_names("manipulator")

        # Set initial state for seeding
        start_joints = [0, 0.3, -0.3, 0, 0.5, 0]
        robot.set_joints(start_joints, joint_names=joint_names)

        goal = Pose.from_xyz_quat([0.8, 0.2, 0.8], TOOL_DOWN)
        program = (
            MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link")
            .set_joint_names(joint_names)
            .move_to(CartesianTarget(Pose.from_xyz_quat([0.8, 0.0, 0.8], TOOL_DOWN)))
            .move_to(CartesianTarget(goal))
        )

        result = composer.plan(robot, program, pipeline="OMPLPipeline")

        assert_trajectory_valid(robot, result, CartesianGoal(goal, "tool0"))

    @pytest.mark.ompl
    def test_freespace_pipeline_with_cartesian_targets(self, robot, composer):
        """Test FreespacePipeline execution with Cartesian targets.

        Coverage for tesseract_qt_py test_freespace_pipeline_execution.
        Uses FreespacePipeline which combines OMPL (global) + TrajOpt (smoothing).
        """
        joint_names = robot.get_joint_names("manipulator")

        # Set initial state for seeding
        start_joints = [0, 0.3, -0.3, 0, 0.5, 0]
        robot.set_joints(start_joints, joint_names=joint_names)

        goal = Pose.from_xyz_quat([0.8, 0.2, 0.8], TOOL_DOWN)
        program = (
            MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link")
            .set_joint_names(joint_names)
            .move_to(CartesianTarget(Pose.from_xyz_quat([0.8, 0.0, 0.8], TOOL_DOWN)))
            .move_to(CartesianTarget(goal))
        )

        result = composer.plan(robot, program, pipeline="FreespacePipeline")

        assert_trajectory_valid(robot, result, CartesianGoal(goal, "tool0"))

    def test_plan_cartesian(self, robot, composer):
        """Test plan_cartesian with TrajOpt (Descartes not in default config)."""
        from tesseract_robotics.planning import (
            StateTarget,
            plan_cartesian,
        )
        from tesseract_robotics.planning.profiles import create_trajopt_default_profiles

        joint_names = robot.get_joint_names("manipulator")

        # Get start pose for Cartesian planning
        start_joints = [0, 0.3, -0.3, 0, 0.5, 0]
        robot.set_joints(start_joints, joint_names=joint_names)
        start_pose = robot.fk("manipulator", start_joints, "tool0")

        # Create Cartesian motion (freespace to Cartesian target)
        start_pos = start_pose.translation
        end_pose = Pose.from_xyz(
            float(start_pos[0]), float(start_pos[1]) + 0.1, float(start_pos[2])
        )

        program = (
            MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link")
            .set_joint_names(joint_names)
            .move_to(StateTarget(start_joints, names=joint_names))
            .move_to(CartesianTarget(end_pose))
        )

        profiles = create_trajopt_default_profiles()
        result = plan_cartesian(
            robot, program, pipeline="TrajOptPipeline", profiles=profiles, composer=composer
        )

        assert result.successful
        assert len(result) > 0


class TestDescartesPipeline:
    """High-level Descartes pipeline support (gh-85)."""

    @pytest.fixture
    def robot(self):
        return Robot.from_tesseract_support(
            "abb_irb2400", GeneralResourceLocator(paths=[get_tesseract_resource_path()])
        )

    @staticmethod
    def _raster_program(robot):
        """Two-waypoint tool-down raster pass, proven reachable for abb_irb2400
        (same poses as tests/tesseract_motion_planners/test_descartes_planner.py)."""
        joint_names = robot.get_joint_names("manipulator")
        robot.set_joints(np.zeros(6), joint_names=joint_names)
        tool_down = [0.0, -1.0, 0.0, 0.0]  # scalar-last [qx, qy, qz, qw]
        return (
            MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link")
            .set_joint_names(joint_names)
            .move_to(CartesianTarget(Pose.from_xyz_quat([0.8, -0.2, 0.8], tool_down)))
            .move_to(CartesianTarget(Pose.from_xyz_quat([0.8, 0.2, 0.8], tool_down)))
        )

    def test_descartes_pipeline_plan(self, robot, composer):
        """DescartesFPipeline solves a Cartesian program through the high-level API."""
        from tesseract_robotics.planning import create_descartes_default_profiles

        profiles = create_descartes_default_profiles()
        result = composer.plan(
            robot, self._raster_program(robot), pipeline="DescartesFPipeline", profiles=profiles
        )
        assert result.successful, f"DescartesFPipeline failed: {result.message}"
        assert len(result) > 0

    def test_descartes_pipeline_axis_sampling(self, robot, composer):
        """Rotation sampling about the tool axis (axis-symmetric process) plans."""
        from tesseract_robotics.planning import create_descartes_default_profiles

        profiles = create_descartes_default_profiles(
            sample_axis=(0, 0, 1),
            sample_resolution=np.radians(30),
        )
        result = composer.plan(
            robot, self._raster_program(robot), pipeline="DescartesFPipeline", profiles=profiles
        )
        assert result.successful, f"axis-sampled DescartesFPipeline failed: {result.message}"

    def test_descartes_custom_move_profile(self, robot, composer):
        """A user-supplied DescartesMoveProfileD flows through the high-level API (gh-83)."""
        from tesseract_robotics.motion_planners_descartes import (
            DescartesDefaultMoveProfileD,
        )
        from tesseract_robotics.planning import create_descartes_default_profiles

        custom = DescartesDefaultMoveProfileD()
        custom.use_redundant_joint_solutions = True

        profiles = create_descartes_default_profiles(move_profile=custom)
        result = composer.plan(
            robot, self._raster_program(robot), pipeline="DescartesFPipeline", profiles=profiles
        )
        assert result.successful, f"custom-profile DescartesFPipeline failed: {result.message}"

    def test_plan_cartesian_defaults_solve(self, robot, composer):
        """plan_cartesian with every default — DescartesDPipeline, one thread per CPU — solves.

        This is the function's own docstring example. With the old default pipeline name it could
        only return "Pipeline 'DescartesPipeline' not found".
        """
        from tesseract_robotics.planning import plan_cartesian

        result = plan_cartesian(robot, self._raster_program(robot), composer=composer)
        assert result.successful, f"plan_cartesian defaults failed: {result.message}"
        assert len(result) > 0

    def test_plan_cartesian_multithreaded_solve(self, robot, composer):
        """Four ladder-graph threads, pinned, so the threaded path is covered on any runner."""
        from tesseract_robotics.planning import create_descartes_default_profiles, plan_cartesian

        profiles = create_descartes_default_profiles(num_threads=4)
        result = plan_cartesian(
            robot, self._raster_program(robot), profiles=profiles, composer=composer
        )
        assert result.successful, f"4-thread Descartes failed: {result.message}"
        assert len(result) > 0

    def test_move_profile_conflicts_with_knobs(self):
        """move_profile is a full override — combining it with knobs fails loud."""
        from tesseract_robotics.motion_planners_descartes import (
            DescartesDefaultMoveProfileD,
        )
        from tesseract_robotics.planning import create_descartes_default_profiles

        with pytest.raises(ConflictingProfileArgumentsError, match="move_profile"):
            create_descartes_default_profiles(
                move_profile=DescartesDefaultMoveProfileD(), ik_solver="OPWInvKin"
            )


WRAPPERS = ("plan_freespace", "plan_ompl", "plan_cartesian")


@pytest.fixture(scope="module")
def registered(composer):
    """The pipeline names the generated task composer config defines."""
    return set(composer.get_available_pipelines())


class TestConvenienceWrapperPipelines:
    """Every convenience wrapper's default pipeline exists in the generated task composer config.

    plan_cartesian defaulted to "DescartesPipeline" after the config's Descartes pipelines had become
    DescartesDPipeline / DescartesFPipeline: the call returned an empty failed result, and the
    function's own docstring example could never succeed.
    """

    @staticmethod
    def _capture_pipeline(monkeypatch):
        from tesseract_robotics.planning import TaskComposer

        seen = {}

        def plan(self, robot, program, pipeline="TrajOptPipeline", profiles=None, auto_seed=True):
            seen["pipeline"] = pipeline

        monkeypatch.setattr(TaskComposer, "plan", plan)
        return seen

    @pytest.mark.parametrize("wrapper", WRAPPERS)
    def test_function_default_is_registered(self, wrapper, registered, composer, monkeypatch):
        import tesseract_robotics.planning as planning

        seen = self._capture_pipeline(monkeypatch)
        getattr(planning, wrapper)(None, None, composer=composer)
        assert seen["pipeline"] in registered

    @pytest.mark.parametrize("wrapper", WRAPPERS)
    def test_method_default_is_registered(self, wrapper, registered, composer, monkeypatch):
        seen = self._capture_pipeline(monkeypatch)
        getattr(composer, wrapper)(None, None)
        assert seen["pipeline"] in registered


class TestConvenienceWrapperComposer:
    """A wrapper given a composer plans through it and loads no plugins (#137).

    Each wrapper built a composer per call, so every call paid the plugin load (~4.3 s on
    macOS arm64) and timing a solve through a wrapper measured the load, not the planner.
    """

    @pytest.mark.parametrize("wrapper", WRAPPERS)
    def test_given_composer_is_used(self, wrapper, monkeypatch):
        import tesseract_robotics.planning as planning
        from tesseract_robotics.planning import TaskComposer

        def no_load(*args, **kwargs):
            raise AssertionError("wrapper built its own composer")

        monkeypatch.setattr(TaskComposer, "from_config", no_load)

        composer = self._recorder()
        profiles = object()
        result = getattr(planning, wrapper)(
            None, None, pipeline="P", profiles=profiles, composer=composer
        )
        assert result == "result"
        assert composer.pipeline == "P"
        assert composer.profiles is profiles

    @pytest.mark.parametrize(
        ("wrapper", "default"),
        [
            ("plan_freespace", "TrajOptPipeline"),
            pytest.param("plan_ompl", "FreespacePipeline", marks=pytest.mark.ompl),
            ("plan_cartesian", "DescartesDPipeline"),
        ],
    )
    def test_given_composer_keeps_the_default_pipeline(self, wrapper, default):
        import tesseract_robotics.planning as planning

        composer = self._recorder()
        getattr(planning, wrapper)(None, None, composer=composer)
        assert composer.pipeline == default

    @staticmethod
    def _recorder():
        from tesseract_robotics.planning import TaskComposer

        class Recorder(TaskComposer):
            """A real composer whose `plan` records the call: the plan_* methods run unchanged."""

            def __init__(self):
                pass

            def plan(self, robot, program, pipeline, profiles):
                self.pipeline = pipeline
                self.profiles = profiles
                return "result"

        return Recorder()


class TestFailureMessage:
    """A failed plan names the node that failed, not the ErrorTask every failure is routed into.

    The infos below are the ones a real TrajOptPipeline failure produces: the planner node carries
    the specific message, and the ErrorTask, the pipeline and the composite report the propagated
    abort. The aborting node is the ErrorTask, so reporting it alone said nothing.
    """

    @staticmethod
    def _info(name, status_code, status_message):
        from types import SimpleNamespace

        return SimpleNamespace(name=name, status_code=status_code, status_message=status_message)

    def _failed_run(self):
        ABORT_PROPAGATION_MESSAGE = "Error (Abort Triggered)"

        return [
            self._info(
                "TrajOptMotionPlannerTask",
                0,
                "Failed to find valid solution: OPT_SCO_ITERATION_LIMIT",
            ),
            self._info("ErrorTask", 0, ABORT_PROPAGATION_MESSAGE),
            self._info("TrajOptPipeline", 0, ABORT_PROPAGATION_MESSAGE),
            self._info("MinLengthTask", 1, "Successful"),
            self._info("MotionPlanningTask", 0, ABORT_PROPAGATION_MESSAGE),
        ]

    def test_the_failing_node_is_reported_over_the_abort(self):
        from tesseract_robotics.planning.composer import _failure_message

        infos = self._failed_run()
        aborting = infos[1]
        assert _failure_message(infos, aborting) == (
            "TrajOptMotionPlannerTask: Failed to find valid solution: OPT_SCO_ITERATION_LIMIT"
        )

    def test_every_failing_node_is_reported_in_name_order(self):
        from tesseract_robotics.planning.composer import _failure_message

        infos = [
            *self._failed_run(),
            self._info("DiscreteContactCheckTask", 0, "Found 2 contacts"),
        ]
        assert _failure_message(infos) == (
            "DiscreteContactCheckTask: Found 2 contacts; "
            "TrajOptMotionPlannerTask: Failed to find valid solution: OPT_SCO_ITERATION_LIMIT"
        )

    def test_a_planner_that_threw_is_reported_over_the_aborts(self):
        """The infos a real FreespacePipeline failure produces (IRB 2400, unreachable goal).

        The OMPL task threw (status code -1) and the nodes the abort passed through report
        "Aborted", not "Error (Abort Triggered)".
        """
        from tesseract_robotics.planning.composer import _failure_message

        thrown = self._info(
            "OMPLMotionPlannerTask",
            -1,
            "Exception thrown: In OMPLRealVectorMoveProfile: All goal states are either in "
            "collision or outside limits (Abort Triggered)",
        )
        infos = [
            self._info("ErrorTask", 0, "Aborted"),
            self._info("FormatInputTask", 1, "Successful"),
            self._info("FreespacePipeline", 0, "Aborted"),
            self._info("MotionPlanningTask", 0, "Aborted"),
            thrown,
        ]
        assert _failure_message(infos, thrown) == f"OMPLMotionPlannerTask: {thrown.status_message}"

    def test_the_aborting_node_is_the_fallback(self):
        from tesseract_robotics.planning.composer import (
            _failure_message,
        )

        aborting = self._info("ErrorTask", 0, "Error (Abort Triggered)")
        assert _failure_message([aborting], aborting) == "ErrorTask: Error (Abort Triggered)"

    def test_planning_failed_when_nothing_says_why(self):
        from tesseract_robotics.planning.composer import _failure_message

        assert _failure_message([]) == "Planning failed"

    def test_a_real_failure_names_the_planner(self, composer):
        """An out-of-reach Cartesian target: TrajOpt fails in about a second."""
        robot = Robot.from_tesseract_support(
            "abb_irb2400", GeneralResourceLocator(paths=[get_tesseract_resource_path()])
        )
        joint_names = robot.get_joint_names("manipulator")
        start = np.zeros(6)
        robot.set_joints(start, joint_names=joint_names)
        program = (
            MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link")
            .set_joint_names(joint_names)
            .move_to(StateTarget(start, names=joint_names))
            .move_to(CartesianTarget(Pose.from_xyz_quat([3.0, 0.0, 1.0], [0, 1.0, 0, 0])))
        )
        result = composer.plan(robot, program, pipeline="TrajOptPipeline")
        assert not result.successful
        assert result.message.startswith("TrajOptMotionPlannerTask: "), result.message
        assert "Abort Triggered" not in result.message


class TestProfileCreation:
    """Tests for profile factory functions."""

    def test_create_trajopt_default_profiles(self):
        """Test TrajOpt profile creation with defaults."""
        from tesseract_robotics.command_language import ProfileDictionary
        from tesseract_robotics.planning import create_trajopt_default_profiles

        profiles = create_trajopt_default_profiles()

        assert isinstance(profiles, ProfileDictionary)

    def test_trajopt_collision_margins_match_cpp_car_seat(self):
        """The margins C++ car_seat_example.cpp passes to TrajOptCollisionConfig(margin, coeff).

        The cost's 5 mm margin is what holds a path off an obstacle; the buffer only widens contact
        collection. Porting the buffer without the margin left the cost inert, and TrajOpt then
        parked paths on the zero-distance boundary that DiscreteContactCheckTask rejects (#103).
        """
        from tesseract_robotics.planning.profiles import create_trajopt_profile_pair

        composite, _ = create_trajopt_profile_pair()
        constraint = composite.collision_constraint_config
        cost = composite.collision_cost_config
        assert constraint.contact_manager_config.default_margin == 0.0
        assert cost.contact_manager_config.default_margin == 0.005
        assert constraint.collision_margin_buffer == 0.005
        assert cost.collision_margin_buffer == 0.01

    def test_create_trajopt_default_profiles_custom_names(self):
        """Test TrajOpt profile creation with custom names."""
        from tesseract_robotics.planning import create_trajopt_default_profiles

        profiles = create_trajopt_default_profiles(profile_names=["MY_PROFILE"])

        assert profiles is not None

    def test_create_trajopt_ifopt_default_profiles(self):
        """Test TrajOptIfopt profile creation with defaults."""
        from tesseract_robotics.command_language import ProfileDictionary
        from tesseract_robotics.planning import create_trajopt_ifopt_default_profiles

        profiles = create_trajopt_ifopt_default_profiles()

        assert isinstance(profiles, ProfileDictionary)

    @pytest.mark.ompl
    def test_create_ompl_default_profiles(self):
        """Test OMPL profile creation with defaults."""
        from tesseract_robotics.command_language import ProfileDictionary
        from tesseract_robotics.planning import create_ompl_default_profiles

        profiles = create_ompl_default_profiles()

        assert isinstance(profiles, ProfileDictionary)

    @pytest.mark.ompl
    def test_create_ompl_default_profiles_custom_params(self):
        """Test OMPL profile creation with custom parameters."""
        from tesseract_robotics.planning import create_ompl_default_profiles

        profiles = create_ompl_default_profiles(
            planning_time=10.0,
            max_solutions=5,
            optimize=False,
            num_planners=2,
        )

        assert profiles is not None

    def test_create_descartes_default_profiles(self):
        """Test Descartes profile creation with defaults."""
        from tesseract_robotics.command_language import ProfileDictionary
        from tesseract_robotics.planning import create_descartes_default_profiles

        profiles = create_descartes_default_profiles()

        assert isinstance(profiles, ProfileDictionary)

    def test_create_descartes_default_profiles_custom_params(self):
        """Test Descartes profile creation with edge collision enabled."""
        from tesseract_robotics.planning import create_descartes_default_profiles

        profiles = create_descartes_default_profiles(
            enable_edge_collision=True,
            num_threads=4,
        )

        assert profiles is not None

    @pytest.mark.ompl
    def test_create_freespace_pipeline_profiles(self):
        """Test freespace pipeline profile creation (OMPL + TrajOpt)."""
        from tesseract_robotics.command_language import ProfileDictionary
        from tesseract_robotics.planning import create_freespace_pipeline_profiles

        profiles = create_freespace_pipeline_profiles()

        assert isinstance(profiles, ProfileDictionary)

    def test_create_cartesian_pipeline_profiles(self):
        """Test cartesian pipeline profile creation (Descartes + TrajOpt)."""
        from tesseract_robotics.command_language import ProfileDictionary
        from tesseract_robotics.planning import create_cartesian_pipeline_profiles

        profiles = create_cartesian_pipeline_profiles()

        assert isinstance(profiles, ProfileDictionary)

    @pytest.mark.ompl
    def test_create_ompl_planner_configurators_default(self):
        """Test OMPL configurator creation with defaults."""
        from tesseract_robotics.planning import create_ompl_planner_configurators

        configurators = create_ompl_planner_configurators()

        assert len(configurators) == 1  # default: 1 RRTConnect

    @pytest.mark.ompl
    def test_create_ompl_planner_configurators_multiple(self):
        """Test OMPL configurator creation with multiple planners."""
        from tesseract_robotics.planning import create_ompl_planner_configurators

        configurators = create_ompl_planner_configurators(
            planners=["RRTConnect", "RRTstar"],
            num_planners=2,
        )

        assert len(configurators) == 4  # 2 types * 2 instances

    @pytest.mark.ompl
    def test_create_ompl_planner_configurators_invalid_planner(self):
        """Test OMPL configurator raises ValueError for invalid planner."""
        from tesseract_robotics.planning import create_ompl_planner_configurators

        with pytest.raises(ValueError, match="Unknown planner"):
            create_ompl_planner_configurators(planners=["InvalidPlanner"])

    def test_create_time_optimal_parameterization(self):
        """Test TOTG parameterization creation."""
        from tesseract_robotics.planning import create_time_optimal_parameterization
        from tesseract_robotics.time_parameterization import (
            TimeOptimalTrajectoryGeneration,
        )

        assert isinstance(create_time_optimal_parameterization(), TimeOptimalTrajectoryGeneration)

    def test_create_iterative_spline_parameterization(self):
        """Test ISP parameterization creation."""
        from tesseract_robotics.planning import create_iterative_spline_parameterization
        from tesseract_robotics.time_parameterization import (
            IterativeSplineParameterization,
        )

        assert isinstance(
            create_iterative_spline_parameterization(), IterativeSplineParameterization
        )

    @pytest.mark.parametrize(
        ("factory", "keyword"),
        [
            ("create_time_optimal_parameterization", "path_tolerance"),
            ("create_time_optimal_parameterization", "min_angle_change"),
            ("create_iterative_spline_parameterization", "add_points"),
        ],
    )
    def test_profile_settings_are_not_factory_arguments(self, factory, keyword):
        """These settings live on the composite profile; the factories used to drop them."""
        from tesseract_robotics import planning

        with pytest.raises(TypeError, match=keyword):
            getattr(planning, factory)(**{keyword: 0.05})


class TestProgramErrors:
    """Tests for error cases in program building."""

    def test_joint_target_requires_names(self):
        """Test JointTarget.to_waypoint raises ValueError without joint names."""
        target = JointTarget([0, 0, 0, 0, 0, 0])

        with pytest.raises(ValueError, match="requires joint names"):
            target.to_waypoint()

    def test_state_target_requires_names(self):
        """Test StateTarget.to_waypoint raises ValueError without joint names."""
        from tesseract_robotics.planning import StateTarget

        target = StateTarget([0, 0, 0, 0, 0, 0])

        with pytest.raises(ValueError, match="requires joint names"):
            target.to_waypoint()

    def test_motion_program_empty_targets_error(self):
        """Test MotionProgram.to_composite_instruction raises ValueError on empty."""
        program = MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link")

        with pytest.raises(ValueError, match="has no targets"):
            program.to_composite_instruction(joint_names=["j1", "j2"])


class TestTrajectoryPoint:
    """Tests for TrajectoryPoint dataclass."""

    def test_creation(self):
        """Test basic TrajectoryPoint creation."""
        from tesseract_robotics.planning import TrajectoryPoint

        point = TrajectoryPoint(
            joint_names=["j1", "j2", "j3"],
            positions=np.array([0.1, 0.2, 0.3]),
        )
        assert len(point.joint_names) == 3
        np.testing.assert_array_almost_equal(point.positions, [0.1, 0.2, 0.3])
        assert point.velocities is None
        assert point.accelerations is None
        assert point.time is None

    def test_with_velocities_and_time(self):
        """Test TrajectoryPoint with optional fields."""
        from tesseract_robotics.planning import TrajectoryPoint

        point = TrajectoryPoint(
            joint_names=["j1", "j2"],
            positions=np.array([0.5, 0.6]),
            velocities=np.array([0.1, 0.2]),
            accelerations=np.array([0.01, 0.02]),
            time=1.5,
        )
        np.testing.assert_array_almost_equal(point.velocities, [0.1, 0.2])
        np.testing.assert_array_almost_equal(point.accelerations, [0.01, 0.02])
        assert point.time == 1.5

    def test_as_dict(self):
        """Test TrajectoryPoint.as_dict() conversion."""
        from tesseract_robotics.planning import TrajectoryPoint

        point = TrajectoryPoint(
            joint_names=["joint_1", "joint_2"],
            positions=np.array([0.5, -0.3]),
        )
        d = point.as_dict()
        assert d["joint_1"] == pytest.approx(0.5)
        assert d["joint_2"] == pytest.approx(-0.3)

    def test_repr(self):
        """Test TrajectoryPoint string representation."""
        from tesseract_robotics.planning import TrajectoryPoint

        point = TrajectoryPoint(
            joint_names=["j1"],
            positions=np.array([0.1234]),
            time=2.5,
        )
        repr_str = repr(point)
        assert "0.1234" in repr_str
        assert "time=2.500" in repr_str


class TestPlanningResult:
    """Tests for PlanningResult dataclass."""

    def test_successful_result(self):
        """Test successful PlanningResult."""
        from tesseract_robotics.planning import TrajectoryPoint
        from tesseract_robotics.planning.composer import PlanningResult

        traj = [
            TrajectoryPoint(["j1"], np.array([0.0])),
            TrajectoryPoint(["j1"], np.array([0.5])),
            TrajectoryPoint(["j1"], np.array([1.0])),
        ]
        result = PlanningResult(
            successful=True,
            message="Planning successful",
            trajectory=traj,
        )

        assert result.successful
        assert bool(result) is True
        assert len(result) == 3
        assert result.message == "Planning successful"

    def test_failed_result(self):
        """Test failed PlanningResult."""
        from tesseract_robotics.planning.composer import PlanningResult

        result = PlanningResult(
            successful=False,
            message="No solution found",
        )

        assert not result.successful
        assert bool(result) is False
        assert len(result) == 0

    def test_iteration(self):
        """Test iterating over PlanningResult trajectory."""
        from tesseract_robotics.planning import TrajectoryPoint
        from tesseract_robotics.planning.composer import PlanningResult

        traj = [
            TrajectoryPoint(["j1"], np.array([0.1])),
            TrajectoryPoint(["j1"], np.array([0.2])),
        ]
        result = PlanningResult(successful=True, trajectory=traj)

        positions = [pt.positions[0] for pt in result]
        np.testing.assert_array_almost_equal(positions, [0.1, 0.2])

    def test_indexing(self):
        """Test indexing PlanningResult trajectory."""
        from tesseract_robotics.planning import TrajectoryPoint
        from tesseract_robotics.planning.composer import PlanningResult

        traj = [
            TrajectoryPoint(["j1"], np.array([0.0])),
            TrajectoryPoint(["j1"], np.array([0.5])),
        ]
        result = PlanningResult(successful=True, trajectory=traj)

        assert result[0].positions[0] == pytest.approx(0.0)
        assert result[1].positions[0] == pytest.approx(0.5)

    def test_to_numpy(self):
        """Test PlanningResult.to_numpy() conversion."""
        from tesseract_robotics.planning import TrajectoryPoint
        from tesseract_robotics.planning.composer import PlanningResult

        traj = [
            TrajectoryPoint(["j1", "j2"], np.array([0.0, 0.1])),
            TrajectoryPoint(["j1", "j2"], np.array([0.5, 0.6])),
            TrajectoryPoint(["j1", "j2"], np.array([1.0, 1.1])),
        ]
        result = PlanningResult(successful=True, trajectory=traj)

        arr = result.to_numpy()
        assert arr.shape == (3, 2)
        np.testing.assert_array_almost_equal(arr[0], [0.0, 0.1])
        np.testing.assert_array_almost_equal(arr[2], [1.0, 1.1])

    def test_to_numpy_empty(self):
        """Test to_numpy() on empty trajectory."""
        from tesseract_robotics.planning.composer import PlanningResult

        result = PlanningResult(successful=False)
        arr = result.to_numpy()
        assert len(arr) == 0

    def test_negative_indexing(self):
        """Test negative indexing on PlanningResult trajectory."""
        from tesseract_robotics.planning import TrajectoryPoint
        from tesseract_robotics.planning.composer import PlanningResult

        traj = [
            TrajectoryPoint(["j1"], np.array([0.0])),
            TrajectoryPoint(["j1"], np.array([0.5])),
            TrajectoryPoint(["j1"], np.array([1.0])),
        ]
        result = PlanningResult(successful=True, trajectory=traj)

        # Negative indexing should work
        assert result[-1].positions[0] == pytest.approx(1.0)
        assert result[-2].positions[0] == pytest.approx(0.5)
        assert result[-3].positions[0] == pytest.approx(0.0)


class TestPluginLifetime:
    """Regression tests for GH #48 — plugin dylibs must stay loaded across GC.

    The fix pins every plugin dylib with RTLD_NODELETE the moment it's loaded,
    so dlclose during factory destruction is a no-op and the OMPL / OSQP /
    TrajOpt static state inside those dylibs is initialized exactly once per
    process. These tests exercise the factory-churn patterns that would
    otherwise crash on macOS.
    """

    @pytest.fixture
    def robot(self):
        return Robot.from_tesseract_support(
            "abb_irb2400", GeneralResourceLocator(paths=[get_tesseract_resource_path()])
        )

    def _simple_program(self, robot):
        joint_names = robot.get_joint_names("manipulator")
        return (
            MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link")
            .set_joint_names(joint_names)
            .move_to(JointTarget([0, 0, 0, 0, 0, 0]))
            .move_to(JointTarget([0.3, 0, 0, 0, 0, 0]))
        )

    def test_plan_survives_factory_gc(self, robot):
        """Plan must run cleanly after a prior composer was dropped and GC'd.

        Repro of the macOS crash pattern: construct composer, plan, drop, gc,
        then plan again. Without the pinning fix, the second plan segfaults
        because the first composer's destruction dlclose'd plugin dylibs that
        the second compute still dispatches into.
        """
        import gc

        from tesseract_robotics.planning import TaskComposer, plan_freespace

        program = self._simple_program(robot)

        composer = TaskComposer.from_config()
        first = composer.plan(robot, program, pipeline="TrajOptPipeline")
        assert first.successful
        del composer
        gc.collect()

        second = plan_freespace(robot, program)
        assert second.successful

    def test_repeated_plans_across_composers(self, robot):
        """Many plan cycles through separate TaskComposer instances must not crash."""
        from tesseract_robotics.planning import TaskComposer

        program = self._simple_program(robot)
        for _ in range(3):
            composer = TaskComposer.from_config()
            result = composer.plan(robot, program, pipeline="TrajOptPipeline")
            assert result.successful
            del composer
