"""Tests for tesseract_motion_planners_descartes bindings."""

import subprocess
import sys
import textwrap
from pathlib import Path
from typing import override

import numpy as np
import pytest

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.collision import ACMOverrideType, ContactManagerConfig
from tesseract_robotics.command_language import (
    CartesianWaypoint,
    CartesianWaypointPoly,
    CompositeInstruction,
    MoveInstruction,
    MoveInstructionPoly,
    MoveInstructionType,
    ProfileDictionary,
)
from tesseract_robotics.common import (
    AllowedCollisionMatrix,
    AngleAxisd,
    GeneralResourceLocator,
    Isometry3d,
    ManipulatorInfo,
    Quaterniond,
    Translation3d,
)
from tesseract_robotics.environment import Environment
from tesseract_robotics.kinematics import KinematicGroup
from tesseract_robotics.motion_planners import MotionPlanner, PlannerRequest
from tesseract_robotics.motion_planners_descartes import (
    DescartesDefaultMoveProfileD,
    DescartesEdgeEvaluatorD,
    DescartesLadderGraphSolverProfileD,
    DescartesMotionPlannerD,
    DescartesMoveProfileD,
    DescartesSolverProfileD,
    DescartesStateD,
    DescartesStateSampleD,
    DescartesWaypointSamplerD,
    ProfileOverrideNotDispatchedError,
    sampleFixed,
    sampleToolAxis,
    sampleToolXAxis,
    sampleToolYAxis,
    sampleToolZAxis,
)
from tesseract_robotics.motion_planners_simple import generateInterpolatedProgram

DESCARTES_DEFAULT_NAMESPACE = "DescartesMotionPlannerTask"


@pytest.fixture
def abb_irb2400_environment():
    """Load ABB IRB2400 robot environment for testing (has OPW kinematics)."""
    locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    urdf_path = Path(
        locator.locateResource("package://tesseract/support/urdf/abb_irb2400.urdf").getFilePath()
    )
    srdf_path = Path(
        locator.locateResource("package://tesseract/support/urdf/abb_irb2400.srdf").getFilePath()
    )

    t_env = Environment()
    assert t_env.init(urdf_path, srdf_path, locator), "Failed to initialize ABB IRB2400"

    manip_info = ManipulatorInfo()
    manip_info.tcp_frame = "tool0"
    manip_info.manipulator = "manipulator"
    manip_info.manipulator_ik_solver = "OPWInvKin"
    manip_info.working_frame = "base_link"

    joint_names = list(t_env.getJointGroup("manipulator").getJointIds())
    return t_env, manip_info, joint_names


class TestDescartesProfiles:
    """Test Descartes profile types."""

    def test_default_plan_profile(self):
        profile = DescartesDefaultMoveProfileD()
        assert profile is not None
        # Test base class methods
        assert profile.getKey() is not None

    def test_default_plan_profile_attributes(self):
        """Test DescartesDefaultMoveProfileD attributes."""
        profile = DescartesDefaultMoveProfileD()

        # Test pose sampling attributes
        profile.target_pose_fixed = False
        assert profile.target_pose_fixed is False

        profile.target_pose_sample_resolution = 0.5
        assert profile.target_pose_sample_resolution == 0.5

        profile.target_pose_sample_min = -np.pi
        assert profile.target_pose_sample_min == pytest.approx(-np.pi)

        profile.target_pose_sample_max = np.pi
        assert profile.target_pose_sample_max == pytest.approx(np.pi)

        # Test collision attributes
        profile.allow_collision = True
        assert profile.allow_collision is True

        profile.enable_collision = False
        assert profile.enable_collision is False

        profile.enable_edge_collision = True
        assert profile.enable_edge_collision is True

        profile.use_redundant_joint_solutions = True
        assert profile.use_redundant_joint_solutions is True

        profile.debug = True
        assert profile.debug is True

    def test_default_plan_profile_contact_manager_config(self):
        """vertex_contact_manager_config / edge_contact_manager_config round-trip."""
        profile = DescartesDefaultMoveProfileD()

        # Both fields are exposed and return a ContactManagerConfig.
        assert isinstance(profile.vertex_contact_manager_config, ContactManagerConfig)
        assert isinstance(profile.edge_contact_manager_config, ContactManagerConfig)

        # Assign a configured ContactManagerConfig to the vertex slot and read it back.
        vertex_cfg = ContactManagerConfig()
        vertex_acm = AllowedCollisionMatrix()
        vertex_acm.addAllowedCollision("link_1", "link_2", "unit_test")
        vertex_cfg.acm = vertex_acm
        vertex_cfg.acm_override_type = ACMOverrideType.OR
        vertex_cfg.modify_object_enabled = {"link_2": False}
        profile.vertex_contact_manager_config = vertex_cfg

        assert profile.vertex_contact_manager_config.acm_override_type == ACMOverrideType.OR
        assert profile.vertex_contact_manager_config.acm.isCollisionAllowed(("link_1", "link_2"))
        assert dict(profile.vertex_contact_manager_config.modify_object_enabled) == {
            "link_2": False
        }

        # Edge slot is independent of the vertex slot.
        edge_cfg = ContactManagerConfig(0.05)
        edge_cfg.acm_override_type = ACMOverrideType.ASSIGN
        profile.edge_contact_manager_config = edge_cfg

        assert profile.edge_contact_manager_config.acm_override_type == ACMOverrideType.ASSIGN
        # Vertex slot is unaffected by the edge assignment.
        assert profile.vertex_contact_manager_config.acm_override_type == ACMOverrideType.OR


class TestDescartesMotionPlanner:
    """Test Descartes motion planner."""

    def test_constructor(self):
        planner = DescartesMotionPlannerD(DESCARTES_DEFAULT_NAMESPACE)
        assert planner is not None
        assert planner.getName() == DESCARTES_DEFAULT_NAMESPACE

    def test_terminate_and_clear(self):
        """Test terminate() and clear() methods."""
        planner = DescartesMotionPlannerD(DESCARTES_DEFAULT_NAMESPACE)
        # These should not raise exceptions
        planner.terminate()
        planner.clear()


class TestDescartesPlanning:
    """Integration test for Descartes motion planning."""

    def test_descartes_freespace_fixed_poses(self, abb_irb2400_environment):
        """Test Descartes planning between two fixed Cartesian poses."""
        env, manip_info, joint_names = abb_irb2400_environment

        # Two cartesian waypoints
        wp1 = CartesianWaypoint(
            Isometry3d.Identity()
            * Translation3d(0.8, -0.2, 0.8)
            * Quaterniond.from_xyzw(0, -1.0, 0, 0)
        )
        wp2 = CartesianWaypoint(
            Isometry3d.Identity()
            * Translation3d(0.8, 0.2, 0.8)
            * Quaterniond.from_xyzw(0, -1.0, 0, 0)
        )

        start_instruction = MoveInstruction(
            CartesianWaypointPoly(wp1),
            MoveInstructionType.LINEAR,
            "TEST_PROFILE",
        )
        start_instruction.setManipulatorInfo(manip_info)

        plan_f1 = MoveInstruction(
            CartesianWaypointPoly(wp2),
            MoveInstructionType.LINEAR,
            "TEST_PROFILE",
        )
        plan_f1.setManipulatorInfo(manip_info)

        program = CompositeInstruction()
        program.setManipulatorInfo(manip_info)
        program.push_back(MoveInstructionPoly(start_instruction))
        program.push_back(MoveInstructionPoly(plan_f1))

        # Interpolate the program (Descartes requires seed trajectory)
        interpolated_program = generateInterpolatedProgram(program, env, 3.14, 1.0, 3.14, 10)

        # Setup Descartes profiles
        plan_profile = DescartesDefaultMoveProfileD()
        # Use cast helper to convert to Profile for ProfileDictionary
        plan_profile_base = plan_profile

        profiles = ProfileDictionary()
        profiles.addProfile(DESCARTES_DEFAULT_NAMESPACE, "TEST_PROFILE", plan_profile_base)

        # Create planner and request
        single_descartes_planner = DescartesMotionPlannerD(DESCARTES_DEFAULT_NAMESPACE)

        request = PlannerRequest()
        request.instructions = interpolated_program
        request.env = env
        request.profiles = profiles

        # Solve
        response = single_descartes_planner.solve(request)
        assert response.successful, f"Descartes planning failed: {response.message}"

        # Verify results - iterate through instructions
        results = response.results
        count = 0
        for instr in results:
            if instr.isMoveInstruction():
                move_instr = instr.asMoveInstruction()
                wp = move_instr.getWaypoint()
                if wp.isStateWaypoint():
                    state_wp = wp.asStateWaypoint()
                    assert len(state_wp.getJointIds()) == 6  # ABB IRB2400 has 6 joints
                    assert isinstance(state_wp.getPosition(), np.ndarray)
                    assert len(state_wp.getPosition()) == 6
                count += 1
        assert count > 0, "Expected at least one move instruction in results"


class TestPythonEdgeEvaluator:
    """End-to-end test of a Python-side custom EdgeEvaluator plugged into a
    Python-side DescartesMoveProfileD subclass."""

    def test_custom_python_edge_evaluator_is_called(self, abb_irb2400_environment):
        env, manip_info, _ = abb_irb2400_environment

        # Counter visible across all instances; cheap way to prove the C++
        # planner called back into our Python evaluate() during the solve.
        call_counter = {"n": 0}

        class JointDistanceEdgeEvaluator(DescartesEdgeEvaluatorD):
            """Cost = L2 norm of joint-space delta; always valid."""

            @override
            def evaluate(self, start, end):
                call_counter["n"] += 1
                delta = end.values - start.values
                cost = float(np.linalg.norm(delta))
                return (True, cost)

        class PythonMoveProfile(DescartesMoveProfileD):
            """Delegates sampling/state-evaluation to the default profile,
            but supplies a Python EdgeEvaluator."""

            def __init__(self):
                super().__init__()
                self._inner = DescartesDefaultMoveProfileD()
                # Keep evaluators alive on the profile so the planner sees
                # the same Python instance for every edge it evaluates.
                self._edge_evaluator = JointDistanceEdgeEvaluator()

            @override
            def createWaypointSampler(self, move_instruction, composite_manip_info, env):
                return self._inner.createWaypointSampler(
                    move_instruction, composite_manip_info, env
                )

            @override
            def createEdgeEvaluator(self, move_instruction, composite_manip_info, env):
                return self._edge_evaluator

            @override
            def createStateEvaluator(self, move_instruction, composite_manip_info, env):
                return self._inner.createStateEvaluator(move_instruction, composite_manip_info, env)

        # Build the same fixed-pose program as the default-profile test.
        wp1 = CartesianWaypoint(
            Isometry3d.Identity()
            * Translation3d(0.8, -0.2, 0.8)
            * Quaterniond.from_xyzw(0, -1.0, 0, 0)
        )
        wp2 = CartesianWaypoint(
            Isometry3d.Identity()
            * Translation3d(0.8, 0.2, 0.8)
            * Quaterniond.from_xyzw(0, -1.0, 0, 0)
        )

        start_instruction = MoveInstruction(
            CartesianWaypointPoly(wp1),
            MoveInstructionType.LINEAR,
            "PY_EDGE_PROFILE",
        )
        start_instruction.setManipulatorInfo(manip_info)

        plan_f1 = MoveInstruction(
            CartesianWaypointPoly(wp2),
            MoveInstructionType.LINEAR,
            "PY_EDGE_PROFILE",
        )
        plan_f1.setManipulatorInfo(manip_info)

        program = CompositeInstruction()
        program.setManipulatorInfo(manip_info)
        program.push_back(MoveInstructionPoly(start_instruction))
        program.push_back(MoveInstructionPoly(plan_f1))

        interpolated_program = generateInterpolatedProgram(program, env, 3.14, 1.0, 3.14, 10)

        py_profile = PythonMoveProfile()
        profiles = ProfileDictionary()
        profiles.addProfile(
            DESCARTES_DEFAULT_NAMESPACE,
            "PY_EDGE_PROFILE",
            py_profile,
        )

        planner = DescartesMotionPlannerD(DESCARTES_DEFAULT_NAMESPACE)
        request = PlannerRequest()
        request.instructions = interpolated_program
        request.env = env
        request.profiles = profiles

        response = planner.solve(request)
        assert response.successful, f"Descartes planning failed: {response.message}"
        assert call_counter["n"] > 0, (
            "Python EdgeEvaluator.evaluate() was never called by the planner"
        )


def _cartesian_move(pose, manip_info, profile="TEST_PROFILE"):
    """A LINEAR MoveInstructionPoly to `pose` carrying `manip_info`."""
    instruction = MoveInstruction(
        CartesianWaypointPoly(CartesianWaypoint(pose)),
        MoveInstructionType.LINEAR,
        profile,
    )
    instruction.setManipulatorInfo(manip_info)
    return MoveInstructionPoly(instruction)


def _fixed_pose_program(manip_info, profile="TEST_PROFILE"):
    """The two fixed Cartesian poses of the planning tests above, as one program."""
    program = CompositeInstruction()
    program.setManipulatorInfo(manip_info)
    for y in (-0.2, 0.2):
        pose = (
            Isometry3d.Identity()
            * Translation3d(0.8, y, 0.8)
            * Quaterniond.from_xyzw(0, -1.0, 0, 0)
        )
        program.push_back(_cartesian_move(pose, manip_info, profile))
    return program


class TestDescartesStateSample:
    """`DescartesStateSampleD(state)` defaults the cost to 0 (gh-310)."""

    def test_state_only_constructor(self):
        state = DescartesStateD(np.array([0.1, 0.2]))
        sample = DescartesStateSampleD(state)
        assert sample.cost == 0.0
        np.testing.assert_array_equal(sample.state.values, state.values)


class TestDescartesWaypointSamplerStr:
    """`str()` on a waypoint sampler shows upstream's `print` (gh-310)."""

    def test_robot_sampler_str(self, abb_irb2400_environment):
        env, manip_info, _ = abb_irb2400_environment
        pose = (
            Isometry3d.Identity()
            * Translation3d(0.8, -0.2, 0.8)
            * Quaterniond.from_xyzw(0, -1.0, 0, 0)
        )
        sampler = DescartesDefaultMoveProfileD().createWaypointSampler(
            _cartesian_move(pose, manip_info), manip_info, env
        )
        text = str(sampler)
        assert "Working Frame:" in text
        assert "TCP Frame:" in text

    def test_python_sampler_keeps_its_own_str(self):
        class NamedSampler(DescartesWaypointSamplerD):
            @override
            def sample(self):
                return []

            @override
            def __str__(self):
                return "named"

        assert str(NamedSampler()) == "named"


class TestDescartesToolPoseSamplers:
    """`sampleFixed` and `sampleTool{,X,Y,Z}Axis` (gh-311)."""

    POSE = (
        Isometry3d.Identity() * Translation3d(0.8, -0.2, 0.8) * Quaterniond.from_xyzw(0, -1.0, 0, 0)
    )

    def test_sample_fixed(self):
        samples = sampleFixed(self.POSE)
        assert isinstance(samples, list)
        assert len(samples) == 1
        np.testing.assert_array_equal(samples[0].matrix, self.POSE.matrix)

    @pytest.mark.parametrize("length", [1.0, 2.0])
    def test_tool_axis_length_does_not_change_rotation(self, length):
        step = np.pi / 2
        samples = sampleToolAxis(self.POSE, [0.0, 0.0, length], step, 0.0, step)
        expected = sampleToolZAxis(self.POSE, step, 0.0, step)
        assert len(samples) == 2
        np.testing.assert_array_equal(samples[-1].matrix, expected[-1].matrix)

    @pytest.mark.parametrize("length", [0.0, np.nan, np.inf])
    def test_invalid_tool_axis(self, length):
        with pytest.raises(ValueError, match="axis"):
            sampleToolAxis(self.POSE, [0.0, 0.0, length], 1.0, 0.0, 1.0)

    def test_sample_tool_z_axis(self):
        # upstream descartes_utils.cpp: angles minimum, minimum + resolution, ... while
        # angle <= maximum, so -pi, -pi/2, 0, pi/2.
        samples = sampleToolZAxis(
            self.POSE, resolution=np.pi / 2, minimum=-np.pi, maximum=np.pi / 2
        )
        assert isinstance(samples, list)
        assert len(samples) == 4
        z_axis = self.POSE.matrix[:3, 2]
        for sample in samples:
            np.testing.assert_allclose(sample.translation, self.POSE.translation)
            np.testing.assert_allclose(sample.matrix[:3, 2], z_axis, atol=1e-12)
        for sample, angle in ((samples[0], -np.pi), (samples[3], np.pi / 2)):
            expected = self.POSE * AngleAxisd(angle, np.array([0.0, 0.0, 1.0]))
            np.testing.assert_allclose(sample.matrix, expected.matrix, atol=1e-12)

    @pytest.mark.parametrize(
        ("sampler", "axis"),
        [(sampleToolXAxis, (1.0, 0.0, 0.0)), (sampleToolYAxis, (0.0, 1.0, 0.0))],
    )
    def test_sample_tool_fixed_axes(self, sampler, axis):
        expected = sampleToolAxis(self.POSE, np.array(axis), 0.5, -1.0, 1.0)
        samples = sampler(self.POSE, 0.5, -1.0, 1.0)
        assert len(samples) == 5
        for sample, other in zip(samples, expected, strict=True):
            np.testing.assert_allclose(sample.matrix, other.matrix)


class TestDescartesMotionPlannerBase:
    """`DescartesMotionPlannerD` is a `MotionPlanner` (gh-299)."""

    def test_isinstance(self):
        assert isinstance(DescartesMotionPlannerD("x"), MotionPlanner)

    def test_base_solve_dispatches(self, abb_irb2400_environment):
        env, manip_info, _ = abb_irb2400_environment
        program = generateInterpolatedProgram(
            _fixed_pose_program(manip_info), env, 3.14, 1.0, 3.14, 10
        )
        profiles = ProfileDictionary()
        profiles.addProfile(
            DESCARTES_DEFAULT_NAMESPACE,
            "TEST_PROFILE",
            DescartesDefaultMoveProfileD(),
        )
        request = PlannerRequest()
        request.instructions = program
        request.env = env
        request.profiles = profiles

        planner = DescartesMotionPlannerD(DESCARTES_DEFAULT_NAMESPACE)
        via_base = MotionPlanner.solve(planner, request)
        direct = planner.solve(request)
        assert via_base.successful, via_base.message
        assert via_base.message == direct.message
        assert len(via_base.results) == len(direct.results)


class TestDescartesProfileEquality:
    """Value `__eq__` on the Descartes profiles; unhashable (gh-261)."""

    def test_default_move_profile(self):
        a, b = DescartesDefaultMoveProfileD(), DescartesDefaultMoveProfileD()
        assert a == b
        b.target_pose_sample_resolution = 0.5
        assert a != b
        with pytest.raises(TypeError):
            hash(a)

    def test_ladder_graph_solver_profile(self):
        a, b = DescartesLadderGraphSolverProfileD(), DescartesLadderGraphSolverProfileD()
        assert a == b
        b.num_threads = 4
        assert a != b
        with pytest.raises(TypeError):
            hash(a)


class TestDescartesProfileCreateKey:
    """Static `createKey()` is the key the profile carries (gh-273)."""

    @pytest.mark.parametrize(
        "cls", [DescartesDefaultMoveProfileD, DescartesLadderGraphSolverProfileD]
    )
    def test_create_key_matches_instance_key(self, cls):
        assert cls.createKey() == cls().getKey()

    def test_move_and_solver_keys_differ(self):
        assert DescartesMoveProfileD.createKey() != DescartesSolverProfileD.createKey()


# s: the child loads the IRB2400 environment and solves IK once; about 1 s on an M-series Mac
CHILD_TIMEOUT_S = 60.0

# A KinematicGroup's IK solver lives in a plugin library the environment loaded: the group must
# keep the environment alive, or deleting the environment unloads the code the group calls.
_KINEMATIC_GROUP_KEEPS_ENV_ALIVE = textwrap.dedent(
    """
    from tesseract_robotics import get_tesseract_resource_path, get_tesseract_support_path
    from tesseract_robotics.common import GeneralResourceLocator
    import gc
    from pathlib import Path

    import numpy as np

    from tesseract_robotics.common import GeneralResourceLocator, ManipulatorInfo
    from tesseract_robotics.environment import Environment
    from tesseract_robotics.kinematics import KinGroupIKInput
    from tesseract_robotics.motion_planners_descartes import DescartesDefaultMoveProfileD

    locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    support = "package://tesseract/support/urdf/abb_irb2400"
    env = Environment()
    assert env.init(
        Path(locator.locateResource(support + ".urdf").getFilePath()),
        Path(locator.locateResource(support + ".srdf").getFilePath()),
        locator,
    )
    manip_info = ManipulatorInfo("manipulator", "base_link", "tool0")
    manip_info.manipulator_ik_solver = "OPWInvKin"
    group = DescartesDefaultMoveProfileD().createKinematicGroup(manip_info, env)
    del env
    gc.collect()
    joints = np.array([0.5, 0.2, -0.3, 0.4, 0.6, -0.2])
    pose = group.calcFwdKin(joints)["tool0"]
    assert len(group.calcInvKin(KinGroupIKInput(pose, "base_link", "tool0"), joints)) > 0
    del group
    gc.collect()
    print("OK")
    """
)


class TestDescartesCreateKinematicGroup:
    """`DescartesMoveProfileD.createKinematicGroup`, the helper a C++ override calls (gh-340)."""

    def test_returns_the_manipulator_group(self, abb_irb2400_environment):
        t_env, manip_info, joint_names = abb_irb2400_environment
        group = DescartesDefaultMoveProfileD().createKinematicGroup(manip_info, t_env)
        assert isinstance(group, KinematicGroup)
        assert list(group.getJointIds()) == joint_names

    def test_on_a_python_profile(self, abb_irb2400_environment):
        t_env, manip_info, _ = abb_irb2400_environment

        class Bare(DescartesMoveProfileD):
            pass

        assert isinstance(Bare().createKinematicGroup(manip_info, t_env), KinematicGroup)

    def test_unknown_manipulator_raises(self, abb_irb2400_environment):
        t_env, _, _ = abb_irb2400_environment
        with pytest.raises(RuntimeError, match="failed to create kinematic group"):
            DescartesDefaultMoveProfileD().createKinematicGroup(
                ManipulatorInfo("no_such_group", "base_link", "tool0"), t_env
            )

    def test_group_keeps_environment_alive(self):
        proc = subprocess.run(
            [sys.executable, "-c", _KINEMATIC_GROUP_KEEPS_ENV_ALIVE],
            capture_output=True,
            text=True,
            check=False,
            timeout=CHILD_TIMEOUT_S,
        )
        traceback_at = proc.stderr.find("Traceback")
        assert proc.returncode == 0, (
            f"child died (rc={proc.returncode}, SIGSEGV is -11/139): "
            f"{proc.stderr[traceback_at:] if traceback_at >= 0 else proc.stderr}"
        )
        assert proc.stdout.splitlines()[-1] == "OK", proc.stdout


class TestDescartesConcreteProfileOverrides:
    """A hook override on a concrete profile is refused, not silently ignored (gh-340)."""

    @pytest.mark.parametrize(
        ("concrete", "hook", "base"),
        [
            (DescartesDefaultMoveProfileD, "createWaypointSampler", "DescartesMoveProfileD"),
            (DescartesDefaultMoveProfileD, "createEdgeEvaluator", "DescartesMoveProfileD"),
            (DescartesDefaultMoveProfileD, "createStateEvaluator", "DescartesMoveProfileD"),
            (DescartesLadderGraphSolverProfileD, "create", "fields"),
        ],
    )
    def test_hook_override_raises(self, concrete, hook, base):
        with pytest.raises(ProfileOverrideNotDispatchedError, match=base):
            type("Overrides", (concrete,), {hook: lambda self, *args: None})

    def test_alias_is_covered(self):
        with pytest.raises(ProfileOverrideNotDispatchedError):
            type("Overrides", (DescartesDefaultMoveProfileD,), {"createEdgeEvaluator": None})

    def test_subclass_without_hooks_is_allowed(self):
        class Configured(DescartesDefaultMoveProfileD):
            pass

        assert isinstance(Configured(), DescartesMoveProfileD)
