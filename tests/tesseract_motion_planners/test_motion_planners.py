"""Tests for tesseract_motion_planners bindings."""

from pathlib import Path

import numpy as np
import pytest

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.collision import (
    CollisionCheckConfig,
    CollisionCheckProgramType,
    CollisionEvaluatorType,
    ContactResultMap,
    ContactTrajectoryResults,
)
from tesseract_robotics.command_language import (
    CartesianWaypoint,
    CartesianWaypointPoly,
    CompositeInstruction,
    InstructionPoly,
    JointWaypoint,
    JointWaypointPoly,
    MoveInstruction,
    MoveInstructionPoly,
    MoveInstructionType,
    ProfileDictionary,
    StateWaypoint,
    StateWaypointPoly,
    WaitInstruction,
    toJointTrajectory,
)
from tesseract_robotics.common import (
    GeneralResourceLocator,
    Isometry3d,
    LinkId,
    ManipulatorInfo,
    Quaterniond,
    Translation3d,
)
from tesseract_robotics.environment import Environment
from tesseract_robotics.geometry import GeometriesConst, Sphere
from tesseract_robotics.kinematics import KinGroupIKInput
from tesseract_robotics.motion_planners import (
    MotionPlanner,
    NoCollisionCheckError,
    PlannerRequest,
    RobotConfig,
    contactCheckProgram,
    formatProgram,
    getJointTurns,
    getRobotConfig,
    isValidState,
    isWithinJointLimits,
    toToolpath,
)
from tesseract_robotics.motion_planners_ompl import (
    OMPLMotionPlanner,
    OMPLRealVectorMoveProfile,
    OMPLSolverConfig,
    RRTConnectConfigurator,
    SBLConfigurator,
)
from tesseract_robotics.motion_planners_simple import (
    SimpleMotionPlanner,
    generateInterpolatedProgram,
)
from tesseract_robotics.planning import Robot

from ..planning_validity import assert_trajectory_valid
from .planned_result import planning_result

OMPL_DEFAULT_NAMESPACE = "OMPLMotionPlannerTask"


@pytest.fixture
def abb_irb2400_environment():
    """Load ABB IRB2400 robot environment for testing."""
    locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    urdf_path = Path(
        locator.locateResource("package://tesseract/support/urdf/abb_irb2400.urdf").getFilePath()
    )
    srdf_path = Path(
        locator.locateResource("package://tesseract/support/urdf/abb_irb2400.srdf").getFilePath()
    )
    t_env = Environment()
    assert t_env.init(urdf_path, srdf_path, locator), "Failed to initialize ABB IRB2400"
    return t_env


class TestPlannerRequest:
    """Test PlannerRequest creation."""

    def test_default_constructor(self):
        request = PlannerRequest()
        assert request is not None


@pytest.mark.ompl
class TestOMPLSolverConfig:
    """Test OMPLSolverConfig bindings."""

    def test_defaults(self):
        """Default-constructed config matches the C++ struct defaults."""
        config = OMPLSolverConfig()
        assert config.planning_time == pytest.approx(5.0)
        assert config.max_solutions == 10
        assert config.simplify is False
        assert config.simplify_time == 0.0
        assert config.optimize is True
        assert len(config.planners) == 0

    def test_scalar_fields_read_write(self):
        """Scalar fields round-trip assigned values."""
        config = OMPLSolverConfig()
        config.planning_time = 2.0
        config.max_solutions = 4
        config.simplify = True
        config.optimize = False
        assert config.planning_time == pytest.approx(2.0)
        assert config.max_solutions == 4
        assert config.simplify is True
        assert config.optimize is False

    def test_simplify_time_default(self):
        """simplify_time defaults to 0.0 (unbounded simplifyMax behavior)."""
        config = OMPLSolverConfig()
        assert config.simplify_time == 0.0

    def test_simplify_time_set(self):
        """simplify_time is read/write and round-trips a positive bound."""
        config = OMPLSolverConfig()
        config.simplify_time = 0.5
        assert config.simplify_time == pytest.approx(0.5)

    def test_add_and_clear_planners(self):
        """addPlanner / len(planners) / clearPlanners manage the planner list."""
        config = OMPLSolverConfig()
        config.addPlanner(RRTConnectConfigurator())
        config.addPlanner(SBLConfigurator())
        assert len(config.planners) == 2
        config.clearPlanners()
        assert len(config.planners) == 0


@pytest.mark.ompl
class TestOMPLMotionPlanner:
    """Test OMPL motion planner."""

    def test_constructor(self):
        planner = OMPLMotionPlanner(OMPL_DEFAULT_NAMESPACE)
        assert planner is not None

    def test_plan_profile(self):
        profile = OMPLRealVectorMoveProfile()
        assert profile is not None


@pytest.mark.ompl
class TestOMPLPlanning:
    """Integration test for OMPL motion planning with ABB robot."""

    def test_ompl_planning_workflow(self, abb_irb2400_environment):
        """Test complete OMPL planning workflow as in abb_irb2400_viewer.py."""
        t_env = abb_irb2400_environment

        # Setup manipulator info
        manip_info = ManipulatorInfo()
        manip_info.tcp_frame = "tool0"
        manip_info.manipulator = "manipulator"
        manip_info.working_frame = "base_link"

        # Set initial state
        joint_names = [f"joint_{i + 1}" for i in range(6)]
        t_env.setState(joint_names, np.ones(6) * 0.1)

        # Define waypoints
        wp1 = CartesianWaypoint(
            Isometry3d.Identity()
            * Translation3d(0.8, -0.3, 1.455)
            * Quaterniond.from_xyzw(0, 0.70710678, 0, 0.70710678)
        )
        wp2 = CartesianWaypoint(
            Isometry3d.Identity()
            * Translation3d(0.8, 0.3, 1.455)
            * Quaterniond.from_xyzw(0, 0.70710678, 0, 0.70710678)
        )

        # Create instructions
        start_instruction = MoveInstruction(
            CartesianWaypointPoly(wp1),
            MoveInstructionType.FREESPACE,
            "DEFAULT",
        )
        plan_f1 = MoveInstruction(
            CartesianWaypointPoly(wp2),
            MoveInstructionType.FREESPACE,
            "DEFAULT",
        )

        # Create program
        program = CompositeInstruction("DEFAULT")
        program.setManipulatorInfo(manip_info)
        program.push_back(MoveInstructionPoly(start_instruction))
        program.push_back(MoveInstructionPoly(plan_f1))

        # Setup OMPL planner - use helper function for cross-module profile registration
        plan_profile = OMPLRealVectorMoveProfile()
        profiles = ProfileDictionary()
        profiles.addProfile(OMPL_DEFAULT_NAMESPACE, "DEFAULT", plan_profile)

        # Create request
        request = PlannerRequest()
        request.instructions = program
        request.env = t_env
        request.profiles = profiles

        # Solve
        ompl_planner = OMPLMotionPlanner(OMPL_DEFAULT_NAMESPACE)
        response = ompl_planner.solve(request)

        assert_trajectory_valid(Robot.build(t_env), planning_result(response))

        # Interpolate results
        interpolated_results = generateInterpolatedProgram(
            response.results, t_env, 3.14, 1.0, 3.14, 10
        )
        assert interpolated_results is not None


# OMPL seed determinism is tested in test_ompl_planner.py (TestOMPLSeedDeterminism).


class TestSimplePlanner:
    """Test simple motion planner utilities."""

    @pytest.mark.ompl
    def test_generate_interpolated_program(self, abb_irb2400_environment):
        """Test generateInterpolatedProgram function."""
        t_env = abb_irb2400_environment

        # Setup manipulator info
        manip_info = ManipulatorInfo()
        manip_info.tcp_frame = "tool0"
        manip_info.manipulator = "manipulator"
        manip_info.working_frame = "base_link"

        # Set initial state
        joint_names = [f"joint_{i + 1}" for i in range(6)]
        t_env.setState(joint_names, np.ones(6) * 0.1)

        # Create simple program with one move
        wp1 = CartesianWaypoint(
            Isometry3d.Identity()
            * Translation3d(0.8, 0.0, 1.455)
            * Quaterniond.from_xyzw(0, 0.70710678, 0, 0.70710678)
        )

        mi = MoveInstruction(
            CartesianWaypointPoly(wp1),
            MoveInstructionType.FREESPACE,
            "DEFAULT",
        )

        program = CompositeInstruction("DEFAULT")
        program.setManipulatorInfo(manip_info)
        program.push_back(MoveInstructionPoly(mi))

        # First solve with OMPL to get a valid result - use helper function
        plan_profile = OMPLRealVectorMoveProfile()
        profiles = ProfileDictionary()
        profiles.addProfile(OMPL_DEFAULT_NAMESPACE, "DEFAULT", plan_profile)

        request = PlannerRequest()
        request.instructions = program
        request.env = t_env
        request.profiles = profiles

        ompl_planner = OMPLMotionPlanner(OMPL_DEFAULT_NAMESPACE)
        response = ompl_planner.solve(request)

        assert response.successful, response.message
        interpolated = generateInterpolatedProgram(response.results, t_env, 3.14, 1.0, 3.14, 10)
        assert interpolated is not None


# ---- shared helpers for the binding-gap tests below (#303, #332, #333) ----

IRB2400_JOINTS = [f"joint_{i + 1}" for i in range(6)]
IRB2400_START = np.zeros(6)
IRB2400_END = np.array([0.5, 0.2, -0.3, 0.4, 0.6, -0.2])
# Shoulder and elbow folded forward and down (both within limits): the arm hits the base.
IRB2400_COLLIDING = np.array([0.0, 1.309, 1.134, 0.0, 0.0, 0.0])


def _irb2400_manip_info():
    return ManipulatorInfo("manipulator", "base_link", "tool0")


def _joint_move(names, values):
    wp = JointWaypointPoly(JointWaypoint(names, values))
    return MoveInstructionPoly(MoveInstruction(wp, MoveInstructionType.FREESPACE, "DEFAULT"))


def _joint_program(*states, names=IRB2400_JOINTS):
    program = CompositeInstruction("DEFAULT")
    program.setManipulatorInfo(_irb2400_manip_info())
    for q in states:
        program.push_back(_joint_move(names, q))
    return program


# A non-root working frame: toToolpath must ignore it and return world-frame poses.
TOOLPATH_WORKING_FRAME = "link_2"


def _link2_manip_info():
    return ManipulatorInfo("manipulator", TOOLPATH_WORKING_FRAME, "tool0")


def _assert_world_frame(env, q, pose):
    transforms = env.getState(IRB2400_JOINTS, q).link_transforms
    np.testing.assert_allclose(pose.matrix, transforms["tool0"].matrix, atol=1e-9)
    in_working = transforms[TOOLPATH_WORKING_FRAME].inverse() * transforms["tool0"]
    assert not np.allclose(pose.matrix, in_working.matrix, atol=1e-6)


class TestToToolpath:
    """#303: toToolpath returns world-frame TCP poses per move, whatever the working frame."""

    def test_composite_overload(self, abb_irb2400_environment):
        env = abb_irb2400_environment
        program = _joint_program(IRB2400_START, IRB2400_END)
        program.setManipulatorInfo(_link2_manip_info())
        toolpath = toToolpath(program, env)
        assert len(toolpath) == 1
        poses = toolpath[0]
        assert len(poses) == 2
        _assert_world_frame(env, IRB2400_START, poses[0])
        _assert_world_frame(env, IRB2400_END, poses[1])

    @pytest.mark.parametrize("with_wait", [False, True])
    def test_nested_toolpath_matches_joint_trajectory(self, abb_irb2400_environment, with_wait):
        env = abb_irb2400_environment
        program = _joint_program()
        program.push_back(_joint_program(IRB2400_START))
        if with_wait:
            program.push_back(WaitInstruction(1.0))
        program.push_back(_joint_program(IRB2400_END))

        path = toToolpath(program, env)
        trajectory = toJointTrajectory(program)
        np.testing.assert_array_equal(
            [s.position for s in trajectory], [IRB2400_START, IRB2400_END]
        )
        group = env.getJointGroup("manipulator")
        assert [len(segment) for segment in path] == [1, 1]
        for segment, state in zip(path, trajectory, strict=True):
            assert segment[0].isApprox(group.calcFwdKin(state.position)["tool0"])

    def test_move_and_instruction_overloads(self, abb_irb2400_environment):
        env = abb_irb2400_environment
        mi = _joint_move(IRB2400_JOINTS, IRB2400_END)
        mi.setManipulatorInfo(_link2_manip_info())
        for arg in (mi, InstructionPoly(mi)):
            toolpath = toToolpath(arg, env)
            assert len(toolpath) == 1
            _assert_world_frame(env, IRB2400_END, toolpath[0][0])


class TestFormatProgram:
    """#303: formatProgram reorders joint waypoints to the group's joint order."""

    def test_reorders_out_of_order_waypoints(self, abb_irb2400_environment):
        reversed_names = list(reversed(IRB2400_JOINTS))
        program = _joint_program(IRB2400_END[::-1].copy(), names=reversed_names)
        assert formatProgram(program, abb_irb2400_environment) is True
        wp = program[0].asMoveInstruction().getWaypoint().asJointWaypoint()
        assert list(wp.getJointIds()) == IRB2400_JOINTS
        np.testing.assert_allclose(wp.getPosition(), IRB2400_END)

    def test_returns_false_when_already_formatted(self, abb_irb2400_environment):
        program = _joint_program(IRB2400_START, IRB2400_END)
        assert formatProgram(program, abb_irb2400_environment) is False


def _state_program(*states):
    program = CompositeInstruction("DEFAULT")
    program.setManipulatorInfo(_irb2400_manip_info())
    for q in states:
        wp = StateWaypointPoly(StateWaypoint(IRB2400_JOINTS, q))
        program.push_back(
            MoveInstructionPoly(MoveInstruction(wp, MoveInstructionType.FREESPACE, "DEFAULT"))
        )
    return program


CONTACT_MANAGERS = pytest.mark.parametrize(
    ("evaluator", "manager"),
    [
        (CollisionEvaluatorType.DISCRETE, "getDiscreteContactManager"),
        (CollisionEvaluatorType.CONTINUOUS, "getContinuousContactManager"),
    ],
    ids=["discrete", "continuous"],
)


class TestContactCheckProgram:
    """#303: contactCheckProgram -> (ContactTrajectoryResults, list[ContactResultMap])."""

    @staticmethod
    def _check(env, evaluator, manager, program):
        config = CollisionCheckConfig()
        config.type = evaluator
        return contactCheckProgram(getattr(env, manager)(), env.getStateSolver(), program, config)

    @CONTACT_MANAGERS
    def test_free_program_has_no_contacts(self, abb_irb2400_environment, evaluator, manager):
        program = _state_program(IRB2400_START, IRB2400_END)
        results, contacts = self._check(abb_irb2400_environment, evaluator, manager, program)
        assert isinstance(results, ContactTrajectoryResults)
        assert not results
        assert all(c.count() == 0 for c in contacts)

    @CONTACT_MANAGERS
    def test_colliding_program_reports_the_step(self, abb_irb2400_environment, evaluator, manager):
        program = _state_program(IRB2400_START, IRB2400_COLLIDING)
        results, contacts = self._check(abb_irb2400_environment, evaluator, manager, program)
        assert results
        assert results.numContacts() > 0
        assert all(isinstance(c, ContactResultMap) for c in contacts)
        # The contact is at the end of the program. Discrete checks states, so the free
        # start state reports nothing; continuous checks the segment into the contact.
        assert contacts[-1].count() > 0
        if evaluator == CollisionEvaluatorType.DISCRETE:
            assert contacts[0].count() == 0

    @pytest.mark.parametrize(
        ("y", "start_hit", "end_hit", "swept_hit"),
        [
            pytest.param(1.05, False, True, True, id="end"),
            pytest.param(0.0, False, False, True, id="interior"),
            pytest.param(-1.05, True, False, True, id="penetration-persists"),
            pytest.param(2.0, False, False, False, id="clear"),
        ],
    )
    def test_continuous_two_point_except_start(
        self, abb_irb2400_environment, continuous_manager, y, start_hit, end_hit, swept_hit
    ):
        # The IRB2400 link_6 origin sweeps from (0, -0.94, 1.455) to (0, 0.94, 1.455).
        q = np.array([np.pi / 2, 0, 0, 0, 0, 0])
        program = _state_program(-q, q)
        solver = abb_irb2400_environment.getStateSolver()
        shapes = GeometriesConst()
        shapes.append(Sphere(0.1))
        for link in ("obstacle", "link_6"):
            assert continuous_manager.addCollisionObject(link, 0, shapes, [Isometry3d.Identity()])
        continuous_manager.setActiveCollisionObjects(["link_6"])
        obstacle = Isometry3d.Identity() * Translation3d(0.1, y, 1.455)
        continuous_manager.setCollisionObjectsTransform("obstacle", obstacle)

        for mode, expected in (
            (CollisionCheckProgramType.START_ONLY, start_hit),
            (CollisionCheckProgramType.ALL, swept_hit),
            (CollisionCheckProgramType.END_ONLY, end_hit),
        ):
            config = CollisionCheckConfig(
                type=CollisionEvaluatorType.CONTINUOUS, check_program_mode=mode
            )
            result, maps = contactCheckProgram(continuous_manager, solver, program, config)
            assert len(maps) == 1
            assert bool(result) == expected, mode
            assert (maps[0].count() > 0) == expected, mode

        assert issubclass(NoCollisionCheckError, RuntimeError)
        # Exclusions remove casts, not instants. With one cast, no edge remains to certify.
        for excluded in (
            CollisionCheckProgramType.ALL_EXCEPT_START,
            CollisionCheckProgramType.ALL_EXCEPT_END,
            CollisionCheckProgramType.INTERMEDIATE_ONLY,
        ):
            for kind in (CollisionEvaluatorType.CONTINUOUS, CollisionEvaluatorType.LVS_CONTINUOUS):
                config = CollisionCheckConfig(type=kind, check_program_mode=excluded)
                config.longest_valid_segment_length = 2 * np.pi
                with pytest.raises(NoCollisionCheckError, match="no sweeps.*ALL"):
                    contactCheckProgram(continuous_manager, solver, program, config)

        # The same two poses produce four casts at this resolution. Excluding the first
        # and last still leaves two real queries, irrespective of how many contacts result.
        config = CollisionCheckConfig(
            type=CollisionEvaluatorType.LVS_CONTINUOUS,
            check_program_mode=CollisionCheckProgramType.INTERMEDIATE_ONLY,
        )
        config.longest_valid_segment_length = np.pi / 4
        _, maps = contactCheckProgram(continuous_manager, solver, program, config)
        assert len(maps) == 1

    def test_discrete_exclusions_must_check_a_state(
        self, abb_irb2400_environment, discrete_manager
    ):
        solver = abb_irb2400_environment.getStateSolver()
        for evaluator in (CollisionEvaluatorType.DISCRETE, CollisionEvaluatorType.LVS_DISCRETE):
            config = CollisionCheckConfig(
                type=evaluator, check_program_mode=CollisionCheckProgramType.INTERMEDIATE_ONLY
            )
            config.longest_valid_segment_length = 2 * np.pi
            for program in (
                _state_program(IRB2400_START),
                _state_program(IRB2400_START, IRB2400_END),
            ):
                with pytest.raises(NoCollisionCheckError, match="no states.*ALL"):
                    contactCheckProgram(discrete_manager, solver, program, config)


class TestCheckRequestReason:
    """#332: checkRequestReason gives the C++ failure reason."""

    def test_invalid_request(self):
        request = PlannerRequest()
        assert MotionPlanner.checkRequest(request) is False
        assert MotionPlanner.checkRequestReason(request) == "PlannerRequest environment is nullptr"

    def test_valid_request(self, abb_irb2400_environment):
        request = PlannerRequest()
        request.env = abb_irb2400_environment
        request.instructions = _joint_program(IRB2400_START, IRB2400_END)
        assert MotionPlanner.checkRequest(request) is True
        assert MotionPlanner.checkRequestReason(request) == ""


class TestAssignSolution:
    """#332: assignSolution writes a joint solution into a move instruction."""

    @staticmethod
    def _cartesian_move():
        wp = CartesianWaypointPoly(CartesianWaypoint(Isometry3d.Identity()))
        return MoveInstructionPoly(MoveInstruction(wp, MoveInstructionType.FREESPACE, "DEFAULT"))

    def test_replaces_waypoint_with_state(self):
        mi = self._cartesian_move()
        MotionPlanner.assignSolution(mi, IRB2400_JOINTS, IRB2400_END, False)
        wp = mi.getWaypoint()
        assert wp.isStateWaypoint()
        swp = wp.asStateWaypoint()
        assert list(swp.getJointIds()) == IRB2400_JOINTS
        np.testing.assert_allclose(swp.getPosition(), IRB2400_END)

    def test_format_as_input_seeds_cartesian(self):
        mi = self._cartesian_move()
        MotionPlanner.assignSolution(mi, IRB2400_JOINTS, IRB2400_END, True)
        wp = mi.getWaypoint()
        assert wp.isCartesianWaypoint()
        seed = wp.asCartesianWaypoint().getSeed()
        np.testing.assert_allclose(seed.position, IRB2400_END)


def _waypoint_positions(composite):
    """Joint positions of every move in a (possibly nested) composite, in order."""
    for instruction in composite:
        if instruction.isCompositeInstruction():
            yield from _waypoint_positions(instruction.asCompositeInstruction())
            continue
        wp = instruction.asMoveInstruction().getWaypoint()
        if wp.isStateWaypoint():
            yield wp.asStateWaypoint().getPosition()
        else:
            yield wp.asJointWaypoint().getPosition()


class TestMotionPlannerBase:
    """#299: SimpleMotionPlanner is a MotionPlanner."""

    def test_simple_is_motion_planner(self):
        assert isinstance(SimpleMotionPlanner("x"), MotionPlanner)

    def test_inherited_methods(self):
        planner = SimpleMotionPlanner("x")
        assert planner.getName() == "x"
        assert planner.terminate() is False  # upstream: not implemented
        planner.clear()
        clone = planner.clone()
        assert type(clone) is SimpleMotionPlanner
        assert clone.getName() == "x"

    def test_base_solve_dispatches(self, abb_irb2400_environment):
        env = abb_irb2400_environment
        env.setState(IRB2400_JOINTS, IRB2400_START)
        request = PlannerRequest()
        request.env = env
        request.instructions = _joint_program(IRB2400_START, IRB2400_END)
        request.profiles = ProfileDictionary()
        planner = SimpleMotionPlanner("x")
        via_base = MotionPlanner.solve(planner, request)
        direct = planner.solve(request)
        assert via_base.successful and direct.successful
        via_base_positions = list(_waypoint_positions(via_base.results))
        direct_positions = list(_waypoint_positions(direct.results))
        assert len(via_base_positions) > 0
        for a, b in zip(via_base_positions, direct_positions, strict=True):
            np.testing.assert_allclose(a, b)


# ---- robot configuration (#333) ----------------------------------------------

IRB2400_IK_TARGET = np.array([0.8, 0.0, 1.0])


def _irb2400_ik_solutions(env):
    manip = env.getKinematicGroup("manipulator")
    target = (
        Isometry3d.Identity()
        * Translation3d(*IRB2400_IK_TARGET)
        * Quaterniond.from_xyzw(0, 0.70710678, 0, 0.70710678)
    )
    return manip, manip.calcInvKin(KinGroupIKInput(target, "base_link", "tool0"), np.zeros(6))


class TestRobotConfig:
    def test_enum_members(self):
        assert [c.name for c in RobotConfig] == [
            "NUT",
            "FUT",
            "NDT",
            "FDT",
            "NDB",
            "FDB",
            "NUB",
            "FUB",
        ]

    def test_home_state_is_fut(self, abb_irb2400_environment):
        manip = abb_irb2400_environment.getKinematicGroup("manipulator")
        # j5 = 0 → flip (F); j3 = 0 < π/2 → up (U); tool0 in front of j1 (T).
        assert getRobotConfig(manip, "base_link", "tool0", np.zeros(6)) == RobotConfig.FUT

    def test_takes_the_link_ids_a_getter_returns(self, abb_irb2400_environment):
        """robot_config.h:75-76 takes `LinkId`; `str` reaches it by implicit conversion."""
        manip = abb_irb2400_environment.getKinematicGroup("manipulator")
        config = getRobotConfig(manip, manip.getBaseLinkId(), LinkId("tool0"), np.zeros(6))
        assert config == RobotConfig.FUT

    def test_ik_solutions_have_distinct_configs(self, abb_irb2400_environment):
        # The IRB2400 joint-3 limits leave the two wrist configurations of the elbow-up,
        # front family; OPW's other six solutions are outside the limits.
        manip, solutions = _irb2400_ik_solutions(abb_irb2400_environment)
        configs = [getRobotConfig(manip, "base_link", "tool0", q) for q in solutions]
        assert sorted(c.name for c in configs) == ["FUT", "NUT"]

    def test_joint_turns(self):
        np.testing.assert_array_equal(getJointTurns(np.zeros(6)), np.zeros(6))
        np.testing.assert_array_equal(
            getJointTurns(np.array([0.0, 0.0, 0.0, 4.0, 0.0, -7.0])), [0, 0, 0, 1, 0, -2]
        )

    def test_is_within_joint_limits(self, abb_irb2400_environment):
        manip = abb_irb2400_environment.getKinematicGroup("manipulator")
        limits = manip.getLimits().joint_limits
        wide_coupling = np.array([-10.0, 10.0])
        assert isWithinJointLimits(np.zeros(6), limits, wide_coupling) is True
        # j4 + j6 = 0.4 outside a tight coupling window
        q = np.array([0.0, 0.0, 0.0, 0.2, 0.0, 0.2])
        assert isWithinJointLimits(q, limits, np.array([-0.1, 0.1])) is False
        assert isWithinJointLimits(limits[:, 1] + 0.1, limits, wide_coupling) is False


class TestIsValidState:
    """`isValidState<double>` needs tesseract_planning#792 (it did not compile before)."""

    def test_home_is_valid(self, abb_irb2400_environment):
        manip = abb_irb2400_environment.getKinematicGroup("manipulator")
        limits = manip.getLimits().joint_limits
        assert isValidState(manip, "base_link", "tool0", np.zeros(6), limits) is True

    def test_joint_beyond_limit_is_invalid(self, abb_irb2400_environment):
        manip = abb_irb2400_environment.getKinematicGroup("manipulator")
        limits = manip.getLimits().joint_limits
        assert isValidState(manip, "base_link", "tool0", limits[:, 1] + 0.1, limits) is False
