"""Tests for tesseract_time_parameterization bindings.

Tests cover:
- TimeOptimalTrajectoryGeneration (TOTG)
- IterativeSplineParameterization (ISP)
- InstructionsTrajectory container
- Profile-based time parameterization (0.33 API)
"""

import gc
import subprocess
import sys

import numpy as np
import pytest

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.command_language import (
    CompositeInstruction,
    MoveInstruction,
    MoveInstructionPoly,
    MoveInstructionType,
    ProfileDictionary,
    StateWaypoint,
    StateWaypointPoly,
)
from tesseract_robotics.common import GeneralResourceLocator, ManipulatorInfo
from tesseract_robotics.planning import Robot
from tesseract_robotics.time_parameterization import (
    ConstantTCPSpeedParameterization,
    ConstantTCPSpeedParameterizationCompositeProfile,
    InstructionsTrajectory,
    IterativeSplineParameterization,
    IterativeSplineParameterizationCompositeProfile,
    IterativeSplineParameterizationMoveProfile,
    RuckigTrajectorySmoothing,
    RuckigTrajectorySmoothingCompositeProfile,
    ScalingsLengthError,
    StaleTrajectoryError,
    TimeOptimalTrajectoryGeneration,
    TimeOptimalTrajectoryGenerationCompositeProfile,
    TimeParameterization,
    ToppraCompositeProfile,
    ToppraMoveProfile,
    ToppraParameterization,
    ToppraParameterizationReport,
    rescaleTimings,
)


class TestTimeOptimalTrajectoryGeneration:
    """Test TOTG time parameterization."""

    def test_default_constructor(self):
        # 0.33 API: constructor takes name
        totg = TimeOptimalTrajectoryGeneration()
        assert totg is not None
        assert totg.getName() == "TOTG"

    def test_custom_name(self):
        # 0.33 API: constructor takes name parameter
        totg = TimeOptimalTrajectoryGeneration("MyTOTG")
        assert totg is not None
        assert totg.getName() == "MyTOTG"


class TestIterativeSplineParameterization:
    """Test ISP time parameterization."""

    def test_default_constructor(self):
        # 0.33 API: constructor takes name
        isp = IterativeSplineParameterization()
        assert isp is not None
        assert isp.getName() == "ISP"

    def test_custom_name(self):
        # 0.33 API: constructor takes name parameter
        isp = IterativeSplineParameterization("MyISP")
        assert isp is not None
        assert isp.getName() == "MyISP"


class TestTOTGCompositeProfile:
    """Test TimeOptimalTrajectoryGenerationCompositeProfile."""

    def test_default_constructor(self):
        profile = TimeOptimalTrajectoryGenerationCompositeProfile()
        assert profile is not None
        assert profile.max_velocity_scaling_factor == 1.0
        assert profile.max_acceleration_scaling_factor == 1.0
        assert profile.path_tolerance == 0.1
        assert profile.min_angle_change == 0.001

    def test_custom_constructor(self):
        profile = TimeOptimalTrajectoryGenerationCompositeProfile(0.5, 0.5, 0.05, 0.002)
        assert profile.max_velocity_scaling_factor == 0.5
        assert profile.max_acceleration_scaling_factor == 0.5
        assert profile.path_tolerance == 0.05
        assert profile.min_angle_change == 0.002

    def test_override_limits(self):
        profile = TimeOptimalTrajectoryGenerationCompositeProfile()
        profile.override_limits = True
        profile.velocity_limits = np.column_stack((-np.ones(6), np.ones(6)))
        profile.acceleration_limits = np.column_stack((-np.ones(6) * 2, np.ones(6) * 2))
        assert profile.override_limits is True
        assert profile.velocity_limits.shape == (6, 2)
        assert profile.acceleration_limits.shape == (6, 2)


class TestISPCompositeProfile:
    """Test IterativeSplineParameterizationCompositeProfile."""

    def test_default_constructor(self):
        profile = IterativeSplineParameterizationCompositeProfile()
        assert profile is not None
        assert profile.add_points is True
        assert profile.max_velocity_scaling_factor == 1.0
        assert profile.max_acceleration_scaling_factor == 1.0

    def test_custom_constructor(self):
        profile = IterativeSplineParameterizationCompositeProfile(0.5, 0.5)
        assert profile.max_velocity_scaling_factor == 0.5
        assert profile.max_acceleration_scaling_factor == 0.5

    def test_add_points_setting(self):
        profile = IterativeSplineParameterizationCompositeProfile()
        profile.add_points = False
        assert profile.add_points is False


class TestISPMoveProfile:
    """Test IterativeSplineParameterizationMoveProfile."""

    def test_default_constructor(self):
        profile = IterativeSplineParameterizationMoveProfile()
        assert profile is not None
        assert profile.max_velocity_scaling_factor == 1.0
        assert profile.max_acceleration_scaling_factor == 1.0


class TestInstructionsTrajectory:
    """Test InstructionsTrajectory container."""

    def test_create_from_composite(self):
        """Test creating InstructionsTrajectory from CompositeInstruction."""
        program = CompositeInstruction("DEFAULT")
        manip = ManipulatorInfo()
        manip.manipulator = "manipulator"
        program.setManipulatorInfo(manip)

        # Add joint waypoints
        joint_names = ["j1", "j2", "j3", "j4", "j5", "j6"]
        positions = [
            np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            np.array([0.1, 0.1, 0.1, 0.1, 0.1, 0.1]),
            np.array([0.2, 0.2, 0.2, 0.2, 0.2, 0.2]),
        ]

        for pos in positions:
            wp = StateWaypoint(joint_names, pos)
            mi = MoveInstruction(
                StateWaypointPoly(wp),
                MoveInstructionType.FREESPACE,
                "DEFAULT",
            )
            program.push_back(MoveInstructionPoly(mi))

        assert len(program) == 3

        # Create trajectory container
        trajectory = InstructionsTrajectory(program)
        assert trajectory.size() == 3
        assert trajectory.dof() == 6
        assert not trajectory.empty()


class TestConstantTCPSpeedParameterization:
    def test_default_constructor(self):
        tp = ConstantTCPSpeedParameterization()
        assert tp is not None
        assert tp.getName() == "ConstantTCPSpeed"

    def test_custom_name(self):
        tp = ConstantTCPSpeedParameterization("MyTCP")
        assert tp.getName() == "MyTCP"

    def test_is_time_parameterization(self):
        tp = ConstantTCPSpeedParameterization()
        assert isinstance(tp, TimeParameterization)


class TestConstantTCPSpeedCompositeProfile:
    def test_default_construction(self):
        p = ConstantTCPSpeedParameterizationCompositeProfile()
        assert p is not None
        # Defaults (from C++ header)
        assert p.max_translational_velocity == pytest.approx(1.0)
        assert p.max_rotational_velocity == pytest.approx(1.0)
        assert p.max_translational_acceleration == pytest.approx(1.0)
        assert p.max_rotational_acceleration == pytest.approx(1.0)
        assert p.max_velocity_scaling_factor == pytest.approx(1.0)
        assert p.max_acceleration_scaling_factor == pytest.approx(1.0)

    def test_full_constructor(self):
        p = ConstantTCPSpeedParameterizationCompositeProfile(
            max_translational_velocity=0.5,
            max_rotational_velocity=0.8,
            max_translational_acceleration=1.5,
            max_rotational_acceleration=2.0,
            max_velocity_scaling_factor=0.75,
            max_acceleration_scaling_factor=0.6,
        )
        assert p.max_translational_velocity == pytest.approx(0.5)
        assert p.max_rotational_velocity == pytest.approx(0.8)
        assert p.max_translational_acceleration == pytest.approx(1.5)
        assert p.max_rotational_acceleration == pytest.approx(2.0)
        assert p.max_velocity_scaling_factor == pytest.approx(0.75)
        assert p.max_acceleration_scaling_factor == pytest.approx(0.6)

    def test_constructor_scaling_defaults(self):
        # scaling factors default to 1.0 when omitted
        p = ConstantTCPSpeedParameterizationCompositeProfile(0.2, 0.3, 0.4, 0.5)
        assert p.max_translational_velocity == pytest.approx(0.2)
        assert p.max_velocity_scaling_factor == pytest.approx(1.0)
        assert p.max_acceleration_scaling_factor == pytest.approx(1.0)

    def test_member_assignment(self):
        p = ConstantTCPSpeedParameterizationCompositeProfile()
        p.max_translational_velocity = 0.123
        p.max_velocity_scaling_factor = 0.5
        assert p.max_translational_velocity == pytest.approx(0.123)
        assert p.max_velocity_scaling_factor == pytest.approx(0.5)


# ---------------------------------------------------------------------------
# Helpers: programs on the ABB IRB2400 joints
# ---------------------------------------------------------------------------

ABB_JOINTS = [f"joint_{i}" for i in range(1, 7)]

# Relative slack on Ruckig's jerk bound when it is checked by finite differences of the
# waypoint accelerations: Ruckig meets the limit exactly, so this only absorbs float rounding.
JERK_RELATIVE_TOLERANCE = 1e-6


def _move(position, time=None):
    swp = StateWaypoint(ABB_JOINTS, np.asarray(position, dtype=np.float64))
    if time is not None:
        swp.setTime(time)
    return MoveInstructionPoly(
        MoveInstruction(StateWaypointPoly(swp), MoveInstructionType.FREESPACE, "DEFAULT")
    )


def _manipulator_info():
    manip = ManipulatorInfo()
    manip.manipulator = "manipulator"
    manip.working_frame = "base_link"
    manip.tcp_frame = "tool0"
    return manip


def _abb_program(num=10, span=1.0):
    """A flat FREESPACE program on the IRB2400 joints, joint_1 swept over `span` rad."""
    program = CompositeInstruction("DEFAULT")
    program.setManipulatorInfo(_manipulator_info())
    for i in range(num + 1):
        p = np.zeros(6)
        p[0] = i * span / num
        p[1] = 0.5 * i * span / num
        program.push_back(_move(p))
    return program


@pytest.fixture(scope="module")
def abb_env():
    return Robot.from_tesseract_support(
        "abb_irb2400", GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    ).env


def _times(program):
    traj = InstructionsTrajectory(program)
    return np.array([traj.getTimeFromStart(i) for i in range(traj.size())])


def _max_jerk(program):
    """Largest joint jerk, by finite differences of the waypoint accelerations."""
    traj = InstructionsTrajectory(program)
    acc = np.array([traj.getAcceleration(i) for i in range(traj.size())])
    return (np.abs(np.diff(acc, axis=0)) / np.diff(_times(program))[:, None]).max()


# ---------------------------------------------------------------------------
# #277: the stub names Environment, not the C++ type
# ---------------------------------------------------------------------------


def test_compute_signature_names_python_environment():
    assert "tesseract::" not in TimeParameterization.compute.__doc__


# ---------------------------------------------------------------------------
# #281: InstructionsTrajectory keeps its program alive
# ---------------------------------------------------------------------------


def test_instructions_trajectory_keeps_program_alive():
    program = CompositeInstruction("DEFAULT")
    program.setManipulatorInfo(_manipulator_info())
    program.push_back(_move(np.zeros(6)))
    refs = sys.getrefcount(program)
    traj = InstructionsTrajectory(program)
    assert sys.getrefcount(program) == refs + 1
    del traj
    gc.collect()
    assert sys.getrefcount(program) == refs


# Every bound method of InstructionsTrajectory, with arguments for a 6-dof program.
_TRAJECTORY_CALLS = {
    "getPosition": (0,),
    "getVelocity": (0,),
    "getAcceleration": (0,),
    "getTimeFromStart": (0,),
    "setData": (0, np.zeros(6), np.zeros(6), 1.0),
    "size": (),
    "dof": (),
    "empty": (),
    "isTimeStrictlyIncreasing": (),
}


@pytest.mark.parametrize("method", sorted(_TRAJECTORY_CALLS))
def test_instructions_trajectory_raises_after_program_append(method):
    program = _abb_program()
    traj = InstructionsTrajectory(program)
    # 5 appends: without the guard the read returned stale values, with no error
    for i in range(5):
        program.push_back(_move(np.full(6, 2.0 + i)))
    with pytest.raises(StaleTrajectoryError, match="build a new InstructionsTrajectory"):
        getattr(traj, method)(*_TRAJECTORY_CALLS[method])


_INDEX_METHODS = ["getPosition", "getVelocity", "getAcceleration", "getTimeFromStart", "setData"]


@pytest.mark.parametrize("method", _INDEX_METHODS)
@pytest.mark.parametrize("index", [11, -1])
def test_instructions_trajectory_index_out_of_range_raises(method, index):
    # Upstream indexes a std::vector unchecked: out of range was undefined behaviour.
    # Negative indices are rejected, not wrapped (upstream takes a size_t).
    traj = InstructionsTrajectory(_abb_program())
    assert traj.size() == 11
    args = (index, *_TRAJECTORY_CALLS[method][1:])
    with pytest.raises(IndexError, match=f"index {index} out of range for 11"):
        getattr(traj, method)(*args)


def test_instructions_trajectory_raises_after_program_clear():
    program = _abb_program()
    traj = InstructionsTrajectory(program)
    program.clear()
    with pytest.raises(StaleTrajectoryError):
        traj.getPosition(0)
    assert issubclass(StaleTrajectoryError, RuntimeError)


@pytest.mark.parametrize("appends", [50, 20000])
def test_instructions_trajectory_stale_read_does_not_crash(appends):
    # Without the guard these read freed memory: a RuntimeError at 50, SIGSEGV at 20000.
    # Subprocess so a crash fails this test instead of killing the worker.
    code = f"""
import numpy as np
from tesseract_robotics import get_tesseract_resource_path, get_tesseract_support_path
from tesseract_robotics.common import GeneralResourceLocator
from tesseract_robotics.command_language import (
    CompositeInstruction, MoveInstruction, MoveInstructionPoly,
    MoveInstructionType, StateWaypoint, StateWaypointPoly,
)
from tesseract_robotics.time_parameterization import (
    InstructionsTrajectory, StaleTrajectoryError,
)

def move(x):
    p = np.zeros(6)
    p[0] = x
    swp = StateWaypointPoly(StateWaypoint([f"joint_{{i}}" for i in range(1, 7)], p))
    return MoveInstructionPoly(
        MoveInstruction(swp, MoveInstructionType.FREESPACE, "DEFAULT")
    )

program = CompositeInstruction("DEFAULT")
for i in range(11):
    program.push_back(move(0.2 * i))
traj = InstructionsTrajectory(program)
for i in range({appends}):
    program.push_back(move(10.0 + i))
try:
    traj.getPosition(0)
except StaleTrajectoryError:
    print("stale")
"""
    proc = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True)
    assert proc.returncode == 0, proc.stderr
    assert proc.stdout.strip() == "stale"


def test_instructions_trajectory_unmutated_program_reads_and_writes_through():
    program = _abb_program()
    traj = InstructionsTrajectory(program)
    np.testing.assert_allclose(traj.getPosition(3), [0.3, 0.15, 0.0, 0.0, 0.0, 0.0])
    velocity = np.full(6, 0.25)
    traj.setData(3, velocity, np.full(6, 0.5), 7.0)
    # Same instructions, same addresses: no error, the written values are read back
    np.testing.assert_array_equal(traj.getVelocity(3), velocity)
    assert traj.getTimeFromStart(3) == 7.0
    # setData wrote into the user's program, not a copy
    waypoint = program[3].asMoveInstruction().getWaypoint().asStateWaypoint()
    assert waypoint.getTime() == 7.0
    assert InstructionsTrajectory(program).getTimeFromStart(3) == 7.0


def test_instructions_trajectory_rebuilt_after_append_works():
    program = _abb_program()
    InstructionsTrajectory(program)
    program.push_back(_move(np.full(6, 2.0)))
    traj = InstructionsTrajectory(program)
    assert traj.size() == 12
    np.testing.assert_array_equal(traj.getPosition(11), np.full(6, 2.0))


# ---------------------------------------------------------------------------
# #280: IterativeSplineParameterizationCompositeProfile.minimum_time_delta
# ---------------------------------------------------------------------------


def test_isp_composite_profile_minimum_time_delta():
    profile = IterativeSplineParameterizationCompositeProfile()
    assert profile.minimum_time_delta == sys.float_info.epsilon
    profile.minimum_time_delta = 1e-3
    assert profile.minimum_time_delta == 1e-3


# ---------------------------------------------------------------------------
# #279: rescaleTimings
# ---------------------------------------------------------------------------


def _two_segment_program():
    """Two timed sub-composites: segment A at t = 0, 1, 2; segment B at t = 3, 4, 5."""
    program = CompositeInstruction("DEFAULT")
    program.setManipulatorInfo(_manipulator_info())
    for times in ([0.0, 1.0, 2.0], [3.0, 4.0, 5.0]):
        segment = CompositeInstruction("DEFAULT")
        segment.setManipulatorInfo(_manipulator_info())
        for t in times:
            segment.push_back(_move(np.full(6, 0.1 * t), time=t))
        program.push_back(segment)
    return program


def test_rescale_timings_halves_speed_of_second_segment():
    program = _two_segment_program()
    before = _times(program)
    rescaleTimings(program, [1.0, 0.5])
    after = _times(program)
    np.testing.assert_allclose(after[:3], before[:3])
    np.testing.assert_allclose(np.diff(after[3:]), 2.0 * np.diff(before[3:]))


def test_rescale_timings_wrong_length_raises():
    program = _two_segment_program()
    with pytest.raises(ScalingsLengthError, match="scalings has 1 elements, program has 2"):
        rescaleTimings(program, [1.0])
    assert issubclass(ScalingsLengthError, ValueError)


# ---------------------------------------------------------------------------
# #278: RuckigTrajectorySmoothing
# ---------------------------------------------------------------------------


class TestRuckigTrajectorySmoothing:
    def test_profile_defaults(self):
        profile = RuckigTrajectorySmoothingCompositeProfile()
        assert profile.duration_extension_fraction == 1.1
        assert profile.max_duration_extension_factor == 10
        assert profile.override_limits is False

    def test_profile_constructor(self):
        profile = RuckigTrajectorySmoothingCompositeProfile(1.5, 4.0)
        assert profile.duration_extension_fraction == 1.5
        assert profile.max_duration_extension_factor == 4.0

    def test_profile_limits_round_trip(self):
        profile = RuckigTrajectorySmoothingCompositeProfile()
        for name, bound in (
            ("velocity_limits", 1.0),
            ("acceleration_limits", 2.0),
            ("jerk_limits", 30.0),
        ):
            limits = np.column_stack((-np.full(6, bound), np.full(6, bound)))
            setattr(profile, name, limits)
            np.testing.assert_array_equal(getattr(profile, name), limits)

    def test_is_time_parameterization(self):
        smoothing = RuckigTrajectorySmoothing()
        assert isinstance(smoothing, TimeParameterization)
        assert smoothing.getName() == "RuckigTrajectorySmoothing"

    def test_compute_respects_jerk_limit(self, abb_env):
        program = _abb_program()
        profiles = ProfileDictionary()
        profiles.addProfile("TOTG", "DEFAULT", TimeOptimalTrajectoryGenerationCompositeProfile())
        assert TimeOptimalTrajectoryGeneration().compute(program, abb_env, profiles)
        # TOTG limits velocity and acceleration only: its output exceeds the jerk limit below,
        # so the bound checked at the end is Ruckig's doing.
        jerk_max = 5.0
        assert _max_jerk(program) > jerk_max

        ruckig_profile = RuckigTrajectorySmoothingCompositeProfile()
        ruckig_profile.override_limits = True
        ruckig_profile.velocity_limits = np.column_stack((-np.full(6, 2.0), np.full(6, 2.0)))
        ruckig_profile.acceleration_limits = np.column_stack((-np.full(6, 4.0), np.full(6, 4.0)))
        ruckig_profile.jerk_limits = np.column_stack((-np.full(6, jerk_max), np.full(6, jerk_max)))
        profiles.addProfile("RuckigTrajectorySmoothing", "DEFAULT", ruckig_profile)
        assert RuckigTrajectorySmoothing().compute(program, abb_env, profiles)

        assert _max_jerk(program) <= jerk_max * (1.0 + JERK_RELATIVE_TOLERANCE)


# ---------------------------------------------------------------------------
# #261: value equality on the profiles; #273: createKey()
# ---------------------------------------------------------------------------

# (class, field, value that differs from the default)
PROFILE_FIELD_CHANGES = [
    (TimeOptimalTrajectoryGenerationCompositeProfile, "path_tolerance", 0.05),
    (IterativeSplineParameterizationCompositeProfile, "add_points", False),
    (IterativeSplineParameterizationMoveProfile, "max_velocity_scaling_factor", 0.5),
    (ConstantTCPSpeedParameterizationCompositeProfile, "max_translational_velocity", 0.5),
    (RuckigTrajectorySmoothingCompositeProfile, "duration_extension_fraction", 1.5),
    (ToppraCompositeProfile, "max_translational_velocity", 0.5),
    (ToppraMoveProfile, "max_translational_velocity", 0.5),
]


@pytest.mark.parametrize(
    ("cls", "field", "value"), PROFILE_FIELD_CHANGES, ids=lambda x: getattr(x, "__name__", None)
)
def test_profile_value_equality(cls, field, value):
    a, b = cls(), cls()
    assert a == b
    assert not (a != b)
    setattr(b, field, value)
    assert a != b
    assert not (a == b)
    with pytest.raises(TypeError):
        hash(a)


@pytest.mark.parametrize("cls", [c for c, _, _ in PROFILE_FIELD_CHANGES], ids=lambda c: c.__name__)
def test_profile_create_key_matches_instance_key(cls):
    assert cls.createKey() == cls().getKey()


def test_profile_create_keys_distinct():
    keys = {c.createKey() for c, _, _ in PROFILE_FIELD_CHANGES}
    assert len(keys) == len(PROFILE_FIELD_CHANGES)


# rad/s^2: TOTG integrates in 1 ms steps; the sampled acceleration on a constant-acceleration
# phase is the limit to round-off. 1e-6 relative of the 1.309 limit.
TOTG_ACCEL_REL_TOL = 1e-6


@pytest.mark.xfail(
    strict=True,
    reason="upstream TOTG: a waypoint on a segment boundary gets a zero time step and "
    "getAcceleration returns 0 (tesseract_planning time_optimal_trajectory_generation.cpp; "
    "fix proposed in tesseract-robotics/tesseract_planning#797)",
)
def test_totg_acceleration_on_accelerating_phase_between_collinear_waypoints(abb_env):
    """Waypoint 1 of 5 collinear waypoints sits on the accelerating phase: a = +a_max, not 0."""
    program = CompositeInstruction("DEFAULT")
    program.setManipulatorInfo(_manipulator_info())
    for s in np.linspace(0.0, 1.0, 5):
        q = np.zeros(6)
        q[0] = s
        program.push_back(_move(q))
    profiles = ProfileDictionary()
    profiles.addProfile("TOTG", "DEFAULT", TimeOptimalTrajectoryGenerationCompositeProfile())
    assert TimeOptimalTrajectoryGeneration().compute(program, abb_env, profiles)

    a_max = abb_env.getJointGroup("manipulator").getLimits().acceleration_limits[0, 1]
    traj = InstructionsTrajectory(program)
    # Decelerating side: already right (backward integration never lands a step on a waypoint).
    assert traj.getAcceleration(3)[0] == pytest.approx(-a_max, rel=TOTG_ACCEL_REL_TOL)
    # Accelerating side: reads exactly 0.0 today.
    assert traj.getAcceleration(1)[0] == pytest.approx(a_max, rel=TOTG_ACCEL_REL_TOL)


# ---------------------------------------------------------------------------
# TOPP-RA (tesseract_planning#830, #844)
# ---------------------------------------------------------------------------


def _toppra(env, profile, num=100):
    """TOPP-RA on a dense IRB2400 sweep: the backend needs waypoints close enough for its spline."""
    program = _abb_program(num=num, span=1.0)
    profiles = ProfileDictionary()
    profiles.addProfile("TOPPRA", "DEFAULT", profile)
    report = ToppraParameterization().computeWithReport(program, env, profiles)
    return program, report


def test_toppra_name_and_report_type():
    assert ToppraParameterization().getName() == "TOPPRA"
    assert isinstance(ToppraParameterizationReport(), ToppraParameterizationReport)


def test_toppra_keeps_the_limits(abb_env):
    program, report = _toppra(abb_env, ToppraCompositeProfile())
    assert report.success
    assert report.worst_limit_ratio <= 1.0 + ToppraCompositeProfile().limit_tolerance
    assert report.worst_limit in ("joint velocity", "joint acceleration")
    times = _times(program)
    assert times[0] == 0.0
    assert np.all(np.diff(times) > 0.0)


def test_toppra_tool_speed_slows_the_motion(abb_env):
    free, _ = _toppra(abb_env, ToppraCompositeProfile())
    profile = ToppraCompositeProfile()
    profile.max_translational_velocity = 0.1
    limited, report = _toppra(abb_env, profile)
    assert report.success
    assert _times(limited)[-1] > _times(free)[-1]


def test_toppra_torque_fields_round_trip():
    profile = ToppraCompositeProfile()
    profile.limit_torque = True
    profile.torque_limits = np.full(6, 100.0)
    profile.payload_center_of_mass = np.array([0.0, 0.0, 0.1])
    profile.payload_inertia = np.diag([0.1, 0.2, 0.3])
    np.testing.assert_array_equal(profile.torque_limits, np.full(6, 100.0))
    np.testing.assert_array_equal(profile.payload_center_of_mass, [0.0, 0.0, 0.1])
    np.testing.assert_array_equal(profile.payload_inertia, np.diag([0.1, 0.2, 0.3]))


def test_toppra_torque_limits_apply(abb_env):
    """A 10 kg payload: generous limits plan as without, limits it cannot hold against gravity fail."""
    generous = ToppraCompositeProfile()
    generous.limit_torque = True
    generous.torque_limits = np.full(6, 1e6)
    generous.payload_mass = 10.0
    _, report = _toppra(abb_env, generous)
    assert report.success
    assert report.worst_limit != "joint torque"

    weak = ToppraCompositeProfile()
    weak.limit_torque = True
    weak.torque_limits = np.full(6, 1e-3)
    weak.payload_mass = 10.0
    _, report = _toppra(abb_env, weak)
    assert not report.success
