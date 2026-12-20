"""Kinodynamic TrajOpt for a mobile manipulator on a differential-drive base.

A KUKA LBR iiwa 14 rides a two-wheeled base. It starts parked with its arm tucked, drives
between two shelves and turns a quarter circle to a table, where it reaches its tool down over
the table's centre. One TrajOpt-Ifopt solve plans the base and the arm together, ten joints per
waypoint, at a fixed time step.

Run it:

```bash
tesseract_diff_drive_mobile_manipulator_example               # the base drives like a car
tesseract_diff_drive_mobile_manipulator_example --holonomic   # TrajOpt's default: it slides
```

**The base is a unicycle, planned as three joints**

The URDF gives the base three joints, `base_x`, `base_y` (prismatic) and `base_theta`
(revolute). On their own they let the base slide sideways, which wheels cannot do. Three
trajectory rules from `tesseract_robotics.trajopt_ifopt.python_constraints` make it drive:

- `DiffDriveNoSlip`: between neighbouring waypoints the base moves along its mean heading,
  `dx sin(th_m) - dy cos(th_m) = 0`. Every constant-curvature arc satisfies it exactly.
- `DiffDriveWheelSpeed`: each wheel's rim speed, `(arc +- turn * track / 2) / dt` with `arc`
  the length of the step's arc, stays under the motors' limit.
- `DiffDriveAcceleration`: forward and yaw accelerations stay bounded, starting and ending at
  rest.

The rules are written at a fixed time step `dt`, chosen from the seed's length at a cruising
speed: the plan's duration is a guess.

**TOPP-RA retimes the plan**

After the solve, TOPP-RA (`ToppraParameterization`) keeps the waypoints and finds the fastest
timing along them. This is not quite optimal because a manually defined parameter,
BASE_SPEED_SHARE, allocates the speed limit between translation and rotation in a way TOPP-RA
understands.

**Where the rules go in**

`DiffDriveCompositeProfile` is a Python `TrajOptIfoptCompositeProfile`: it builds the default
profile's terms (collision and smoothing) and appends the rules, plus per-step arm velocity and
acceleration limits. The planner calls it with the waypoints' nodes and solves everything in
C++, calling back into Python only to evaluate the rules.

**The seed is a flat output**

A unicycle is differentially flat: its position `(x, y)` alone fixes the rest, heading
`th = atan2(dy/dt, dx/dt)`. The default seed is a cubic Hermite curve in `(x, y)` from the start
to an approach pose, tangent to both headings, with the heading read off its derivative; it is
already nearly drivable, so TrajOpt only has to bend it around the shelves.

**What `--holonomic` shows**

The same problem without the three base rules: TrajOpt treats the base as three independent
joints, and the base slips sideways and accelerates beyond the limits wherever that is cheaper.
"""

from __future__ import annotations

import argparse
import sys
import time
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from typing import TYPE_CHECKING, override

import numpy as np

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics import trajopt_ifopt as ti
from tesseract_robotics.collision import (
    CollisionCheckConfig,
    CollisionCheckProgramType,
    CollisionEvaluatorType,
)
from tesseract_robotics.command_language import (
    CartesianWaypoint,
    CartesianWaypointPoly,
    CompositeInstruction,
    JointWaypoint,
    JointWaypointPoly,
    MoveInstruction,
    MoveInstructionPoly,
    MoveInstructionType,
    ProfileDictionary,
)
from tesseract_robotics.common import (
    CollisionMarginData,
    GeneralResourceLocator,
    Isometry3d,
    JointState,
    ManipulatorInfo,
)
from tesseract_robotics.environment import Environment, checkTrajectory
from tesseract_robotics.examples.failures import PlanningFailedError, require_success
from tesseract_robotics.motion_planners import PlannerRequest
from tesseract_robotics.motion_planners_trajopt_ifopt import (
    TrajOptIfoptCompositeProfile,
    TrajOptIfoptDefaultCompositeProfile,
    TrajOptIfoptDefaultMoveProfile,
    TrajOptIfoptMotionPlanner,
    TrajOptIfoptPIQPSolverProfile,
)
from tesseract_robotics.planning import Pose, Robot, box, create_obstacle
from tesseract_robotics.time_parameterization import (
    ToppraCompositeProfile,
    ToppraParameterization,
    ToppraParameterizationReport,
)
from tesseract_robotics.trajopt_ifopt.python_constraints import (
    DiffDriveAcceleration,
    DiffDriveNoSlip,
    DiffDriveWheelSpeed,
)

if TYPE_CHECKING:
    from tesseract_robotics.viewer import TesseractViewer, Trajectory

ARM_URDF_URL = "package://tesseract/support/urdf/lbr_iiwa_14_r820.urdf"
ARM_SRDF_URL = "package://tesseract/support/urdf/lbr_iiwa_14_r820.srdf"
CONTACT_MANAGERS_URL = "package://tesseract/support/urdf/contact_manager_plugins.yaml"
GROUP = "mobile_manipulator"
TCP = "tool0"
BASE_LINK = "base_footprint"
TRAJOPT_IFOPT_NAMESPACE = "TrajOptIfoptMotionPlannerTask"
TOPPRA_NAMESPACE = "TOPPRA"

# Base geometry [m]: chassis length, width, height and ground clearance; drive-wheel radius,
# width and track (distance between the wheels); caster radius; arm mount ahead of the axle.
CHASSIS_L, CHASSIS_W, CHASSIS_H, CLEARANCE = 0.70, 0.50, 0.22, 0.06
WHEEL_R, WHEEL_W, TRACK = 0.09, 0.05, 0.57
CASTER_R = 0.04
ARM_MOUNT_X = 0.12
# The base's planar joints: x and y travel [m], yaw [rad] (two turns each way, so the yaw
# never has to wrap).
BASE_TRAVEL_M = 20.0
BASE_YAW_RAD = 2.0 * np.pi

# Drive limits: wheel rim speed [m/s], forward acceleration [m/s^2], yaw acceleration
# [rad/s^2], and the cruising speed the time step is chosen for [m/s].
MAX_WHEEL_SPEED = 1.0
MAX_ACCEL = 0.6
MAX_YAW_ACCEL = 1.5
CRUISE_SPEED = 0.5
# Arm limits: fraction of each joint's URDF velocity limit, and one acceleration [rad/s^2].
ARM_SPEED_FRACTION = 0.5
ARM_ACCEL = 2.0
# Retiming: the share of the wheel speed limit given to the base's speed; the rest is for
# turning. This path is mostly a wide arc, where the speed binds and the yaw rate stays low.
BASE_SPEED_SHARE = 0.8

# Waypoints, start included.
N_WAYPOINTS = 40
# Hermite tangent length per metre of chord: 1.2 bends the seed close to a circular arc.
HERMITE_TANGENT_PER_CHORD = 1.2
# Samples for measuring the seed curve's length.
LENGTH_SAMPLES = 400

# Start and approach poses of the base: x [m], y [m], yaw [rad].
START_POSE = np.array([0.0, 0.0, 0.0])
APPROACH_POSE = np.array([2.4, 2.4, np.pi / 2])
# Arm joints a1..a7 [rad]: tucked over the chassis for driving, and reaching forward with the
# tool pointing down.
ARM_TUCKED = np.array([0.0, -1.2, 0.0, 1.8, 0.0, -1.6, 0.0])
ARM_REACH = np.array([0.0, 0.75, 0.0, -1.2, 0.0, 1.15, 0.0])

# Obstacles: name, size (x, y, z) [m], centre (x, y, z) [m], RGBA colour.
SHELF_RGBA = (0.62, 0.45, 0.28, 1.0)
TABLE_RGBA = (0.80, 0.80, 0.76, 1.0)
OBSTACLES = (
    ("shelf_inner", (1.2, 0.5, 1.6), (0.9, 2.0, 0.8), SHELF_RGBA),
    ("shelf_outer", (0.6, 1.6, 1.6), (3.3, 0.6, 0.8), SHELF_RGBA),
    ("table", (0.8, 0.7, 0.55), (2.4, 3.35, 0.275), TABLE_RGBA),
)
# Tool goal: 12 cm above the table's centre, pointing down, its x axis along -y [m, rad].
TARGET_XYZ = (2.4, 3.18, 0.67)
TARGET_RPY = (np.pi, 0.0, -np.pi / 2)

# TrajOpt collision constraint: margin [m], merit coefficient, and the longest segment
# between collision checks along each step [joint units].
COLLISION_MARGIN = 0.05
COLLISION_COEFF = 20.0
COLLISION_LVS = 0.05
# Merit coefficient of the no-slip rows: their violations are in metres per step, small.
NO_SLIP_COEFF = 10.0
# The SQP's limit on convexifications per penalty iteration.
SQP_MAX_ITER = 200
# Final check of the plan: swept collision between waypoints at zero margin, segment [joint units].
CHECK_LVS = 0.02
# Tolerances the plan is held to: no-slip [m/s], limits [relative], tool position [m].
SLIP_SPEED_TOL = 1e-3
LIMIT_TOL = 1e-2
TOOL_POSITION_TOL = 1e-3


# --8<-- [start:robot]
def _base_urdf() -> str:
    """The wheeled base's links and joints, ending in a fixed joint to the arm's `base_link`."""
    tyre = '<material name="tyre"><color rgba="0.08 0.08 0.08 1"/></material>'
    wheel = f'<cylinder radius="{WHEEL_R}" length="{WHEEL_W}"/>'
    chassis = f'<box size="{CHASSIS_L} {CHASSIS_W} {CHASSIS_H}"/>'
    caster_x = CHASSIS_L / 2 - 0.07
    return f"""<robot>
  <link name="world"/>
  <link name="base_x_link"/>
  <link name="base_y_link"/>
  <link name="{BASE_LINK}"/>
  <joint name="base_x" type="prismatic">
    <parent link="world"/><child link="base_x_link"/><axis xyz="1 0 0"/>
    <limit lower="{-BASE_TRAVEL_M}" upper="{BASE_TRAVEL_M}" velocity="{MAX_WHEEL_SPEED}" effort="0"/>
  </joint>
  <joint name="base_y" type="prismatic">
    <parent link="base_x_link"/><child link="base_y_link"/><axis xyz="0 1 0"/>
    <limit lower="{-BASE_TRAVEL_M}" upper="{BASE_TRAVEL_M}" velocity="{MAX_WHEEL_SPEED}" effort="0"/>
  </joint>
  <joint name="base_theta" type="revolute">
    <parent link="base_y_link"/><child link="{BASE_LINK}"/><axis xyz="0 0 1"/>
    <limit lower="{-BASE_YAW_RAD}" upper="{BASE_YAW_RAD}"
           velocity="{2 * MAX_WHEEL_SPEED / TRACK}" effort="0"/>
  </joint>
  <link name="chassis">
    <visual><geometry>{chassis}</geometry>
      <material name="chassis"><color rgba="0.25 0.27 0.30 1"/></material></visual>
    <collision><geometry>{chassis}</geometry></collision>
  </link>
  <joint name="{BASE_LINK}-chassis" type="fixed">
    <parent link="{BASE_LINK}"/><child link="chassis"/>
    <origin xyz="0 0 {CLEARANCE + CHASSIS_H / 2}"/>
  </joint>
  <link name="wheel_left">
    <visual><geometry>{wheel}</geometry>{tyre}</visual>
    <collision><geometry>{wheel}</geometry></collision>
  </link>
  <joint name="{BASE_LINK}-wheel_left" type="fixed">
    <parent link="{BASE_LINK}"/><child link="wheel_left"/>
    <origin xyz="0 {TRACK / 2} {WHEEL_R}" rpy="{np.pi / 2} 0 0"/>
  </joint>
  <link name="wheel_right">
    <visual><geometry>{wheel}</geometry>{tyre}</visual>
    <collision><geometry>{wheel}</geometry></collision>
  </link>
  <joint name="{BASE_LINK}-wheel_right" type="fixed">
    <parent link="{BASE_LINK}"/><child link="wheel_right"/>
    <origin xyz="0 {-TRACK / 2} {WHEEL_R}" rpy="{np.pi / 2} 0 0"/>
  </joint>
  <link name="caster_front">
    <visual><geometry><sphere radius="{CASTER_R}"/></geometry>{tyre}</visual>
  </link>
  <joint name="{BASE_LINK}-caster_front" type="fixed">
    <parent link="{BASE_LINK}"/><child link="caster_front"/>
    <origin xyz="{caster_x} 0 {CASTER_R}"/>
  </joint>
  <link name="caster_rear">
    <visual><geometry><sphere radius="{CASTER_R}"/></geometry>{tyre}</visual>
  </link>
  <joint name="{BASE_LINK}-caster_rear" type="fixed">
    <parent link="{BASE_LINK}"/><child link="caster_rear"/>
    <origin xyz="{-caster_x} 0 {CASTER_R}"/>
  </joint>
  <joint name="chassis-base_link" type="fixed">
    <parent link="chassis"/><child link="base_link"/>
    <origin xyz="{ARM_MOUNT_X} 0 {CHASSIS_H / 2}"/>
  </joint>
</robot>"""


# Links bolted to the chassis: none can move against another, so no pair is checked.
RIGID_LINKS = ("chassis", "wheel_left", "wheel_right", "base_link")


def build_robot(locator: GeneralResourceLocator) -> Robot:
    """The iiwa from tesseract_support on the wheeled base, as one URDF and SRDF.

    The arm's URDF is read whole (its meshes stay `package://` URLs) and the base's elements
    are appended to it. The SRDF keeps the arm's disabled collision pairs, adds the rigid base
    pairs, and defines one group from `world` to the tool: base and arm, ten joints.
    """
    arm_urdf = locator.locateResource(ARM_URDF_URL)
    arm_srdf = locator.locateResource(ARM_SRDF_URL)
    if arm_urdf is None or arm_srdf is None:
        raise FileNotFoundError(f"{ARM_URDF_URL} or {ARM_SRDF_URL}")
    ET.register_namespace("tesseract", "https://github.com/tesseract-robotics/tesseract")
    ET.register_namespace("xacro", "http://wiki.ros.org/xacro")
    robot_xml = ET.parse(arm_urdf.getFilePath()).getroot()
    robot_xml.set("name", "diff_drive_iiwa")
    robot_xml.extend(ET.fromstring(_base_urdf()))

    pairs = [
        (pair.get("link1"), pair.get("link2"), pair.get("reason"))
        for pair in ET.parse(arm_srdf.getFilePath()).getroot().iter("disable_collisions")
    ]
    pairs += [(a, b, "Never") for i, a in enumerate(RIGID_LINKS) for b in RIGID_LINKS[i + 1 :]]
    disabled = "\n".join(
        f'  <disable_collisions link1="{a}" link2="{b}" reason="{reason}"/>'
        for a, b, reason in pairs
    )
    srdf = f"""<robot name="diff_drive_iiwa">
  <group name="{GROUP}"><chain base_link="world" tip_link="{TCP}"/></group>
  <contact_managers_plugin_config filename="{CONTACT_MANAGERS_URL}"/>
{disabled}
</robot>"""

    env = Environment()
    if not env.init(ET.tostring(robot_xml, encoding="unicode"), srdf, locator):
        raise RuntimeError("the mobile manipulator's environment failed to initialise")
    return Robot.build(env, locator)


# --8<-- [end:robot]


def add_scene(robot: Robot) -> None:
    """Two shelves either side of the turn, and the table at its end."""
    for name, size, centre, rgba in OBSTACLES:
        create_obstacle(
            robot, name, box(*size), Pose.from_xyz(*centre), parent_link="world", color=rgba
        )


def target_pose() -> Isometry3d:
    """The tool's goal over the table."""
    return Pose.from_xyz_rpy(TARGET_XYZ, TARGET_RPY)


# --8<-- [start:seed]
def _hermite(start: np.ndarray, end: np.ndarray, s: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Position and derivative along the cubic from `start` to `end` (x, y, yaw), at `s`."""
    tangent = HERMITE_TANGENT_PER_CHORD * np.linalg.norm(end[:2] - start[:2])
    m0 = tangent * np.array([np.cos(start[2]), np.sin(start[2])])
    m1 = tangent * np.array([np.cos(end[2]), np.sin(end[2])])
    s = s[:, None]
    p = (
        (2 * s**3 - 3 * s**2 + 1) * start[:2]
        + (s**3 - 2 * s**2 + s) * m0
        + (-2 * s**3 + 3 * s**2) * end[:2]
        + (s**3 - s**2) * m1
    )
    dp = (
        (6 * s**2 - 6 * s) * start[:2]
        + (3 * s**2 - 4 * s + 1) * m0
        + (-6 * s**2 + 6 * s) * end[:2]
        + (3 * s**2 - 2 * s) * m1
    )
    return p, dp


def time_step(n_waypoints: int = N_WAYPOINTS) -> float:
    """Time between waypoints [s]: the seed curve at cruising speed, plus one speed-up."""
    p, _ = _hermite(START_POSE, APPROACH_POSE, np.linspace(0.0, 1.0, LENGTH_SAMPLES))
    length = np.sum(np.linalg.norm(np.diff(p, axis=0), axis=1))
    duration = length / CRUISE_SPEED + CRUISE_SPEED / MAX_ACCEL
    return duration / (n_waypoints - 1)


def flat_seed(n_waypoints: int = N_WAYPOINTS) -> np.ndarray:
    """Waypoints (base x, y, yaw, then arm) along the flat-output curve, rest to rest.

    Used as a rough first guess. The base follows the Hermite curve in (x, y) with its heading `atan2(dy, dx)`:
    a unicycle's flat output and the state it fixes. A smoothstep in time starts and stops it at rest; the
    curve's shape, and so the no-slip condition, does not depend on the timing.
    """
    tau = np.linspace(0.0, 1.0, n_waypoints)
    s = 3 * tau**2 - 2 * tau**3
    p, dp = _hermite(START_POSE, APPROACH_POSE, s)
    heading = np.arctan2(dp[:, 1], dp[:, 0])
    arm = ARM_TUCKED + np.outer(s, ARM_REACH - ARM_TUCKED)
    return np.column_stack([p, np.unwrap(heading), arm])


# --8<-- [end:seed]


def build_program(
    joint_names: list[str], seed: np.ndarray, target: Isometry3d
) -> CompositeInstruction:
    """Start fixed at the seed's first row, free waypoints along it, the tool's goal last.

    The free waypoints are unconstrained joint waypoints: the planner starts its nodes from
    them and adds no terms for them. The goal is Cartesian, so the base's final pose is the
    optimizer's choice; the seed's last row is where it starts looking.
    """
    program = CompositeInstruction("DEFAULT")
    program.setManipulatorInfo(ManipulatorInfo(GROUP, "world", TCP))

    def move(waypoint) -> MoveInstructionPoly:
        return MoveInstructionPoly(
            MoveInstruction(waypoint, MoveInstructionType.FREESPACE, "DEFAULT")
        )

    program.push_back(move(JointWaypointPoly(JointWaypoint(joint_names, seed[0]))))
    for q in seed[1:-1]:
        program.push_back(
            move(JointWaypointPoly(JointWaypoint(joint_names, q, is_constrained=False)))
        )
    goal = CartesianWaypoint(target)
    goal.setSeed(JointState(joint_names, seed[-1]))
    program.push_back(move(CartesianWaypointPoly(goal)))
    return program


# --8<-- [start:profile]
class DiffDriveCompositeProfile(TrajOptIfoptCompositeProfile):
    """The default composite terms, plus the differential-drive rules and the arm's limits.

    Args:
        dt: time between waypoints [s]
        arm_speed: per arm joint, the highest speed [rad/s]
        diff_drive: add the base rules; False leaves the base three independent joints
    """

    def __init__(self, dt: float, arm_speed: np.ndarray, diff_drive: bool = True) -> None:
        super().__init__()
        self.dt, self.arm_speed, self.diff_drive = dt, np.asarray(arm_speed), diff_drive
        n_joints = 3 + len(self.arm_speed)
        self.default = TrajOptIfoptDefaultCompositeProfile()
        self.default.collision_cost_config.enabled = False
        self.default.collision_constraint_config = ti.TrajOptCollisionConfig(
            COLLISION_MARGIN,
            COLLISION_COEFF,
            type=CollisionEvaluatorType.LVS_DISCRETE,
            longest_valid_segment_length=COLLISION_LVS,
        )
        self.default.velocity_coeff = np.ones(n_joints)
        self.default.smooth_accelerations = True
        self.default.acceleration_coeff = np.ones(n_joints)

    @override
    def create(self, composite_manip_info, env, nodes, fixed_indices):
        terms = self.default.create(composite_manip_info, env, nodes, fixed_indices)
        waypoints = [node.getVar("position") for node in nodes]
        # Per-step joint limits, in joint units per step. The base's rows hold what the wheel
        # speed limit already implies: at most a full-speed step along x or y, or a turn on the
        # spot at full wheel speed. Its acceleration rows hold two such steps in opposite
        # directions, so they never bind: the base's accelerations are the diff-drive rule's.
        base_step = MAX_WHEEL_SPEED * self.dt * np.array([1.0, 1.0, 2.0 / TRACK])
        step = np.concatenate([base_step, self.arm_speed * self.dt])
        change = np.concatenate(
            [2.0 * base_step, np.full(len(self.arm_speed), ARM_ACCEL * self.dt**2)]
        )
        rules: list[ti.ConstraintSet] = [
            ti.JointVelConstraint([ti.Bounds(-b, b) for b in step], waypoints, [], "JointSpeed"),
            ti.JointAccelConstraint(
                [ti.Bounds(-b, b) for b in change], waypoints, [], "JointAccel"
            ),
        ]
        if self.diff_drive:
            rules += [
                DiffDriveNoSlip(waypoints, coeff=NO_SLIP_COEFF),
                DiffDriveWheelSpeed(waypoints, TRACK, MAX_WHEEL_SPEED, self.dt),
                DiffDriveAcceleration(waypoints, MAX_ACCEL, MAX_YAW_ACCEL, self.dt),
            ]
        terms.constraints = [*terms.constraints, *rules]
        return terms


# --8<-- [end:profile]


@dataclass(frozen=True)
class DriveMetrics:
    """Peaks of the base's motion over a plan.

    Attributes:
        slip_speed: sideways speed [m/s]
        wheel_speed: either wheel's rim speed [m/s]
        accel: forward acceleration, from rest and to rest [m/s^2]
        yaw_accel: yaw acceleration, from rest and to rest [rad/s^2]
    """

    slip_speed: float
    wheel_speed: float
    accel: float
    yaw_accel: float

    @classmethod
    def measure(cls, positions: np.ndarray, times: np.ndarray) -> DriveMetrics:
        """Measure the base columns (x, y, yaw first) of `positions`, reached at `times` [s]."""
        durations = np.diff(times)
        dx, dy, turn = (np.diff(positions[:, i]) for i in range(3))
        mid = 0.5 * (positions[:-1, 2] + positions[1:, 2])
        forward = dx * np.cos(mid) + dy * np.sin(mid)
        slip = dx * np.sin(mid) - dy * np.cos(mid)
        # the step's arc is the chord over sinc(turn / 2); np.sinc(x) is sin(pi x) / (pi x)
        arc = forward / np.sinc(turn / (2 * np.pi))
        wheels = np.abs(arc) + np.abs(turn) * TRACK / 2
        padded = np.concatenate([durations[:1], durations, durations[-1:]])
        between_midpoints = 0.5 * (padded[:-1] + padded[1:])

        def peak_accel(per_step: np.ndarray) -> float:
            speeds = np.concatenate([[0.0], per_step / durations, [0.0]])
            return float(np.abs(np.diff(speeds) / between_midpoints).max())

        return cls(
            slip_speed=float(np.abs(slip / durations).max()),
            wheel_speed=float((wheels / durations).max()),
            accel=peak_accel(forward),
            yaw_accel=peak_accel(turn),
        )

    def within_limits(self) -> bool:
        """The plan drives like a differential drive, within the drive limits."""
        slack = 1.0 + LIMIT_TOL
        return (
            self.slip_speed <= SLIP_SPEED_TOL
            and self.wheel_speed <= MAX_WHEEL_SPEED * slack
            and self.accel <= MAX_ACCEL * slack
            and self.yaw_accel <= MAX_YAW_ACCEL * slack
        )


def planned_positions(program: CompositeInstruction) -> np.ndarray:
    """Joint values of every planned waypoint, one row each."""
    rows = []
    for instruction in program:
        waypoint = instruction.asMoveInstruction().getWaypoint()
        rows.append(np.asarray(waypoint.asStateWaypoint().getPosition()))
    return np.array(rows)


def planned_times(program: CompositeInstruction) -> np.ndarray:
    """Time of every planned waypoint [s]."""
    return np.array(
        [
            instruction.asMoveInstruction().getWaypoint().asStateWaypoint().getTime()
            for instruction in program
        ]
    )


# --8<-- [start:retime]
def retime(
    program: CompositeInstruction, robot: Robot, arm_speed: np.ndarray
) -> ToppraParameterizationReport:
    """Time the planned waypoints as fast as the limits allow, with TOPP-RA.

    TOPP-RA keeps the waypoints and writes each one's time, velocity and acceleration. Its frame
    limits act on the program's TCP, so the program's manipulator info is pointed at the base's
    `base_footprint`: its speed and yaw rate share the wheel limit, its acceleration and yaw
    acceleration take the drive's limits. The arm keeps the TrajOpt profile's joint limits.

    Args:
        program: the planned waypoints; their times are written in place
        robot: the mobile manipulator
        arm_speed: per arm joint, the highest speed [rad/s]

    Raises:
        PlanningFailedError: TOPP-RA found no timing within the limits.
    """
    program.setManipulatorInfo(ManipulatorInfo(GROUP, "world", BASE_LINK))
    max_yaw_rate = (1.0 - BASE_SPEED_SHARE) * MAX_WHEEL_SPEED * 2.0 / TRACK
    profile = ToppraCompositeProfile()
    profile.max_translational_velocity = BASE_SPEED_SHARE * MAX_WHEEL_SPEED
    profile.max_rotational_velocity = max_yaw_rate
    profile.max_translational_acceleration = MAX_ACCEL
    profile.max_rotational_acceleration = MAX_YAW_ACCEL
    # The joint limits: the base's rows repeat what the frame limits imply, the arm's are the
    # TrajOpt profile's.
    speed = np.concatenate([[MAX_WHEEL_SPEED, MAX_WHEEL_SPEED, max_yaw_rate], arm_speed])
    accel = np.concatenate(
        [[MAX_ACCEL, MAX_ACCEL, MAX_YAW_ACCEL], np.full(len(arm_speed), ARM_ACCEL)]
    )
    profile.override_limits = True
    profile.velocity_limits = np.column_stack([-speed, speed])
    profile.acceleration_limits = np.column_stack([-accel, accel])

    profiles = ProfileDictionary()
    profiles.addProfile(TOPPRA_NAMESPACE, "DEFAULT", profile)
    report = ToppraParameterization(TOPPRA_NAMESPACE).computeWithReport(
        program, robot.env, profiles
    )
    if not report.success:
        raise PlanningFailedError(
            f"TOPP-RA could not time the plan: the {report.worst_limit} is used "
            f"{report.worst_limit_ratio:.3f} times over"
        )
    return report


# --8<-- [end:retime]


def count_contacts(robot: Robot, positions: np.ndarray) -> int:
    """Contacts along the plan, swept between waypoints by the continuous manager, at zero margin."""
    group = robot.env.getJointGroup(GROUP)
    manager = robot.env.getContinuousContactManager()
    manager.setActiveCollisionObjects([link.name() for link in group.getActiveLinkIds()])
    manager.setCollisionMarginData(CollisionMarginData(0.0))
    config = CollisionCheckConfig()
    config.type = CollisionEvaluatorType.LVS_CONTINUOUS
    config.longest_valid_segment_length = CHECK_LVS
    config.check_program_mode = CollisionCheckProgramType.ALL
    summary, _ = checkTrajectory(manager, group, positions, config)
    return summary.numContacts()


def run(*, holonomic: bool = False) -> dict:
    """Plan the drive to the table and the reach over it.

    Args:
        holonomic: leave out the differential-drive rules, as TrajOpt plans a base by default

    Returns:
        dict with keys:
            - robot: the mobile manipulator in its scene
            - joint_names: base x, y, yaw, then the arm's seven
            - seed: the seed waypoints, one row each
            - positions: the planned waypoints, one row each
            - times_s: each waypoint's time as TOPP-RA retimed it [s]
            - duration_s: the retimed plan's duration [s]
            - metrics: `DriveMetrics` of the retimed plan
            - retime_report: TOPP-RA's `ToppraParameterizationReport`
            - dt: time between waypoints as TrajOpt planned them [s]
            - fixed_times_s: each waypoint's time as TrajOpt planned it, `dt` apart [s]
            - fixed_duration_s: the planned duration before retiming [s]
            - fixed_metrics: `DriveMetrics` of the plan before retiming
            - tool_error_m: distance of the tool from its goal [m]
            - contacts: contacts along the plan (0 for a collision-free plan)
            - solve_s: wall time of the TrajOpt solve [s]
            - retime_s: wall time of the TOPP-RA retiming [s]
            - success: the plan reaches the goal without contact and, unless `holonomic`,
              drives within the limits, both as planned and as retimed

    Raises:
        PlanningFailedError: TrajOpt found no solution, or TOPP-RA no timing.
    """
    locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    robot = build_robot(locator)
    add_scene(robot)
    group = robot.env.getJointGroup(GROUP)
    joint_names = [joint.name() for joint in group.getJointIds()]

    dt = time_step()
    seed_rows = flat_seed()
    target = target_pose()
    arm_speed = ARM_SPEED_FRACTION * group.getLimits().velocity_limits[3:, 1]

    profiles = ProfileDictionary()
    profiles.addProfile(TRAJOPT_IFOPT_NAMESPACE, "DEFAULT", TrajOptIfoptDefaultMoveProfile())
    profiles.addProfile(
        TRAJOPT_IFOPT_NAMESPACE,
        "DEFAULT",
        DiffDriveCompositeProfile(dt, arm_speed, diff_drive=not holonomic),
    )
    solver = TrajOptIfoptPIQPSolverProfile()
    solver.opt_params.max_iter = SQP_MAX_ITER
    profiles.addProfile(TRAJOPT_IFOPT_NAMESPACE, "DEFAULT", solver)

    request = PlannerRequest()
    request.instructions = build_program(joint_names, seed_rows, target)
    request.env = robot.env
    request.profiles = profiles

    print(
        f"Planning {len(seed_rows)} waypoints {dt:.3f} s apart"
        f"{' (holonomic)' if holonomic else ''}..."
    )
    start = time.perf_counter()
    response = TrajOptIfoptMotionPlanner(TRAJOPT_IFOPT_NAMESPACE).solve(request)
    solve_s = time.perf_counter() - start
    require_success(response, "diff-drive")

    positions = planned_positions(response.results)
    fixed_times_s = dt * np.arange(len(positions))
    fixed_metrics = DriveMetrics.measure(positions, fixed_times_s)

    start = time.perf_counter()
    retime_report = retime(response.results, robot, arm_speed)
    retime_s = time.perf_counter() - start
    times_s = planned_times(response.results)
    metrics = DriveMetrics.measure(positions, times_s)

    # The waypoints are TrajOpt's, unchanged by the retiming: so are the tool and the contacts.
    tool = group.calcFwdKin(positions[-1])[TCP].translation
    tool_error_m = float(np.linalg.norm(tool - target.translation))
    contacts = count_contacts(robot, positions)
    success = (
        tool_error_m <= TOOL_POSITION_TOL
        and contacts == 0
        and (holonomic or (fixed_metrics.within_limits() and metrics.within_limits()))
    )
    return {
        "robot": robot,
        "joint_names": joint_names,
        "seed": seed_rows,
        "positions": positions,
        "times_s": times_s,
        "duration_s": float(times_s[-1]),
        "metrics": metrics,
        "retime_report": retime_report,
        "dt": dt,
        "fixed_times_s": fixed_times_s,
        "fixed_duration_s": float(fixed_times_s[-1]),
        "fixed_metrics": fixed_metrics,
        "tool_error_m": tool_error_m,
        "contacts": contacts,
        "solve_s": solve_s,
        "retime_s": retime_s,
        "success": success,
    }


def print_report(results: dict) -> None:
    """The plan's duration before and after retiming, and its drive metrics against the limits."""
    fixed: DriveMetrics = results["fixed_metrics"]
    m: DriveMetrics = results["metrics"]
    report: ToppraParameterizationReport = results["retime_report"]
    fixed_s, retimed_s = results["fixed_duration_s"], results["duration_s"]
    print(f"Solved in {results['solve_s']:.2f} s; retimed in {results['retime_s']:.2f} s")
    print(
        f"  duration          {fixed_s:8.2f} s as planned, {retimed_s:.2f} s retimed"
        f" ({1.0 - retimed_s / fixed_s:.0%} shorter)"
    )
    print(f"  TOPP-RA's binding limit: {report.worst_limit} ({report.worst_limit_ratio:.3f})")

    def row(name: str, fmt: str, planned: float, retimed: float, unit: str, note: str) -> None:
        print(f"  {name:<17} {planned:{fmt}}  {retimed:{fmt}} {unit:<8} {note}")

    print(f"{'':20}{'planned':>8}  {'retimed':>8}")
    row("sideways slip", "8.1e", fixed.slip_speed, m.slip_speed, "m/s", "(wheels cannot: 0)")
    row(
        "wheel speed", "8.3f", fixed.wheel_speed, m.wheel_speed, "m/s", f"(limit {MAX_WHEEL_SPEED})"
    )
    row("acceleration", "8.3f", fixed.accel, m.accel, "m/s^2", f"(limit {MAX_ACCEL})")
    row(
        "yaw acceleration",
        "8.3f",
        fixed.yaw_accel,
        m.yaw_accel,
        "rad/s^2",
        f"(limit {MAX_YAW_ACCEL})",
    )
    print(f"  tool error        {results['tool_error_m'] * 1e3:8.3f} mm")
    print(f"  contacts          {results['contacts']:8d}")


def planned_trajectory(results: dict) -> Trajectory:
    """The plan as the viewer plays it: the waypoints at their times."""
    from tesseract_robotics.viewer import Trajectory

    return Trajectory.build(results["joint_names"], results["positions"], results["times_s"])


def draw_paths(viewer: TesseractViewer, trajectory: Trajectory) -> None:
    """The base's path with its heading at each waypoint, and the tool's path.

    When the base drives, each heading triad's x axis is tangent to the base's path; when it
    slides, the triads turn away from it.
    """
    viewer.plot_trajectory(trajectory, ManipulatorInfo(GROUP, "world", BASE_LINK))
    viewer.plot_trajectory(trajectory, ManipulatorInfo(GROUP, "world", TCP))


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=(__doc__ or "").splitlines()[0])
    parser.add_argument(
        "--holonomic",
        action="store_true",
        help="plan without the differential-drive rules: the base slides",
    )
    args = parser.parse_args(argv)

    try:
        results = run(holonomic=args.holonomic)
    except PlanningFailedError as error:
        print(error)
        return 1
    print_report(results)

    from tesseract_robotics.viewer import TesseractViewer

    trajectory = planned_trajectory(results)
    with TesseractViewer() as viewer:
        viewer.update_environment(results["robot"].env)
        draw_paths(viewer, trajectory)
        viewer.update_trajectory(trajectory)
        print(f"Viewer at {viewer.url}")
        input("Press Enter to exit...")
    return 0 if results["success"] else 1


if __name__ == "__main__":
    sys.exit(main())
