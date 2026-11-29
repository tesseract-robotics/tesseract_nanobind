"""Freespace clearance objective example: end OMPL's optimize loop on cost, not on time.

A KUKA IIWA sweeps joint_a1 from -1.2 to 1.2 rad through six cubes of different sizes
and orientations, staggered in radius and height along the tool's arc. It is planned three
times with RRTConnect + `FreespaceIfoptPipeline` (#362), with no solution-count exit; each
case's optimize loop ends another way, and the OMPL node reports the criterion its returned
solution meets, and whether the solve reached `planning_time`:

1. `default`: path length, `optimize = True`. No criterion holds, so `planning_time` ends the
   loop (`TIME_LIMIT`, deadline reached).
2. `threshold`: a Python `OMPLRealVectorMoveProfile` subclass whose
   `createOptimizationObjective` returns `MultiOptimizationObjective(PathLength x 1,
   MaximizeMinClearance x w)`, `w < 0`, with a cost threshold. The loop ends at the first
   priced path that costs less than `COST_THRESHOLD` (`OBJECTIVE_SATISFIED`, before the
   deadline). As shipped, `run()` plans it first on `THRESHOLD_SEED` with one planner, whose
   first path already costs less than `COST_THRESHOLD`: the loop ends at the first solution,
   however fast the machine. It checks that pick first, in fresh processes, and raises
   `StaleSeedPickError` where the seed draws another first path. `threshold_seed=None` opts
   into the unseeded run instead: a race against the clock, which may end `TIME_LIMIT`;
   `run()` then raises `TerminationReasonError`. `COST_THRESHOLD`'s comment gives the
   measured miss rates; one sample of the cost held at the cap is not a bound.
3. `convergence`: path length with `solver_config.cost_convergence = OMPLCostConvergence()`.
   Its default window and epsilon fire at the tenth priced solve, whether or not the cost
   stopped improving (`COST_CONVERGED`, before the deadline). RRTConnect reports no
   intermediate solutions, so the check is fed once per solve.

Case 2's clearance term is live: its profile sets `clearance_distance`, so the state
validator reports each state's clearance past the collision margin, up to
`CLEARANCE_DISTANCE_M`. The term is a sum over motions of each motion's minimum clearance, not
a max-min. With RRTConnect the shortest path found so far is what the loop prices and returns:
the term decides when to stop, not which path comes back.

Related examples:
- freespace_hybrid_example.py - one sphere, the default objective
"""

from __future__ import annotations

import math
import multiprocessing
import sys
import time
from collections.abc import Mapping, Sequence
from dataclasses import dataclass

import numpy as np

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.collision import (
    ContactRequest,
    ContactResultMap,
    ContactResultVector,
    ContactTestType,
)
from tesseract_robotics.common import CollisionMarginData, GeneralResourceLocator
from tesseract_robotics.examples.freespace_hybrid_example import add_ifopt_profiles
from tesseract_robotics.motion_planners_ompl import (
    Cost,
    MaximizeMinClearanceObjective,
    MultiOptimizationObjective,
    OMPLCostConvergence,
    OMPLRealVectorMoveProfile,
    OMPLTerminationReason,
    PathLengthOptimizationObjective,
    RNG_setSeed,
    toString,
)
from tesseract_robotics.motion_planners_ompl.termination import (
    SegmentTermination,
    parse_segment_terminations,
)
from tesseract_robotics.motion_planners_trajopt_ifopt import (
    TrajOptIfoptOSQPSolverProfile,
)
from tesseract_robotics.planning import (
    MotionProgram,
    Pose,
    Robot,
    StateTarget,
    TaskComposer,
    box,
    create_obstacle,
)
from tesseract_robotics.planning.composer import PlanningResult
from tesseract_robotics.planning.profiles import (
    OMPL_CONTACT_MARGIN_M,
    OMPL_DEFAULT_NAMESPACE,
    TRAJOPT_IFOPT_DEFAULT_NAMESPACE,
    create_freespace_ifopt_pipeline_profiles,
    create_ompl_planner_configurators,
)
from tesseract_robotics.state_solver import OFKTStateSolver
from tesseract_robotics.task_composer import TaskComposerNodeInfo
from tesseract_robotics.trajopt_sqp import SQPCallback

PIPELINE = "FreespaceIfoptPipeline"
# Millimetres in a metre [mm/m].
MM_PER_M = 1000
PROFILE = "FREESPACE"
OMPL_NODE = "OMPLMotionPlannerTask"

# freespace_hybrid_example.py's arm pose, swept over a wider joint_a1 range: tool0 runs
# along a 0.52 m radius arc at z = 0.62 m, 1.25 m long.
JOINT_START = np.array([-1.2, 0.2762, 0.0, -1.3348, 0.0, 1.4959, 0.0])
JOINT_END = np.array([1.2, 0.2762, 0.0, -1.3348, 0.0, 1.4959, 0.0])
# Cubes along the arc: (edge m, centre xyz m, rpy rad). Centres sit at joint_a1
# -0.85 ... 0.85, alternately inside/outside the 0.52 m arc and above/below its height.
CUBES = (
    (0.10, (0.330, -0.376, 0.70), (0.0, 0.0, np.deg2rad(30))),
    (0.14, (0.491, -0.268, 0.55), (np.deg2rad(20), 0.0, np.deg2rad(45))),
    (0.07, (0.473, -0.081, 0.66), (0.0, np.deg2rad(35), 0.0)),
    (0.12, (0.542, 0.093, 0.58), (np.deg2rad(45), 0.0, np.deg2rad(15))),
    (0.08, (0.439, 0.240, 0.68), (0.0, np.deg2rad(-25), np.deg2rad(60))),
    (0.11, (0.356, 0.406, 0.60), (np.deg2rad(30), np.deg2rad(30), np.deg2rad(30))),
)
NUM_PLANNERS = 2  # the C++ example's parallel RRTConnect planners
PLANNER_RANGE_RAD = 0.01  # the C++ example's RRTConnect range

# s: the freespace profile helpers' default planning_time, every case's cap on the optimize
# loop. `default` has no other exit and runs to it; a `threshold` run that misses ends at it too.
PLANNING_TIME_S = 10.0
# No solution-count exit: only the objective, the convergence check or the time cap ends the
# optimize loop.
UNREACHABLE_MAX_SOLUTIONS = 1_000_000
# m: reach of the state validator's clearance(), as the report's scan (CLEARANCE_REPORT_DISTANCE_M):
# beyond the distances a path keeps from the cubes, so a cube's clearance is not clipped.
CLEARANCE_DISTANCE_M = 0.3
# 1: k·D, the share of a motion's length its clearance can pay back when nothing is within
# CLEARANCE_DISTANCE_M. Under 1, so a full range-sized motion costs at least r(1 - k·D) > 0 and the
# cost stays positive; at 0.5 a path saturated everywhere still pays half its length. Chosen, not
# measured.
CLEARANCE_SATURATED_DISCOUNT = 0.5
# 1/m: k, the clearance rate.
CLEARANCE_RATE_PER_M = CLEARANCE_SATURATED_DISCOUNT / CLEARANCE_DISTANCE_M
# rad/m: w = -k·r, negative so clearance lowers the cost. The Multi adds one minimum clearance per
# motion; scaled by the planner range, w·sum(m_i) approximates -k times the integral of clearance
# along the path, so C ≈ L(1 - k·mean m_i) whatever the state count. Valid for RRTConnect at
# PLANNER_RANGE_RAD only: a planner with longer edges adds fewer minima.
CLEARANCE_WEIGHT = -CLEARANCE_RATE_PER_M * PLANNER_RANGE_RAD
# rad: the `threshold` case's cost threshold, the objective's own (`[OBJECTIVE_SATISFIED]`); OMPL's
# test is strict, a path must cost less. Picked 2026-11-11 as the smallest 3-decimal value above
# the highest cost the optimize loop held at the 10 s cap in one batch (B2: 2 planners, seeds 1-30,
# max 3.4815 on seed 7, priced by scripts/ompl_cost_distribution.py; 1-min load 83-199). That max
# is one sample, not a bound: the cost held at the cap depends on how many solves fit in it, so on
# the clock and the load, and two planners race. What was measured is a rate, libc++ macOS arm64,
# binding 63b64464, each run the case alone in a fresh process:
# - 2 planners, held-out seeds 31-60 (batch V, load 9 at its start, 210 at its end): 30 of 30 met
#   it, a miss rate below 9.5 % at 95 % confidence on that setup.
# - 1 planner, seeds 1-30 (batch V1): 7 of 30 missed (TIME_LIMIT). 3 of the 7 (seeds 3, 13, 14)
#   report 949-983 s of OMPL: the machine slept through their solves (steady_clock counts sleep).
#   Awake, seed 3 misses the same way: 3 of 3 repeats, same path (scripts/ompl_threshold_repeats.py).
# - Repeats, seeds 1-10 x 3 (scripts/ompl_threshold_repeats.py, commit 100d4bdc, 1-min load
#   8-274): every seed's path repeated in all 3 runs, 2 planners too; 2 planners 0 of 60 missed;
#   1 planner, seeds 2 and 3 missed 3 of 3 each at load < 16. A miss here was the seed's, not the
#   load's.
# - 2 planners, per-seed report rerun 2026-11-11 (1-min load 17 -> 43): 1 of 10 missed (seed 5,
#   TIME_LIMIT at 3.5347 after 10.38 s of OMPL).
# A run that misses meets no criterion and ends at planning_time with TIME_LIMIT. `run()` as
# shipped does not race: it seeds the case (THRESHOLD_SEED) so its first path already meets this.
COST_THRESHOLD = 3.482
# The `threshold` case's seed as shipped. Of seeds 1-30, the one whose one-planner first path
# (`optimize = False`) costs least, THRESHOLD_SEED_FIRST_PATH_COST_RAD (batch F1 of
# scripts/ompl_cost_distribution.py, 2026-11-11, libc++ macOS arm64, binding 63b64464); its
# thresholded run ended OBJECTIVE_SATISFIED on that same path (batch V1, same path digest). Another
# standard library, architecture or a rebuilt binary can draw another stream: `check_seed_pick`
# refuses the pick there.
THRESHOLD_SEED = 9
# One planner: two race, so a seed does not pin which first path the loop prices.
THRESHOLD_PLANNERS = 1
# rad: THRESHOLD_SEED's one-planner first path, priced in Python by
# `ompl_cost_distribution.run_one` (batch F1 row of seed 9). The planner's own cost of that path is
# the same double: its strict threshold test flips between this value and the next double up
# (`check_seed_pick`). 0.20 rad under COST_THRESHOLD.
THRESHOLD_SEED_FIRST_PATH_COST_RAD = 3.2820945342420997
# Whether `RNG_setSeed` reaches the planner (#103): on every platform the binding and the planner
# share one seed generator per process (a shared libompl on Linux and macOS; on Windows the wheel
# keeps OMPL's RNG state in the shared `ompl_runtime.dll`, docs/developer/windows-wheels.md). The
# wheel CI's Windows suite passes `test_ompl_output_variant_is_bit_identical_to_stock`, which needs
# it. False only in tests that exercise the unseeded path.
OMPL_SEED_REACHES_PLANNER = True
# The seed check's solution count: the loop stops after the first solution, so the reason says
# whether that first path met the threshold (OBJECTIVE_SATISFIED) or not (MAX_SOLUTIONS).
FIRST_SOLUTION = 1
# s: a child process's time outside OMPL's capped solves (imports, plugin loading, TrajOptIfopt,
# clearance scans): 3 x the worst whole three-case child seen. Per-child wall time was not
# recorded; the worst child is reconstructed from what was (`ompl-seed-report`, N = 10 sequential
# children, 2026-11-11, macOS arm64, load 99.6 -> 293): report wall 09:01:08 -> 09:12:00 = 652 s;
# composer planning ("total (s)", summed over a child's 3 cases) 187.12 s over all 10, at most
# 24.72 s (seed 8). Worst child ~ 24.72 + (652 - 187.12) / 10 = 24.72 + 46.49 = 71.21 s: the worst
# planning plus the mean time outside planning. 3 x 71.21 = 213.6, rounded up.
CHILD_OVERHEAD_S = 214.0
# s: how long one seed-check child may run: its one capped OMPL solve plus a child's overhead.
SEED_CHECK_TIMEOUT_S = PLANNING_TIME_S + CHILD_OVERHEAD_S
# Why each case's optimize loop ends when it works as built, one reason per planned segment (one
# here). `default` has no exit but the cap (UNREACHABLE_MAX_SOLUTIONS, and a length objective's
# base threshold of 0 no positive length meets); `convergence`'s default OMPLCostConvergence fires
# at its tenth priced solve, which says the count was reached, not that the cost stalled.
EXPECTED_TERMINATION = {
    "default": (OMPLTerminationReason.TIME_LIMIT,),
    "threshold": (OMPLTerminationReason.OBJECTIVE_SATISFIED,),
    "convergence": (OMPLTerminationReason.COST_CONVERGED,),
}

# Contact reporting distance of the clearance scan (m): beyond the farthest cube a path
# keeps its distance from, so each cube's closest approach is measured, not clipped.
CLEARANCE_REPORT_DISTANCE_M = 0.3
# Joint-space step of the clearance scan between planned states (rad). On joint_a1 it moves
# tool0 0.52 m x 0.005 = 2.6 mm along its arc.
CLEARANCE_SCAN_STEP_RAD = 0.005
# Viewer markers of each cube's closest approach.
CLEARANCE_COLOR_RGB = (220, 40, 40)
CLEARANCE_LINE_THICKNESS_M = 0.003
# The view the labels are laid out for, and the demo recording's camera (manifest.toml) [m, rad].
VIEW_POSITION_M = (1.55, -1.35, 1.25)
VIEW_LOOK_AT_M = (0.4, 0.0, 0.6)
VIEW_FOV_RAD = 0.6109
# A distance label's size as a fraction of the view's height: the widest, "152 mm", measured
# 128 x 47 px in the 1054 px tall poster. Labels keep their pixel size as the view zooms.
LABEL_WIDTH_FRACTION = 128 / 1054
LABEL_HEIGHT_FRACTION = 47 / 1054
# Height a label is raised by while it overlaps one placed before it [m].
LABEL_RAISE_STEP_M = 0.005
# Highest a label may be raised above its cube's nearest point [m]: past it, give up loudly.
LABEL_MAX_RAISE_M = 0.5
TOOLPATH_AXES_LENGTH_M = 0.03


class PlanningFailedError(RuntimeError):
    """A case of the example did not produce a plan."""


class ObjectiveNotUsedError(RuntimeError):
    """The planner did not build its objective from the Python profile exactly once."""


class TerminationReasonError(RuntimeError):
    """A case's OMPL solve ended for another reason than the one the case is built to end on."""


class SeedDoesNotReachPlannerError(RuntimeError):
    """A seed was asked for where `RNG_setSeed` does not reach the planner (#103)."""


class StaleSeedPickError(RuntimeError):
    """`THRESHOLD_SEED`'s first path here is not the one it was picked on."""


class SeedCheckHungError(RuntimeError):
    """A seed-check child outlived `SEED_CHECK_TIMEOUT_S`."""


class NodeInfoMissingError(LookupError):
    """The run has not exactly one info for a node that is read."""


class CubeContactError(RuntimeError):
    """The `threshold` case's path touches a cube."""


class CubeOutOfReachError(RuntimeError):
    """A cube never came within `CLEARANCE_REPORT_DISTANCE_M` of the path, so its closest approach is unmeasured."""


@dataclass(frozen=True)
class Clearance:
    """Closest approach of the robot to one cube along a planned path.

    Attributes:
        cube: Cube link name.
        link: Robot link that comes closest.
        distance_m: Signed distance (m); negative is penetration.
        robot_point_m: Nearest point on `link`, world frame (m).
        cube_point_m: Nearest point on the cube, world frame (m).
    """

    cube: str
    link: str
    distance_m: float
    robot_point_m: np.ndarray
    cube_point_m: np.ndarray


def termination_tokens(reasons: Sequence[OMPLTerminationReason]) -> str:
    """The reasons' tokens, joined by `, `."""
    return ", ".join(toString(reason) for reason in reasons)


def termination_entries(segments: Sequence[SegmentTermination]) -> str:
    """The segments' entries, written and joined as the planner's message writes them."""
    return ", ".join(
        f"{toString(segment.reason)} deadline_reached={str(segment.deadline_reached).lower()}"
        for segment in segments
    )


def node_info(result: PlanningResult, name: str) -> TaskComposerNodeInfo:
    """The run's one info for node `name`.

    Raises:
        NodeInfoMissingError: none, or more than one.
    """
    infos = [info for info in result.task_infos if info.name == name]
    if len(infos) != 1:
        raise NodeInfoMissingError(f"{len(infos)} infos for node {name!r}, expected 1")
    return infos[0]


# --8<-- [start:reason_checks]
def check_termination_reasons(reasons: Mapping[str, Sequence[OMPLTerminationReason]]) -> None:
    """Check that each case's OMPL solve ended for the reason the case is built to end on.

    Each reason is the OMPL node's own report (`run_case` reads it), so neither the machine's load
    nor the rest of the pipeline enters the verdict.

    Args:
        reasons: Per case name, the reasons its OMPL node reported (`run_case`'s `termination`).

    Raises:
        TerminationReasonError: a case reports another reason than `EXPECTED_TERMINATION`'s.
    """
    for name, expected in EXPECTED_TERMINATION.items():
        reported = reasons[name]
        if list(reported) != list(expected):
            raise TerminationReasonError(
                f"{name} case ended on [{termination_tokens(reported)}], "
                f"expected [{termination_tokens(expected)}]"
            )


# --8<-- [end:reason_checks]


def closest_approaches(robot: Robot, result: PlanningResult) -> list[Clearance]:
    """Each cube's closest approach to the robot along `result`'s path.

    The path is scanned between planned states in `CLEARANCE_SCAN_STEP_RAD` steps.

    Args:
        robot: The robot whose environment holds the cubes.
        result: A successful plan of the manipulator group.

    Returns:
        One `Clearance` per cube, in `CUBES` order.

    Raises:
        CubeOutOfReachError: a cube never came within `CLEARANCE_REPORT_DISTANCE_M` of the path.
    """
    env = robot.env
    joint_names = robot.get_joint_names("manipulator")
    positions = [np.asarray(state.positions) for state in result]
    cubes = [f"cube_{i}" for i in range(len(CUBES))]
    solver = OFKTStateSolver(env.getSceneGraph())
    manager = env.getDiscreteContactManager()
    manager.setActiveCollisionObjects(env.getActiveLinkIds())
    manager.setCollisionMarginData(CollisionMarginData(CLEARANCE_REPORT_DISTANCE_M))
    closest: dict[str, Clearance] = {}
    for start, end in zip(positions[:-1], positions[1:]):
        steps = max(1, int(np.ceil(np.max(np.abs(end - start)) / CLEARANCE_SCAN_STEP_RAD)))
        for fraction in np.linspace(0.0, 1.0, steps + 1):
            solver.setState(joint_names, start + fraction * (end - start))
            manager.setCollisionObjectsTransform(solver.getState().link_transforms)
            contacts = ContactResultMap()
            manager.contactTest(contacts, ContactRequest(ContactTestType.ALL))
            flat = ContactResultVector()
            contacts.flattenMoveResults(flat)
            for index in range(len(flat)):
                contact = flat[index]
                links = [str(link) for link in contact.link_ids]
                if links[0] in cubes:
                    cube_side = 0
                elif links[1] in cubes:
                    cube_side = 1
                else:
                    continue
                cube = links[cube_side]
                if cube in closest and closest[cube].distance_m <= contact.distance:
                    continue
                points = contact.nearest_points
                closest[cube] = Clearance(
                    cube=cube,
                    link=links[1 - cube_side],
                    distance_m=contact.distance,
                    robot_point_m=np.array(points[1 - cube_side]),
                    cube_point_m=np.array(points[cube_side]),
                )
    unseen = [cube for cube in cubes if cube not in closest]
    if unseen:
        raise CubeOutOfReachError(
            f"{unseen} never within {CLEARANCE_REPORT_DISTANCE_M} m of the path: "
            "their closest approach is unmeasured"
        )
    return [closest[cube] for cube in cubes]


# --8<-- [start:objective_profile]
class LengthAndClearanceProfile(OMPLRealVectorMoveProfile):
    """OMPL move profile: path length + w x the sum over motions of that motion's minimum clearance.

    Not a max-min: inside a `MultiOptimizationObjective` each motion adds its own minimum. With a
    cost threshold, the objective's own, so the planner reports `OBJECTIVE_SATISFIED`.

    Args:
        cost_threshold: The optimize loop ends at the first priced path whose cost is below it.
            OMPL's `isSatisfied` is strict: a path costing exactly the threshold does not end it.
    """

    def __init__(self, cost_threshold: float) -> None:
        super().__init__()
        self.cost_threshold = cost_threshold
        self.objective_calls = 0
        # At 0 the validator reports 0 clearance for every state and the term prices nothing.
        self.clearance_distance = CLEARANCE_DISTANCE_M

    def createOptimizationObjective(self, si, env, manip):
        """Build the weighted objective the planner's optimize loop checks.

        Args:
            si: The problem's OMPL `SpaceInformation`.
            env: The planning environment.
            manip: The planning `JointGroup`.

        Returns:
            The `MultiOptimizationObjective`.
        """
        self.objective_calls += 1
        objective = MultiOptimizationObjective(si)
        objective.addObjective(PathLengthOptimizationObjective(si), 1.0)
        objective.addObjective(MaximizeMinClearanceObjective(si), CLEARANCE_WEIGHT)
        objective.setCostThreshold(Cost(self.cost_threshold))
        return objective


# --8<-- [end:objective_profile]


def _cases(
    cost_threshold: float = COST_THRESHOLD,
) -> tuple[tuple[str, OMPLRealVectorMoveProfile | None], ...]:
    """The example's cases, in planning order: name and OMPL move profile (None: the default).

    `_profiles` gives every profile the same planners, time cap and collision margin. Only
    `threshold` sets `clearance_distance`.

    Args:
        cost_threshold: The `threshold` case's cost threshold (rad).
    """
    convergence = OMPLRealVectorMoveProfile()
    convergence.solver_config.cost_convergence = OMPLCostConvergence()
    return (
        ("default", None),
        ("threshold", LengthAndClearanceProfile(cost_threshold)),
        ("convergence", convergence),
    )


def _scene() -> tuple[Robot, MotionProgram]:
    robot = Robot.from_tesseract_support(
        "lbr_iiwa_14_r820", GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    )
    for i, (edge_m, centre_m, rpy_rad) in enumerate(CUBES):
        create_obstacle(
            robot, f"cube_{i}", box(edge_m, edge_m, edge_m), Pose.from_xyz_rpy(centre_m, rpy_rad)
        )
    joint_names = robot.get_joint_names("manipulator")
    robot.set_joints(JOINT_START, joint_names=joint_names)
    program = (
        MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link", profile=PROFILE)
        .set_joint_names(joint_names)
        .move_to(StateTarget(JOINT_START, names=joint_names, profile=PROFILE))
        .move_to(StateTarget(JOINT_END, names=joint_names, profile=PROFILE))
    )
    return robot, program


def _profiles(
    planning_time_s: float,
    ompl_profile: OMPLRealVectorMoveProfile | None,
    *,
    num_planners: int,
    sqp_callback: SQPCallback | None,
    max_solutions: int = UNREACHABLE_MAX_SOLUTIONS,
):
    profiles = create_freespace_ifopt_pipeline_profiles(
        num_planners=num_planners,
        planner_range=PLANNER_RANGE_RAD,
        planning_time=planning_time_s,
        max_solutions=max_solutions,
    )
    add_ifopt_profiles(profiles)
    if sqp_callback is not None:
        # The profile helpers' solver profile is a default TrajOptIfoptOSQPSolverProfile; this
        # one differs from it only in the callback.
        solver = TrajOptIfoptOSQPSolverProfile()
        solver.callbacks = [sqp_callback]
        profiles.addProfile(TRAJOPT_IFOPT_DEFAULT_NAMESPACE, PROFILE, solver)
    if ompl_profile is not None:
        ompl_profile.solver_config.planners = create_ompl_planner_configurators(
            num_planners=num_planners, range=PLANNER_RANGE_RAD
        )
        ompl_profile.solver_config.planning_time = planning_time_s
        ompl_profile.solver_config.max_solutions = max_solutions
        ompl_profile.solver_config.optimize = True
        # A fresh OMPLRealVectorMoveProfile has no collision margin; case 1's profile, from the
        # helpers, has OMPL_CONTACT_MARGIN_M. The cases differ only in the objective.
        ompl_profile.contact_manager_config.default_margin = OMPL_CONTACT_MARGIN_M
        profiles.addProfile(OMPL_DEFAULT_NAMESPACE, PROFILE, ompl_profile)
    return profiles


def run_case(
    name: str,
    ompl_profile: OMPLRealVectorMoveProfile | None,
    planning_time_s: float,
    *,
    composer: TaskComposer,
    num_planners: int,
    sqp_callback: SQPCallback | None = None,
    pipeline: str = PIPELINE,
    max_solutions: int = UNREACHABLE_MAX_SOLUTIONS,
) -> dict:
    """Plan the sweep once with `ompl_profile` (None: the default objective).

    Args:
        name: The case's name, for the printout and errors.
        ompl_profile: The OMPL move profile, or None for the profile helpers' default.
        planning_time_s: OMPL `planning_time` (s).
        composer: Composer to plan with; it must provide `pipeline`.
        num_planners: Parallel OMPL planners. One plans reproducibly on a seed; two race, so a
            seed does not pin their plan. No default: each caller says which it runs.
        sqp_callback: Registered on the TrajOptIfopt solver profile, if given.
        pipeline: `FreespaceIfoptPipeline`, or a variant of it with the same nodes.
        max_solutions: OMPL's solution-count exit; by default unreachable.

    Returns:
        dict with `robot`, `result`, `success`, `wall_time_s`, `termination`, the OMPL node's
        reason per planned segment, and `deadline_reached`, per planned segment whether its
        `planning_time` budget had run out when its solve ended.

    Raises:
        PlanningFailedError: the case did not plan.
        NodeInfoMissingError: the run has not exactly one OMPL node info.
        TerminationReasonMissingError: the OMPL node's message names no reason.
        TerminationEntryMalformedError: a segment entry of the OMPL node's message is not two
            space-separated fields.
        TerminationReasonUnknownError: a token in the OMPL node's message names no
            `OMPLTerminationReason`.
        DeadlineReachedFieldError: an entry's `deadline_reached` field is missing or invalid.
    """
    robot, program = _scene()
    profiles = _profiles(
        planning_time_s,
        ompl_profile,
        num_planners=num_planners,
        sqp_callback=sqp_callback,
        max_solutions=max_solutions,
    )
    start = time.perf_counter()
    result = composer.plan(robot, program, pipeline=pipeline, profiles=profiles)
    wall_time_s = time.perf_counter() - start
    print(f"{name:>11}: success={result.successful} wall time {wall_time_s:.2f} s")
    if not result.successful:
        raise PlanningFailedError(f"{name} case: {result.message}")
    # Read after the success check: a failed solve's token is never a reason.
    segments = parse_segment_terminations(node_info(result, OMPL_NODE).status_message)
    print(f"{name:>11}: termination {termination_entries(segments)}")
    return {
        "robot": robot,
        "result": result,
        "success": True,
        "wall_time_s": wall_time_s,
        "termination": [segment.reason for segment in segments],
        "deadline_reached": [segment.deadline_reached for segment in segments],
    }


def first_path_reasons(seed: int, cost_threshold: float) -> list[str]:
    """The `threshold` case's reason after its first solution, on `seed` (run in a fresh process).

    Plans the case with `THRESHOLD_PLANNERS` planners and `FIRST_SOLUTION` as the solution
    count, so the loop prices the first path and stops: `OBJECTIVE_SATISFIED` if that path costs
    less than `cost_threshold`, `MAX_SOLUTIONS` if not. The planner's own strict test judges it.

    Args:
        seed: OMPL RNG seed, set before any planning in this process.
        cost_threshold: The objective's cost threshold (rad).

    Returns:
        The OMPL node's reason tokens, one per planned segment.
    """
    composer = TaskComposer.from_config()
    composer.warmup([PIPELINE])
    RNG_setSeed(seed)
    case = run_case(
        f"seed {seed} below {cost_threshold!r}",
        LengthAndClearanceProfile(cost_threshold),
        PLANNING_TIME_S,
        composer=composer,
        num_planners=THRESHOLD_PLANNERS,
        max_solutions=FIRST_SOLUTION,
    )
    return [toString(reason) for reason in case["termination"]]


# The seed check's two thresholds and the reason each must report when THRESHOLD_SEED draws its
# picked first path: at its cost the strict test fails, one double above it holds. Together they
# pin the planner's cost of that path to THRESHOLD_SEED_FIRST_PATH_COST_RAD exactly.
SEED_CHECK_BRACKET = (
    (THRESHOLD_SEED_FIRST_PATH_COST_RAD, ("MAX_SOLUTIONS",)),
    (math.nextafter(THRESHOLD_SEED_FIRST_PATH_COST_RAD, math.inf), ("OBJECTIVE_SATISFIED",)),
)


def check_seed_pick() -> None:
    """Check that `THRESHOLD_SEED` still draws the first path it was picked on.

    Runs `first_path_reasons` at each threshold of `SEED_CHECK_BRACKET`, each in a fresh process
    (OMPL's RNG takes a seed only before planning starts), both at once.

    Raises:
        SeedDoesNotReachPlannerError: `OMPL_SEED_REACHES_PLANNER` is false (#103).
        StaleSeedPickError: a threshold's reason differs: the planner prices another first path.
        SeedCheckHungError: a child outlived `SEED_CHECK_TIMEOUT_S`.
    """
    require_seed_reaches_planner()
    with multiprocessing.get_context("spawn").Pool(len(SEED_CHECK_BRACKET)) as pool:
        pending = [
            (threshold, pool.apply_async(first_path_reasons, (THRESHOLD_SEED, threshold)))
            for threshold, _expected in SEED_CHECK_BRACKET
        ]
        reported = []
        for threshold, result in pending:
            try:
                reported.append(result.get(SEED_CHECK_TIMEOUT_S))
            except multiprocessing.TimeoutError as hung:
                raise SeedCheckHungError(
                    f"seed {THRESHOLD_SEED}'s first-path check at threshold {threshold!r} still "
                    f"running after {SEED_CHECK_TIMEOUT_S} s"
                ) from hung
    judge_seed_pick(reported)


def judge_seed_pick(reported: Sequence[Sequence[str]]) -> None:
    """Judge the seed check's reasons, one list per `SEED_CHECK_BRACKET` threshold, in its order.

    Raises:
        StaleSeedPickError: a threshold's reasons differ from the bracket's expected ones.
    """
    for (threshold, expected), tokens in zip(SEED_CHECK_BRACKET, reported, strict=True):
        if tuple(tokens) != expected:
            raise StaleSeedPickError(
                f"seed {THRESHOLD_SEED}'s one-planner first path, thresholded at {threshold!r} "
                f"rad, ended on {list(tokens)}, not {list(expected)}: its cost here is not "
                f"{THRESHOLD_SEED_FIRST_PATH_COST_RAD!r} rad. The pick was made on libc++ (macOS "
                "arm64); another standard library, architecture or a rebuilt binary can draw "
                "another stream. Re-pick THRESHOLD_SEED and THRESHOLD_SEED_FIRST_PATH_COST_RAD "
                "from batch F1 of scripts/ompl_cost_distribution.py run here, or pass "
                "threshold_seed=None to run the unseeded race."
            )


def require_seed_reaches_planner() -> None:
    """Refuse a seed where it cannot reach the planner.

    Raises:
        SeedDoesNotReachPlannerError: `OMPL_SEED_REACHES_PLANNER` is false (#103).
    """
    if not OMPL_SEED_REACHES_PLANNER:
        raise SeedDoesNotReachPlannerError(
            f"RNG_setSeed does not reach the planner on {sys.platform} (#103), so a seed cannot "
            "pin the threshold case. Pass threshold_seed=None explicitly to run it unseeded: a "
            "race against the clock that may end TIME_LIMIT."
        )


def run(
    planning_time_s: float = PLANNING_TIME_S,
    cost_threshold: float = COST_THRESHOLD,
    *,
    composer: TaskComposer | None = None,
    threshold_seed: int | None = THRESHOLD_SEED,
    threshold_planners: int = THRESHOLD_PLANNERS,
) -> dict:
    """Plan the sweep once per case of `_cases()`: default, thresholded, converging.

    As shipped the `threshold` case plans first, on `THRESHOLD_SEED` with one planner, after
    `check_seed_pick` confirmed that seed's first path in fresh processes. That path already
    costs less than `COST_THRESHOLD`, so the loop ends at the first solution on any machine.

    Args:
        planning_time_s: OMPL `planning_time` of every case (s).
        cost_threshold: The `threshold` case's cost threshold (rad).
        composer: Composer to plan with; one is built (loading the plugins) if omitted.
        threshold_seed: `RNG_setSeed(threshold_seed)` runs after the warmup and the `threshold`
            case plans first, so the seed reaches it before any other planning in the process.
            It pins the plan only in a fresh process, with one planner. `THRESHOLD_SEED` with
            `THRESHOLD_PLANNERS` planners is checked first (`check_seed_pick`). None opts into
            the unseeded run: a race against the clock, which may end `TIME_LIMIT`; `run()` then
            raises `TerminationReasonError`.
        threshold_planners: Parallel OMPL planners of the `threshold` case.

    Returns:
        dict with a `default`, `threshold` and `convergence` entry, each `run_case`'s dict, plus
        `objective_calls` of the `threshold` profile and `clearances`, each cube's closest
        approach along the `threshold` case's path.

    Raises:
        SeedDoesNotReachPlannerError: a seed is given and `OMPL_SEED_REACHES_PLANNER` is false.
        StaleSeedPickError: `THRESHOLD_SEED` draws another first path here.
        SeedCheckHungError: a seed-check child outlived `SEED_CHECK_TIMEOUT_S`.
        PlanningFailedError: a case did not plan.
        ObjectiveNotUsedError: the Python objective was not built exactly once.
        NodeInfoMissingError: a plan has not exactly one OMPL node info.
        TerminationReasonError: a case's OMPL solve ended for another reason than
            `EXPECTED_TERMINATION`'s.
        CubeContactError: the `threshold` case's path touches a cube.
        CubeOutOfReachError: a cube never came within `CLEARANCE_REPORT_DISTANCE_M` of the
            `threshold` case's path.
    """
    if threshold_seed is not None:
        require_seed_reaches_planner()
        if (threshold_seed, threshold_planners) == (THRESHOLD_SEED, THRESHOLD_PLANNERS):
            check_seed_pick()
    composer = composer or TaskComposer.from_config()
    composer.warmup([PIPELINE])

    cases: dict = {}
    ompl_profiles = dict(_cases(cost_threshold))
    order = list(ompl_profiles)
    if threshold_seed is not None:
        RNG_setSeed(threshold_seed)
        order.sort(key=lambda name: name != "threshold")
    for name in order:
        planners = threshold_planners if name == "threshold" else NUM_PLANNERS
        cases[name] = run_case(
            name, ompl_profiles[name], planning_time_s, composer=composer, num_planners=planners
        )

    threshold_profile = ompl_profiles["threshold"]
    if not isinstance(threshold_profile, LengthAndClearanceProfile):
        raise ObjectiveNotUsedError(f"the threshold case planned with {threshold_profile!r}")
    cases["objective_calls"] = threshold_profile.objective_calls
    if threshold_profile.objective_calls != 1:
        raise ObjectiveNotUsedError(f"built {threshold_profile.objective_calls} times, not once")
    # --8<-- [start:checks]
    # Each case's OMPL node names the criterion its returned solution meets.
    check_termination_reasons({name: cases[name]["termination"] for name in ompl_profiles})
    cases["clearances"] = closest_approaches(
        cases["threshold"]["robot"], cases["threshold"]["result"]
    )
    for clearance in cases["clearances"]:
        print(f"{clearance.cube}: {clearance.distance_m * MM_PER_M:.1f} mm from {clearance.link}")
    touching = [c.cube for c in cases["clearances"] if c.distance_m <= 0]
    if touching:
        raise CubeContactError(f"the threshold case's path touches {touching}")
    # --8<-- [end:checks]
    return cases


# --8<-- [start:markers]
class LabelPlacementError(RuntimeError):
    """A label still overlaps another after rising `LABEL_MAX_RAISE_M`."""


@dataclass(frozen=True)
class LabelView:
    """A pinhole view along which labels must not overlap, world frame (m, rad), z up."""

    position_m: tuple[float, float, float]
    look_at_m: tuple[float, float, float]
    fov_rad: float

    def image_xy(self, point_m: np.ndarray) -> np.ndarray:
        """`point_m` on the image plane at unit depth: (right, up), in units of depth."""
        forward = np.subtract(self.look_at_m, self.position_m)
        forward = forward / np.linalg.norm(forward)
        right = np.cross(forward, (0.0, 0.0, 1.0))
        right = right / np.linalg.norm(right)
        up = np.cross(right, forward)
        ray = np.asarray(point_m) - np.asarray(self.position_m)
        depth = ray @ forward
        return np.array([ray @ right, ray @ up]) / depth

    def label_size(self) -> np.ndarray:
        """A label's (width, height) on the unit-depth image plane."""
        view_height = 2.0 * np.tan(self.fov_rad / 2.0)
        return view_height * np.array([LABEL_WIDTH_FRACTION, LABEL_HEIGHT_FRACTION])

    def overlap(self, a_m: np.ndarray, b_m: np.ndarray) -> bool:
        """Whether labels anchored at `a_m` and `b_m` overlap in this view."""
        gap = np.abs(self.image_xy(a_m) - self.image_xy(b_m))
        return bool(np.all(gap < self.label_size()))


DEFAULT_VIEW = LabelView(VIEW_POSITION_M, VIEW_LOOK_AT_M, VIEW_FOV_RAD)


def label_anchors(clearances: list[Clearance], view: LabelView = DEFAULT_VIEW) -> list[np.ndarray]:
    """Where each distance label goes: at its cube's nearest point, raised clear of the others.

    Labels keep their pixel size, so whether two overlap depends on the view, not on their
    distance in space: cubes behind one another along the line of sight put their labels on
    top of each other however far apart they are. In `clearances` order, a label starts at its
    cube's nearest point and rises in `LABEL_RAISE_STEP_M` steps until it overlaps no label
    placed before it in `view`. Rising keeps it above the end of its own line.

    Args:
        clearances: From `closest_approaches`.
        view: The view to keep the labels apart in.

    Returns:
        One world-frame anchor (m) per clearance, in the same order.

    Raises:
        LabelPlacementError: a label overlaps another after rising `LABEL_MAX_RAISE_M`.
    """
    step = np.array([0.0, 0.0, LABEL_RAISE_STEP_M])
    anchors: list[np.ndarray] = []
    for clearance in clearances:
        start = np.array(clearance.cube_point_m, dtype=np.float64)
        anchor = start
        while any(view.overlap(anchor, placed) for placed in anchors):
            anchor = anchor + step
            if anchor[2] - start[2] > LABEL_MAX_RAISE_M:
                raise LabelPlacementError(
                    f"{clearance.cube}: label still overlaps after rising {LABEL_MAX_RAISE_M} m"
                )
        anchors.append(anchor)
    return anchors


def draw_clearances(viewer, clearances: list[Clearance]) -> None:
    """Mark each cube's closest approach: a line between the nearest points, labelled in mm at the cube.

    Labels that would overlap in `DEFAULT_VIEW` are stacked apart (`label_anchors`).

    Args:
        viewer: The `TesseractViewer` showing the scene.
        clearances: From `closest_approaches`.
    """
    for clearance, anchor in zip(clearances, label_anchors(clearances), strict=True):
        segment = np.array([[clearance.robot_point_m, clearance.cube_point_m]])
        viewer.server.scene.add_line_segments(
            f"/clearance/{clearance.cube}",
            segment,
            CLEARANCE_COLOR_RGB,
            thickness=CLEARANCE_LINE_THICKNESS_M,
        )
        viewer.server.scene.add_label(
            f"/clearance/{clearance.cube}/label",
            f"{clearance.distance_m * MM_PER_M:.0f} mm",
            position=anchor,
        )


# --8<-- [end:markers]


def main() -> int:
    cases = run()

    from tesseract_robotics.viewer import TesseractViewer

    # The thresholded objective is the one this example introduces.
    shown = cases["threshold"]
    with TesseractViewer() as viewer:
        # Open on the view the labels are laid out for.
        viewer.server.initial_camera.position = VIEW_POSITION_M
        viewer.server.initial_camera.look_at = VIEW_LOOK_AT_M
        viewer.server.initial_camera.fov = VIEW_FOV_RAD
        viewer.update_environment(shown["robot"].env)
        if shown["result"].raw_results is not None:
            viewer.update_trajectory(shown["result"].raw_results)
            viewer.plot_trajectory(
                shown["result"].raw_results,
                shown["robot"].get_manipulator_info("manipulator", "tool0", "base_link"),
                axes_length=TOOLPATH_AXES_LENGTH_M,
            )
        draw_clearances(viewer, cases["clearances"])
        print(f"Viewer at {viewer.url}")
        input("Press Enter to exit...")

    return 0


if __name__ == "__main__":
    sys.exit(main())
