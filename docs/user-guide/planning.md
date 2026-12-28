# Motion planning

<!-- snippet: ambient
from tesseract_robotics.planning import JointTarget, MotionProgram, Pose

joint_values = np.zeros(6)
pose = Pose.from_xyz_quat(0.8, -0.2, 0.8, 0.0, -1.0, 0.0, 0.0)
program = (
    MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link")
    .set_joint_names(robot.get_joint_names("manipulator"))
    .move_to(JointTarget(joint_values))
    .move_to(JointTarget(np.full(6, 0.2)))
)
-->

Plan a move among obstacles with `plan_ompl`, a move whose straight joint path is nearly
collision-free with `plan_freespace`, and a Cartesian toolpath with `plan_cartesian`; replan
every tick from the last solution with the [low-level SQP API](low-level-sqp.md). Each `plan_*`
call runs a [pipeline](task-composer.md#available-pipelines): the planner, a contact check of
the result, then time parameterization, and returns a `PlanningResult`. This page covers the
choice, the settings that matter for each planner, and what to do when a plan fails. The terms
(waypoint, profile, pipeline, TCP) are defined in the [glossary](../concepts/glossary.md).

## Choosing a planner

```mermaid
flowchart TD
    Q0{"Replanning every tick<br/>from the last solution?"}
    Q0 -->|yes| S["Low-level SQP<br/>TrajOpt-Ifopt"]
    Q0 -->|no| Q1{"Are the targets a dense<br/>Cartesian toolpath?"}
    Q1 -->|yes| D["plan_cartesian<br/>Descartes"]
    Q1 -->|no| Q2{"Must the path go<br/>around obstacles?"}
    Q2 -->|"yes, or unsure"| O["plan_ompl<br/>OMPL, then TrajOpt"]
    Q2 -->|"no: the straight path<br/>is nearly right"| T["plan_freespace<br/>TrajOpt"]
```

| Planner | Kind | Use for | What it guarantees |
| --- | --- | --- | --- |
| OMPL | sampling | free space among obstacles | probabilistically complete: finds a path if one exists, given enough time; nothing within a fixed time |
| TrajOpt | sequential convex optimization | smoothing, Cartesian paths, constraints | on success, a local (stationary) point of the costs with constraints holding to the solver tolerance at the evaluated points; a failed solve guarantees neither |
| TrajOpt-Ifopt | SQP with PIQP | replanning from a warm start | as TrajOpt: on success, a local (stationary) point of the costs with constraints holding to the solver tolerance at the evaluated points; a failed solve guarantees neither |
| Descartes | graph search over IK solutions | dense Cartesian toolpaths | the minimum-cost path through the sampled solutions: optimal for that discretization, not for the continuous problem |
| Simple | interpolation | seeds, joint moves | none; no collision checking |

On one freespace problem, measured:

<figure markdown>
![Strip plots of 20 seeds per planner (OMPL, OMPL + TrajOpt, TrajOpt, TrajOptIfopt) with median bars, for joint path length, TCP path length, minimum clearance, planner-task time (log scale) and whole-pipeline time. OMPL is spread wide and long; the TrajOpt variants are tight; pipeline times all sit near 500–600 ms.](../assets/figures/planner_comparison.svg#only-light)
![Strip plots of 20 seeds per planner (OMPL, OMPL + TrajOpt, TrajOpt, TrajOptIfopt) with median bars, for joint path length, TCP path length, minimum clearance, planner-task time (log scale) and whole-pipeline time. OMPL is spread wide and long; the TrajOpt variants are tight; pipeline times all sit near 500–600 ms.](../assets/figures/planner_comparison-dark.svg#only-dark)
<figcaption markdown="span">On upstream's freespace example (IIWA 14, joint_a1 −0.4 → 0.4 rad past a 0.15 m sphere), TrajOpt and OMPL + TrajOpt find the same short path (median 0.86 rad, 0.46 m of TCP travel, 5 mm clearance: TrajOpt's safety margin); raw OMPL (first RRTConnect solution, no smoothing) travels 5.8 rad and keeps 25 mm; TrajOptIfopt converges to a longer path (1.75 rad). Planner-node times differ by 10×, from 5 ms (TrajOptIfopt) to 65 ms (OMPL + TrajOpt), but each whole pipeline takes about 0.5 s, dominated by its other tasks. N = 20 seeds, one process each, first plan after `TaskComposer.warmup`, OMPL 1.7.0 with one planner thread; Apple M1 Max (10 logical CPUs), macOS 15.3.2, 1-min load 20 during the run (other work on the host: absolute times are pessimistic). Descartes is not compared: it follows Cartesian paths and has no joint-to-joint query. Data: `docs/assets/figures/data/planner_comparison.json` (hardware, OS, library build, git commit, seeds, raw rows). Re-measure: `pixi run docs-figures-measure planner_comparison`, then `pixi run docs-figures planner_comparison`.</figcaption>
</figure>

## Plan with the high-level calls

All three calls take a `Robot` and a `MotionProgram` (or a `CompositeInstruction`) and return a
`PlanningResult`.

=== "plan_ompl"

    `FreespacePipeline`: parallel RRTConnect finds a path, TrajOpt smooths it, a discrete contact
    check validates it and iterative spline parameterization times it.

    ```python
    import numpy as np
    from tesseract_robotics.planning import (
        Robot, MotionProgram, JointTarget, plan_ompl,
    )

    locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])  # the tesseract-robotics-nanobind-support wheel
    robot = Robot.from_tesseract_support("abb_irb2400", locator)
    program = (
        MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link")
        .move_to(JointTarget(np.zeros(6)))
        .move_to(JointTarget(np.array([0.5, -0.5, 0.5, 0.0, 0.5, 0.0])))  # rad
    )

    result = plan_ompl(robot, program)
    if result.successful:
        for state in result.trajectory:
            print(state.positions)
    ```

=== "plan_freespace"

    `TrajOptPipeline`: TrajOpt optimizes the program, then the same contact check and time
    parameterization run. TrajOpt is a local method: use it when the
    straight path is nearly collision-free.

    ```python
    from tesseract_robotics.planning import plan_freespace

    result = plan_freespace(robot, program)
    assert result.successful, result.message
    robot.check_goals(program, result)
    ```

=== "plan_cartesian"

    `DescartesDPipeline`: Descartes searches the IK solutions of every Cartesian waypoint for the
    cheapest joint path, then the contact check and time parameterization run. Use it when the
    program is a sequence of `CartesianTarget` poses the tool must hit.

    ```python
    from tesseract_robotics.planning import CartesianTarget, Pose, plan_cartesian

    cartesian_program = (
        MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link")
        # m in base_link, tool pointing down: [qx, qy, qz, qw] = [0, 1, 0, 0]
        .move_to(CartesianTarget(Pose.from_xyz_quat(0.8, -0.2, 0.5, 0.0, 1.0, 0.0, 0.0)))
        .linear_to(CartesianTarget(Pose.from_xyz_quat(0.8, 0.2, 0.5, 0.0, 1.0, 0.0, 0.0)))
    )

    result = plan_cartesian(robot, cartesian_program)
    assert result.successful, result.message
    ```

| Call | Pipeline | Default profiles | Settings |
|---|---|---|---|
| `plan_ompl` | `FreespacePipeline` | `create_freespace_pipeline_profiles()` | [OMPL](#ompl), [TrajOpt](#trajopt) |
| `plan_freespace` | `TrajOptPipeline` | `create_trajopt_default_profiles()` | [TrajOpt](#trajopt) |
| `plan_cartesian` | `DescartesDPipeline` | `create_descartes_default_profiles()` | [Descartes](#descartes) |

Every call takes `pipeline=` to run another pipeline (`plan_ompl(..., pipeline="OMPLPipeline")`
returns OMPL's path without the TrajOpt step), `profiles=` to replace the defaults, and
`composer=`. Without `composer=`, each call loads the task composer plugins again: hold one
`TaskComposer` and pass it to every call when you plan more than once
([Plugin warmup](task-composer.md#plugin-warmup)).

## Trajectory output

```python
if result.successful:
    print(f"Waypoints: {len(result.trajectory)}")
    first = result.trajectory[0]
    print(first.joint_names, first.positions, first.velocities, first.time)
    positions = result.to_numpy()  # (N, joints)
```

`PlanningResult` is truthy when `successful`. Its fields:

| Field | Content |
|---|---|
| `trajectory` | `TrajectoryPoint`s: `joint_names`, `positions` (rad, or m for a prismatic joint), and `velocities`, `accelerations`, `time` (s from the start) where the pipeline time-parameterized the waypoint, else `None` |
| `message` | `"Planning successful"`, or `"<task>: <message>"` for each task that failed |
| `raw_results` | the output `CompositeInstruction` for the viewer or a second plan. The default TrajOpt pipeline returns timed `StateWaypoint` samples that [program emitters](emitters.md) reject. |
| `task_infos` | one `TaskComposerNodeInfo` per node that ran (`name`, `status_message`, `elapsed_time`) |
| `data_storage` | the run's data storage, with each nested pipeline's own storage under its uuid |

Each planned move contributes one state, including moves inside nested programs and repeated
states at segment boundaries. Non-motion instructions stay in `raw_results`. When a segment
clock restarts, its times accumulate from the preceding segment's end. A zero timestamp with
no derivatives is indistinguishable from an untimed native state and reads as `None`.
A move without a valid `StateWaypoint` raises `UnsupportedTrajectoryWaypointError` with its
zero-based move index. `result.to_numpy()` orders every row by the first point's joint names
and rejects a different set of joints.

**Migrating from graph-only success.** Planning now checks the original moves in order,
including repeated and intermediate targets. A missed hard goal returns a false result with
an empty trajectory, `raw_results=None` and `data_storage=None`. Nested task stores can also
contain a rejected program. Inspect `message` and `task_infos` for diagnostics.
Code that relied on a clipped target must now handle the failed result.

TrajOpt and TrajOptIfopt allow 0.0001 rad or m of numerical error on exact targets.
OMPL and Descartes allow 0.00001 rad or m for fixed samples and IK. Descartes tool-axis
sampling accepts the configured alternatives. Explicit tolerance intervals apply as given.
The optimizer's move settings govern the shipped two-stage pipelines.

An unknown profile or ambiguous planner raises `GoalConfigurationError`. Register the move
profile under the executing planner's namespace and the move's profile name. The planning
helpers register these together. A composite-only TrajOpt configuration uses the native
hard defaults for standard names. When a pipeline has one move profile family, planning
checks the names before submitting work. In a hybrid graph, the check follows the returned
program back to the planner that wrote it, including nested graph output overrides.
A seed planner can have different constraints. A native `RemapTask` with `copy: true`
overwrites a destination. With `copy: false`, moving to an occupied key leaves its
previous value in place. Give the final planner a distinct output key to avoid ambiguous
writers or overlapping remaps, which raise `GoalConfigurationError`.

Call `robot.check_goals(program, result)` to check a result again. It returns `None` on
success and raises `GoalValidationError` for a failed or missed plan. Hard Cartesian
goals require matching working and tool frames and the same resolved TCP offset.
Seeding, solving and checking use one environment snapshot per call to `plan` or
`plan_each`. The checker resolves each named tool calibration before submitting the
corresponding motion. Keep calibration callbacks stable while the planner runs.
Rechecking uses the submitted calibration even if the lookup has since changed.
Moving a positioner afterwards also leaves the original check reproducible.
Changing the scene revision or using another scene raises `GoalConfigurationError`.
Plan again to evaluate a different workpiece position or a recalibrated tool.

The time stamps come from the pipeline's time parameterization task, which moves along the
planned path as fast as the joint limits allow. The shipped pipelines run iterative spline
parameterization; the figure shows TOTG:

<figure markdown>
![Three stacked plots over 4.2 s for six joints: smooth joint positions; triangular velocity profiles staying within ±0.4 of the limit lines; piecewise-constant accelerations that repeatedly touch the ±1 limit lines.](../assets/figures/time_parameterization.svg#only-light)
![Three stacked plots over 4.2 s for six joints: smooth joint positions; triangular velocity profiles staying within ±0.4 of the limit lines; piecewise-constant accelerations that repeatedly touch the ±1 limit lines.](../assets/figures/time_parameterization-dark.svg#only-dark)
<figcaption markdown="span">TOTG times a path against the URDF limits: here no joint reaches its velocity limit, and outside the blends at the two interior configurations one joint is always on its acceleration limit. The IRB2400 path runs through four joint configurations (dotted lines mark the interior two), 40 waypoints per segment, `TimeOptimalTrajectoryGeneration` with the default composite profile. Velocity and acceleration are fractions of each joint's limit; acceleration is the change of TOTG's waypoint velocities over each interval (Δv/Δt). Reproduce: `pixi run docs-figures time_parameterization`.</figcaption>
</figure>

## Motion types

Each builder method of `MotionProgram` adds a move of one type to a target:

| Method | Move type | The TCP between waypoints |
|---|---|---|
| `move_to(target)` | `FREESPACE` | any collision-free path |
| `linear_to(target)` | `LINEAR` | a straight line in the working frame |
| `circular_to(target)` | `CIRCULAR` | an arc |

```python
from tesseract_robotics.planning import CartesianTarget

moves = (
    MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link")
    .move_to(JointTarget(joint_values))
    .move_to(CartesianTarget(pose))  # freespace to a pose
    .linear_to(CartesianTarget(pose))
)
```

A target is a `JointTarget`, a `StateTarget` or a `CartesianTarget`, and may name a `profile`;
without one it takes the program's. A raster combines the move types: a freespace approach, then
linear strokes joined by linear step-overs.

For joint and state targets, `names=` gives the order of the input vectors. A target that omits
it uses `program.set_joint_names(...)`, then the robot group's order if neither supplied names.
When planning, positions, velocities and accelerations move together into group order.
The names must cover every joint in the group exactly once. Calling
`program.to_composite_instruction()` without a group order preserves each target's input order.

<figure markdown>
![Left, the IRB2400 over a plate with the raster drawn on it and a dashed arc from above for the approach. Right, the plate zoomed: five parallel blue strokes joined by short orange step-overs, with a blue downward tick and a short red tick at each waypoint; "start" and "end" labels.](../assets/figures/raster_toolpath.svg#only-light)
![Left, the IRB2400 over a plate with the raster drawn on it and a dashed arc from above for the approach. Right, the plate zoomed: five parallel blue strokes joined by short orange step-overs, with a blue downward tick and a short red tick at each waypoint; "start" and "end" labels.](../assets/figures/raster_toolpath-dark.svg#only-dark)
<figcaption markdown="span">A zigzag raster planned with `CartesianPipeline` (Descartes, then TrajOpt): five 50 cm strokes 5 cm apart, 35 cm above base_link, tool down, joined by linear step-overs, after a freespace approach from home. Path and glyphs are forward kinematics of the planned joint states: blue strokes, orange step-overs, the dashed approach is the TCP under joint-space interpolation (not a straight line). Glyphs: TCP z (tool axis, blue) and x (red) at every planned state; the strokes stay on the plane to within 1 mm. Reproduce: `pixi run docs-figures raster_toolpath`.</figcaption>
</figure>

`MotionProgram` builds a `CompositeInstruction` of `MoveInstruction`s; the planning calls accept
either. The [`command_language` reference](../api/command_language.md) shows the instruction
types.

## Frames and the TCP

A `MotionProgram` names its `tcp_frame` and `working_frame`, and optionally a `tcp_offset`; the
planner puts `tcp_frame` · `tcp_offset` on each Cartesian target, expressed in `working_frame`.
[Frames and poses](../concepts/frames.md) defines each frame with a figure and a worked check;
[TCP offsets](../api/environment.md#tcp-offsets) has the lookup rule of a named offset.
`Robot.fk` and `Robot.ik` take a link, not a named TCP: apply or strip the offset yourself (see
[Tool frames](kinematics.md#tool-frames)).

### Check a moving workpiece

A stationary laser still moves relative to a rotating pipe. At a radius of 100 mm,
a chuck speed of 1 rad/s gives a relative speed of 0.1 m/s. Recheck the original
request with `robot.check_goals(program, result)`. Use the same pipe frame and
laser focus offset for [`tcp_path`](../examples/tcp-path.md) and
[`check_timing`](../examples/check-timing.md) on `result.trajectory`.

A pin on the pipe can clear a fixed stop at −0.05 and +0.05 rad and hit it at
zero. `contacts_each` checks individual joint states. Use
[`contacts_along`](collision.md#find-contacts-between-waypoints) to inspect the
segments between them. The cast resolution matters on a rotating link.
Adding a stop changes the scene, so plan again before rechecking the goals.

Run this example with the installed package. The pin and stop have a combined
radius of 3 mm. At each adjacent sample their centres are about 5 mm apart.
The cast finds the contact on segment 5, counting from zero.

```python
import numpy as np

from tesseract_robotics.examples.pipe_cut_example import CHUCK_SPEED, build_cell
from tesseract_robotics.examples.pipe_cut_geometry import FOCAL_LENGTH, HALF_LENGTH, TUBE_RADIUS
from tesseract_robotics.planning import (
    JointRateLimits, JointTarget, MotionProgram, Pose, Robot, TaskComposer,
    TCPLimits, create_obstacle, sphere,
)
from tesseract_robotics.planning.collision import Metres
from tesseract_robotics.planning.path_contacts import Radians


def check_rotating_pipe() -> None:
    robot = Robot.build(build_cell())
    radius = Metres(0.0015)
    pin = Pose.from_xyz(0, HALF_LENGTH, TUBE_RADIUS)
    create_obstacle(robot, "pin", sphere(radius), pin, parent_link="pipe")
    stop = Pose(robot.env.getState().link_transforms["pin"])  # pin at zero chuck angle

    angles = np.linspace(Radians(-0.55), Radians(0.45), 11)
    robot.set_joints({"chuck": float(angles[0])})
    parked = robot.get_state().as_dict()
    names = robot.get_joint_names("cut")
    offset = Pose.from_xyz(0, 0, FOCAL_LENGTH)
    program = MotionProgram("cut", "tool0", "pipe", tcp_offset=offset).set_joint_names(names)
    for angle in angles:
        target = {**parked, "chuck": angle}
        program.move_to(JointTarget([target[name] for name in names]))

    result = TaskComposer.from_config(num_threads=1).plan(robot, program)
    assert result.successful, result.message
    robot.check_goals(program, result)
    path = robot.tcp_path(program, result.trajectory)
    assert len(path.points) == len(result)

    limits = {
        name: JointRateLimits("rad", cap["velocity"], cap["acceleration"])
        for name, cap in robot.get_joint_limits("cut").items()
    }
    frame = robot.get_manipulator_info("cut", "tool0", "pipe", tcp_offset=offset)
    tcp = TCPLimits(frame, speed_m_s=TUBE_RADIUS * CHUCK_SPEED, angular_speed_rad_s=CHUCK_SPEED)
    robot.check_timing(result.trajectory, limits, tcp=tcp)

    # Change the cell and inspect the old trajectory against the new stop.
    create_obstacle(robot, "stop", sphere(radius), stop)
    rows = robot.contacts_each(result.to_numpy(), joint_names=result[0].joint_names)
    assert not any(rows)
    report = robot.contacts_along(
        result.trajectory, max_revolute_step=Radians(0.01),
        max_prismatic_step=Metres(0.005), margin=Metres(0),
    )
    assert {hit.segment for hit in report.contacts} == {5}


check_rotating_pipe()
```

## Standard toolpaths

`tesseract_robotics.planning.toolpaths` has fixed, parametric toolpaths, so a new solver,
constraint or emitter is judged on the same path every time (#84). Each factory returns a
`list[Pose]` in the working frame; profiles and move types stay with the caller.

| Factory | Shape | Poses | Used by |
|---|---|---|---|
| `zigzag_square()` | 0.8 m × 0.8 m square outline (x 0.6 to 1.4 m, y −0.4 to 0.4 m, z = 0.4 m), then 11 zigzag lines at 0.08 m spacing, tool down | `OUTLINE_POSE_COUNT + 2 * ZIGZAG_LINE_COUNT` = 27 | the RAPID golden test (`tests/emitters/rapid/test_zigzag_square.py`) |
| `circle(radius_m, n_waypoints, center=, z_m=)` | horizontal circle, tool down, evenly spaced, counter-clockwise from `+X`, start not repeated | `n_waypoints` (≥ 3) | the Descartes pool measurements of #140 (84 to 419 waypoints on the IRB 2400) |

```python
from tesseract_robotics.planning import CartesianTarget, MotionProgram
from tesseract_robotics.planning.toolpaths import OUTLINE_POSE_COUNT, circle, zigzag_square

raster = MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link")
for i, pose in enumerate(zigzag_square()):
    raster.linear_to(CartesianTarget(pose, profile="OUTLINE" if i < OUTLINE_POSE_COUNT else "RASTER"))

contour = circle(0.25, 210, center=(0.8, 0.0), z_m=0.6)  # m
```

Every zigzag pose has `ZIGZAG_QUAT_XYZW = (0, 1, 0, 0)`: 180° about the working frame's y axis,
so the TCP z axis points along −z, into the workpiece. The IRB 2400 reaches every pose of the
default placement tool down. `tests/conftest.py` serves the zigzag square as the
`zigzag_square_poses` fixture.

## OMPL

OMPL samples joint space for a collision-free path. `plan_ompl` runs it in `FreespacePipeline`,
with `create_freespace_pipeline_profiles` (the OMPL settings below plus the
[TrajOpt defaults](#trajopt) for the smoothing step); `create_ompl_default_profiles` takes the
same OMPL arguments for `OMPLPipeline`.

| Argument | Default | Effect |
|---|---|---|
| `planning_time` | 10 s | wall-clock budget of all planners together |
| `num_planners` | `min(4, CPU count)` | parallel RRTConnect planners |
| `optimize` | `True` | keep solving until the budget, `max_solutions` or the [objective](#ompl-optimization-objectives) ends the loop; `False` returns the first path |
| `max_solutions` | 10 | solutions after which the loop ends |
| `planner_range` | 0: OMPL's estimate from the joint ranges | longest RRTConnect extension step, rad of joint-space norm |
| `simplify` (`create_ompl_default_profiles` only) | `False` | simplify the path after planning |

A state closer than 10 mm to an obstacle is invalid (`OMPL_CONTACT_MARGIN_M`). Any argument out
of range raises `InvalidProfileArgumentError`.

```python
from tesseract_robotics.planning import TaskComposer, plan_ompl
from tesseract_robotics.planning.profiles import create_freespace_pipeline_profiles

composer = TaskComposer.from_config()
profiles = create_freespace_pipeline_profiles(planning_time=5.0, num_planners=2, optimize=False)
result = plan_ompl(robot, program, profiles=profiles, composer=composer)
assert result.successful, result.message
```

`create_ompl_planner_configurators(planners=[...], num_planners=n, **fields)` builds the
planner list of a profile from any `OMPLPlannerType`: `SBL`, `EST`, `LBKPIECE1`, `BKPIECE1`,
`KPIECE1`, `BiTRRT`, `RRT`, `RRTConnect`, `RRTstar`, `TRRT`, `PRM`, `PRMstar`, `LazyPRMstar`,
`SPARS`; the [OMPL reference](../api/motion_planners_ompl.md) shows it on a profile.

### OMPL optimization objectives

With `optimize = True`, the OMPL planner re-solves until `planning_time` runs out,
`max_solutions` solutions exist, or the objective calls the best path good enough
(`objective.isSatisfied(cost)`). The default objective is joint-space path length with no
threshold, so the loop ends on time or count. A Python subclass of `OMPLRealVectorMoveProfile`
can supply its own objective by overriding `createOptimizationObjective(si, env, manip)`; the
planner calls it once per solve, and a cost threshold on the returned objective ends the loop as
soon as a path meets it (#362).

```python
from tesseract_robotics.motion_planners_ompl import (
    Cost,
    MaximizeMinClearanceObjective,
    MultiOptimizationObjective,
    OMPLRealVectorMoveProfile,
    PathLengthOptimizationObjective,
)


# rad/m: negative, so clearance lowers the cost; the example's CLEARANCE_WEIGHT,
# -(0.5 / 0.3 m) x 0.01 rad, its RRTConnect range.
CLEARANCE_WEIGHT = -0.5 / 0.3 * 0.01
# Objective cost, not a length: path length (rad) + CLEARANCE_WEIGHT x the sum over motions of
# each motion's minimum clearance (m). The example's COST_THRESHOLD, picked for its scene.
COST_THRESHOLD = 3.482


class LengthAndClearance(OMPLRealVectorMoveProfile):
    def __init__(self):
        super().__init__()
        self.clearance_distance = 0.3  # m; at 0 the clearance term prices nothing

    def createOptimizationObjective(self, si, env, manip):
        objective = MultiOptimizationObjective(si)
        objective.addObjective(PathLengthOptimizationObjective(si), 1.0)
        objective.addObjective(MaximizeMinClearanceObjective(si), CLEARANCE_WEIGHT)
        objective.setCostThreshold(Cost(COST_THRESHOLD))
        return objective
```

Register the instance under `OMPL_DEFAULT_NAMESPACE` like any OMPL profile.

| Type | Role |
|---|---|
| `SpaceInformation` | the problem's OMPL space information; opaque, the objectives are built on it |
| `Cost` | a cost value: `Cost(2.0)`, `.value()` |
| `OptimizationObjective` | base: `isSatisfied`, `setCostThreshold`, `getCostThreshold`, `getDescription` |
| `PathLengthOptimizationObjective` | joint-space path length, the default |
| `MaximizeMinClearanceObjective` | maximise the smallest clearance along the path |
| `MechanicalWorkOptimizationObjective` | mechanical work, plus a small path-length term |
| `MultiOptimizationObjective` | weighted sum: `addObjective(objective, weight)`; subclass it to override `isSatisfied(cost) -> bool`, which the planner calls with its own price of the path (a non-`bool` result raises `OMPLIsSatisfiedReturnTypeError`, a `TypeError`, from `solve`) |
| `StateCostIntegralObjective` | integral of a per-state cost; subclass it to price states in Python |

The override may return `None` for no objective; anything else that is not an
`OptimizationObjective` raises `OMPLObjectiveReturnTypeError` from `solve`, and a Python error
raised in it propagates from `solve` as itself. Of the objectives,
`StateCostIntegralObjective` (`stateCost`) and `MultiOptimizationObjective` (`isSatisfied`) can be
subclassed in Python; the planner calls either override on its thread with the GIL taken, and a
Python error in it propagates from `solve`. The clearance example's `FirstPathThreshold` sets its
threshold from the first cost the planner judges ([OMPL examples](../examples/ompl.md)).

| Raised | When |
|---|---|
| `OMPLIsSatisfiedReturnTypeError` (a `TypeError`), from `solve` | an `isSatisfied` override returned something other than a `bool` |

!!! note "Who calls `isSatisfied`, and with what"
    OMPL calls it on the planner's thread with the cost of each path a planner files as a
    solution (since OMPL 2.0.2; 1.7.0 did not), then the optimize loop calls it once per solve with
    its price of the best exact path. So one solve of N RRTConnect planners makes up to N + 1
    calls, and the first cost judged need not be the best. BIT\*, AIT\* and EIT\* also call it
    while they search, first with `+inf`, before they hold a path; each call from Python is one GIL
    round-trip (`test_plans_six_cube_sweep` records their verdicts).

The planner reports, per planned segment, which criterion the returned solution meets and,
separately, whether its solve reached `planning_time`. The message holds one entry per segment,
`<TOKEN> deadline_reached=<true|false>`. `parse_segment_terminations(response.message)`
(`tesseract_robotics.motion_planners_ompl.termination`) returns one
`SegmentTermination(reason, deadline_reached)` per segment of a successful solve, and
`parse_termination_reasons` the reasons alone. Both raise a named error on a failed solve's
message and on each malformed part of an entry (`SegmentTermination.build`).

The reason is the strongest criterion the returned exact solution meets, in the order
`OBJECTIVE_SATISFIED` (the objective's own threshold), `COST_THRESHOLD`
(`solver_config.cost_threshold`), `COST_CONVERGED` (`cost_convergence`), `MAX_SOLUTIONS`, whether
or not the solve ran to the deadline; `TIME_LIMIT` when none holds. Only an exact solution meets
a criterion. `MAX_SOLUTIONS` is reported only when the loop stopped on the count between solves:
an anytime planner (AIT\*, EIT\*) solves once and files each improvement as a solution, so it can
hold `max_solutions` solutions when the deadline ends it, and with no other criterion set that
reports `TIME_LIMIT deadline_reached=true` (`test_solve_run_to_deadline_reports_time_limit`).
`deadline_reached=true` means the segment's `planning_time` budget had run out when its solve
ended: the last solve ran to the deadline, or pricing its path used up the rest.
`deadline_reached=false` means the solve ended with budget left. `TIME_LIMIT` always carries
`deadline_reached=true`; a met criterion can carry either. `SegmentTermination.build`, and both
parsers through it, refuse a `TIME_LIMIT deadline_reached=false` entry with
`TimeLimitWithoutDeadlineError`. `cost_convergence` is also fed every
solution an anytime planner (RRTstar, BIT\*, AIT\*, EIT\*) reports during its solve, so
convergence can end that solve early (`test_cost_convergence_ends_eit_solve`).

Measured on `freespace_clearance_objective_example.py` (the KUKA IIWA sweeps joint_a1
from -1.2 to 1.2 rad through six rotated cubes; `FreespaceIfoptOMPLOutputPipeline`, the report's copy of
`FreespaceIfoptPipeline` that also keeps OMPL's program; two RRTConnect
planners, no solution-count exit, `planning_time = 10`, the profile helpers' default;
osx-arm64, OMPL 1.7.0, one run of 10 seeds, all three cases at the helpers' 10 mm OMPL collision margin,
[per-seed table](../examples/ompl.md#per-seed); timings are load-sensitive, load rose from 100
to 293 during the run): the default objective reported `TIME_LIMIT` on all 10 seeds after
10.61 to 13.12 s of OMPL, 12.57 to 18.53 s end to end. The `threshold` case, path length plus a
clearance term with a cost threshold of 3.482 rad, reported `OBJECTIVE_SATISFIED` on all 10 after
0.13 to 1.60 s of OMPL, 1.81 to 6.33 s end to end, at costs of 3.1945 to 3.4794 rad. That is one
run, not a bound: a rerun the same day missed once in 10 (seed 5, `TIME_LIMIT`). The
`convergence` case, `OMPLCostConvergence()`'s defaults, reported `COST_CONVERGED` on all 10 after
0.05 to 0.22 s. How the fixed threshold was picked, how often runs at it miss it, and why the example
as shipped takes that case's threshold from its first path are on
[the example's page](../examples/ompl.md#ending-the-optimize-loop-on-cost).
On the sphere sweep of `freespace_hybrid_example.py`,
`tests/tesseract_motion_planners/test_ompl_objective.py` asserts
that an infinite threshold returns in under 2 s at `planning_time = 10.0`.

!!! warning "Clearance is reported only with `clearance_distance > 0`"
    The state validator's `clearance()` is computed when the move profile's
    `clearance_distance` (m) is above 0: a state's smallest distance past the collision margin,
    capped at `clearance_distance`. At the default, 0, every state reports 0 and
    `MaximizeMinClearanceObjective` adds a constant, so a clearance-weighted objective optimizes
    path length alone. At solve, a negative or non-finite value raises
    `ClearanceDistanceOutOfRangeError`, and a value above 0 with a `collision_check_config.type`
    other than `DISCRETE` or `LVS_DISCRETE` raises `ClearanceCollisionTypeError`. Inside a `MultiOptimizationObjective` the term is not a
    max-min: each motion contributes its minimum and the sum runs over the path. RRTConnect
    searches without the objective; the term decides when the loop stops and which of the paths
    found comes back, the cheapest (OMPL 1.7.0 returned the shortest).

#### A per-state cost in Python

`StateCostIntegralObjective` prices each state with `stateCost` and integrates the cost
along each motion: the mean of the two end states' costs times the motion's length, or the
sum over `validSegmentCount` sub-motions with `enable_motion_cost_interpolation=True`.
Without an override every state costs 1, so the integral is path length. Override
`stateCost(self, values) -> float` to price states in Python. `values` is a copy of the
state's joint positions (rad, or m for a prismatic joint, in the group's joint order).
Use it to price what the state validator does not report; clearance it reports itself once
`clearance_distance > 0` (above).

```python
from tesseract_robotics.motion_planners_ompl import (
    Cost,
    OMPLRealVectorMoveProfile,
    StateCostIntegralObjective,
)


class AvoidJointA1Extremes(StateCostIntegralObjective):
    def stateCost(self, values):
        return 1.0 + values[0] ** 2  # values[0]: joint_a1 (rad)


class Profile(OMPLRealVectorMoveProfile):
    def createOptimizationObjective(self, si, env, manip):
        objective = AvoidJointA1Extremes(si)
        objective.setCostThreshold(Cost(6.0))
        return objective
```

Only the optimize loop prices paths: with `optimize = False` the planner builds no objective,
so `stateCost` is never called.

| Raised | When |
|---|---|
| `OMPLStateCostError` (a `TypeError`), from `solve` | `stateCost` returned something other than a `float` (a numpy float qualifies) |
| `OMPLStateSpaceTypeError` (a `TypeError`), building the subclass | the planning space is not a `RealVectorStateSpace` |
| the override's own exception, from `solve` | `stateCost` raised, on the thread that called `solve` or on a planner thread (see the note below) |

`scripts/bench_state_cost.py` measures what the Python calls cost: one RRTConnect planner on
seed 1 on the sphere sweep, an infinite cost threshold so the loop prices the first path once,
motion-cost interpolation on, a C++ arm against a Python `stateCost` arm, each in its own
processes. Run it on your machine; the figures depend on the hardware and the scene.

!!! note "Each call takes the GIL"
    `solve` releases the GIL and every `stateCost` call takes it back. Parallel planners
    that price states serialise on the GIL while they do, and a slow `stateCost` slows
    every planner thread.

!!! note "Optimizing planners: a raising `stateCost` is raised from `solve`"
    RRTConnect never prices states itself. tesseract's optimize loop does, on the thread
    that called `solve`, so a Python error reaches the caller. An optimizing planner such
    as RRT\* prices states inside its own solve, on its planner thread. There the first
    error stops every planner, and `solve` raises it once all planners have joined; an
    error another planner raises after it is dropped. The process plans on afterwards:
    `test_raising_state_cost_on_rrtstar`
    (`tests/tesseract_motion_planners/test_ompl_termination.py`) checks this with two RRT\*
    planners, for a raising override and for a non-float return (`OMPLStateCostError`).

## TrajOpt

TrajOpt optimizes the whole trajectory by sequential convex optimization: it linearizes the
costs and constraints around the current trajectory, solves a QP inside a trust region, and
repeats until it converges. It finds a local optimum near its seed. Two profiles configure it,
both in the `TrajOptMotionPlannerTask` namespace: the **move profile**
(`TrajOptDefaultMoveProfile`, per waypoint: how a target is held) and the **composite profile**
(`TrajOptDefaultCompositeProfile`, over the trajectory: collision and smoothing).
`create_trajopt_default_profiles()` sets them from the C++ examples:

| Setting | Default profiles |
|---|---|
| Joint and Cartesian targets | constraints (`joint_constraint_config`, `cartesian_constraint_config`); the cost forms are off |
| Collision constraint | margin 0 m, buffer 5 mm, coefficient 10 |
| Collision cost | margin 5 mm, buffer 10 mm, coefficient 50 |
| Collision evaluator | `LVS_CONTINUOUS`, `longest_valid_segment_length` 0.1 (joint-space norm) |
| Smoothing | `smooth_velocities`, `smooth_accelerations` and `smooth_jerks` stay at the C++ default (`True`); the Ifopt helper, `create_trajopt_ifopt_default_profiles`, sets all three to `False` |

```python
from tesseract_robotics.planning.profiles import create_trajopt_profile_pair

composite, move = create_trajopt_profile_pair()
composite.collision_cost_config.contact_manager_config.default_margin = 0.025  # m
```

### Collision configuration

The **margin** is the clearance a collision term drives toward; it lives in
`contact_manager_config.default_margin`, which `TrajOptCollisionConfig`'s first argument sets.
`collision_margin_buffer` only widens the distance within which contacts are collected and adds
no error, so it cannot stand in for the margin. [Distance, margin and
penetration](collision.md#distance-margin-and-penetration) shows what a check reports inside and
outside the margin.

```python
from tesseract_robotics.trajopt_ifopt import TrajOptCollisionConfig
from tesseract_robotics.collision import CollisionEvaluatorType

collision_config = TrajOptCollisionConfig(0.025, 20.0)  # margin (m), coefficient
collision_config.collision_margin_buffer = 0.005  # m: collect contacts 5 mm past the margin
collision_config.collision_check_config.type = CollisionEvaluatorType.LVS_DISCRETE
collision_config.collision_check_config.longest_valid_segment_length = 0.05  # LVS step
```

`TrajOptCollisionConfig` lives in `trajopt_ifopt` and is shared by both TrajOpt planners. A
default-constructed config has no margin (`default_margin` is `None`): the term then engages
only at contact, TrajOpt settles paths on the obstacle's surface, and the pipeline's contact
check can reject them. `DISCRETE` checks the waypoints only. Interpolated states and
casts can reveal contacts between waypoints, but [a rotating link can leave the cast](collision.md#when-a-cast-misses-a-rotating-link).
Record the evaluator and joint-space resolution used for each check.

### Costs vs constraints (soft vs hard)

| Kind | The solver | Use for |
|---|---|---|
| Cost | minimises its weighted error; it may stay nonzero | preferences: clearance beyond the minimum, smoothness, a preferred pose |
| Constraint | drives its error to zero at the evaluated points, raising its penalty until it does or the solve stops | requirements: a target pose, a minimum clearance, an orientation |

The default profiles use both for collision: a cost with a 5 mm margin pushes the path clear,
and a constraint at 0 m forbids penetration at the checked states. Without the cost, TrajOpt
converged onto the zero-distance boundary and the pipeline's contact check rejected the path
whenever the solver's residual came out negative (#103).

```python
from tesseract_robotics.collision import CollisionEvaluatorType
from tesseract_robotics.motion_planners_trajopt import (
    TrajOptDefaultCompositeProfile,
    TrajOptDefaultMoveProfile,
)

composite = TrajOptDefaultCompositeProfile()
composite.collision_cost_config.enabled = True
composite.collision_cost_config.contact_manager_config.default_margin = 0.025  # m
composite.collision_cost_config.collision_coeff_data.setDefaultCollisionCoeff(20.0)
composite.collision_cost_config.collision_check_config.type = CollisionEvaluatorType.DISCRETE
composite.collision_constraint_config.enabled = True
composite.collision_constraint_config.contact_manager_config.default_margin = 0.01  # m
composite.collision_constraint_config.collision_check_config.type = CollisionEvaluatorType.DISCRETE

move = TrajOptDefaultMoveProfile()
move.cartesian_cost_config.enabled = True  # try to reach the pose ...
move.cartesian_cost_config.coeff = [10, 10, 10, 5, 5, 5]  # x, y, z, rx, ry, rz
move.cartesian_constraint_config.enabled = False  # ... instead of having to
```

A `coeff` weights each axis' error, `[x, y, z, rx, ry, rz]` for a Cartesian term and one per
joint for a joint term; a zero frees that axis. Start with costs, check the solution, and add
constraints one at a time: a set of constraints with no common solution ends the solve at
`OPT_PENALTY_ITERATION_LIMIT`.

### Orientation and joint constraints

The `UPRIGHT` profile holds the tool's orientation and leaves its position free (Cartesian
constraint `coeff = [0, 0, 0, 1, 1, 1]`, as the C++ glass upright example); a program uses it by
naming it:

```python
from tesseract_robotics.planning import StateTarget, plan_freespace
from tesseract_robotics.planning.profiles import create_trajopt_upright_profiles

names = robot.get_joint_names("manipulator")
upright = (
    MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link", profile="UPRIGHT")
    .set_joint_names(names)
    .linear_to(StateTarget(np.zeros(6), names=names))
    .linear_to(StateTarget(np.array([0.4, 0.0, 0.0, 0.0, 0.0, 0.0]), names=names))  # rad
)
result = plan_freespace(robot, upright, profiles=create_trajopt_upright_profiles(), composer=composer)
assert result.successful, result.message
```

A joint term weights joints the same way. `joint_cost_config` is disabled by default and the joint
constraint is the default, so enable the cost and set the weights:

```python
move.joint_cost_config.enabled = True
move.joint_cost_config.coeff = [100, 1, 1, 1, 1, 1]
```

The first joint's deviation from a joint target now weighs a hundred times that of the others. The
[glass upright example](../examples/planning.md#glass-upright-orientation-constraint) runs
the full scene.

## Descartes

Descartes samples the IK solutions of every Cartesian waypoint, links the solutions of
consecutive waypoints into a ladder graph, and returns the cheapest path through it (joint-space
distance by default). It follows the poses exactly or fails; it does not smooth. Use it for dense
toolpaths (welding, painting, machining), alone (`plan_cartesian`) or as the seed of TrajOpt
(`CartesianPipeline`, the raster pipelines).

| `create_descartes_default_profiles` argument | Default | Effect |
|---|---|---|
| `enable_collision` | on | reject waypoint solutions in collision |
| `enable_edge_collision` | off | also check the motion between solutions; slower |
| `num_threads` | CPU count | threads of the ladder-graph solver |
| `sample_axis`, `sample_resolution`, `sample_min`, `sample_max` | target fixed; once one is set, the library's −π to π/2 in π/2 steps | sample the target's rotation about a tool axis (rad), for axis-symmetric tools; set `sample_max` with the resolution |
| `ik_solver` | the group's | IK solver used for sampling, such as `"OPWInvKin"` |
| `use_redundant_joint_solutions` | off | also sample joint-redundant solutions (wrist flips) |
| `move_profile` | none | a whole `DescartesDefaultMoveProfileD` / `F`; excludes the arguments above |

```python
from tesseract_robotics.planning.profiles import create_descartes_default_profiles

profiles = create_descartes_default_profiles(
    enable_collision=True,
    enable_edge_collision=False,
    num_threads=1,
)
result = plan_cartesian(robot, cartesian_program, profiles=profiles, composer=composer)
assert result.successful, result.message
```

!!! note "Two scalar types"
    `plan_cartesian`'s `DescartesDPipeline` runs Descartes on `double` states and reads the `D`
    profiles; `CartesianPipeline`, `DescartesFPipeline` and every raster pipeline run it on
    `float` states and read the `F` ones. The helpers register both, and `TaskComposer.plan`
    raises `ProfileTypeMismatchError` if a pipeline would find only the other type (see the
    [Descartes API page](../api/motion_planners_descartes.md#scalar-types-d-and-f)).

### Custom edge and state evaluators in Python

To change which IK branch Descartes picks (penalise wrist flips, weight joints, score edges with
an external signal), subclass the evaluator interfaces in Python:

| Class | Override | When it runs |
|-------|----------|--------------|
| `DescartesWaypointSamplerD` | `sample() -> list[DescartesStateSampleD]` | generating IK candidates for a waypoint |
| `DescartesEdgeEvaluatorD` | `evaluate(start, end) -> (valid, cost)` | an edge between two graph states |
| `DescartesStateEvaluatorD` | `evaluate(state) -> (valid, cost)` | a per-state cost |

Each has an `F` twin (`DescartesEdgeEvaluatorF`, …) on `float32` states; use the type of the
pipeline you plan with. `start` and `end` are `DescartesStateD` objects whose `.values` is a 1-D
numpy array of joint positions in the group's order. A subclass of `DescartesMoveProfileD`
returns your objects from its three factory methods and delegates the others to a
`DescartesDefaultMoveProfileD`:

```python
import numpy as np
from tesseract_robotics.motion_planners_descartes import (
    DescartesDefaultMoveProfileD,
    DescartesEdgeEvaluatorD,
    DescartesMoveProfileD,
)

class WristFlipPenaltyEvaluator(DescartesEdgeEvaluatorD):
    """Cost = L2 joint delta; reject a wrist swing over 90 degrees."""

    def evaluate(self, start, end):
        delta = end.values - start.values
        cost = float(np.linalg.norm(delta))
        if abs(delta[-1]) > np.pi / 2:   # wrist joint flip
            return (False, cost)         # reject this edge
        return (True, cost)


class MyMoveProfile(DescartesMoveProfileD):
    def __init__(self):
        super().__init__()
        self._inner = DescartesDefaultMoveProfileD()
        # One evaluator instance for every edge evaluation
        self._edge_evaluator = WristFlipPenaltyEvaluator()

    def createWaypointSampler(self, move_instruction, composite_manip_info, env):
        return self._inner.createWaypointSampler(move_instruction, composite_manip_info, env)

    def createEdgeEvaluator(self, move_instruction, composite_manip_info, env):
        return self._edge_evaluator

    def createStateEvaluator(self, move_instruction, composite_manip_info, env):
        return self._inner.createStateEvaluator(move_instruction, composite_manip_info, env)
```

Register it in a `ProfileDictionary` yourself, under the namespace and the profile name the
instructions carry; `create_descartes_default_profiles(move_profile=...)` refuses a subclass,
because its hooks have no twin of the other scalar type.

```python
from tesseract_robotics.command_language import ProfileDictionary

profiles = ProfileDictionary()
profiles.addProfile("DescartesMotionPlannerTask", "MY_PROFILE", MyMoveProfile())
```

An edge evaluator is also how to keep one IK branch across a raster program: the raster pipeline
does not backtrack when a later transition fails, so the branch has to be chosen during the
Descartes search.

!!! warning "Threading and the GIL"
    Each call into Python takes the GIL, so with `num_threads > 1` the Python evaluators run
    one at a time; only the C++ IK sampling runs in parallel. Keep `evaluate` small (numpy
    operations, no allocations). On macOS a wheel installed into a conda or pixi environment
    brings a second OpenMP runtime, and the ladder solver segfaults above one thread
    ([macOS wheel gotchas](../developer/macos-wheels.md)).

### Setup cost with vertex collision

With vertex collision on, a Descartes solve is dominated by setup, not search. Building each
waypoint's sampler constructs a `DescartesCollision`, which clones the environment's Bullet
contact manager, and a Bullet clone rebuilds and zero-fills its pool allocators. A `sample`
profile of `DescartesMotionPlannerD.solve` on a 419-waypoint contour (`abb_irb2400`, redundant
solutions on) puts about 97 % of the solve there, serially on the calling thread, before the
parallel ladder build starts. Source: [#140](https://github.com/tesseract-robotics/tesseract_nanobind/issues/140) (0.35.0.7, macOS arm64; the issue does not record
the chip):

| Vertex collision | Threads | Wall | CPU / wall |
|---|---|---|---|
| on | 1 | 435.4 ms | 1.00 |
| on | 8 | 432.3 ms | 1.02 |
| off | 1 | 2.7 ms | 1.00 |
| off | 8 | 1.9 ms | 1.78 |

So `num_threads` changes nothing measurable while vertex collision is on. Turning vertex
collision off needs `allow_collision = True` as well, or the planner refuses for want of a
checker, and collisions must then be checked elsewhere, such as by the pipeline's
`DiscreteContactCheckTask`.

Smaller Bullet pools cut the clone cost. They are sized by default for a physics world (4096
persistent manifolds, 4096 collision algorithms; about 7 MiB per clone), and the Bullet plugins
read both sizes from the contact-manager plugin YAML your SRDF points to:

```yaml
contact_manager_plugins:
  discrete_plugins:
    default: BulletDiscreteBVHManager
    plugins:
      BulletDiscreteBVHManager:
        class: BulletDiscreteBVHManagerFactory
        config:
          max_persistent_manifold_pool_size: 16
          max_collision_algorithm_pool_size: 16
```

Pool size is capacity, not semantics: the contacts are the same
(`tests/tesseract_collision/test_bullet_pool_config.py`). Measured in
[#140](https://github.com/tesseract-robotics/tesseract_nanobind/issues/140) (0.35.0.7, macOS arm64; the issue does not record the chip):

| Scene | Planner | Default pools (4096/4096) | 16/16 pools | Output |
|---|---|---|---|---|
| free space, 419 wp | Descartes | 413 ms, +2922 MiB peak RSS | 17.8 ms, +30 MiB | identical joints |
| `docs/assets/sample.ply` octree (333 boxes), tool 5 cm above, 210 wp | Descartes | 247 ms | 43 ms | identical joints |
| same scan at 1 cm (4021 boxes), edge collision on | Descartes | 6.6 s | 5.6 s | identical joints |
| BasicCartesianExample, C++ example's octomap | TrajOpt | 60 ms, +404 MiB | 38 ms, +8 MiB | both plan |

The per-waypoint clones are upstream's: TrajOpt's are tesseract-robotics/trajopt#625 (fix in
tesseract_planning#789); Descartes's have no upstream issue yet.

## When a plan fails

A planner that ran and found no solution returns `successful=False`, and `result.message` names
the task that failed, `"<task>: <message>"`. A configuration error (an unknown pipeline, profiles
of the wrong type, an empty program) raises instead; the
[task composer page](task-composer.md#what-goes-wrong) lists those. The messages below were
recorded on the IRB2400:

| `result.message` | Cause | Fix |
|---|---|---|
| `DescartesMotionPlannerTask: Failed to build graph` | a Cartesian waypoint has no valid IK solution: out of reach, every solution in collision, or no edge to the next waypoint | check the pose and the TCP ([Frames and the TCP](#frames-and-the-tcp)); sample the tool axis (`sample_axis`) |
| `TrajOptMotionPlannerTask: Failed to find valid solution: OPT_PENALTY_ITERATION_LIMIT` | the constraints cannot all hold near the seed: a target out of reach or in collision, or an obstacle the straight seed cannot be pushed around | check the targets; plan around obstacles with `plan_ompl` |
| `OMPLMotionPlannerTask: Failed to find valid solution: Exceeded allowed time` | no path within `planning_time`, or the start or goal is in collision (the log then reads `Goal state is in collision` with the link pair) | check the start and goal states; raise `planning_time` |
| `DiscreteContactCheckTask: Contact(s) found:`, a `Format:` header, then one line per contact, `Step <n>: [link_a, link_b] @ <distance m>` (negative is penetration) | the planned path is within the contact check's margin at the listed step | widen TrajOpt's collision cost margin; check the motion between waypoints with an LVS evaluator |

Check the start and goal states for contacts before you change planners:

```python
joint_names = robot.get_joint_names("manipulator")
for name, joints in {"start": np.zeros(6), "goal": np.full(6, 0.2)}.items():  # rad
    for contact in robot.contacts(joints, joint_names):
        print(f"{name}: {contact.link_a} <-> {contact.link_b} at {contact.distance:.4f} m")
```

`result.task_infos` holds every node that ran, with its `status_message` and `elapsed_time`;
the [annotated pipeline graph](task-composer.md#debugging-a-failed-plan) shows which node
stopped the run.

## Next steps

- [Task composer](task-composer.md): pipelines, profiles, custom graphs.
- [Low-level SQP](low-level-sqp.md): build and step the optimization problem yourself.
- [Planning examples](../examples/planning.md): runnable scenes for each planner.
