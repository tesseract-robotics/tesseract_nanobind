"""
Task Composer helpers for high-level planning pipelines.

Wraps the TaskComposer system with a simpler interface that handles
all the AnyPoly wrapping and boilerplate.

Example:
    from tesseract_robotics.planning import Robot, MotionProgram, TaskComposer

    robot = Robot.from_tesseract_support("abb_irb2400")
    program = MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link").move_to(...)

    composer = TaskComposer.from_config()
    result = composer.plan(robot, program, pipeline="TrajOptPipeline")

    if result.successful:
        for waypoint in result.trajectory:
            print(waypoint)
"""

from __future__ import annotations

import copy
import threading
from collections.abc import Generator, Iterable, Iterator, Sequence
from contextlib import contextmanager
from dataclasses import dataclass, field
from datetime import timedelta
from pathlib import Path
from typing import TYPE_CHECKING, Final

import numpy as np
from loguru import logger
from numpy.typing import NDArray

if TYPE_CHECKING:
    from tesseract_robotics.planning.core import Robot

import tesseract_robotics.planning.errors as errors
from tesseract_robotics.command_language import (
    CompositeInstruction,
    ProfileDictionary,
)
from tesseract_robotics.common import (
    GeneralResourceLocator,
)
from tesseract_robotics.motion_planners import assignCurrentStateAsSeed
from tesseract_robotics.motion_planners_ompl import isObjectiveCallbackFor
from tesseract_robotics.planning._composite_clock import (
    CompositeClock,
    CompositeClockError,
    composite_moves,
    elapsed_times,
)
from tesseract_robotics.planning._goal_request import (
    GoalRequest,
    PlanningScene,
    check_move_profile_names,
)
from tesseract_robotics.planning._goals import capture_tools
from tesseract_robotics.planning._joint_vectors import joint_order, joint_vector
from tesseract_robotics.planning._trajectory_time import Seconds
from tesseract_robotics.planning.errors import (
    ConflictingExecutorError,
    DuplicateJointError,
    GoalValidationError,
    InvalidThreadCountError,
    JointCountMismatchError,
    JointNamesRequiredError,
    JointNamesTypeError,
    NonFiniteJointValueError,
    PipelineLayoutError,
    PipelineWarmupError,
    UnknownPipelineError,
    UnsupportedTrajectoryWaypointError,
)
from tesseract_robotics.planning.profile_types import (
    PlannerLayout,
    check_descartes_profile_types,
    planner_layout,
)
from tesseract_robotics.planning.profiles.pipelines import default_profiles_for
from tesseract_robotics.planning.program import MotionProgram
from tesseract_robotics.task_composer import (
    AnyPoly_as_CompositeInstruction,
    AnyPoly_wrap_CompositeInstruction,
    AnyPoly_wrap_EnvironmentConst,
    AnyPoly_wrap_ProfileDictionary,
    TaskComposerDataStorage,
    TaskComposerExecutor,
    TaskComposerFuture,
    TaskComposerNodeInfo,
    TaskComposerPluginError,
    TaskComposerPluginFactory,
    TaskflowTaskComposerExecutor,
)


@dataclass
class TrajectoryPoint:
    """
    Single point in a planned trajectory.

    Attributes:
        joint_names: Names of joints
        positions: Joint positions (rad for revolute joints, m for prismatic joints)
        velocities: Optional joint velocities (rad/s or m/s)
        accelerations: Optional joint accelerations (rad/s² or m/s²)
        time: Seconds from the start, or None for a position-only state with no timestamp.
    """

    joint_names: list[str]
    positions: NDArray[np.float64]
    velocities: NDArray[np.float64] | None = None
    accelerations: NDArray[np.float64] | None = None
    time: float | None = None

    def as_dict(self) -> dict[str, float]:
        """Return positions as {name: position} dictionary."""
        return dict(zip(self.joint_names, self.positions, strict=True))

    def __repr__(self) -> str:
        pos_str = ", ".join(f"{p:.4f}" for p in self.positions)
        time_str = f", time={self.time:.3f}" if self.time is not None else ""
        return f"TrajectoryPoint([{pos_str}]{time_str})"


def _derivative(
    values: NDArray[np.float64], field: str, names: list[str]
) -> NDArray[np.float64] | None:
    """A native empty vector means no derivative was supplied."""
    return joint_vector(values, field, names) if values.size else None


@dataclass
class PlanningResult:
    """
    Result from a planning operation.

    Attributes:
        successful: Whether planning succeeded
        message: Status or error message
        trajectory: List of trajectory points (if successful)
        raw_results: Raw CompositeInstruction output
        task_infos: The run's node infos (name, status_message, elapsed_time, ...), one per
            node that ran, in no particular order. A rejected goal retains the diagnostics
            without each node's stored payloads. Empty if the pipeline never ran.
        data_storage: The run's data storage, including each nested pipeline's own storage
            under its uuid. Absent for an unstarted run or a rejected goal.
    """

    successful: bool
    message: str = ""
    trajectory: list[TrajectoryPoint] = field(default_factory=list)
    raw_results: CompositeInstruction | None = None
    task_infos: list[TaskComposerNodeInfo] = field(default_factory=list)
    data_storage: TaskComposerDataStorage | None = None
    _goals: GoalRequest | None = field(default=None, init=False, repr=False, compare=False)

    def __bool__(self) -> bool:
        """Allow `if result:` checks."""
        return self.successful

    def __len__(self) -> int:
        """Return number of waypoints in trajectory."""
        return len(self.trajectory)

    def __iter__(self) -> Iterator[TrajectoryPoint]:
        """Iterate over trajectory points."""
        return iter(self.trajectory)

    def __getitem__(self, idx: int) -> TrajectoryPoint:
        """Get trajectory point by index."""
        return self.trajectory[idx]

    def to_numpy(self) -> NDArray[np.float64]:
        """
        Return joint positions in the first point's joint order.

        Returns:
            Array of shape (N, num_joints) with joint positions; shape (0, 0) for an empty
            trajectory, which does not know its joint count.

        Raises:
            JointNotFoundError: A later point introduces a different joint.
            JointCountMismatchError: A later point omits a joint.
        """
        if not self.trajectory:
            return np.empty((0, 0))
        first = self.trajectory[0].joint_names
        rows = []
        for point in self.trajectory:
            names, columns = joint_order(point.joint_names, first)
            rows.append(joint_vector(point.positions, "positions", names, columns))
        return np.array(rows)


# What a pipeline's ErrorTask, the pipeline node, and every composite a failure propagates
# through report: "Error (Abort Triggered)" after a node took its failure branch, "Aborted" after a
# node threw. The node that actually failed carries its own, specific message.
ABORT_PROPAGATION_MESSAGES: Final = frozenset({"Error (Abort Triggered)", "Aborted"})
# TaskComposerNodeInfo.status_code of a node that failed: 0 took its failure branch, -1 threw.
FAILED_STATUS_CODES: Final = frozenset({0, -1})


def _failure_message(
    infos: Iterable[TaskComposerNodeInfo], aborting: TaskComposerNodeInfo | None = None
) -> str:
    """Name the node that failed, not the ErrorTask a pipeline routes every failure into.

    When a node fails, the pipeline triggers an abort, and its ErrorTask, the pipeline itself and each
    composite on the way up all report "Error (Abort Triggered)" (or "Aborted" when the node threw). The informative message — a planner
    that ran out of iterations, a contact check that found a collision — is on the node that failed.
    Reporting the aborting node alone returned "ErrorTask: Error (Abort Triggered)" for a TrajOpt
    solve that had ended at OPT_SCO_ITERATION_LIMIT.

    Args:
        infos: The failed run's `TaskComposerNodeInfo` objects (`name`, `status_code`,
            `status_message`).
        aborting: The aborting node's info, `getInfo(getAbortingNode())` (`None` when no node
            aborted), reported when no node carries a specific message.

    Returns:
        `"<node>: <message>"` for every failed node with a specific message, sorted by node and
        joined with `"; "`; else the aborting node's message; else `"Planning failed"`.
    """
    specific = sorted(
        f"{info.name}: {info.status_message}"
        for info in infos
        if info.status_code in FAILED_STATUS_CODES
        and info.status_message
        and info.status_message not in ABORT_PROPAGATION_MESSAGES
    )
    if specific:
        return "; ".join(specific)
    if aborting is not None and aborting.status_message:
        return f"{aborting.name}: {aborting.status_message}"
    return "Planning failed"


# Pipelines the `plan_*` conveniences run when none is named.
DEFAULT_FREESPACE_PIPELINE: Final = "TrajOptPipeline"
DEFAULT_OMPL_PIPELINE: Final = "FreespacePipeline"
DEFAULT_CARTESIAN_PIPELINE: Final = "DescartesDPipeline"

# Pipelines `warmup()` loads when none are named: the ones the `plan_*` conveniences and the
# IFOPT variants run.
DEFAULT_WARMUP_PIPELINES: Final = (
    "TrajOptPipeline",
    "TrajOptIfoptPipeline",
    "FreespacePipeline",
    "FreespaceIfoptPipeline",
    "CartesianPipeline",
    "OMPLPipeline",
)

# Name of the executor plugin the factory builds when no thread count is given.
EXECUTOR_PLUGIN_NAME: Final = "TaskflowExecutor"

# A pool-wide wait would also block on unrelated work. Bound the delay before noticing
# another completion to one millisecond without spinning or holding the GIL between scans.
_RESCAN_INTERVAL: Final = timedelta(milliseconds=1)


@dataclass(slots=True)
class _PendingPlan:
    """Keep each future together with the unseeded request it must satisfy."""

    future: TaskComposerFuture
    output_key: str
    original: CompositeInstruction
    scene: PlanningScene
    profiles: ProfileDictionary
    layout: PlannerLayout


def _ready_index(running: dict[int, _PendingPlan]) -> int:
    """Make room for another request even if the oldest request is still solving."""
    oldest = next(iter(running.values())).future
    while True:
        for index, pending in running.items():
            if pending.future.ready():
                return index
        oldest.waitFor(_RESCAN_INTERVAL)


@contextmanager
def _at_program(index: int) -> Generator[None, None, None]:
    """Keep the original exception type, message and traceback for callers of plan()."""
    try:
        yield
    except Exception as error:
        error.add_note(f"programs[{index}]")
        raise


class TaskComposer:
    """
    High-level interface for task composer planning pipelines.

    Wraps the TaskComposerPluginFactory and handles all the AnyPoly
    boilerplate for setting up and running planning tasks.

    Available Pipelines (the full registry: `get_available_pipelines()`):
        FreespacePipeline: OMPL + TrajOpt smoothing + time param (recommended)
        CartesianPipeline: Cartesian path with TrajOpt
        OMPLPipeline: OMPL sampling-based planning only
        TrajOptPipeline: TrajOpt optimization only
        DescartesDPipeline: Descartes graph search, double precision
            (DescartesFPipeline in float; the *NPC variants skip the
            post-plan contact check)

    Error model: a configuration or programming error (unknown pipeline, profiles of the
    wrong type, a malformed program) raises; a planner that ran and found no solution returns
    a `PlanningResult` with `successful=False` and the failing node's message.

    Example:
        ```python
        composer = TaskComposer.from_config()

        # Plan with TrajOpt (optimization-based)
        result = composer.plan_freespace(robot, program)

        # Plan with OMPL + TrajOpt smoothing (sampling-based: RRT, RRT*, PRM, etc.)
        result = composer.plan_ompl(robot, program)

        # Plan Cartesian path
        result = composer.plan_cartesian(robot, program)

        # Or specify pipeline directly
        result = composer.plan(robot, program, pipeline="TrajOptPipeline")
        ```
    """

    def __init__(
        self,
        factory: TaskComposerPluginFactory,
        locator: GeneralResourceLocator | None = None,
        num_threads: int | None = None,
        executor: TaskComposerExecutor | None = None,
    ):
        """
        Initialize TaskComposer.

        Args:
            factory: Initialized TaskComposerPluginFactory
            locator: Resource locator
            num_threads: Number of threads for executor (overrides YAML config); not capped to
                the core count
            executor: Pre-configured executor (overrides num_threads and YAML)

        Raises:
            TypeError: If factory is not a TaskComposerPluginFactory
            ConflictingExecutorError: If both num_threads and executor are provided
            InvalidThreadCountError: If num_threads is below 1

        Note:
            Use TaskComposer.from_config() for simpler initialization.
            Do not pass a Robot or Environment - use the factory pattern.
        """
        if not isinstance(factory, TaskComposerPluginFactory):
            type_name = type(factory).__name__
            raise TypeError(
                f"Expected TaskComposerPluginFactory, got {type_name}. "
                f"Use TaskComposer.from_config() for easy initialization, or "
                f"create a factory with TaskComposerPluginFactory(config_path, locator)."
            )
        if num_threads is not None and executor is not None:
            raise ConflictingExecutorError("Cannot specify both num_threads and executor")
        if num_threads is not None and num_threads < 1:
            raise InvalidThreadCountError(f"num_threads must be at least 1, got {num_threads}")
        self.factory = factory
        self.locator = locator or GeneralResourceLocator()
        self._num_threads = num_threads
        self._executor = executor
        self._executor_lock = threading.Lock()

    @classmethod
    def from_config(
        cls,
        config_path: str | Path | None = None,
        locator: GeneralResourceLocator | None = None,
        num_threads: int | None = None,
        executor: TaskComposerExecutor | None = None,
        warmup: bool | list[str] = False,
    ) -> TaskComposer:
        """
        Create TaskComposer from config file.

        If no config_path is provided, uses get_task_composer_config_path():
        TESSERACT_TASK_COMPOSER_CONFIG_FILE when set, else the bundled config.

        Args:
            config_path: Path to task composer config YAML
            locator: Resource locator
            num_threads: Number of threads for executor (overrides YAML config)
            executor: Pre-configured executor (overrides num_threads and YAML)
            warmup: Create the pipelines' task nodes at startup, so the first plan does not.
                    True = load common pipelines, list = specific pipelines, False = skip.

        Returns:
            Initialized TaskComposer

        Raises:
            PipelineWarmupError: A pipeline to warm up does not load.

        Example:
            ```python
            # Use YAML config (default)
            composer = TaskComposer.from_config()

            # Pre-load plugins at init (recommended for interactive use)
            composer = TaskComposer.from_config(warmup=True)

            # Override thread count
            composer = TaskComposer.from_config(num_threads=4)

            # Use custom executor
            from tesseract_robotics.task_composer import TaskflowTaskComposerExecutor
            executor = TaskflowTaskComposerExecutor("MyExecutor", 8)
            composer = TaskComposer.from_config(executor=executor)
            ```
        """
        from tesseract_robotics import get_task_composer_config_path

        locator = locator or GeneralResourceLocator()
        if config_path is None:
            # TaskComposerConfigNotFoundError (a FileNotFoundError) names what it checked
            config_path = get_task_composer_config_path()

        # A Path: the factory reads a `str` as YAML text (#337).
        factory = TaskComposerPluginFactory(Path(config_path), locator)

        instance = cls(factory, locator, num_threads=num_threads, executor=executor)

        # Pre-load plugins if requested
        if warmup:
            pipelines = warmup if isinstance(warmup, list) else None
            loaded = instance.warmup(pipelines)
            logger.debug(f"Warmed up {len(loaded)} pipelines: {loaded}")

        return instance

    def warmup(self, pipelines: list[str] | None = None) -> list[str]:
        """
        Create the pipelines' task nodes ahead of the first plan.

        The TaskComposer loads its tasks as plugins (boost_plugin_loader / dlopen).
        Building the composer loads the factory (about 0.3 to 1.0 s on an M1 Max);
        the first plan through a pipeline is slower than later ones through the same
        composer.

        Call warmup() once at application startup to keep that off the first plan.

        Args:
            pipelines: Specific pipelines to load, or None for commonly used ones.
                       Pass [] (empty list) to skip loading (useful for tests).

        Returns:
            The pipeline names that were loaded (every name asked for).

        Raises:
            PipelineWarmupError: A pipeline does not load; the message names it and the
                factory's reason.

        Example:
            ```python
            # At application startup
            composer = TaskComposer.from_config()
            composer.warmup()  # creates the common pipelines' nodes

            # Later planning calls are fast
            result = composer.plan(robot, program)  # does not pay for node creation
            ```
        """
        if pipelines is None:
            pipelines = list(DEFAULT_WARMUP_PIPELINES)

        for name in pipelines:
            try:
                self.factory.createTaskComposerNode(name)
            except TaskComposerPluginError as e:
                raise PipelineWarmupError(f"Pipeline '{name}' failed to load: {e}") from e

        return list(pipelines)

    @property
    def executor(self) -> TaskComposerExecutor:
        """The task executor, created on first use (thread-safe)."""
        with self._executor_lock:
            if self._executor is None:
                if self._num_threads is not None:
                    self._executor = TaskflowTaskComposerExecutor(
                        EXECUTOR_PLUGIN_NAME, self._num_threads
                    )
                else:
                    # Use factory (respects YAML config)
                    self._executor = self.factory.createTaskComposerExecutor(EXECUTOR_PLUGIN_NAME)
            return self._executor

    def plan(
        self,
        robot: Robot,
        program: MotionProgram | CompositeInstruction,
        pipeline: str = "TrajOptPipeline",
        profiles: ProfileDictionary | None = None,
        auto_seed: bool = True,
    ) -> PlanningResult:
        """
        Plan a motion program using specified pipeline.

        Args:
            robot: Robot instance
            program: Motion program or CompositeInstruction; never modified
            pipeline: Pipeline name (e.g., "TrajOptPipeline", "OMPLPipeline")
            profiles: Custom profiles; None uses the defaults of `pipeline`
            auto_seed: Seed Cartesian waypoints with current robot state (default: True), on
                a copy of the program. Set to False if you've already provided waypoint seeds.

        Returns:
            PlanningResult: with a trajectory if the planner succeeded, with `successful=False`
            and the failing node's message if it ran and found no solution.

        Raises:
            InvalidProgramSequenceError: The input is not a motion program or composite.
            UnknownPipelineError: `pipeline` is not a configured task node of the factory.
            NoDefaultProfilesError: `profiles` is None and `pipeline` has no default profiles.
            PipelineLayoutError: `pipeline` lacks the `program` output or an input port.
            ProfileTypeMismatchError: a Descartes node of `pipeline` reads a scalar type that
                `profiles` holds only as the other type under some profile name.
            EmptyProgramError: `program` is a `MotionProgram` with no targets.
            GoalConfigurationError: The executed planner's hard targets cannot be determined.
            UnsupportedTrajectoryWaypointError: A move lacks a valid planned state.
            TaskComposerPluginError: a plugin of `pipeline` fails to load.
        """
        pending = self._start_plan(robot, program, pipeline, profiles, auto_seed)
        return self._finish_plan(robot, pending)

    def _start_plan(
        self,
        robot: Robot,
        program: MotionProgram | CompositeInstruction,
        pipeline: str,
        profiles: ProfileDictionary | None,
        auto_seed: bool,
        scene: PlanningScene | None = None,
    ) -> _PendingPlan:
        """Create one independent task and storage. The binding holds both until completion."""
        if not isinstance(program, MotionProgram | CompositeInstruction):
            raise errors.InvalidProgramSequenceError(
                f"Expected MotionProgram or CompositeInstruction, got {type(program).__name__}"
            )
        plugins = self.factory.getTaskComposerNodePlugins()
        if pipeline not in plugins:
            raise UnknownPipelineError(
                f"Unknown pipeline '{pipeline}'; configured: {', '.join(sorted(plugins))}"
            )

        # Convert MotionProgram to CompositeInstruction if needed
        if isinstance(program, CompositeInstruction):
            composite = program
            original = copy.deepcopy(program)
        else:
            joint_names = robot.get_joint_names(program.group_name)
            composite = program.to_composite_instruction(joint_names)
            original = composite

        if scene is None:
            scene = PlanningScene.capture(robot.env)
        if auto_seed:
            # assignCurrentStateAsSeed writes into the composite: seed a copy
            composite = copy.deepcopy(composite)
            assignCurrentStateAsSeed(composite, scene.environment)

        if profiles is None:
            profiles = default_profiles_for(pipeline)

        task = self.factory.createTaskComposerNode(pipeline)

        # A Descartes node never finds a profile of the other scalar type: refuse before planning.
        layout = planner_layout(self.factory, pipeline, task)
        check_descartes_profile_types(
            self.factory, pipeline, task, profiles, planners=layout.planners
        )

        output_ports = task.getOutputPortMappings()
        if not output_ports.contains("program"):
            raise PipelineLayoutError(f"Pipeline '{pipeline}' has no 'program' output key")
        output_key = output_ports.single("program")
        # Different pipelines use different input keys
        input_ports = task.getInputPortMappings()
        if input_ports.contains("planning_input"):
            input_key = input_ports.single("planning_input")
        elif input_ports.contains("program"):
            input_key = input_ports.single("program")
        else:
            raise PipelineLayoutError(
                f"Pipeline '{pipeline}' has neither a 'planning_input' nor a 'program' input key"
            )

        check_move_profile_names(original, profiles, layout.planners)
        capture_tools(original, scene)

        # Wrap data for task composer
        program_anypoly = AnyPoly_wrap_CompositeInstruction(composite)
        environment_anypoly = AnyPoly_wrap_EnvironmentConst(scene.environment)
        profiles_anypoly = AnyPoly_wrap_ProfileDictionary(profiles)

        task_data = TaskComposerDataStorage()
        task_data.setData(input_key, program_anypoly)
        task_data.setData("environment", environment_anypoly)
        task_data.setData("profiles", profiles_anypoly)

        try:
            return _PendingPlan(
                self.executor.run(task, task_data), output_key, original, scene, profiles, layout
            )
        finally:
            del task_data
            del program_anypoly
            del environment_anypoly
            del profiles_anypoly

    def _finish_plan(self, robot: Robot, pending: _PendingPlan) -> PlanningResult:
        """Read only this run's context, including its diagnostics when no path was found."""
        future = pending.future
        try:
            future.wait()

            task_infos = future.context.task_infos
            info_map = task_infos.getInfoMap() if task_infos is not None else {}
            node_infos = list(info_map.values())
            root = info_map.get(task_infos.getRootNode()) if task_infos is not None else None
            # A child failure can be recovered. The root pipeline reports its terminal's
            # status even without an abort. Its return value is a terminal index (zero
            # can succeed), while Taskflow leaves graph return values unset (-1).
            if not future.context.isSuccessful() or (
                root is not None
                and root.return_value >= 0
                and root.status_code in FAILED_STATUS_CODES
            ):
                message = (
                    _failure_message(node_infos, info_map.get(task_infos.getAbortingNode()))
                    if task_infos is not None
                    else "Planning failed"
                )
                return PlanningResult(
                    successful=False,
                    message=message,
                    task_infos=node_infos,
                    data_storage=future.context.data_storage,
                )

            # Extract results
            output_composite = AnyPoly_as_CompositeInstruction(
                future.context.data_storage.getData(pending.output_key)
            )

            trajectory = self._extract_trajectory(output_composite)

            result = PlanningResult(
                successful=True,
                message="Planning successful",
                trajectory=trajectory,
                raw_results=output_composite,
                task_infos=node_infos,
                data_storage=future.context.data_storage,
            )
            result._goals = GoalRequest.capture(
                pending.original, pending.scene, pending.profiles, node_infos, pending.layout
            )
            try:
                robot.check_goals(pending.original, result)
            except GoalValidationError as error:
                # getInfoMap returns copies. Detach each copy's payload because custom
                # nodes can retain a candidate independently of the pipeline output.
                for info in node_infos:
                    info.data_storage = TaskComposerDataStorage()
                return PlanningResult(
                    successful=False,
                    message=str(error),
                    task_infos=node_infos,
                )
            return result

        finally:
            del future

    def plan_each(
        self,
        robot: Robot,
        programs: Sequence[MotionProgram | CompositeInstruction],
        pipeline: str = "TrajOptPipeline",
        profiles: ProfileDictionary | None = None,
        auto_seed: bool = True,
        *,
        max_in_flight: int | None = None,
    ) -> list[PlanningResult]:
        """Plan independent programs in one scene and return one result per input, in order.

        Each program is a complete request. A planner that finds no solution leaves a
        failed result in that slot. Configuration and programming errors propagate as
        in `plan()`, with a note identifying the zero-based program index.

        Args:
            robot: Keep the scene and robot state fixed until the call returns.
            programs: Independent programs in the desired result order.
            pipeline: One configured pipeline for the entire batch.
            profiles: Read-only during planning. Custom callbacks must be safe to run
                concurrently. One slot serializes programs. An OMPL request can
                still run several planners and their callbacks concurrently.
            auto_seed: Seed a private copy of each program from the robot state.
            max_in_flight: Positive upper bound on outstanding programs. The executor's
                worker count is the default and cap. This does not set the number
                of planners within an OMPL request.

        Returns:
            One result per program, including failed plans. Empty input returns an empty list.

        Raises:
            InvalidProgramSequenceError: An unordered input or a non-program element.
            InvalidInFlightLimitError: A non-integer or non-positive limit.
            PlanEachFromWorkerError: A Taskflow worker or a planner callback tried
                to start a nonempty batch on its own executor.

        Started requests finish before an exception from `plan()` propagates.
        """
        if max_in_flight is not None and (
            isinstance(max_in_flight, bool)
            or not isinstance(max_in_flight, int)
            or max_in_flight < 1
        ):
            raise errors.InvalidInFlightLimitError("max_in_flight must be a positive integer")
        if not isinstance(programs, Sequence) or isinstance(programs, (str, bytes)):
            raise errors.InvalidProgramSequenceError(
                "programs must be an ordered sequence of motion programs"
            )
        count = len(programs)
        if not count:
            return []
        executor = self.executor
        # A callback waiting for a free batch slot can park the last worker.
        # Native graph joins use a separate cooperative wait inside Taskflow.
        if isinstance(executor, TaskflowTaskComposerExecutor) and (
            executor.isWorkerThread() or isObjectiveCallbackFor(executor)
        ):
            raise errors.PlanEachFromWorkerError(
                "A worker cannot call plan_each() on its own executor"
            )
        workers = executor.getWorkerCount()
        limit = min(workers, count, max_in_flight if max_in_flight is not None else workers)
        scene = PlanningScene.capture(robot.env)
        running: dict[int, _PendingPlan] = {}
        results: dict[int, PlanningResult] = {}

        def finish(index: int) -> None:
            with _at_program(index):
                results[index] = self._finish_plan(robot, running[index])
                del running[index]

        try:
            for index, program in enumerate(programs):
                with _at_program(index):
                    running[index] = self._start_plan(
                        robot, program, pipeline, profiles, auto_seed, scene
                    )
                if limit == 1:
                    finish(index)
                elif index + 1 < count and len(running) == limit:
                    finish(_ready_index(running))

            # Nothing left to submit. Direct waits now avoid any further timed rescans.
            while running:
                finish(next(iter(running)))
            return [results[i] for i in range(count)]
        finally:
            # An exception stops submission. Drain only this call's runs, on the caller
            # thread, so a worker can still enter a Python callback and finish.
            for pending in running.values():
                pending.future.wait()
            running.clear()
            results.clear()

    def plan_freespace(
        self,
        robot: Robot,
        program: MotionProgram | CompositeInstruction,
        pipeline: str | None = None,
        profiles: ProfileDictionary | None = None,
    ) -> PlanningResult:
        """
        Plan freespace motion.

        Uses TrajOpt for collision-free point-to-point motion.

        Args:
            robot: Robot instance
            program: Motion program or CompositeInstruction
            pipeline: Pipeline name (default: `DEFAULT_FREESPACE_PIPELINE`, "TrajOptPipeline")
            profiles: Custom profiles

        Returns:
            PlanningResult
        """
        return self.plan(
            robot, program, pipeline=pipeline or DEFAULT_FREESPACE_PIPELINE, profiles=profiles
        )

    def plan_ompl(
        self,
        robot: Robot,
        program: MotionProgram | CompositeInstruction,
        pipeline: str | None = None,
        profiles: ProfileDictionary | None = None,
    ) -> PlanningResult:
        """
        Plan freespace motion with OMPL sampling-based planners.

        Uses OMPL (RRT, RRT*, PRM, etc.) for collision-free motion planning. Good for complex
        environments where optimization-based planners may get stuck in local minima.

        The default pipeline is `FreespacePipeline`: OMPL finds the path, TrajOpt smooths it, and
        time parameterization follows. A raw OMPL path with no smoothing step comes from
        `pipeline="OMPLPipeline"`. The module-level `plan_ompl` shares this default.

        Args:
            robot: Robot instance
            program: Motion program or CompositeInstruction
            pipeline: Pipeline name (default: `DEFAULT_OMPL_PIPELINE`, "FreespacePipeline")
            profiles: Custom profiles (use to configure specific OMPL planner)

        Returns:
            PlanningResult
        """
        return self.plan(
            robot, program, pipeline=pipeline or DEFAULT_OMPL_PIPELINE, profiles=profiles
        )

    def plan_cartesian(
        self,
        robot: Robot,
        program: MotionProgram | CompositeInstruction,
        pipeline: str | None = None,
        profiles: ProfileDictionary | None = None,
    ) -> PlanningResult:
        """
        Plan Cartesian motion.

        Uses Descartes for precise Cartesian path following.

        Args:
            robot: Robot instance
            program: Motion program or CompositeInstruction
            pipeline: Pipeline name (default: `DEFAULT_CARTESIAN_PIPELINE`, "DescartesDPipeline",
                the double-precision Descartes pipeline; "DescartesFPipeline" is the float
                one, and their "NPC" variants skip the post-plan contact check)
            profiles: Custom profiles

        Returns:
            PlanningResult
        """
        return self.plan(
            robot, program, pipeline=pipeline or DEFAULT_CARTESIAN_PIPELINE, profiles=profiles
        )

    def _extract_trajectory(self, composite: CompositeInstruction) -> list[TrajectoryPoint]:
        """Read every planned move in execution order, including nested raster segments.

        A joint target or Cartesian seed is not a planned state. Native `toJointTrajectory`
        assigns synthetic timestamps to those inputs, so require state waypoints here.
        """
        trajectory: list[TrajectoryPoint] = []
        move_clocks: list[tuple[CompositeClock, ...]] = []
        for move, clocks in composite_moves(composite):
            wp = move.getWaypoint()
            if not wp.isStateWaypoint():
                raise UnsupportedTrajectoryWaypointError(
                    f"Expected a planned StateWaypoint at move {len(trajectory)}"
                )

            state_wp = wp.asStateWaypoint()
            try:
                names, _ = joint_order(state_wp.getJointIds())
                positions = joint_vector(state_wp.getPosition(), "positions", names)
                velocities = _derivative(state_wp.getVelocity(), "velocities", names)
                accelerations = _derivative(state_wp.getAcceleration(), "accelerations", names)
            except (
                JointNamesRequiredError,
                JointNamesTypeError,
                DuplicateJointError,
                JointCountMismatchError,
                NonFiniteJointValueError,
            ) as error:
                raise UnsupportedTrajectoryWaypointError(
                    f"Invalid StateWaypoint at move {len(trajectory)}: {error}"
                ) from error
            local_s = state_wp.getTime()
            if not np.isfinite(local_s) or local_s < 0:
                raise UnsupportedTrajectoryWaypointError(
                    f"Invalid time at move {len(trajectory)}: {local_s} s"
                )
            # Native state waypoints default to zero even when no timing was supplied.
            timed = local_s != 0.0 or velocities is not None or accelerations is not None
            point = TrajectoryPoint(
                joint_names=names,
                positions=positions,
                velocities=velocities,
                accelerations=accelerations,
                time=local_s if timed else None,
            )

            trajectory.append(point)
            move_clocks.append(clocks)

        try:
            timeline = elapsed_times(
                [Seconds(point.time) if point.time is not None else None for point in trajectory],
                move_clocks,
                lambda i: trajectory[i - 1].as_dict() == trajectory[i].as_dict(),
            )
        except CompositeClockError as error:
            raise UnsupportedTrajectoryWaypointError(str(error)) from error
        for point, elapsed_s in zip(trajectory, timeline, strict=True):
            if point.time is not None:
                point.time = elapsed_s
        return trajectory

    def get_available_pipelines(self) -> list[str]:
        """
        Get the pipeline names this composer can run.

        Takes the configured node names from the factory
        (`TaskComposerPluginFactory.getTaskComposerNodePlugins`), so a config
        that uses `!include` is read as the C++ factory expanded it. Each name is
        then created once to check that its C++ plugin loads; names that raise
        `TaskComposerPluginError` are logged and left out (listing is introspection,
        so one broken plugin does not hide the rest; `warmup` raises instead).

        Returns:
            Sorted list of pipeline names that can be used with plan().
            Common pipelines include:
                - FreespacePipeline: OMPL + TrajOpt smoothing + time param
                - CartesianPipeline: Cartesian path with TrajOpt
                - OMPLPipeline: OMPL sampling-based planning only
                - TrajOptPipeline: TrajOpt optimization only
                - DescartesFPipeline: Descartes graph search
        """
        available = []
        failed = []
        for name in sorted(self.factory.getTaskComposerNodePlugins()):
            try:
                self.factory.createTaskComposerNode(name)
                available.append(name)
            except TaskComposerPluginError as e:
                failed.append((name, str(e)))

        if failed:
            logger.warning(
                f"Failed to load {len(failed)} plugins: "
                + ", ".join(f"{name}" for name, _ in failed)
            )
            for name, err in failed:
                logger.debug(f"  {name}: {err}")

        return available
