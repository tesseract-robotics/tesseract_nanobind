# Taskflow in Tesseract

[Taskflow](https://taskflow.github.io/taskflow/) schedules C++ work. [Task Composer](task-composer.md)
defines the robotics tasks, their inputs and the dependencies between them. From Python,
use `TaskComposer.plan()` for a motion program and the [batched API](batched.md) for
independent rows. Both calls wait for their results. Neither needs a separate Python
Taskflow package.

## Plan a motion and inspect its waypoints

Move the first joint of an ABB IRB2400 by 15 degrees, then compute the pose of
`tool0` at every waypoint. This example uses the [support package](../getting-started/installation.md).

```python
import numpy as np

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.common import GeneralResourceLocator
from tesseract_robotics.planning import JointTarget, MotionProgram, Robot, TaskComposer

locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])
robot = Robot.from_tesseract_support("abb_irb2400", locator)
names = robot.get_joint_names("manipulator")
start_rad = np.zeros(len(names))
goal_rad = start_rad.copy()
goal_rad[0] = np.deg2rad(15)
program = (
    MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link")
    .set_joint_names(names)
    .move_to(JointTarget(start_rad))
    .move_to(JointTarget(goal_rad))
)

composer = TaskComposer.from_config(num_threads=2)
assert composer.executor.getWorkerCount() == 2
result = composer.plan(robot, program, pipeline="TrajOptPipeline")
assert result.successful, result.message

assert result[0].joint_names == names
group = robot.env.getJointGroup("manipulator")
joints_rad = result.to_numpy()
poses = group.calcFwdKin_each(joints_rad, ["tool0"], threads=2)
assert poses.shape == (len(result), 1, 4, 4)
print(f"{len(result)} waypoints, {len(result.task_infos)} recorded nodes")
```

The plan finishes before forward kinematics starts. The planner owns the order of
the waypoints. Once the positions are known, each FK row is independent. A short
trajectory like this one runs inline even with `threads=2`.

## Which workers run my code?

| Setting | What it controls |
| --- | --- |
| `TaskComposer.from_config(num_threads=2)` | Two workers for this composer's executor. Omit the argument to use the YAML configuration. The bundled `TaskflowExecutor` specifies five. |
| `calcFwdKin_each(...)` and other [batch calls](batched.md#split-rows-across-threads) | Omit `threads` or pass `None` to use all available CPUs in the shared pool. `threads=2` caps this call at two workers. `threads=1` and small inputs run on the caller. |
| [`ContactTestEach`](batched.md#keeping-the-workers-contacttesteach) | A reusable checker owns its workers, collision manager copies and buffers. Reuse it across calls. Only one call can use a handle at a time. |
| [Solver profiles](task-composer.md#profiles) | Descartes solver threads and OMPL parallel planners are separate settings. A composer worker can itself run a parallel solver. |

Reuse the composer. If you already own a Tesseract executor, pass it through
`executor=` and leave out `num_threads`. The two settings are mutually exclusive.

```python
from tesseract_robotics.task_composer import TaskflowTaskComposerExecutor

executor = TaskflowTaskComposerExecutor("planning", 2)
composer = TaskComposer.from_config(executor=executor)
assert composer.executor is executor
```

There is no process-wide thread budget. When several calls run concurrently,
start with one worker per inner numeric batch. Measure wall time for the complete
workload before increasing a limit. Keep the scene and input arrays unchanged
until the call returns.

## Where a raster can run in parallel

A pipeline follows a path through its nodes. A graph can schedule independent
branches together. A raster task builds a graph from the actual passes in the
program at run time. For two passes, the dependencies for the connecting move
look like this.

```mermaid
flowchart LR
    S[Start] --> A[Plan pass 1]
    S --> B[Plan pass 2]
    A -->|End of pass 1| U[Update transition endpoints]
    B -->|Start of pass 2| U
    U --> T[Plan transition]
```

The passes can finish in either order. The transition needs both results.
The output program still reads **pass 1 → transition → pass 2**.
Adding workers cannot shorten a chain of tasks that depend on each other.

Inspect `result.task_infos` to see which nodes ran. A parent can include the
time of its children, and independent tasks can overlap. Adding node durations
can therefore overstate elapsed time. See [visualizing a pipeline](task-composer.md#visualizing-pipelines)
for the full graphs and [diagnosing a failed plan](task-composer.md#debugging-a-failed-plan)
for the run that produced them.

## When a call waits

- `plan()` returns a `PlanningResult`. Check `result.successful` before using its trajectory.
- The [low-level executor](../api/task_composer.md#taskflowtaskcomposerexecutor)
  returns a [future](../api/task_composer.md#taskcomposerfuture) from `run()`.
  Call `future.wait()` and then check `future.context.isSuccessful()`.
  A timeout from `waitFor()` leaves the work running.
- The bindings release the [GIL](../developer/threading.md#batch-workers) while
  waiting for native work. A Python contact validator reacquires it. Callbacks
  may run out of order. IK and contact batches report the earliest failing
  input row without retrying it.

A raster pipeline can submit a child graph to its own executor. With the
[native Taskflow fixes](https://github.com/tesseract-robotics/tesseract_planning/pull/862),
a worker calling `wait()` on that graph helps run queued work until the child
finishes. Even a single worker can make progress. The child runs once.
Callers outside that executor still block.

Use the future to wait for one plan. Its result can be ready while the executor
is still retiring the graph. At interpreter exit, bindings with the
[Taskflow idle barrier](../developer/threading.md#upstream-task-composer)
wait for the executor to finish that work.

!!! warning "Older planning libraries"
    Without cooperative waits, a nested graph can
    [stall when all workers are waiting](https://github.com/tesseract-robotics/tesseract_planning/issues/860).
    Extra workers can postpone the stall. Avoid polling `getTaskCount()` for
    completion, especially on [older C++17 builds](https://github.com/tesseract-robotics/tesseract_planning/issues/861).
