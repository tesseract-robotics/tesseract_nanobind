# tesseract_robotics.task_composer

<!-- snippet: ambient
from pathlib import Path

import tesseract_robotics
from tesseract_robotics.command_language import ProfileDictionary
from tesseract_robotics.task_composer import (
    AnyPoly_wrap_CompositeInstruction, TaskComposerDataStorage, TaskComposerPluginFactory,
)
from tests.docs.doc_assets import enter_scratch_dir, joint_program

enter_scratch_dir()
config_path = tesseract_robotics.get_task_composer_config_path()
program = joint_program(robot)
profiles = ProfileDictionary()
factory = TaskComposerPluginFactory(config_path, locator)
executor = factory.createTaskComposerExecutor("TaskflowExecutor")
task = factory.createTaskComposerNode("TrajOptPipeline")
plugin_info = factory.getTaskComposerNodePlugins()["TrajOptPipeline"]
data_storage = TaskComposerDataStorage()
data = data_storage
any_poly = AnyPoly_wrap_CompositeInstruction(program)
-->

Task composition and planning pipelines.

## Overview

TaskComposer orchestrates complex planning tasks by chaining planners,
post-processors, and validators into pipelines.

```python
from tesseract_robotics.task_composer import (
    TaskComposerPluginFactory, TaskflowTaskComposerExecutor,
    TaskComposerDataStorage, TaskComposerContext, TaskComposerServer,
)
```

## Quick Start

```python
import tesseract_robotics
from tesseract_robotics.common import GeneralResourceLocator
from tesseract_robotics.task_composer import (
    AnyPoly_as_CompositeInstruction, AnyPoly_wrap_CompositeInstruction,
    AnyPoly_wrap_EnvironmentConst, AnyPoly_wrap_ProfileDictionary,
    TaskComposerDataStorage, TaskComposerPluginFactory,
)

# Create factory and executor
config = tesseract_robotics.get_task_composer_config_path()  # a pathlib.Path
factory = TaskComposerPluginFactory(config, GeneralResourceLocator())
executor = factory.createTaskComposerExecutor("TaskflowExecutor")

# Get pipeline task
task = factory.createTaskComposerNode("TrajOptPipeline")

# Setup data storage
data = TaskComposerDataStorage()
data.setData("planning_input", AnyPoly_wrap_CompositeInstruction(program))
data.setData("environment", AnyPoly_wrap_EnvironmentConst(env))
data.setData("profiles", AnyPoly_wrap_ProfileDictionary(profiles))

# Execute
future = executor.run(task, data)
future.wait()

# Get result
context = future.context
output_key = task.getOutputPortMappings().single("program")
result = AnyPoly_as_CompositeInstruction(context.data_storage.getData(output_key))
```

## Components

### TaskComposerPluginFactory

Loads pipeline definitions from YAML config. As on the kinematics and contact-manager plugin
factories, an `os.PathLike` (`pathlib.Path`) is a config file and a `str` is YAML text:

```python
from pathlib import Path

from tesseract_robotics.task_composer import TaskComposerPluginFactory

factory = TaskComposerPluginFactory(Path(config_path), locator)       # a file
factory = TaskComposerPluginFactory(Path(config_path).read_text(), locator)  # YAML text

# Or build it up
factory = TaskComposerPluginFactory()
factory.loadConfig(Path(config_path), locator)

# Get available pipelines
# Common pipelines: TrajOptPipeline, OMPLPipeline, FreespacePipeline
task = factory.createTaskComposerNode("TrajOptPipeline")

# Inspect and edit the loaded config (after `!include` expansion)
factory.getTaskComposerNodePlugins()               # {node name: PluginInfo}, a copy
factory.getTaskComposerExecutorPlugins()           # {executor name: PluginInfo}, a copy
factory.getAvailableTaskComposerNodePlugins()      # node factory class names; loads the plugin libraries
factory.getAvailableTaskComposerExecutorPlugins()  # executor factory class names; the same
factory.addTaskComposerNodePlugin("MyTrajOpt", plugin_info)
factory.createTaskComposerNode("Unconfigured", plugin_info)  # from an explicit PluginInfo
factory.getConfig()                                # the config as a YAML document string
factory.saveConfig(Path("task_composer_plugins.yaml"))
```

A path passed as `str` is parsed as YAML text and raises `TaskComposerConfigError` (a
`ValueError`) naming the text; so does YAML text without a top-level `task_composer_plugins`
mapping (empty, `~`, a list, an unrelated mapping), which upstream loads as an empty config.

`createTaskComposerNode` and `createTaskComposerExecutor` raise `TaskComposerPluginError` (a
`RuntimeError`) when the name is not configured, listing the configured names, or when its plugin
fails to load or build; they never return `None`. Upstream only logs a tesseract warning
and returns null, so the warning on stderr carries the build failure's cause.
`remove*Plugin` and `setDefault*Plugin` raise `KeyError` for an unknown name.

### TaskflowTaskComposerExecutor

Use `future.wait()` to read one submission's result. When several tasks share an
executor, stop submitting work and call `executor.waitForIdle()` before releasing
resources used by the pool. This waits through Taskflow's final cleanup. A zero
from `getTaskCount()` is only a snapshot.

```python
from tesseract_robotics.task_composer import TaskflowTaskComposerExecutor

executor = TaskflowTaskComposerExecutor("MyExecutor", 4)  # name, threads

future = executor.run(task, data_storage)
future.wait()

# Check success
if future.context.isSuccessful():
    print("Planning succeeded")

executor.waitForIdle()
```

The wait releases the Python GIL so callbacks can finish. It leaves the executor
available for new work. A worker waiting on its own pool would block its own
completion, as would an OMPL objective callback that the pool is waiting for.
Both calls raise `ExecutorSelfWaitError`.

### TaskComposerDataStorage

Key-value storage for pipeline data.

```python
from tesseract_robotics.task_composer import TaskComposerDataStorage

data = TaskComposerDataStorage()  # or TaskComposerDataStorage("name")

# Set inputs
data.setData("planning_input", AnyPoly_wrap_CompositeInstruction(program))
data.setData("environment", AnyPoly_wrap_EnvironmentConst(env))
data.setData("profiles", AnyPoly_wrap_ProfileDictionary(profiles))

# Get outputs
result = data.getData("program")
everything = data.getData()        # {key: AnyPoly}
data.remapData({"program": "seed"})  # rename keys; copy=True keeps both
```

### TaskComposerContext

Execution context with results and status. `executor.run(task, data)` builds one from the data
storage (named `"run"`, or `name=`); build one yourself to choose its name, share a node-info
container, or abort it:

```python
from tesseract_robotics.task_composer import TaskComposerContext

context = TaskComposerContext("my_run", data)
future = executor.run(task, context)
future.wait()
assert future.context is context

# Check status
if context.isSuccessful():
    output = context.data_storage.getData(output_key)
else:
    print("Failed")

# Access task info
info = context.task_infos
```

`task.run(context, executor)` runs a node synchronously in the calling thread; graphs and
pipelines still need an executor for their children.

### TaskComposerFuture

Async execution handle.

```python
future = executor.run(task, data)

# Wait for completion
future.wait()

# Or wait with timeout (seconds)
status = future.waitFor(5.0)  # FutureStatus.ready / .timeout

# Get context
context = future.context
```

The run uses the node, the data and the executor after `run` returns. The bindings hold them
until the run ends, independent of the future: dropping the future, the node or the executor
mid-run is safe and never blocks. A finished run's node and executor are released when a future
is seen done (`wait()`, `waitFor()` returning `FutureStatus.ready`, `ready()` returning `True`)
or at the next `run`. A server run also holds the executor it runs on, so
`TaskComposerServer.addExecutor` may replace it mid-run. At interpreter exit, runs still in
flight, including runs started while waiting (also by a Python log record handler on a
worker), are waited for (an `atexit` hook).

### Node infos

Every node that ran records a `TaskComposerNodeInfo` in `context.task_infos`, keyed by node
uuid (a canonical uuid `str`):

```python
infos = future.context.task_infos
root = infos.getInfo(infos.getRootNode())   # the node passed to run()
print(root.name, root.status_message, root.start_time, root.elapsed_time)

for uuid, info in infos.getInfoMap().items():
    print(uuid, info.name, info.return_value)

trajopt = infos.find(lambda i: i.name == "TrajOptMotionPlannerTask")
aborting = infos.getInfo(infos.getAbortingNode())  # None if nothing aborted

# prune edits every stored info: the callback gets a copy, which is stored when prune returns
infos.prune(lambda i: setattr(i, "data_storage", TaskComposerDataStorage()))
```

`find` and `prune` call back on a snapshot taken before the first call, outside the
container's lock, so a callback may call into the container. `prune` stores the copies its
callback changed, each only if the stored info is still the one the callback was given; when one
was changed or removed meanwhile, the other edits are stored and `TaskComposerPruneConflictError`
(a `RuntimeError`) names the conflicting uuids. An info kept from a `prune` callback is an
independent copy: edits made to it after `prune` returns are not stored.

### Graphs and pipelines

Pipelines from the factory are `TaskComposerPipeline` objects (a `TaskComposerGraph`):
their children, terminals and override keys are readable, and a graph can be built in Python
from factory nodes:

```python
from tesseract_robotics.task_composer import TaskComposerGraph

pipeline = factory.createTaskComposerNode("TrajOptPipeline")
pipeline.getNodes()     # {uuid: TaskComposerNode}
pipeline.getTerminals()

graph = TaskComposerGraph("two_pass")
first = graph.addNode(factory.createTaskComposerNode("TrajOptPipeline"))
second = graph.addNode(factory.createTaskComposerNode("TrajOptPipeline"))
graph.addEdges(first, [second])
graph.setTerminals([second])
# A graph has no port contract of its own: its boundary mappings declare the ports
nodes = graph.getNodes()
graph.setPortMappings(nodes[first].getInputPortMappings(), nodes[second].getOutputPortMappings())
assert graph.isValid()[0]
future = executor.run(graph, data)
```

### TaskComposerServer

Upstream's top-level entry point: one config, executors and tasks by name.

```python
from tesseract_robotics.task_composer import TaskComposerServer

server = TaskComposerServer()
server.loadConfig(config, GeneralResourceLocator())  # Path; a str is YAML text
future = server.run("TrajOptPipeline", data, False, "TaskflowExecutor")
future.wait()
```

The server's tasks cannot be held: upstream exposes them only as `const&`. So a server task is
never replaced while a run or Python can reach it. `loadConfig` (which re-creates every task) and
`addTask` with an existing task's name raise `TaskComposerServerBusyError` (a `RuntimeError`)
naming the task and the reason:

- the task is running: a run by name, `server.run(task, ...)` or `executor.run(task, ...)` with a
  `getTask()` result is unfinished. `wait()` for its future first;
- the task is referenced from Python: a `getTask()` result is alive. `del` it first. A result
  caught in a reference cycle stays alive, and blocks replacement, until `gc.collect()`. A task you
  added with `addTask` is owned by its Python object and never blocks.

```python
task = server.getTask("TrajOptPipeline")
future = executor.run(task, data)
future.wait()
del task
server.loadConfig(config, GeneralResourceLocator())  # now allowed
```

While a server is inside `loadConfig`, `addTask` or `addExecutor`, other threads wait for it,
including a Python log record handler on an executor worker. Only calls from inside it
raise the same error: calls from a Python `ResourceLocator` that runs during the reload. A call
made from inside another server's reload raises too while this server reloads: two reloads whose
locators reach each other's server would wait for each other. Adding a task under a new name,
and running a node you built yourself, are unaffected.

A reload never waits for the log handlers, so a handler waiting for it always gets its turn. A
handler runs on the thread that logs: one called by the reloading thread itself (a record logged
inside `loadConfig`) is a call from inside the reload and raises.

### TaskComposerLog

Upstream's record of a run for replay: the input data, the finished context and the dot graph.
`serialization` saves and loads it:

```python
from tesseract_robotics.serialization import (
    task_composer_log_from_file, task_composer_log_to_file,
)
from tesseract_robotics.task_composer import TaskComposerLog

task = factory.createTaskComposerNode("TrajOptPipeline")
log = TaskComposerLog("failing plan")
log.initial_data = data            # a copy, taken before the run
future = executor.run(task, data)
future.wait()
log.context = future.context
log.dotgraph = task.getDotgraph(future.context.task_infos.getInfoMap())
task_composer_log_to_file(log, "failing_plan.tclx")
replay = task_composer_log_from_file("failing_plan.tclx")
```

The archive holds planner profiles (`TrajOptDefaultMoveProfile`, …) as well as the program and
environment; `serialization` registers them on every platform. A data storage holding an
environment is large: tens of MB as XML for a robot with meshes, so prefer the binary form.
A loaded log is not `==` to the original: `AnyPoly` compares `shared_ptr` payloads (environment,
profiles, nested data storages) by pointer. Nor is its XML byte-identical when saved again: the
storage's `unordered_map` iterates differently after a reload, and cereal numbers types and
pointers in the order it meets them. The content is the same.

### DOT Graph Export

Every `TaskComposerNode` (pipelines included) exports its task graph as Graphviz DOT, mirroring the C++ `dump()`:

```python
task = factory.createTaskComposerNode("FreespacePipeline")

# Structure only
dot = task.getDotgraph()             # DOT source as a string
task.saveDotgraph("pipeline.dot")    # write to file (str or Path); OSError if it cannot

# Annotated with execution results — pass the run's info map:
# successful nodes render green with execution time, failed/aborted nodes red
future = executor.run(task, data)
future.wait()
results = future.context.task_infos.getInfoMap()
dot = task.getDotgraph(results)
task.saveDotgraph("debug.dot", results)
```

Render with graphviz: `dot -Tsvg pipeline.dot -o pipeline.svg`.

See [Visualizing Pipelines](../user-guide/task-composer.md#visualizing-pipelines) for rendered graphs of the stock pipelines.

## Available Pipelines

### High-Level API (TaskComposer)

The `TaskComposer` class provides user-friendly pipeline names:

| Pipeline | Description |
|----------|-------------|
| `FreespacePipeline` | OMPL + TrajOpt smoothing + time param |
| `CartesianPipeline` | Cartesian path with TrajOpt |
| `OMPLPipeline` | OMPL sampling-based planning only |
| `TrajOptPipeline` | TrajOpt optimization only |
| `DescartesDPipeline` | Descartes graph search, double precision (`DescartesFPipeline` in float; the `*NPC` variants skip the post-plan contact check) |

### Raw Config Pipelines

All pipelines available via `createTaskComposerNode()`:

| Pipeline | Description |
|----------|-------------|
| `FreespacePipeline` | OMPL + TrajOpt + time param |
| `FreespaceIfoptPipeline` | OMPL + TrajOptIfopt (OSQP) |
| `CartesianPipeline` | Cartesian path planning |
| `OMPLPipeline` | OMPL only |
| `TrajOptPipeline` | TrajOpt only |
| `TrajOptIfoptPipeline` | TrajOptIfopt (OSQP solver) |
| `DescartesFPipeline` | Descartes forward search |
| `DescartesDPipeline` | Descartes backward search |
| `RasterFtPipeline` | Raster with freespace transitions |
| `RasterCtPipeline` | Raster with cartesian transitions |
| `RasterFtOnlyPipeline` | Raster freespace only |
| `RasterCtOnlyPipeline` | Raster cartesian only |

See `task_composer_plugins.yaml` for the full list including global variants.

## Pipeline Input/Output Keys

Different pipelines use different data keys:

```python
# Get keys from task
input_ports = task.getInputPortMappings()   # TaskComposerPortMap: port -> storage key(s)
output_ports = task.getOutputPortMappings()

# Common patterns:
# TrajOptPipeline: input="planning_input", output="program"
# OMPLPipeline: input="program", output="program"

# Check available ports; write to the storage key the port maps to
if input_ports.contains("planning_input"):
    data.setData(input_ports.single("planning_input"), any_poly)
elif input_ports.contains("program"):
    data.setData(input_ports.single("program"), any_poly)
```

## AnyPoly Wrapping

TaskComposer uses type-erased `AnyPoly` for data storage:

```python
from tesseract_robotics.task_composer import (
    AnyPoly_wrap_CompositeInstruction,
    AnyPoly_wrap_EnvironmentConst,
    AnyPoly_wrap_ProfileDictionary,
    AnyPoly_as_CompositeInstruction,
)

# Wrap for storage
wrapped_program = AnyPoly_wrap_CompositeInstruction(program)
wrapped_env = AnyPoly_wrap_EnvironmentConst(env)
wrapped_profiles = AnyPoly_wrap_ProfileDictionary(profiles)

# Unwrap from storage
program = AnyPoly_as_CompositeInstruction(any_poly)
```

## Complete Example

```python
import tesseract_robotics
from tesseract_robotics.common import GeneralResourceLocator
from tesseract_robotics.task_composer import (
    AnyPoly_as_CompositeInstruction, AnyPoly_wrap_CompositeInstruction,
    AnyPoly_wrap_EnvironmentConst, AnyPoly_wrap_ProfileDictionary,
    TaskComposerDataStorage, TaskComposerPluginFactory,
)

# Setup
factory = TaskComposerPluginFactory(
    tesseract_robotics.get_task_composer_config_path(), GeneralResourceLocator()
)
executor = factory.createTaskComposerExecutor("TaskflowExecutor")
task = factory.createTaskComposerNode("FreespacePipeline")

# Prepare data
data = TaskComposerDataStorage()
data.setData("planning_input", AnyPoly_wrap_CompositeInstruction(program))
data.setData("environment", AnyPoly_wrap_EnvironmentConst(env))
data.setData("profiles", AnyPoly_wrap_ProfileDictionary(profiles))

# Execute pipeline
future = executor.run(task, data)
future.wait()

# Extract result
context = future.context
if context.isSuccessful():
    output_key = task.getOutputPortMappings().single("program")
    result = AnyPoly_as_CompositeInstruction(
        context.data_storage.getData(output_key)
    )
    print(f"Planned trajectory with {len(result)} instructions")
else:
    print("Planning failed")
    for info in context.task_infos.getInfoMap().values():
        if info.status_message:
            print(f"  {info.name}: {info.status_message}")
```

## High-Level Alternative

For most users the `tesseract_robotics.planning` module is simpler:

```python
from tesseract_robotics.planning import Robot, TaskComposer, plan_freespace

locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])  # the tesseract-robotics-nanobind-support wheel
robot = Robot.from_tesseract_support("abb_irb2400", locator)

# One-liner — picks pipeline defaults per entry point
result = plan_freespace(robot, program)

# Or reuse a composer to amortize plugin loading across calls
composer = TaskComposer.from_config(warmup=True)
result = composer.plan(robot, program, pipeline="TrajOptPipeline")

if result.successful:
    for point in result:
        print(point.positions)
```

## Reference

::: tesseract_robotics.task_composer
