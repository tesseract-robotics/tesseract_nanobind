# Python batches vs C++

For batches of 1,000 inputs on an ABB IRB 2400, **seven of nine kinematics cases
finished within 3% of direct C++**. The median paired gap was 2.5% for forward
kinematics, 1.7% for Jacobians and 7.3% for inverse kinematics with a common seed.
Across five single-worker Bullet queries on 256 states or sweeps, the gap ranged
from 1.0% to 4.8%.

[Download the raw timings](../assets/benchmarks/batched.csv) ·
[Read the Python and C++ source](https://github.com/tesseract-robotics/tesseract_nanobind/tree/main/tests/benchmarks/batched) ·
[Use the batched API](batched.md)

## When does batching pay off?

| Input rows | Forward kinematics | Jacobian | Inverse kinematics |
| ---: | ---: | ---: | ---: |
| 1 | +147.0% | +135.9% | +177.4% |
| 16 | +16.3% | +10.8% | +18.1% |
| 128 | +3.5% | +2.7% | +6.8% |
| 1,000 | +2.5% | +1.7% | +7.3% |
| 1,000,000 | +1.8% | +3.8% | +15.4% |

Each percentage is the median extra time for a Python batch relative to direct C++ on
the same rows. One call per trajectory spreads the cost of crossing the Python boundary
over every waypoint. In this run, 128 rows were enough to bring all three within 7%.
The gap widened again for a million IK inputs, where the two paths use different
[allocation strategies](#kinematics-and-transforms).

The fastest alternative depends on what you are replacing.

- **Python loops.** Transforming 1,000 points took about 798 µs in a loop and 2.2 µs in
  one `apply_points` call. For a signed distance field, switching from one callback per
  point to one NumPy callback cut the sampling time by a factor of 48–55.
- **Direct C++.** The same 1,000 points took about 0.9 µs in Eigen. The C++ sphere
  function also beat the NumPy callback. Even a large gain over a Python loop can leave
  a measurable gap to C++.
- **More workers.** The one-worker collision numbers were much steadier on this busy
  machine. Four workers sometimes took longer on 256 states. Measure on your own scene
  before choosing a worker count.
- **Independent plans.** For four requests on four workers, `plan_each` took 0.554 s
  with TrajOpt and 0.522 s with OMPL. Sequential calls to `plan` took 2.075 s and
  2.103 s respectively. The 960 timed trajectories across all four planning cases
  passed the [trajectory checks](#motion-planning).

## All measurements

Times are medians for the **whole call** over 24 rounds. **Gain** divides the median
Python loop time by the median Python batch time. A dash means there is no scalar
comparison. **Δ** is the median of `100 × (Python / C++ − 1)` computed **within each
round**. Brackets show the middle half of those percentages, from the first to the
third quartile. They describe run-to-run variation. Negative values mean the Python
path took less time in the paired comparison. Scheduling, cache effects and differences
between the implementations can all influence the result.

For example, the million-pose forward kinematics medians were 0.625 s and 0.587 s.
Dividing those separate medians gives a 6.5% gap. Pairing calls from the same round
gives a median gap of 1.8%, with the middle half spanning −9.5% to +15.6%. That spread
is too wide to distinguish a small systematic difference on this machine.

For `Robot.contacts_each` and `TaskComposer.plan_each`, **Loop** and **Batch** include
the public Python API. The last three columns compare the same lower-level work from
Python and C++ with the inputs prepared. Only these two prepared times enter Δ.

--8<-- "docs/includes/batch-results.md"

## What the clocks include

The Python clock (`perf_counter_ns`) starts before the call and stops when the result is
available. It includes argument handling, checks, input copies and returned Python
objects. The C++ clock (`steady_clock`) runs inside a private benchmark module, after
argument conversion and before wrapping results for Python. It includes native output
allocation and computation. Both clocks stop before the caller discards the output.

The gap measures the cost of choosing the public Python path over the C++ implementation
shown here. Both call the same installed Tesseract libraries. The binding translation
units use nanobind's default size optimization (`-Os`). The direct C++ loops use `-O3`.
Compiler optimization, input validation, data layout and the algorithms used to collect
results all contribute. The experiment cannot isolate nanobind dispatch alone.

### Kinematics and transforms

The six-axis ABB IRB 2400 uses `base_link` and `tool0`. Joint positions come from the
middle 80% of each joint's limits, independently sampled with NumPy seed 2026. Smaller
batches use a prefix of the same sequence. The million-row cases each time **one real
call**. Inverse kinematics takes the corresponding forward poses and returns
**2,815,486 solutions** plus 1,000,001 offsets for the shared zero seed.

- The native FK loop reuses its link map. Jacobians cover the tool origin, a tool
  point, motion relative to `link_2` and that point relative to `link_2`.
- The batch IK call checks every rigid transform, builds the inputs and collects
  variable-length solutions into a contiguous array. The native loop consumes one
  pose at a time and reserves space for the eight possible OPW branches. Both return
  all branches in the same order. Their memory costs differ, especially at a million poses.
- The small Python loops keep lists of individual results. At a million rows, the
  loops write NumPy arrays directly to avoid retaining millions of Python objects.
  Verification compares every matrix, joint row and offset with the C++ results.
- Transform tests use the same poses and their translations as XYZ vectors. C++ checks
  rigidity for composition and per-pose direction transforms. Each distance-field test
  constructs a fresh field and reads all 16 × 16 × 16 distances to a sphere of radius
  0.6 m. Reading the grid forces evaluation of the lazy constructor. The scalar callback
  and the array callback use NumPy, and the C++ callback uses Eigen. Norms and sphere
  distances allow for floating-point rounding in the two libraries.

### Collision detection

Eight moving spheres pass eight fixed spheres on separate tracks. The Bullet BVH managers
receive 256 independent states or 256 start–end pairs from seed 560. Pose updates start
from a different position each time. The array conversions pack 478 real contacts.

The one-shot calls create their own manager clones. `ContactTestEach.run` reuses clones
between calls. C++ runs the same native engines, including pose checks and packing the
requested fields. The clock stops before transferring buffers to NumPy. The harness
compares the packed fields and offsets with C++ and matches each row to a scalar query.

`Robot.contacts_each` moves the ABB arm from a clear state into a box. The public calls
return tuples of contacts. The prepared comparison times forward kinematics and discrete
collision detection through to packed arrays. C++ passes the transforms directly to the
collision engine.

### Motion planning

Each case requests one or four independent joint moves in the same ABB scene, with four
Taskflow workers. The four moves have different starts and goals. The public baseline
calls `plan` sequentially. `plan_each` can run the requests concurrently. OMPL uses one
RRTConnect planner per request, a one-second limit, one solution and no optimization.
These are open paths. Harder scenes and other profiles can change the result.

The prepared clocks start with fresh graphs and contexts and time submission through
the last wait. Scene preparation, graph construction and trajectory extraction sit
outside those two clocks. Every returned trajectory must pass the same checks for
start, goal, finite positions, joint limits and reported collision casts. A failure
stops the run. Different valid paths are allowed, particularly for randomized OMPL.
The cast checks have [geometric limits](collision.md#when-a-cast-misses-a-rotating-link).

## Reproduce the comparison

Measured on 28 December 2026 on a 10-core Apple M1 Max with 64 GB of memory and macOS
15.3.2. The editable build used CPython 3.14.11, NumPy 2.5.5, nanobind 3.1.0 and Apple
Clang 17 in Release mode. The Python extensions and benchmark use the same Tesseract
libraries from [the checkout's native dependencies](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/dependencies.rosinstall).
This was a shared machine with other jobs running. The one-minute load average was 55.7
at launch and 98.1 at the end. Treat the results as one machine's measurements.

From a [source checkout](../getting-started/installation.md#developers-build-from-source)
on macOS or Linux, run the following commands.

```bash
pixi run install
pixi run bench-batched --output timings.csv
pixi run bench-batched-report timings.csv > tables.md
```

For a shorter run, use `pixi run bench-batched --section kinematics`. The other
sections are `transforms`, `distance-fields`, `contacts`, `planning` and `million`.
To rebuild the published tables without running any solvers, use
`pixi run bench-batched-report docs/assets/benchmarks/batched.csv`.

The runner warms up each path once, then interleaves all permutations in a shuffled
order with seed 2026. Twenty-four rounds balance every position for two, three or four
paths. BLAS and OpenMP thread limits are one. Only the explicitly parallel collision
and planning cases request more workers. The CSV preserves order and elapsed
nanoseconds for each whole call. Empty cells mean that a path was not measured.
