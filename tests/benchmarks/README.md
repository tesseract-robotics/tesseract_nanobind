# Benchmarks

## Python batches against C++

On macOS or Linux, build the checkout and run the paired comparison outside pytest.

```bash
pixi run install
pixi run bench-batched --output timings.csv
```

The task builds [a private reference module](batched/CMakeLists.txt) under
`.native/batched/` against the same libraries as the editable install. It never ships in
the wheel. Use `--section kinematics`, `transforms`, `distance-fields`, `contacts`,
`planning` or `million` for a subset. Use `--rounds 1` for a correctness check. Use the
default 24 rounds for balanced timing comparisons.

The [benchmark report](../../docs/user-guide/batch-benchmarks.md) explains the clocks,
the difference between prepared and public calls, and how to reproduce the tables.

## Pytest benchmarks

Run `pixi run test-benchmark` for timings. Under xdist the benchmark plugin makes one
untimed call. The same motion checks run in either mode.

Planning cases use one warm-up and fixed rounds without calibration. A dependent
example sums the wall intervals of its `TaskComposer.plan` calls. Before each call
the test captures the named start, all requested goals and a copy of the scene.
The result must visit the intermediate goals in order, even when both endpoints
are home. The checks run outside both timers before the next phase can use that
result. Each online request plans from the original pose with the person at that
iteration's location.

The JSON `extra_info` records attempts, valid plans, failures, timeouts, elapsed solve
seconds and elapsed wall seconds. Valid plans per second uses the wall time of
**all** measured calls, including failures. Only an explicit timeout counts as a
timeout. The `unchecked` field records
the omitted collision check for intentional contact during a pick. A missing named start
or an uncheckable target fails the benchmark. A failed case reports the offending round,
solve, request and counts in the test failure and publishes no timing row.

In JSON, `requests` counts all requested slots and `requests_per_call` gives the
size of each independent problem set. `attempts` counts scalar calls and batch slots
with attributable results. A raised batch exception counts once in `batch_exceptions`,
including once in `batch_timeouts` for a timeout. Slots without attributable outcomes
count as `unobserved_batch_slots`. They may never have started.

The trajectory check rejects reported cast contacts at the configured joint-space step.
It cannot establish continuous geometric clearance. See [the validator](../planning_validity.py)
and [the CI mutations](../test_planning_measurements.py).

The batched-API benchmark times calls whose results the normal suite checks bitwise against
the loop.

| File | What it times |
|---|---|
| `test_planning_benchmarks.py` | Sum of solve times per example run, and the freespace examples at 1, 2, 4 and 8 OMPL planners |
| `test_parallel_scaling.py` | OMPL planner count against solve time on a sphere-obstacle freespace problem, with `optimize=True` and `optimize=False` |
| `test_qp_solver_scaling.py` | Independent QP solves (OSQP, PIQP) from a pool of 4 and 8 threads against a loop; asserts 3x on 4 threads for QPs of 1 ms and more, and bit-identical solutions |
| `test_pose_accessors.py` | `Pose` scalar accessors; asserts the ratios the `transforms.py` perf note claims |
| `test_batched_api.py` | Kinematics and transforms against a Python loop, plus FK, Jacobian and IK split across 1–8 threads. The normal suite checks the results in `tests/tesseract_kinematics/test_batched_kinematics.py`. |
| `test_contact_test_each.py` | `DiscreteContactManager.contactTest_each` against the Python loop of `setCollisionObjectsTransform` / `contactTest` / `to_arrays()` split over threads, and against itself on 1 and 8 threads; asserts lower bounds on the ratios the Batched API page quotes. Its results are checked against the loop in the normal suite (`tests/tesseract_collision/test_contact_test_each.py`); `scripts/bench_contact_test_each.py` (`pixi run bench-contact-test-each MODE`) is the evidence bench: speed-up against M on a coherent trajectory, paired interleaved comparisons (median and IQR of the per-round ratio, load average per round), the dynamically scheduled Python-thread control, the 1-18 thread curve, the process ceiling, the cost split and a profiling loop |
| `freespace_problems.py` | The scaling problem. Its correctness tests run in the normal suite (`tests/test_freespace_benchmark_problems.py`) |
| `test_collision_backend_benchmarks.py` | Contact queries (`FIRST` / `CLOSEST` / `ALL`) on every manager of the backend matrix, and the glass-upright TrajOpt plan per backend (#488); `collision_backend_report.py` writes `docs/developer/collision-backend-benchmarks.md` |

```bash
pixi run test-benchmark
pixi run pytest tests/benchmarks --benchmark-only --benchmark-json=results.json
pixi run python tests/benchmarks/plot_benchmarks.py results.json
```

## Independent motion programs

On Linux and macOS, `pixi run bench-plan-each` writes CSV. Each combination of
pipeline, request count and API runs in a fresh process. The first call includes
lazy executor creation. Seven more calls reuse that executor. Each round measures
one wall interval through result collection, covering the full scalar `plan` loop
or one blocking `plan_each` call. Program construction, scene capture, plugin
factory loading and path validation stay outside the timer.

The scalar loop and `plan_each` both have four Task Composer workers. Each OMPL
request uses one RRTConnect planner, a one-second limit and the first solution.
The fixture blocks one target in the correctness tests. The timed requests use
only clear targets. Each result must reach its own named start and goal, respect
joint order and limits, and pass the configured segment casts. Both the CSV and
pytest benchmark use the same checks. A failed request preserves its slot. The
other independent requests are still checked.

`valid_per_s` divides the valid count by `elapsed_wall_s`, including failed calls.
`elapsed_solve_s` sums just the planner invocations. In the CSV, `requests` gives
the number per call and `requested` the total for that phase. `success_fraction`
divides the valid count by `attempted` and is blank without observed attempts.
The `failures` and `timeouts` counts are disjoint. Batch exceptions and unobserved
slots are reported separately. The CSV retains both phases after an exception
and the process exits with the failing case, round and diagnostic.
`peak_mib` is the process high-water resident memory through each phase, including
setup, native libraries and validation. The repeated phase includes the earlier peak.

## Why more planners do not make this problem faster

The measured table is at the top of `test_parallel_scaling.py`, with its hardware and method.
Two facts explain it:

- With `optimize=True` OMPL keeps improving the path until `planning_time` is spent, so extra
  planners add threads, not speed.
- With `optimize=False` the first solution ends the call, but the sphere problem is solved by
  one planner in about 100 ms; thread start-up then
  outweighs the extra samplers.

Parallel planners pay off on problems where finding any solution is slow: narrow passages,
many obstacles, tight margins. Hold one `TaskComposer` for every timed call: building one
loads the plugins again (about 4 s) and swamps the planning time.
