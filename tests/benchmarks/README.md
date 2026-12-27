# Benchmarks

Run serially with `pixi run test-benchmark` (pytest-benchmark disables itself under xdist).
Every planning benchmark validates the result it times with `assert_trajectory_valid`; a fast
but unusable trajectory fails. The batched-API benchmark times calls whose results the normal
suite checks bitwise against the loop.

| File | What it times |
|---|---|
| `test_planning_benchmarks.py` | Each planning example's `run()`, and the freespace examples at 1, 2, 4 and 8 OMPL planners |
| `test_parallel_scaling.py` | OMPL planner count against solve time on a sphere-obstacle freespace problem, with `optimize=True` and `optimize=False` |
| `test_qp_solver_scaling.py` | Independent QP solves (OSQP, PIQP) from a pool of 4 and 8 threads against a loop; asserts 3x on 4 threads for QPs of 1 ms and more, and bit-identical solutions |
| `test_pose_accessors.py` | `Pose` scalar accessors; asserts the ratios the `transforms.py` perf note claims |
| `test_batched_api.py` | Every batched call (`calcFwdKin_each`, `calcInvKin_each`, `compose_each`, ...) against the Python loop it replaces, and FK / Jacobian / IK split across 1-8 threads; asserts lower bounds on the ratios the user guide's Batched API page quotes. Its results are checked bitwise in the normal suite (`tests/tesseract_kinematics/test_batched_kinematics.py`) |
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
lazy executor creation. Seven more calls reuse that executor. Timing covers
preparing, running and collecting the plans. Scene construction, plugin factory
loading and path validation happen outside the timer.

The scalar loop and `plan_each` both have four Task Composer workers. Each OMPL
request uses one RRTConnect planner, a one-second limit and the first solution.
The fixture blocks one target in the correctness tests. The timed requests use
only clear targets. Each result must reach its own start and goal, respect joint
order and limits and pass the continuous collision check. A bad path fails the run.

`valid_per_s` is the number of validated plans divided by elapsed planning time.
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
