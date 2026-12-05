# Collision backend benchmarks

Coal is the fastest backend on these scenes. On the robot, the primitives and the convex hulls
it answers every discrete and cast query 1.3 to 3.1 times faster than Bullet's BVH managers, and
the glass-upright TrajOpt plan takes 0.37 of Bullet's time with the `DISCRETE` evaluator and
0.61 with `CONTINUOUS`. FCL is 2.5 to 6.5 times slower than Bullet on those scenes and the
fastest only on two overlapping triangle meshes (4.8 to 6.8 times Bullet, 1.3 to 1.8 times
Coal), where the backends do not report the same penetration anyway. Bullet's simple and BVH
managers time alike at this scene size, except `FIRST` on the primitives, where the simple one
is 1.8 (discrete) and 3.9 (cast) times slower. The query times repeat to a few percent between
runs on a loaded machine; the plan times only to about 20 %, their ratios between backends
better.

What the numbers support:

- For a planner on scenes like these (one robot, a few primitive or convex obstacles), Coal's
  managers do the same contact work in less time, and they report the same pairs as Bullet's.
  Bullet stays the default; switching is
  [one call per manager kind](../user-guide/collision.md#choosing-a-backend).
- FCL buys no speed on primitives or convex shapes. It is fast on concave triangle meshes, but
  see the margin caveat below before relying on its mesh results.
- A plan's time follows the cost of cloning a manager more than the cost of a query. FCL's
  queries are 2.8 to 3.6 times slower than Bullet's on the robot, yet its `DISCRETE` plan takes
  18.2 ms to Bullet's 31.8 ms. On the robot scene a clone takes 450 µs on Bullet's BVH manager,
  6.4 µs on FCL's and 4.4 µs on Coal's (minimum of 20 × 200 clones), and TrajOpt's collision
  evaluators clone managers during a plan of 11 states. The 13.6 ms gap matches about 30 Bullet
  clones. The clones per plan are not counted, so this is an explanation consistent with the
  numbers, not a measured one.

What they do not support:

- Coal's lead on the cast `FIRST` on the primitives. It wins there by its minimum (8.62 µs to
  Bullet's 11.4) and loses by its median (16.4 to 11.6): its times fall into two groups, and
  what decides which one a call lands in is not established.
- Large scenes. The robot scene has 11 objects; the broadphase of a BVH manager pays off with
  hundreds, which nothing here measures. That is also why Bullet's simple manager keeps up with
  its BVH manager.
- Other machines. One Apple M1 Max under macOS; the Linux and Windows wheels are not measured.
- Plan times to better than about 20 %. Two runs back to back gave plan minima 4 to 20 % apart
  (see Method). Ratios between backends within one run moved less: Coal's `DISCRETE` plan took
  0.368 and 0.374 of Bullet's.
- With the `CONTINUOUS` evaluator the pipeline's final contact check still runs on the active
  discrete manager, Bullet's BVH manager, so the cast plans are not all-Coal or all-Bullet.
- Differences of a microsecond or two. Each timed call includes setting the transforms, the
  transforms-only rows, 1 to 8 µs, which is about the same for every manager within a scene.

## Method

`tests/benchmarks/test_collision_backend_benchmarks.py` (#488) runs every manager of the test
matrix (`tests/contact_manager_backends.py`) on the same scenes with the same transforms, margin
and request:

| scene | objects | discrete pose | cast motion |
|---|---|---|---|
| robot | glass-upright KUKA iiwa and its 0.15 m sphere (11 links, the 8 moving ones active) | halfway between the example's start and end: links 5, 6 and 7 at the sphere | start to end |
| primitives | box, sphere, cylinder, capsule, cone, each stacked 0.3 m over a static primitive of another shape | stacked, penetrating | from 1 m above to 1 m below |
| mesh | two triangle meshes of a 0.25 m sphere (upstream's `collision_mesh_mesh_unit`), 0.2 m apart | overlapping | not run |
| convex | the convex hulls of those meshes | overlapping | from x = −1 m to x = 1 m |

Before timing, each benchmark runs 20 untimed queries (the first ones build bounding-volume
trees), then checks the result: `CLOSEST` and `ALL` report exactly the pairs the scene puts in
contact, with a penetration among them; `FIRST` reports one of them (which one depends on the
backend). Every manager passed those checks, so each row compares equal work. On the mesh scene
`ALL` reports a different number of contacts per backend (44 to 48), shown in the table.
pytest-benchmark then calibrates the rounds (thousands per query case). The plan benchmark plans
the glass-upright problem of `tests/tesseract_motion_planners/test_trajopt_backends.py` with one
`TaskComposer` for the whole run, one untimed warm-up plan and 50 timed plans per manager, and
validates the last trajectory.

The machine is shared: other test suites run beside the benchmarks. Load can only add time to a
call, so each case is reported by its minimum over the rounds, with the median beside it. Two
full runs back to back (load average 34.5 and 33.2 at their starts, rising to 148 during the
second) agreed case by case as follows, as |ratio − 1| of the second run's value to the first's:

| cases | statistic | median | worst | worst case |
|---|---|---|---|---|
| 100 queries | minimum | 1.4 % | 14.3 % | FCL, primitives `FIRST` (11.4 % on `ALL`; every other case under 5.4 %) |
| 100 queries | median | 1.3 % | 5.6 % | Bullet cast, convex transforms only |
| 7 plans | minimum | 11.4 % | 19.8 % | Bullet simple, `DISCRETE` (every plan slower in the second run) |
| 7 plans | median | 58 % | 86 % | Coal, `DISCRETE` |

For the queries, thousands of rounds make both statistics repeat; the minimum is the one load
cannot raise. For the plans the median follows the load and the minimum does not fully escape
it: 50 plans of 10 to 50 ms each rarely all run undisturbed on a machine loaded to several times
its core count. `pixi run python -m tests.benchmarks.collision_backend_report --compare A B`
prints this comparison for any two runs' JSON.

!!! warning "FCL hides mesh penetration at a positive margin"
    With a margin above 0, FCL's manager answers with a distance query
    (`fcl_utils.cpp`, `distanceCallback`), and FCL's distance between overlapping triangle
    meshes is 0.0. The two meshes of the mesh scene at margin 0.05 m: FCL reports one contact at
    distance 0.0; Bullet and Coal report 192 contacts, the deepest at −0.028 m and −0.135 m. At
    margin 0 FCL runs its collision query and reports −0.112 m, so the mesh scene runs at margin
    0. Convex shapes and primitives are not affected.

## Rerun

```bash
pixi run python -m tests.benchmarks.collision_backend_report
```

It runs the benchmarks serially (2.5 to 5 minutes on the loaded machine), saves
pytest-benchmark's JSON to `build/collision_backend_benchmarks.json`, and rewrites the generated
block below from that JSON alone, stamping the date, platform, wheel version and load average
from the running environment. `--json PATH` renders an earlier run without benchmarking. The
prose above quotes the ratios of the run below: check them after a rerun.

<!-- collision-backend-benchmarks:begin (generated; do not edit) -->

- Date: 2026-12-05
- Platform: Darwin 24.3.0 arm64, Apple M1 Max, 10 logical CPUs
- Python 3.14.10, `tesseract-robotics-nanobind` 0.36.0.0rc2.dev64
- Load average when the run started: 33.2
- Command: `pixi run python -m tests.benchmarks.collision_backend_report`
- Contact margin: robot 0.05 m, primitives 0.05 m, mesh 0 m, convex 0.05 m

Contact queries, minimum µs per call over the rounds (median in brackets); the manager
with the lowest minimum of each row in bold. A query sets the transforms and runs
`contactTest`; the transforms-only rows time the first part alone.

| discrete query | `BulletDiscreteBVHManager` | `BulletDiscreteSimpleManager` | `FCLDiscreteBVHManager` | `CoalDiscreteBVHManager` |
|---|---|---|---|---|
| robot, transforms only | 5.92 (6.13) | 5.87 (6.13) | **5.83 (6.04)** | 5.92 (6.13) |
| robot `FIRST` | 10.8 (11.1) | 10.1 (10.3) | 30.7 (32.3) | **7.33 (7.58)** |
| robot `CLOSEST` | 19.2 (19.5) | 19.5 (19.7) | 67 (72) | **8.92 (9.21)** |
| robot `ALL` | 19.2 (19.5) | 19.5 (19.8) | 68.2 (71.9) | **8.92 (9.17)** |
| primitives, transforms only | 3.04 (3.25) | **2.96 (3.1)** | 3 (3.15) | 3 (3.21) |
| primitives `FIRST` | 4.79 (5.08) | 8.83 (9.08) | 18.2 (22.6) | **3.29 (3.54)** |
| primitives `CLOSEST` | 14.9 (15.3) | 15.9 (16.3) | 96.5 (101) | **6.29 (7.29)** |
| primitives `ALL` | 14.9 (15.3) | 16 (16.3) | 87.2 (105) | **6.29 (7.25)** |
| mesh, transforms only | 1.74 (1.82) | 1.71 (1.79) | **1.69 (1.78)** | 1.71 (1.79) |
| mesh `FIRST` | 42.4 (44.2) | 46.2 (48.2) | **6.25 (6.5)** | 8.12 (8.5) |
| mesh `CLOSEST` | 231 (235) | 254 (259) | **47.1 (47.5)** | 84.9 (88.2) |
| mesh `ALL` | 233 (237) [44 contacts] | 255 (261) [44 contacts] | **48 (48.4)** [45 contacts] | 86.2 (88.9) [48 contacts] |
| convex, transforms only | 1.72 (1.81) | **1.69 (1.79)** | 1.71 (1.79) | 1.71 (1.79) |
| convex `FIRST` | 7.21 (7.46) | 7.29 (7.5) | 18 (20.2) | **5.21 (5.42)** |
| convex `CLOSEST` | 7.21 (7.46) | 7.29 (7.5) | 18.1 (20.3) | **5.21 (5.46)** |
| convex `ALL` | 7.25 (7.46) | 7.29 (7.5) | 18.1 (20.3) | **5.21 (5.42)** |

| cast query | `BulletCastBVHManager` | `BulletCastSimpleManager` | `CoalCastBVHManager` |
|---|---|---|---|
| robot, transforms only | 7.21 (7.42) | **6.92 (7.12)** | 7.79 (8.08) |
| robot `FIRST` | 20.9 (21.2) | 18 (18.2) | **9.25 (10.3)** |
| robot `CLOSEST` | 40.9 (41.3) | 41.3 (41.7) | **13.4 (13.8)** |
| robot `ALL` | 41.1 (41.5) | 41.4 (41.7) | **13.4 (13.8)** |
| primitives, transforms only | 2.08 (2.19) | **1.82 (1.9)** | 2.44 (2.56) |
| primitives `FIRST` | 11.4 (11.6) | 45 (45.4) | **8.62 (16.4)** |
| primitives `CLOSEST` | 159 (161) | 160 (161) | **65.2 (69.6)** |
| primitives `ALL` | 159 (161) | 160 (161) | **65.3 (69.2)** |
| convex, transforms only | 1.02 (1.06) | **1 (1.04)** | 1.1 (1.14) |
| convex `FIRST` | 15.8 (16) | 15.7 (16) | **9.79 (10)** |
| convex `CLOSEST` | 15.8 (16) | 15.7 (16) | **9.79 (10)** |
| convex `ALL` | 15.8 (16) | 15.7 (16) | **9.79 (10)** |

Glass-upright TrajOpt plan, one held `TaskComposer`, one warm-up plan per manager; the
lowest minimum per evaluator in bold:

| manager | evaluator | minimum (ms) | median (ms) | rounds |
|---|---|---|---|---|
| `BulletDiscreteBVHManager` | `DISCRETE` | 31.8 | 47.6 | 50 |
| `BulletDiscreteSimpleManager` | `DISCRETE` | 36.1 | 48.4 | 50 |
| `FCLDiscreteBVHManager` | `DISCRETE` | 18.2 | 28.8 | 50 |
| `CoalDiscreteBVHManager` | `DISCRETE` | **11.9** | 26.2 | 50 |
| `BulletCastBVHManager` | `CONTINUOUS` | 46.6 | 82.1 | 50 |
| `BulletCastSimpleManager` | `CONTINUOUS` | 43.9 | 85.8 | 50 |
| `CoalCastBVHManager` | `CONTINUOUS` | **28.6** | 49.8 | 50 |

<!-- collision-backend-benchmarks:end -->
