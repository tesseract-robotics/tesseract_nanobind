# Collision backend benchmarks

Coal is the fastest backend on these scenes: it wins every discrete and cast query on the
robot, the primitives and the convex hulls but one (a cast `FIRST` on the primitives), 1.3 to
3.2 times faster than Bullet's BVH managers, and the glass-upright TrajOpt plan takes about a
third of Bullet's time with the `DISCRETE` evaluator and about half with `CONTINUOUS`. FCL is
the slowest on all of those (about 3 to 7 times Bullet on `CLOSEST` and `ALL`) and the fastest
only on two overlapping triangle meshes, where
the backends do not report the same penetration anyway. Bullet's simple and BVH managers time
alike at this scene size. The numbers come from one machine, small scenes and one thread, and
the run below is preliminary: other test suites loaded the machine while it ran.

What the numbers support:

- For a planner on scenes like these (one robot, a few primitive or convex obstacles), Coal's
  managers do the same contact work in less time, and they report the same pairs as Bullet's.
  Bullet stays the default; switching is
  [one call per manager kind](../user-guide/collision.md#choosing-a-backend).
- FCL buys no speed on primitives or convex shapes. It is fast on concave triangle meshes, but
  see the margin caveat below before relying on its mesh results.

What they do not support:

- Large scenes. The robot scene has 11 objects; the broadphase of a BVH manager pays off with
  hundreds, which nothing here measures. That is also why Bullet's simple manager keeps up with
  its BVH manager.
- Other machines. One Apple M1 Max under macOS; the Linux and Windows wheels are not measured.
- The plan's share of collision work. A plan's time is not its queries' time: the backends
  report different distances (see the [user guide](../user-guide/collision.md)), so TrajOpt's
  iterations can differ, and a plan also clones managers and runs the solver. FCL's plan is
  faster than Bullet's although its queries are slower; why is not established.
  With the `CONTINUOUS` evaluator the pipeline's final contact check still runs on the active
  discrete manager, Bullet's BVH manager.
- Differences of a microsecond or two. Each timed call includes setting the transforms, the
  transforms-only rows, 1 to 7 µs, which is the same for every manager within a scene.

## Method

`tests/benchmarks/test_collision_backend_benchmarks.py` (#488) runs every manager of the test matrix
(`tests/contact_manager_backends.py`) on the same scenes with the same transforms, margin and
request:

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
pytest-benchmark then calibrates the rounds; the tables give the median and the interquartile
range. The plan benchmark plans the glass-upright problem of
`tests/tesseract_motion_planners/test_trajopt_backends.py` with one `TaskComposer` for the
whole run, one untimed warm-up plan and 20 timed plans per manager, and validates the last
trajectory.

!!! warning "FCL hides mesh penetration at a positive margin"
    With a margin above 0, FCL's manager answers with a distance query
    (`fcl_utils.cpp`, `distanceCallback`), and FCL's distance between overlapping triangle
    meshes is 0.0. The two meshes of the mesh scene at margin 0.05 m: FCL reports one contact at
    distance 0.0; Bullet and Coal report 192 contacts, the deepest at −0.028 m and −0.135 m. At
    margin 0 FCL runs its collision query and reports −0.112 m, so the mesh scene runs at margin
    0. Convex shapes and primitives are not affected.

## Rerun

On a quiet machine:

```bash
pixi run python -m tests.benchmarks.collision_backend_report
```

It runs the benchmarks serially (about 2.5 minutes), saves pytest-benchmark's JSON to
`build/collision_backend_benchmarks.json`, and rewrites the generated block below from that JSON
alone. `--json PATH` renders an earlier run without benchmarking; `--preliminary` marks a run
taken on a loaded machine. The prose above quotes this run's ratios: check them after a rerun.

<!-- collision-backend-benchmarks:begin (generated; do not edit) -->

!!! warning "Preliminary"
    Measured while other test suites ran on the same machine. Rerun on a quiet
    machine before drawing conclusions from small differences.

- Date: 2026-12-05
- Platform: Darwin 24.3.0 arm64, Apple M1 Max, 10 logical CPUs
- Python 3.14.10, `tesseract-robotics-nanobind` 0.36.0.0rc2.dev44
- Load average when the run started: 7.6
- Command: `pixi run python -m tests.benchmarks.collision_backend_report`
- Contact margin: robot 0.05 m, primitives 0.05 m, mesh 0 m, convex 0.05 m

Contact queries, median µs per call (Q1–Q3); the fastest manager of each row in bold.
A query sets the transforms and runs `contactTest`; the transforms-only rows time the
first part alone.

| discrete query | `BulletDiscreteBVHManager` | `BulletDiscreteSimpleManager` | `FCLDiscreteBVHManager` | `CoalDiscreteBVHManager` |
|---|---|---|---|---|
| robot, transforms only | 5.88 (5.79–6.04) | 5.92 (5.79–6) | **5.75 (5.67–5.88)** | 5.92 (5.83–6) |
| robot `FIRST` | 10.7 (10.6–10.9) | 9.96 (9.87–10.2) | 32.5 (31.8–33.2) | **7.46 (7.33–7.54)** |
| robot `CLOSEST` | 19 (18.7–19.5) | 19 (18.9–19.6) | 70.9 (69–72.9) | **9.04 (8.96–9.12)** |
| robot `ALL` | 19.3 (18.8–19.5) | 19.2 (18.9–19.8) | 71.8 (70.2–73.3) | **8.83 (8.63–9)** |
| primitives, transforms only | 2.9 (2.83–2.94) | **2.81 (2.77–2.87)** | 2.9 (2.85–2.96) | 2.83 (2.77–2.88) |
| primitives `FIRST` | 4.88 (4.79–4.96) | 8.71 (8.58–8.96) | 22.3 (21.6–22.9) | **3.13 (3.08–3.21)** |
| primitives `CLOSEST` | 15 (14.7–15.2) | 15.6 (15.4–16) | 105 (103–107) | **6.67 (6.17–7)** |
| primitives `ALL` | 15.1 (14.7–15.3) | 15.7 (15.5–16.2) | 105 (103–107) | **6.67 (6.21–7)** |
| mesh, transforms only | **1.69 (1.65–1.72)** | 1.69 (1.67–1.74) | 1.74 (1.69–1.76) | 1.72 (1.68–1.75) |
| mesh `FIRST` | 45.3 (43.6–49.9) | 48.1 (46.5–51.4) | **6.42 (6.29–6.5)** | 8.17 (8.04–8.37) |
| mesh `CLOSEST` | 235 (228–246) | 258 (247–281) | **47.4 (46.1–47.6)** | 85.6 (83.8–87.7) |
| mesh `ALL` | 231 (226–240) [44 contacts] | 258 (250–273) [44 contacts] | **48.2 (46.9–48.6)** [45 contacts] | 89.4 (87.4–90) [48 contacts] |
| convex, transforms only | 1.72 (1.68–1.75) | **1.67 (1.64–1.69)** | 1.72 (1.69–1.76) | 1.71 (1.69–1.75) |
| convex `FIRST` | 7.17 (7.12–7.37) | 7.5 (7.33–7.58) | 20.2 (19.8–20.7) | **5.38 (5.25–5.46)** |
| convex `CLOSEST` | 7.21 (7.13–7.42) | 7.5 (7.42–7.58) | 20.3 (19.8–20.7) | **5.42 (5.29–5.5)** |
| convex `ALL` | 7.17 (7.08–7.38) | 7.5 (7.33–7.58) | 20.4 (20–20.8) | **5.38 (5.29–5.46)** |

| cast query | `BulletCastBVHManager` | `BulletCastSimpleManager` | `CoalCastBVHManager` |
|---|---|---|---|
| robot, transforms only | 6.96 (6.88–7.08) | **6.79 (6.71–6.92)** | 7.58 (7.5–7.71) |
| robot `FIRST` | 20.9 (20.5–21) | 17.5 (17.3–18) | **9.54 (9.33–9.83)** |
| robot `CLOSEST` | 41 (39.9–41.3) | 39.8 (39.7–41.3) | **13 (12.8–13.4)** |
| robot `ALL` | 41.1 (40–41.3) | 39.9 (39.7–41.3) | **13 (12.9–13.3)** |
| primitives, transforms only | 2 (1.99–2.06) | **1.75 (1.74–1.79)** | 2.35 (2.31–2.42) |
| primitives `FIRST` | **11.6 (11.3–11.7)** | 43.7 (43.5–45.1) | 15.7 (8.42–16.6) |
| primitives `CLOSEST` | 161 (157–162) | 156 (155–161) | **68.2 (66.4–70.9)** |
| primitives `ALL` | 160 (156–162) | 156 (155–162) | **70 (68.2–72.9)** |
| convex, transforms only | 0.975 (0.967–0.99) | **0.95 (0.942–0.967)** | 1.05 (1.04–1.07) |
| convex `FIRST` | 15.5 (15.3–16) | 15.5 (15.3–16) | **9.63 (9.54–9.88)** |
| convex `CLOSEST` | 15.5 (15.3–16) | 15.6 (15.4–16) | **9.62 (9.54–9.83)** |
| convex `ALL` | 15.4 (15.3–16) | 15.7 (15.5–16) | **9.67 (9.58–9.92)** |

Glass-upright TrajOpt plan, one held `TaskComposer`, one warm-up plan per manager:

| manager | evaluator | median (s) | Q1–Q3 (s) | rounds |
|---|---|---|---|---|
| `BulletDiscreteBVHManager` | `DISCRETE` | 0.0326 | 0.0318–0.0337 | 20 |
| `BulletDiscreteSimpleManager` | `DISCRETE` | 0.034 | 0.0333–0.0349 | 20 |
| `FCLDiscreteBVHManager` | `DISCRETE` | 0.0173 | 0.017–0.0175 | 20 |
| `CoalDiscreteBVHManager` | `DISCRETE` | 0.0111 | 0.0109–0.0113 | 20 |
| `BulletCastBVHManager` | `CONTINUOUS` | 0.0448 | 0.0433–0.0457 | 20 |
| `BulletCastSimpleManager` | `CONTINUOUS` | 0.0454 | 0.0436–0.0466 | 20 |
| `CoalCastBVHManager` | `CONTINUOUS` | 0.0242 | 0.0229–0.0252 | 20 |

<!-- collision-backend-benchmarks:end -->
