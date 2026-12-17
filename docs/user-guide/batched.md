# Batched API

If you have many configurations, poses or transforms, pass them as one numpy array instead of
looping in Python. Each batched call crosses into C++ once, computes every row there and returns
one array. Row for row, the result is bitwise what the single-sample call returns: the batched
call makes the same upstream call with the same values. On a 6-joint arm, batched forward
kinematics is **6× faster** than a Python loop over `calcFwdKin`, and inverse kinematics is
**5.1× faster**. The kinematics calls also release the GIL, so splitting the rows across threads
multiplies the gain. With 8 threads on one group, forward kinematics costs **85 ns a row against
2.8 µs in the loop (33×)**, IK **232 ns against 5.8 µs (25×)** and Jacobians **164 ns against
2.2 µs (13×)** (see [threads](#split-rows-across-threads)).

| Call | In | Out | Each row is |
|---|---|---|---|
| `JointGroup.calcFwdKin_each(q, link_ids)` | `(M, N)` rad | `(M, L, 4, 4)`, group base frame, m | `calcFwdKin(q[m])[link].matrix` |
| `JointGroup.calcJacobian_each(q, ...)` | `(M, N)` rad, the four `calcJacobian` argument forms | `(M, 6, N)` | `calcJacobian(q[m], ...)` |
| `KinematicGroup.calcInvKin_each(poses, wf, tip, seed)` | `(M, 4, 4)` and an `(N,)` or `(M, N)` seed | `(S, N)` solutions and `(M + 1,)` offsets | `calcInvKin(KinGroupIKInput(Isometry3d(poses[m]), wf, tip), seed)` |
| `Environment.link_transforms_batch(joint_ids, q, link_ids)` | `(M, N)` rad | `(M, L, 4, 4)`, world frame, m | `getState(joint_ids, q[m]).link_transforms[link].matrix` |
| `calcManipulabilityVolume_each(J)` | `(M, 6, n)` | `(M,)` | `calcManipulabilityVolume(J[m])` |
| `Isometry3d.compose_each(T)` / `precompose_each(T)` | `(M, 4, 4)` | `(M, 4, 4)` | `self * Isometry3d(T[m])` / `Isometry3d(T[m]) * self` |
| `Isometry3d.apply_points(p)` / `apply_directions(v)` | `(M, 3)` | `(M, 3)` | `self * p[m]` / the rotation applied to `v[m]` |
| `apply_directions_each(T, v)` | `(M, 4, 4)`, `(M, 3)` | `(M, 3)` | `T[m]`'s rotation applied to `v[m]` |
| `orthonormality_residual_each(T)`, `rotation_determinant_each(T)`, `norm_each(v)` | `(M, 4, 4)` / `(M, 3)` | `(M,)` | the single readout of row `m` |
| `ContactManager.setCollisionObjectsTransform(ids, T)` | `K` ids, `(K, 4, 4)` | (sets) | the `(ids, list[Isometry3d])` overload |
| `ContactResultMap.to_arrays()` | (reads) | `ContactArrays` | one row per contact ([Collision](collision.md#reading-every-result-as-arrays)) |
| `DiscreteContactManager.contactTest_each(ids, T, request, threads)` | `K` ids, `(M, K, 4, 4)` | `ContactArrays` and `(M + 1,)` offsets | the contacts of configuration `m`: set `ids` to `T[m]`, `contactTest`, `to_arrays()` ([below](#contact-queries)) |
| `ContactTestEach(manager, threads).run(ids, T, request)` | `K` ids, `(M, K, 4, 4)` | as `contactTest_each` | the same, on workers and clones kept between calls ([below](#keeping-the-workers-contacttesteach)) |

Any C-contiguous float64 array is read in place; any other layout or dtype is converted first.
The batched calls refuse input the single call would refuse, and they check it before computing
any row: a joint count other than the group's raises `ValueError`, a link outside the group
raises `KeyError`, and a pose that is not a rigid transform raises `NotRotationError`, naming its
row.

## Forward kinematics

```python
manip = env.getKinematicGroup("manipulator")
limits = manip.getLimits().joint_limits
rng = np.random.default_rng(0)
qs = rng.uniform(0.8 * limits[:, 0], 0.8 * limits[:, 1], size=(1000, 6))  # (M, N), rad

poses = manip.calcFwdKin_each(qs, ["tool0", "link_2"])  # (1000, 2, 4, 4) in base_link, m
assert np.array_equal(poses[7, 0], manip.calcFwdKin(qs[7])["tool0"].matrix)
```

The single call `calcFwdKin` returns every link of the group as a dict of `Isometry3d`. The
batched call returns only the links you name, so name only the ones you read. To get a pose
relative to a moving link, for example a tool in the frame of a part held by a positioner, invert
and compose in numpy over the whole stack:

```python
tool, part = poses[:, 0], poses[:, 1]
tool_in_part = np.linalg.inv(part) @ tool  # (1000, 4, 4): part⁻¹ · tool, row by row
```

`Environment.link_transforms_batch` does the same through the environment's state solver. It
reports world-frame poses of any link in the scene and leaves the joints outside `joint_ids` at
their current values. It costs about 2.7× `calcFwdKin_each` per row (table below).

## Jacobians

`calcJacobian_each` takes the same trailing arguments as `calcJacobian`, in all four forms:

```python
J = manip.calcJacobian_each(qs, "tool0")                    # (1000, 6, 6) in base_link
J_point = manip.calcJacobian_each(qs, "tool0", [0.0, 0.0, 0.15])  # at a point on tool0 (m, tool0 frame)
J_rel = manip.calcJacobian_each(qs, "link_2", "tool0")      # tool0 relative to link_2
assert np.array_equal(J_rel[3], manip.calcJacobian(qs[3], "link_2", "tool0"))
```

Pass the stack straight to `calcManipulabilityVolume_each` to get the manipulability along a
path (see [Singularity detection](kinematics.md#singularity-detection)):

```python
from tesseract_robotics.kinematics import calcManipulabilityVolume_each

volumes = calcManipulabilityVolume_each(J)  # (1000,)
```

## Inverse kinematics

A pose can have any number of solutions, including none, so all the solutions come back in one
`(S, N)` array, together with `(M + 1,)` offsets. Pose `i`'s solutions are rows
`offsets[i]:offsets[i + 1]`, in the order `calcInvKin` returns them:

```python
targets = poses[:, 0]  # (1000, 4, 4): tool0 in base_link
solutions, offsets = manip.calcInvKin_each(targets, "base_link", "tool0", np.zeros(6))

per_pose = np.split(solutions, offsets[1:-1])  # list of (K_i, 6) arrays, when you want a list
counts = np.diff(offsets)                      # solutions per pose; 0 means unreachable
assert counts.min() > 0                        # every target came from FK
```

Picking one solution per pose stays in numpy. For example, take the solution nearest a
reference configuration. `calcInvKin` wraps each redundancy-capable joint (all six on the
IRB2400) into [-π, π), so wrap the reference the same way before comparing. Otherwise a sample
with |q6| > π, about 40 % of these, finds its own configuration 2π away:

```python
reference = (qs + np.pi) % (2 * np.pi) - np.pi        # qs wrapped into [-π, π), as IK returns
pose_of = np.repeat(np.arange(len(targets)), counts)  # which pose each solution solves
distance = np.linalg.norm(solutions - reference[pose_of], axis=1)
order = np.lexsort((distance, pose_of))               # by pose, then by distance
nearest = solutions[order[offsets[:-1]]]              # (1000, 6): the first of each pose's run
# OPW recovers each source configuration to about 2e-8 rad; 1e-6 rad leaves 50x margin
assert np.allclose(nearest, reference, rtol=0.0, atol=1e-6)
```

To get the solutions 2π away as well, pass them through `getRedundantSolutions` with the
group's limits.

`seed` is one `(N,)` seed for every pose or an `(M, N)` array with one seed per pose. OPW and UR
ignore the seed; numerical solvers such as KDL start from it.

## Contact queries

`DiscreteContactManager.contactTest_each` checks M configurations of the same scene in one call.
A configuration is a pose for each of K collision objects, typically a robot's links at one
joint state (`link_transforms_batch` gives them in the world frame). For each configuration it
does what this loop does, and returns every configuration's contacts as one `ContactArrays`
plus `(M + 1,)` offsets:

```python
from tesseract_robotics.collision import ContactRequest, ContactResultMap, ContactTestType

manager = env.getDiscreteContactManager()
manager.setDefaultCollisionMargin(0.05)                       # m: report pairs within 5 cm
link_ids = list(manager.getActiveCollisionObjects())          # K moving objects
T = env.link_transforms_batch(manip.getJointIds(), qs, link_ids)  # (M, K, 4, 4), world frame, m
request = ContactRequest(ContactTestType.ALL)
arrays, offsets = manager.contactTest_each(link_ids, T, request, threads=8)
assert offsets.shape == (len(qs) + 1,)

# the same contacts, one configuration at a time
for m in range(5):
    manager.setCollisionObjectsTransform(link_ids, T[m])
    results = ContactResultMap()
    manager.contactTest(results, request)
    rows = results.to_arrays()  # arrays rows offsets[m]:offsets[m + 1], up to canonical form
    assert len(rows.distance) == offsets[m + 1] - offsets[m]
```

Configuration `m`'s contacts are rows `offsets[m]:offsets[m + 1]` of every `ContactArrays`
field; `np.diff(offsets)` counts them, 0 for a free configuration. `links` and `link_index`
span the whole batch.

How it works, and the rules it keeps:

- **One C++ call, the GIL released throughout.** The call checks its arguments with the GIL
  held (K ids against axis 1 of `T`, every pose by `Isometry3d(matrix)`'s rule, so nothing runs
  if any pose is refused), releases the GIL for the whole batch (transform updates, broad and
  narrow phase, copying the results into the output buffers), and takes it back only to hand the
  buffers to numpy. Threads calling it, or anything else, run in parallel.
- **The manager is not changed.** The batch runs on `clone()`s of the manager, one per worker
  thread, made inside the call (or kept by a [`ContactTestEach`](#keeping-the-workers-contacttesteach)). Objects other than `ids` keep the poses, enabled state, margins
  and validators they have in the manager. Afterwards the manager is as it was, so it is safe to
  call from several Python threads at once (a concurrent `setCollisionObjectsTransform` or
  `addCollisionObject` on the same manager is not).
- **Dynamic scheduling.** `threads` workers (a [Taskflow](https://taskflow.github.io/) executor)
  claim configurations in chunks of `ContactTestEach.chunk` (8) from a shared counter, so a
  worker on a slower core, or one that draws costly configurations, takes fewer. No fixed split:
  on a machine with mixed core types (an M5 Pro's "Super" and performance cores) the slow cores
  do not set the wall time. A chunk of 8 makes the claim (one atomic add on a counter all
  workers share) cheap against 8 contact tests, and still gives 32 chunks for M = 256 on 18
  workers. `threads` above M runs M workers. The calling thread waits while the workers run
  the batch. Below `ContactTestEach.inline_below` (64) configurations, or with `threads=1`, the
  calling thread runs the batch itself and no worker is woken: 64 configurations are 8 chunks,
  and fewer leave most workers idle while the wake-up and join still cost tens of
  microseconds on a loaded machine. The worker pool starts at the first call that needs it, so
  `contactTest_each` on a small batch starts no thread.
- **No allocation per configuration.** Each worker keeps its poses, its `ContactResultMap`
  (keys and vectors kept from one configuration to the next), and the rows and read order of
  the configurations it ran, in buffers that grow geometrically. The canonical order is an index
  sort (`std::sort` on a total key, no temporary buffer). What the backend's `contactTest`
  allocates inside is the backend's. `ContactTestEach` keeps the buffers between calls, so a
  warm call grows none of them; a test counts the growths.
- **Canonical form.** Which worker's clone runs a configuration must not show in the result,
  and three things in a plain `contactTest` depend on the manager's history: the row order (a
  `ContactResultMap` is an `unordered_map`, and its buckets follow the order the pairs were
  inserted), which body is slot 0 (Coal picks it by its tree's traversal order for two moving
  objects), and the order of a pair's results when a body has several shapes (FCL meets them as
  separate broad-phase objects). So each row has slot 0 the link whose name sorts first: where
  the manager chose the other, every two-slot field is swapped and `normal` negated, which
  describes the same contact from the other body. A configuration's rows are sorted by the two
  link names, `shape_id` and `subshape_id` of both slots, then `distance` (a NaN after every
  number, so the sort's order stays total); distance last, so that several contacts of one pair
  and shapes (ALL) do not keep the manager's order. Rows equal in every key keep the order the
  manager added them to their pair. This is
  the order of [`Robot.contacts`](collision.md#check-one-state) (`link_a < link_b`).
- **A lean row by default.** `transform`, `cc_time`, `cc_type` and `cc_transform` come back
  with 0 rows: the poses are `T[m]` for `ids` and the manager's for the rest, and a discrete
  test has no cast, so a row carries 25 scalars instead of 93. `full=True` returns every field.
- **Same contacts as the serial path.** Tests check, on Bullet (BVH and simple), FCL and Coal,
  with CLOSEST and ALL, that the loop above, put in canonical form, gives the same rows, slots,
  ids and shapes exactly, and the same distances, points, normals and (`full=True`) transforms
  within 1e-12 m (FCL: see the next point), for `contactTest_each` and `ContactTestEach` alike;
  also free configurations, M = 0, K = 0, `threads` > M, a Python validator (and one that
  raises after accepting pairs: the next call has no stale rows), a scene of triangle meshes,
  M = 20,000 (checked on 200 configurations), and six Python threads calling one handle, several
  handles, or `contactTest_each` on one manager at once.
- **`threads` changes nothing but the time, on Bullet and Coal.** Rows, slots, ids, shapes and
  floats are identical for any `threads` (to 1e-12 m in the tests). FCL does not reproduce its
  own floats: the same Python loop run twice on two clones in one process, 6 loops of 2000
  configurations, gives the same pairs but distances up to 4.6e-7 m apart, normal components
  up to 6.3e-3 and nearest points up to 4.7e-4 m (Bullet and Coal: bitwise equal). The tests
  compare FCL within about twice that (`FCL_LOOP_SPREAD`) and keep the measurement as a test.
  Since distance is a sort key, two rows of one pair and shapes whose distances lie within that
  spread can also come back in either order on FCL.
- **FIRST** stops at the first contact the broad phase meets, and which one that is depends on
  the manager's history, in the loop as in the batch. The batch reports one row exactly for the
  configurations in contact, and its pair is one that ALL reports.
- **Errors.** K ids against another axis-1 length raises `TransformCountMismatchError`, a pose
  that is not rigid raises `NotRotationError` naming `[m, k]`, `threads < 1` raises
  `ThreadCountError`, all before any work. An id the manager does not hold is skipped, as in
  `setCollisionObjectsTransform`.

A Python `ContactResultValidator` on the request, or a Python contact-allowed validator on the
manager, still works, but it takes the GIL for every pair it judges, so the threads take turns
again. Keep validators in C++ (the ACM's) for a threaded batch.

### Keeping the workers: ContactTestEach

`contactTest_each` starts its workers and clones the manager once per worker at every call, and
drops them after. A caller that checks batch after batch against the same scene (a planner
validating edges, an optimizer checking each iterate) keeps them with a handle:

```python
from tesseract_robotics.collision import ContactTestEach

checker = ContactTestEach(manager)        # threads=None: the hardware concurrency
batches = [T[:100], T[100:]]               # e.g. a planner's edges, each (M, K, 4, 4)
for batch in batches:
    arrays, offsets = checker.run(link_ids, batch, request)
```

`run()` gives what `manager.contactTest_each(link_ids, T, request, threads=checker.threads)`
gives. The handle keeps the manager alive and re-reads it at every `run()`: objects added or
removed, enabled or disabled, a geometry or shape pose replaced, the active set, the margins or
the contact-allowed validator changed, and the clones are rebuilt; only object poses changed,
and they are applied to the clones as they are. Each is tested, as is a call with other `ids`
than the last (the objects the last call moved stand at the manager's poses again). The manager
must not be changed while a `run()` is under way. Calls on one handle run one at a time, so
Python threads may share it; calls on different handles run at once (tested with six threads on
one shared handle and two others).

A worker keeps the capacity of its buffers between calls, the high-water mark of the rows it
held, one `ContactResult` per row, until the handle is dropped.

### Measured

Measured on 2026-12-16, with full rows (the default before the lean row), on an Apple M5 Pro (6 "Super" and 12 performance cores) with Python
3.14. The scene is the ABB IRB2400's 7 link hulls against 300 primitives (boxes, spheres and
cylinders, 3 to 10 cm) scattered within its reach, with 4000 random joint states and a CLOSEST
request at 5 cm. That gives 5.6 contacts a configuration, and 18 % of the configurations are
free. Each time is the best of 5 runs. Other sessions were running (load average 4.5 to 6), and
macOS does not report which core a thread runs on, so the absolute times move by up to 2×
between runs as threads land on Super or performance cores. Read the ratios.

One configuration through the Python loop, on one thread, in µs:

| Manager | Transform update | `contactTest` | `to_arrays()` | Python glue | Total | GIL held |
|---|---:|---:|---:|---:|---:|---:|
| Coal | 2.3 | 27.3 | 1.9 | 0.4 | 31.8 | 7 to 14 % |
| Bullet | 6.1 | 105.6 | 2.2 | 0.5 | 114.3 | 2 to 8 % |

The GIL is held through the glue and `to_arrays()`, and through the argument handling of the two
calls that release it; the share lies between those two bounds.

µs per configuration on 1 to 18 threads. The loop runs one clone per thread over fixed chunks
(`np.array_split`, a `ThreadPoolExecutor`). `contactTest_each` runs with `threads=t`:

| Threads | Coal, loop | Coal, `contactTest_each` | Ratio | Bullet, loop | Bullet, `contactTest_each` | Ratio |
|---:|---:|---:|---:|---:|---:|---:|
| 1 | 35.4 | 34.8 | 1.0× | 113.0 | 109.6 | 1.0× |
| 2 | 20.4 | 18.4 | 1.1× | 61.0 | 55.4 | 1.1× |
| 4 | 15.0 | 10.4 | 1.4× | 34.4 | 31.8 | 1.1× |
| 6 | 20.0 | 8.0 | 2.5× | 33.7 | 23.3 | 1.4× |
| 8 | 21.6 | 6.8 | 3.2× | 31.8 | 19.6 | 1.6× |
| 12 | 22.6 | 6.0 | 3.8× | 32.6 | 15.5 | 2.1× |
| 18 | 22.8 | 5.5 | 4.2× | 32.9 | 12.2 | 2.7× |

What the numbers show:

- **The loop stops scaling at 4 threads, and more threads make it slower.** Coal's loop reaches
  2.4× at 4 threads and falls back to 1.6× at 8, though it holds the GIL for at most 14 % of
  the time. That share alone would allow 4× at 8 threads; where the rest goes is not measured
  yet.
- **The batched call keeps scaling.** On Coal it gives 5.1× at 8 threads and 6.3× at 18 over one
  thread, and 3.2× (8 threads) to 4.2× (18) over the loop on as many threads. Bullet, whose
  queries cost 3.9× Coal's, scales to 9× at 18 threads. Neither is linear past the 6 Super
  cores: the performance cores are slower.
- **On one thread, batching saves little here.** With 7 moving objects, the calls around the
  query cost 14 % of a Coal configuration; the one-thread times above differ by less than the
  run-to-run spread. With more moving objects those calls cost more. The threaded gain does
  not depend on them.
- **A clone costs 0.1 ms (Coal) to 0.3 ms (Bullet)** for these 307 objects, once per worker and
  call, in parallel. Batches of a few hundred configurations or more amortize it;
  `ContactTestEach` pays it once per handle.

Reproduce with `pixi run bench-contact-test-each -- --manager CoalDiscreteBVHManager --each --out
build/contact_test_each.json` (data of this run: `docs/assets/figures/data/contact_test_each.json`).
`tests/benchmarks/test_contact_test_each.py` asserts about half the 8-thread ratios: 1.5× over
the threaded loop and 2.5× over one thread.

## Split rows across threads

The kinematics calls run their rows with the GIL released, so a thread pool that splits the rows
into chunks runs them in parallel on the same group:

```python
from concurrent.futures import ThreadPoolExecutor

with ThreadPoolExecutor(4) as pool:
    parts = list(pool.map(lambda chunk: manip.calcFwdKin_each(chunk, ["tool0"]), np.array_split(qs, 4)))
assert np.array_equal(np.concatenate(parts), manip.calcFwdKin_each(qs, ["tool0"]))
```

Chunks of the same group can run concurrently. tesseract's KDL state solver keeps its joint
cache per thread and one jacobian solver per thread, and the test suite checks that the threaded
result is bitwise the serial one for FK, Jacobians and IK
(`tests/tesseract_kinematics/test_batched_kinematics.py`).

!!! note "Jacobians on a shared group scale since tesseract#1430"
    Before tesseract#1430, Jacobians on one shared group stopped scaling at 2 threads, and 8
    threads were slower than one. Each Jacobian looked up the calling thread's solver in a map
    that a `std::shared_mutex` guards (`KDLStateSolver::getJacobianSolver`). libc++'s
    `lock_shared` takes an exclusive `std::mutex` internally, so every Jacobian on the group
    serialized on that one mutex: a profile of 8 threads showed 1510 of the 2466 samples in
    `getJacobian` waiting in `lock_shared`. tesseract#1430 finds the solver through a
    `thread_local` cache instead, without the lock, and these bindings build tesseract with it.
    On a tesseract without it, give each thread its own group. `Environment.getJointGroup` and
    `getKinematicGroup` return one cached object per name, so build the groups with the
    constructor:

    ```python
    from tesseract_robotics.kinematics import JointGroup

    groups = [JointGroup("manipulator", manip.getJointIds(), env.getSceneGraph(), env.getState())
              for _ in range(4)]
    with ThreadPoolExecutor(4) as pool:
        parts = list(pool.map(lambda g, c: g.calcJacobian_each(c, "tool0"), groups, np.array_split(qs, 4)))
    assert np.array_equal(np.concatenate(parts), manip.calcJacobian_each(qs, "tool0"))
    ```

## Performance

Measured on 2026-12-05 on an Apple M1 Max (10 cores) with Python 3.14, against the ABB IRB2400
(6 joints, OPW IK), with tesseract at `7473cee5` (tesseract#1430 included). Each case times 1000
rows, and the table gives the median over at least 166 pytest-benchmark rounds. The machine had
other work running (load average about 77 on 10 cores), which can only add time, so read the ratios rather
than the absolute times.

| Operation | Loop, per row | Batched, per row | Ratio |
|---|---:|---:|---:|
| Forward kinematics, one link (`calcFwdKin_each`) | 2790 ns | 434 ns | 6.4× |
| Jacobian (`calcJacobian_each(q, link)`) | 2159 ns | 684 ns | 3.2× |
| Relative Jacobian (`calcJacobian_each(q, base, link)`) | 5016 ns | 1938 ns | 2.6× |
| IK, OPW (`calcInvKin_each`) | 5843 ns | 1153 ns | 5.1× |
| Environment FK (`link_transforms_batch`) | 3975 ns | 1190 ns | 3.3× |
| Compose (`compose_each`) | 2380 ns | 13 ns | 189× |
| Manipulability (`calcManipulabilityVolume_each`) | 4434 ns | 3831 ns | 1.2× |

Rows split across threads with `np.array_split` (100 000 rows per call, ns per row), in the same
run:

| Threads | FK | IK | Jacobian, one shared group | Jacobian, one group per thread |
|---:|---:|---:|---:|---:|
| 1 | 409 | 843 | 669 | 678 |
| 2 | 225 | 484 | 347 | 339 |
| 4 | 121 | 309 | 201 | 205 |
| 8 | 85 | 232 | 164 | 143 |

<figure markdown>
![Top: horizontal bars of ns per row on a log scale, Python loop against batched call, for FK, Jacobian, relative Jacobian, IK, environment FK, compose and manipulability, each annotated with the loop / batched ratio (6.4×, 3.2×, 2.6×, 5.1×, 3.3×, 189×, 1.2×). Bottom: ns per row against 1, 2, 4 and 8 threads on log axes; FK, IK and Jacobian, on one shared group and on one group per thread, all fall with threads, the two Jacobian lines almost on top of each other, all well below the dotted Python-loop levels.](../assets/figures/batched_api.svg#only-light)
![Top: horizontal bars of ns per row on a log scale, Python loop against batched call, for FK, Jacobian, relative Jacobian, IK, environment FK, compose and manipulability, each annotated with the loop / batched ratio (6.4×, 3.2×, 2.6×, 5.1×, 3.3×, 189×, 1.2×). Bottom: ns per row against 1, 2, 4 and 8 threads on log axes; FK, IK and Jacobian, on one shared group and on one group per thread, all fall with threads, the two Jacobian lines almost on top of each other, all well below the dotted Python-loop levels.](../assets/figures/batched_api-dark.svg#only-dark)
<figcaption markdown="span">The tables as a figure, in ns per row. Data: `docs/assets/figures/data/batched_api.json`. Reproduce: `pixi run docs-figures-measure batched_api`, then `pixi run docs-figures batched_api`.</figcaption>
</figure>

What the numbers show:

- **A loop pays about 2 µs a row in Python.** Batched FK costs 0.43 µs a row, and that is the
  KDL tree walk itself. The other 2.4 µs of a loop row are the Python call, the dict of every
  link's `Isometry3d` that `calcFwdKin` builds, and `.matrix` on the result. Batching removes
  all three, so the gain is largest where the C++ work is smallest: `compose_each` multiplies
  two 4×4 matrices per row, and its loop is almost all Python.
- **Batching helps little when the C++ work dominates.** About 85 % of a manipulability row is the
  SVD, so the batch saves only the remaining 15 %. The batched call is still the right one: it
  releases the GIL.
- **A relative Jacobian costs 2.8× a plain one.** tesseract computes both links' Jacobians and
  every link transform, then changes the reference frame. Ask for a relative Jacobian only when
  you need one.
- **Threads multiply the batch gain.** 8 threads on one group give 4.8× over one thread for FK,
  3.6× for IK and 4.1× for Jacobians. Together with batching, that is 33×, 25× and 13× over the
  Python loop.
- **A shared group no longer caps Jacobians.** Since tesseract#1430 a Jacobian finds its
  thread's solver without a lock, and one shared group scales almost as one group per thread
  does (164 against 143 ns a row at 8 threads). FK and IK
  never took such a lock: the state solver's FK path keeps its joint cache in a `thread_local`,
  and OPW holds no per-call state.

!!! note "Status"
    Confirmed: every batched row is bitwise the single-sample call, and threaded chunks are
    bitwise the serial result (tests). Confirmed on macOS: with tesseract#1430, Jacobians on one
    shared group scale with threads (table above; `test_ratio_threads_scale[jacobian]` asserts
    it), and the fix is race-free (upstream gtests and a ThreadSanitizer run). Unmeasured:
    Linux, before and after the fix; libstdc++'s `shared_mutex` is a `pthread_rwlock`, so the
    old cap may have been lower there.

Reproduce the tables with:

```bash
pixi run pytest tests/benchmarks/test_batched_api.py --benchmark-only
pixi run pytest tests/benchmarks/test_batched_api.py -k ratio   # the asserted lower bounds only
```

The ratio tests assert a lower bound of about half each measured ratio. That fails a batched
call that has lost its batching, for example one that loops in Python or takes the GIL per row,
without failing on a loaded machine.

## Next steps

- [Kinematics](kinematics.md): groups, single-sample FK and IK, IK solvers
- [Collision checking](collision.md): batch updates of contact managers and contact results as arrays
- [Threading and the GIL](../developer/threading.md): which calls release the GIL, and why
