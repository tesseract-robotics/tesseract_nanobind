# Batched API

Pass a stack of configurations, poses or transforms to C++ in one call. Forward kinematics and
Jacobians return one result per input. [Inverse kinematics](#inverse-kinematics),
[discrete contact queries](#contact-queries) and [independent sweeps](#independent-sweeps)
can return zero or many results per input. They pack the results together and return
`M + 1` offsets for `M` inputs. For example, counts of
`[2, 0, 3]` give offsets `[0, 2, 2, 5]`. The middle input keeps its place.

In the [six-joint IRB2400 benchmark](#performance), batched forward kinematics ran **6× faster**
than a Python loop over `calcFwdKin` and inverse kinematics ran **5.1× faster**. The kinematics
calls also release the GIL. Splitting rows across 8 Python threads on one group gave
forward kinematics **85 ns a row against
2.8 µs in the loop (33×)**, IK **232 ns against 5.8 µs (25×)** and Jacobians **164 ns against
2.2 µs (13×)** (see [threads](#split-rows-across-threads)).

Every call in the table takes the same keyword-only [`threads=` limit](#split-rows-across-threads).
Every call blocks until its results are ready or an error is raised. **By default, a batch
can use all available CPUs.** Pass `threads=1` to run on the calling thread or a positive
limit to share the machine with other work. A reusable checker respects its configured limit.
The inputs, row order and output shapes stay the same.

| Call | In | Out | Single-sample equivalent |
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
| `DiscreteContactManager.contactTest_each(ids, T, request, threads=t)` | `K` ids, `(M, K, 4, 4)` | `ContactArrays` and `(M + 1,)` offsets | the contacts of configuration `m`: set `ids` to `T[m]`, `contactTest`, `to_arrays()` ([below](#contact-queries)) |
| `ContinuousContactManager.contactTest_each(ids, starts, ends, request, threads=t)` | `K` ids, two `(M, K, 4, 4)` arrays | full `ContactArrays` and `(M + 1,)` offsets | one [independent sweep](#independent-sweeps) from `starts[m]` to `ends[m]` |
| `ContactTestEach.run(ids, T, request, threads=t)` | `K` ids, `(M, K, 4, 4)` | as `contactTest_each` | the same, on workers and clones kept between calls ([below](#keeping-the-workers-contacttesteach)) |

Two related calls operate on **one scene or result**. Neither takes `threads=`.
`manager.setCollisionObjectsTransform(ids, T)` sets K objects in one scene from a
`(K, 4, 4)` stack. [`results.to_arrays()`](collision.md#reading-every-result-as-arrays)
converts one contact map or vector to `ContactArrays`.

Use C-contiguous `float64` arrays to avoid conversion. A wrong joint count raises `ValueError`
in the group calls. FK and Jacobians raise `KeyError` for links outside the group. IK and
contact queries check the transforms before starting the batch and report the index of a
non-rigid pose in `NotRotationError`.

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

## Independent sweeps

Choose the query by which motions you want to check.

- **Discrete samples** use [`DiscreteContactManager.contactTest_each`](#contact-queries).
  Two clear samples can have an obstacle between them.
- **Independent edges** use `ContinuousContactManager.contactTest_each`. Each row pairs
  `starts[m]` with `ends[m]`. The manager never connects `ends[m]` to `starts[m + 1]`.
- **A connected joint path** uses [`checkTrajectory`](collision.md#check-a-trajectory)
  with a continuous manager for casts between successive waypoints.

A cast takes two poses. A rotating link can pass outside their sweep. `LVS_CONTINUOUS`
subdivides the joint path before casting, which can [reveal a missed contact](collision.md#when-a-cast-misses-a-rotating-link).

Here a probe moves along x past a sphere at the origin. The first two edges stay on opposite
sides. The third edge explicitly crosses the gap between them. Both endpoints are clear.

```python
import numpy as np

from tesseract_robotics import get_tesseract_support_path
from tesseract_robotics.collision import ContactManagersPluginFactory, ContactRequest, ContactTestType
from tesseract_robotics.common import GeneralResourceLocator, Isometry3d
from tesseract_robotics.geometry import Sphere

config = get_tesseract_support_path() / "urdf" / "contact_manager_plugins.yaml"
factory = ContactManagersPluginFactory(config, GeneralResourceLocator())
cast = factory.createContinuousContactManager("BulletCastBVHManager")
cast.addCollisionObject("obstacle", 0, [Sphere(0.10)], [Isometry3d()])
cast.addCollisionObject("probe", 1, [Sphere(0.05)], [Isometry3d()])
cast.setActiveCollisionObjects(["probe"])
cast.setDefaultCollisionMargin(0.0)

starts = np.tile(np.eye(4), (3, 1, 1, 1))  # 3 sweeps, 1 moving object
starts[:, 0, 2, 3] = 0.125                 # probe height in metres
ends = starts.copy()
starts[:, 0, 0, 3] = [-2.0, 1.0, -1.0]
ends[:, 0, 0, 3] = [-1.0, 2.0, 1.0]
request = ContactRequest(ContactTestType.ALL)
hits, offsets = cast.contactTest_each(["probe"], starts, ends, request)
assert offsets.tolist() == [0, 0, 0, 1]
assert hits.distance[0] < 0
probe = [hits.links[i].name() for i in hits.link_index[0]].index("probe")
assert 0 < hits.cc_time[0, probe] < 1
```

Supply world transforms in metres, with column `k` for `ids[k]` in both arrays. Each sweep
calls `setCollisionObjectsTransform(ids, start_poses, end_poses)` and `contactTest` on a clone.
The source manager stays unchanged. Independent sweeps use the same pool and
[worker limits](#split-rows-across-threads) as discrete contact queries.
For a scalar comparison, start the loop on `cast.clone()` too. Bullet BVH can select a
different witness point on the original tree, even when both queries report the same distance.

Slice every field with `offsets[m]:offsets[m + 1]`. Equal offsets mean the request reported
no contacts for that edge. An empty batch returns `[0]`. Each pair is ordered by link name,
so look up the moving body by `link_index`. The start pose `transform`, end pose
`cc_transform`, normalized time `cc_time` and contact type `cc_type` all follow that body
slot. These fields are always populated for continuous results.

## Contact queries

`DiscreteContactManager.contactTest_each` checks `M` configurations of one scene. Each input
row holds the world poses of `K` collision objects in the order of `link_ids`. Use
`Environment.link_transforms_batch` to get those poses from joint states. A group can have a
base frame different from the world frame.

**Only the supplied configurations are checked.** Two clear endpoints can straddle an
obstacle. For casts between successive states, see [independent sweeps](#independent-sweeps)
and [`checkTrajectory`](collision.md#check-a-trajectory).

```python
from tesseract_robotics.collision import ContactRequest, ContactResultMap, ContactTestType

manager = env.getDiscreteContactManager()
manager.setDefaultCollisionMargin(0.05)                       # m: report pairs within 5 cm
link_ids = list(manager.getActiveCollisionObjects())          # K moving objects
T = env.link_transforms_batch(manip.getJointIds(), qs, link_ids)  # (M, K, 4, 4), world frame, m
request = ContactRequest(ContactTestType.ALL)
arrays, offsets = manager.contactTest_each(link_ids, T, request)
assert offsets.shape == (len(qs) + 1,)
assert offsets[0] == 0 and offsets[-1] == len(arrays.distance)
contact_counts = np.diff(offsets)

# Compare the configurations with the fewest and most contacts to the scalar query.
for m in (contact_counts.argmin(), contact_counts.argmax()):
    distances = arrays.distance[offsets[m]:offsets[m + 1]]
    manager.setCollisionObjectsTransform(link_ids, T[m])
    results = ContactResultMap()
    manager.contactTest(results, request)
    assert len(distances) == len(results.to_arrays().distance)
```

The same slice selects configuration `m` in each populated field, including `link_index`.
All rows share one `links` table. Look up body `k` of row `r` with
`arrays.links[arrays.link_index[r, k]]`. A zero count means the request reported no contacts
at that configuration under the current margins and filters.

How it works, and the rules it keeps:

- **One C++ call.** The caller checks the number of ids against axis 1 of `T`, validates each
  pose by `Isometry3d(matrix)`'s rule and copies the request while holding the GIL. It releases
  the GIL while synchronizing and cloning the manager, updating poses, testing contacts and
  assembling the output. Python validators reacquire it for each callback, and the caller
  takes it back to hand the buffers to NumPy.
- **The manager is not changed.** The batch runs on `clone()`s of the manager, one per worker
  that can get work (at most one per chunk of configurations), made by the calling thread, one
  after another, before any worker starts (or kept by a
  [`ContactTestEach`](#keeping-the-workers-contacttesteach)). No worker ever reads the manager,
  and what the clones share (geometry, validators) is only read during the batch: in the pinned
  Coal, a geometry's local bounding box is computed once, before the geometry is shared, and a
  clone copies its collision objects over the shared geometry and writes only their own world
  boxes (cited line by line at the head of `src/bindings/contact_test_each.h`); Bullet and FCL
  likewise. Objects outside `ids` keep their manager poses. You can call `contactTest_each`
  concurrently on one manager. While a batch is running, avoid any operation that can change
  that manager, including the scalar `contactTest`.
- **Dynamic scheduling.** Workers on a [Taskflow](https://taskflow.github.io/) executor
  claim configurations in chunks of `ContactTestEach.chunk` (8) from a shared counter, so a
  worker on a slower core, or one that draws costly configurations, can take fewer.
  A chunk of 8 makes the claim (one atomic add on a counter all
  workers share) cheap against 8 contact tests, and still gives 32 chunks for M = 256 on 18
  workers. `threads` sets an upper bound. With 64 configurations and 8 per chunk, at most
  8 workers can claim work, even with `threads=18`. The shared pool also limits concurrency.
  Below `ContactTestEach.inline_below` (64) configurations, or with `threads=1`, the
  calling thread runs the batch itself. This avoids waking workers and waiting for them
  to finish, which can cost tens of microseconds on a loaded machine. The pool starts at
  the first call that needs it.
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
- **Reproducibility with `ALL`.** On Bullet and Coal, the tests compare rows, slots, ids,
  shapes and floats exactly across 1, 2, 5 and 18 threads. For a repeated pose, a scalar
  Coal query can reuse its previous GJK search direction and change the last digits of
  the distance and nearest points. Each discrete batch row starts with a fresh direction,
  even on a reused worker. Compare such a row with a query on a fresh clone.
  FCL does not reproduce its
  own floats: the same Python loop run twice on two clones in one process, 6 loops of 2000
  configurations, gives the same pairs but distances up to 4.6e-7 m apart, normal components
  up to 6.3e-3 and nearest points up to 4.7e-4 m (Bullet and Coal: bitwise equal). The tests
  compare FCL within about twice that (`FCL_LOOP_SPREAD`) and keep the measurement as a test.
  Since distance is a sort key, two rows of one pair and shapes whose distances lie within that
  spread can also come back in either order on FCL; the tests match such a group's rows as a
  set.
- **ThreadSanitizer.** The [on-demand workflow](../developer/threading.md#threadsanitizer-on-demand)
  builds the bindings with
  `-fsanitize=thread` and runs the batch tests on Linux, serially, with `halt_on_error=1`. A
  report goes to a log file the job prints and uploads. Only the bindings are instrumented:
  tesseract, Coal, Bullet, FCL and CPython are not, so a race wholly inside them is not seen.
  libomp is in the process (the native libraries link it) though no OpenMP region runs; the job
  loads LLVM's Archer as its tool so that any OpenMP synchronisation is visible to TSAN. The
  suppression list is empty. Local discrete query and handle tests ran under Apple clang's TSAN, serially
  (xdist's workers would import the uninstrumented build), in 8 processes over a split of the
  tests. The first serial run, in CI, found a race on a Python validator: see below.
- **FIRST** stops at the first contact the broad phase meets, and which one that is depends on
  the manager's history, in the loop as in the batch. The batch reports one row exactly for the
  configurations in contact, and its pair is one that ALL reports.
- **LIMITED** follows the [same per-pair behavior as the scalar query](collision.md#request-options).
  Use `ALL` when you need every reported contact.
- **Errors.** K ids against another axis-1 length raises `TransformCountMismatchError`, a pose
  that is not rigid raises `NotRotationError` naming `[m, k]`, `threads` outside 1 to 1024 raises
  `ThreadCountError`, all before any work. An id the manager does not hold is skipped, as in
  `setCollisionObjectsTransform`. If multiple queries raise, the exception for the earliest
  input row reaches the caller. Workers may invoke validators out of order. The batch never
  retries a row to choose its error.

A Python `ContactResultValidator` can run on a worker and see rows out of input order.
Pass `threads=1` if it needs the calling thread or depends on row order. It takes the GIL
for every pair it judges, so the threads take turns again. Keep validators in C++ (the ACM's) for a
threaded batch. (A contact-allowed validator cannot be written in Python:
`ContactAllowedValidator` has no Python constructor.)

Workers making a fresh validator's first calls at once look up its `__call__` concurrently.
nanobind 3.1's trampoline (`src/trampoline.cpp`) probes a per-type table that is never modified
once published: readers take it with an acquire load and no lock, and the first call publishes a
replacement with a release store, holding the GIL. ThreadSanitizer finds no race there
(`test_a_fresh_python_validator_first_called_from_many_workers` and `..._two_python_threads`).
nanobind 2.12 read a per-instance cache with plain loads while the first call filled it, and the
same tests reported that race.

### Keeping the workers: ContactTestEach

`contactTest_each` borrows a process-wide pool for parallel calls and drops its clones after
each batch. For repeated queries on the same scene, `ContactTestEach` keeps its own pool,
clones and scratch buffers. Each `run` returns offsets starting at zero.

```python
from tesseract_robotics.collision import ContactTestEach

checker = ContactTestEach(manager)  # threads=None uses the available CPUs
batches = [T[:100], T[100:]]
batch_counts = []
for batch in batches:
    batch_arrays, batch_offsets = checker.run(link_ids, batch, request)
    assert batch_offsets[0] == 0 and batch_offsets[-1] == len(batch_arrays.distance)
    batch_counts.append(np.diff(batch_offsets))
np.testing.assert_array_equal(np.concatenate(batch_counts), contact_counts)
```

`run()` accepts the same inputs and `full` option as `DiscreteContactManager.contactTest_each`.
`checker.run(..., threads=t)` lets at most `min(t, checker.threads)` workers compute queries
or copy results at once. The pool keeps its configured size. Passing 1 runs on the caller.
Omitting `threads` or passing `None` uses the configured limit again.

The handle keeps its manager alive and checks for scene changes before workers start.

- If only world poses changed, the handle updates the existing clones. When `ids` changes,
  objects omitted from the new call return to their poses in the manager.
- Changes to the object list, enabled flags, geometry, shape poses, active set, margins or
  contact-allowed validator rebuild the clones. The comparison of default and pair margins
  is exact. Tests cover a change of 1e-9 m, within `CollisionMarginData`'s equality tolerance.
- If you remove and re-add an object with only a different `mask_id`, create a new handle.
  The manager exposes no getter for this ID, so a kept clone can retain the old value.

Keep the manager unchanged during a call. Calls on one handle run one at a time. Calls on
different handles can run concurrently. A Python validator must never call `run()` on the
handle that invoked it, because each call would wait for the other.

At construction, `threads=None` uses the same [CPU count](#split-rows-across-threads)
as a one-shot call. A handle keeps that limit for its lifetime.

When a handle uses at least two workers for two or more chunks, different workers take the
first two chunks. The first worker starts immediately. If it finishes its chunk before a peer
has claimed the second, it waits for that claim. All remaining chunks are scheduled dynamically.
The one-shot call shares its pool with other calls, including nested calls, so its workers
never wait for a peer to claim work.

A worker keeps the capacity of its buffers between calls. Until the copy, it holds one whole
`ContactResult` per row (about 784 B, against about 161 B for a lean output row): the scratch is
about 5× the lean output, up to 10× reserved after geometric growth. A worker that held more
than `retained_rows` rows in a call (default 65,536, about 51 MB) frees them after it, so one
huge batch does not pin its scratch for the handle's life; one at or below the bound keeps its
buffers, and its next call allocates nothing (both tested; the bound applies to the rows held,
not to the capacity, which geometric growth can take up to twice the rows). Splitting a very
large batch over several `run()` calls bounds the peak.

### Measured

Measured on 2026-12-18 on an Apple M5 Pro (6 "Super" and 12 performance cores), Python 3.14,
Coal, from a clean tree at commit `b756a90d` (nanobind 2.12; `2a17f23f` once rebased onto
nanobind 3.1, see below). The scene is the ABB IRB2400's 7 link hulls
against 300 primitives (boxes, spheres and cylinders, 3 to 10 cm) scattered within its reach;
the batch is 4000 consecutive states of a smooth joint-space path of the arm (`--traj
sinusoid`), so neighbouring configurations are coherent, as a planner's edge or an optimizer's
trajectory is. CLOSEST at 5 cm: 10.2 contacts a configuration, none free. Rows were checked
against the Python loop (256 configurations, 18 threads: bitwise equal).

The machine was shared. The 1-minute load average was 6.2 to 10.4 on 18 cores (logged with
every round; it counts the bench's own threads and processes too). Each implementation ran once
per round, in an order rotated round by round, for 20 rounds after 2 warm-up runs; every figure
is the median and interquartile range of the per-round ratio. CPU time (`time.process_time`, all
threads; summed over the processes of the ceiling) was recorded beside wall time; CPU time over
wall time is the number of cores a run actually got. No absolute time here is a claim.

**Speed-up over the serial Python loop** (`setCollisionObjectsTransform`, `contactTest`,
`to_arrays()` per configuration), by batch size M (`msweep` mode). `dynamic@t` is the control:
that loop on t threads, one clone each, claiming chunks of 8 from a shared counter. `each@t` is
a one-shot `contactTest_each(threads=t)`, `handle@t` a warm `ContactTestEach(threads=t)`:

| M | `dynamic@8` | `each@8` | `handle@8` | `handle@18` |
|---:|---:|---:|---:|---:|
| 16 | 0.94× [0.86, 0.99] | 0.69× [0.67, 0.71] | 1.14× [1.13, 1.16] | 1.15× [1.11, 1.15] |
| 64 | 0.86× [0.78, 1.00] | 0.88× [0.79, 0.92] | 3.56× [3.02, 4.76] | 3.54× [2.86, 4.15] |
| 256 | 1.46× [1.40, 1.49] | 2.82× [2.59, 2.95] | 6.68× [5.30, 6.88] | 7.55× [4.87, 9.16] |
| 4000 | 1.69× [1.31, 1.83] | 7.03× [4.40, 8.57] | 7.32× [6.08, 9.95] | 12.09× [8.94, 13.14] |

At M = 4000 on 8 threads the warm handle is 7.3× [6.1, 10.0] faster than the serial loop and
4.8× [4.5, 5.2] faster than the dynamically scheduled threaded loop, which burns 1.96× [1.74,
2.06] the handle's CPU time for the same work. On 18 threads: 12.1× and 8.6× [7.8, 8.8]. The
earlier runs at load 8 to 20 (round 3 at commit `548d7a65`, round 2 at `0c484464`) gave 6.9×
and 3.1× over the serial loop, 4.8× and 2.4× over the dynamic loop, and 1.60 and 1.63 for its
CPU: wall-time ratios move with the load, and this run had the least. The table is `msweep`,
the only mode that pairs the handle with the serial loop; its rows were checked.

**nanobind 3.1.** The table was measured on nanobind 2.12. Built on nanobind 3.1, the same code
was paired with that build in one session (`paired` mode, the 2.12 build as the baseline
interpreter, 20 rounds, load 24 to 26). 3.1 over 2.12, median [IQR] of the per-round ratio:
the warm `handle@8` at M = 4000 takes 1.03× [0.98, 1.10] the wall-clock speed and 0.99× [0.96,
1.02] the CPU time; at M = 16, where the binding's own cost weighs most, 1.01× [0.94, 1.15] and
0.99× [0.87, 1.06]; the serial Python loop, one binding call per configuration, 1.05× [0.99,
1.18] and 0.97× [0.95, 1.01]. Every interval contains 1: the move to nanobind 3.1 changes no
cost measured here. (A full `msweep` on 3.1 at load 37 to 47 got 1.55 cores for `handle@8`
where this table's run got 7.70; its wall-clock ratios say nothing about the code, and it is not
quoted.) The data is `docs/assets/figures/data/contact_test_each_nanobind_ab.json`.

**A handle's first call** builds its clones on the calling thread before the workers start:
1.3 ms [0.7, 1.6] for 8 clones of these 307 objects, 3.3 ms [3.0, 3.5] for 18 (`msweep`'s
first-call record, five new handles each, M = 4000). The one-shot `contactTest_each` pays that
at every call, which is why it loses to the loop below M = 256 (0.88× at M = 64, where round 3,
whose workers cloned in parallel inside the batch, gave 1.17×) and is 1.21× [1.18, 1.22]
slower than the warm handle at M = 4000 for the same CPU time (0.98×).

**Threads and the process ceiling, paired**, M = 4000 (`scaling` mode). Each round runs
`handle@t` for every t, P = t independent processes each checking the same batch on one thread
at once (nothing shared; throughput P × wall(1) / wall(P)) and the dynamic control:

| t or P | `handle@t` over `handle@1` | P processes over 1 | handle over processes | cores: handle | cores: processes |
|---:|---:|---:|---:|---:|---:|
| 2 | 1.89× [1.41, 2.72] | 2.21× [2.07, 2.32] | 0.84 [0.68, 1.02] | 2.0 | 2.0 |
| 4 | 3.59× [2.64, 4.27] | 4.62× [3.90, 4.96] | 0.75 [0.61, 1.24] | 3.9 | 4.0 |
| 8 | 6.46× [4.31, 7.17] | 6.59× [5.24, 8.28] | 0.89 [0.59, 1.36] | 7.7 | 7.6 |
| 12 | 8.01× [5.60, 9.77] | 6.45× [5.72, 7.46] | 1.24 [0.92, 1.62] | 11.3 | 6.8 |
| 18 | 8.73× [6.62, 11.62] | 6.32× [5.40, 7.17] | 1.41 [1.09, 1.83] | 13.3 | 6.9 |

What the numbers show, and what they do not:

- **Up to 8, the handle and the processes got the same cores, and their quartiles overlap**
  (handle over processes 0.89 [0.59, 1.36] at 8 on 7.7 and 7.6 cores): this run does not
  separate them. From 12 on the processes got fewer cores (6.8 against 11.3 at 12): a process
  run lasts longer and meets the load differently, so the ceiling measured there is no upper
  bound.
- **The wall times are bimodal.** `handle@8` took 15 to 25 ms in 17 rounds and 37 to 65 ms in
  3; `handle@18` 9 to 15 ms in 15 and 22 to 46 ms in 5. A wide or skewed interquartile range is
  two populations, not a spread around one value. The cause was not measured.
- **Load balance.** The lanes end within 1 to 2 % of each other at M = 4000 (latest lane end
  over the mean: 1.01 [1.00, 1.01] on 8, 1.02 [1.01, 1.04] on 18; `schedule` mode, load 9.6 to
  10.1), 8 % and 18 % at M = 256. Claims of 4 configurations are no faster than 8 at either size
  (0.99× and 1.06× [1.00, 1.25] at M = 256), claims of 16 and guided claims are slower (0.82× to
  0.96× at M = 256), so the chunk stays at 8.
- **The numbering and row copy** take 1.8 % [1.2, 2.2] of a call at M = 4000 on 8 threads and
  at most 5.6 % (M = 256, 18 threads); the copy already runs on every lane.
- **The threads cost some CPU.** On 8 threads the handle uses 1.05× [0.84, 1.27] the serial
  loop's CPU time, and 1.14× [1.06, 1.68] (8) and 1.35× [1.19, 1.75] (18) the CPU time of the
  same handle on one thread (`scaling`). The profile below, at an earlier commit and a higher
  load, puts 14 % (8) and 27 % (18) of the workers' CPU in kernel wait and yield, Taskflow's idle
  workers looking for work before they sleep: consistent with the extra CPU, not a measurement
  of it. This machine's two core types also make a CPU second not a fixed amount of work.
- **Keep the handle for small batches.** Below `inline_below` (64) the handle runs on the calling
  thread with its kept clone: 1.14× the serial loop at M = 16. The inline bound was not swept,
  the chunk only at 4, 8 and 16.
- **Bullet**, M = 4000 (load 9.6): `handle@8` 7.40× [6.38, 8.69] the serial loop, 2.04×
  [1.61, 2.49] the dynamic control on 8 threads. A Bullet query costs 3.6× a Coal query (`each@1`
  CPU per configuration, 107 against 30 µs).
- **Earlier runs, for comparison.** On 2026-12-16, at load 4.5 to 6, the one-shot call on 8
  threads ran 5.1× over itself on one thread (best of 5, older code without the handle;
  `tests/benchmarks/test_contact_test_each.py`). On 2026-12-17, `handle@8` over one thread was
  2.58× (load 41 to 57), 6.18× (load 11 to 20) and 6.19× (load 8 to 10.5); here 6.46×. The
  wall-time speed-up follows the cores the machine hands out.

A profile at 8 and 18 threads (samply, commit `da230df8`, the same per-configuration loop, load
about 50) put 73 % (8) and 62 % (18) of the workers' CPU in Coal, 14 % and 27 % in kernel wait
and yield (Taskflow's idle workers), 6 % in tesseract_collision's own code (`flattenMoveResults`
5 %), 2 % in the binding's own code (loop, canonical form, row copy) and none in `clone()` on a
warm handle.

One configuration through the Python loop, on one thread, in µs (2026-12-16, 4000 random joint
states, full rows, load 4.5 to 6):

| Manager | Transform update | `contactTest` | `to_arrays()` | Python glue | Total | GIL held |
|---|---:|---:|---:|---:|---:|---:|
| Coal | 2.3 | 27.3 | 1.9 | 0.4 | 31.8 | 7 to 14 % |
| Bullet | 6.1 | 105.6 | 2.2 | 0.5 | 114.3 | 2 to 8 % |

The GIL is held through the glue and `to_arrays()`, and through the argument handling of the two
calls that release it; the share lies between those two bounds.

Reproduce from a clean tree with `pixi run bench-contact-test-each scaling --traj sinusoid
--rounds 20 --warmup 2 --counts 1,2,4,8,12,18 --out build/evidence/scaling.json`, `msweep --traj
sinusoid --rounds 20 --warmup 2 --ms 16,64,256,4000 --threads 8,18 --check --out
build/evidence/msweep.json` and `msweep --manager BulletDiscreteBVHManager --traj sinusoid
--rounds 20 --warmup 2 --ms 4000 --threads 8,18 --out build/evidence/msweep_bullet.json`, then
`pixi run merge-contact-test-each-evidence --scaling build/evidence/scaling.json --msweep
build/evidence/msweep.json --msweep-bullet build/evidence/msweep_bullet.json`, which writes the
three runs and the paired statistics quoted above (`paired_summary`) to
`docs/assets/figures/data/contact_test_each.json` and refuses runs from a dirty tree or from
different commits. The load-balance figures are `schedule --traj sinusoid --rounds 20 --warmup 2
--ms 256,4000 --threads 8,18 --schedules c4,c16,g8`, committed as is to
`docs/assets/figures/data/contact_test_each_schedule.json`; the first-call record is in the
`msweep` run (`first_call`).
`tests/benchmarks/test_contact_test_each.py` asserts lower bounds on the 8-thread ratios of the
one-shot call, 1.5× over the threaded loop and 2.5× over one thread, scaled down by the share of
8 CPUs the process may use and by the 1-minute load average over the CPU count.

## Split rows across threads

Omit `threads` or pass `threads=None` to use all CPUs available to the process, up to 1024.
Linux uses the affinity mask, including `taskset` and container cpusets. Other platforms
use hardware concurrency. A CPU time quota such as cgroup `cpu.max` or `docker --cpus`
does not change affinity. Set an explicit limit under a quota.

Every overload accepts a keyword-only limit from 1 through 1024. An invalid limit raises
`tesseract_robotics.collision.ThreadCountError` even for empty input. If the system cannot
report a CPU count, pass an explicit limit. Here each stage can use up to four workers.

```python
threads = 4
jacobians = manip.calcJacobian_each(qs, "tool0", threads=threads)
scores = calcManipulabilityVolume_each(jacobians, threads=threads)
assert np.array_equal(scores, volumes)

world = env.link_transforms_batch(manip.getJointIds(), qs, link_ids, threads=threads)
_, direct = manager.contactTest_each(link_ids, world, request, threads=threads)
_, reused = checker.run(link_ids, world, request, threads=threads)
assert np.array_equal(direct, reused)
```

With `threads=1` the caller computes every row. Small inputs also run inline. The first
parallel sizes are 64 contact queries, 128 IK poses, 512 FK, Jacobian or manipulability
rows, 16,384 transforms and 131,072 vectors. Once a batch reaches its threshold, every
available worker can participate up to the number of rows or independent chunks.

One Taskflow pool serves kinematics, environment, transforms,
vectors and one-shot contact queries. The pool starts on demand with one worker per
usable CPU. `threads` limits how many can work on **this call**. Concurrent calls can use
different workers. [`ContactTestEach`](#keeping-the-workers-contacttesteach) retains its
own pool and clones. [Task Composer](task-composer.md#run-a-pipeline) has its own executor.
See [which workers run each call](taskflow.md#which-workers-run-my-code) when combining
planning and batch computations.

Forward kinematics, Jacobians and vector operations split the input into contiguous
ranges. Inverse kinematics and [contact queries](#contact-queries) use dynamic
scheduling because some configurations take longer than others. IK still returns
solutions and offsets in pose order. Both IK and contact queries wait for earlier
rows to finish and raise the first error in input order.
Keep input arrays and the scene unchanged until the call returns. Other Python threads
can run while the caller waits. More workers can cost more time on a busy machine.

If you already split the input in a Python thread pool, pass `threads=1` to each inner
call to avoid nested parallelism. Kinematics releases the GIL, so the
chunks can run in parallel on the same group.

```python
from concurrent.futures import ThreadPoolExecutor

with ThreadPoolExecutor(4) as pool:
    parts = list(pool.map(lambda chunk: manip.calcFwdKin_each(chunk, ["tool0"], threads=1), np.array_split(qs, 4)))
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
        parts = list(pool.map(lambda g, c: g.calcJacobian_each(c, "tool0", threads=1), groups, np.array_split(qs, 4)))
    assert np.array_equal(np.concatenate(parts), manip.calcJacobian_each(qs, "tool0"))
    ```

## Performance

Measured on 2026-12-05 on an Apple M1 Max (10 cores) with Python 3.14, against the ABB IRB2400
(6 joints, OPW IK), with tesseract at `7473cee5` (tesseract#1430 included). Each case times 1000
rows on one thread (`threads=1` today), and the table gives the median over at least 166 pytest-benchmark rounds. The machine had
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

Rows split across **Python threads** with `np.array_split` (100 000 rows per call, ns per row), in the same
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
  does (164 against 143 ns a row at 8 threads). FK uses a thread-local joint cache.
  The IK figures here are for OPW. Iterative KDL solvers lock the solver during
  each solve. A single parallel `calcInvKin_each` call gives each range its own
  solver, even when the caller uses one group.

!!! note "Kinematics results"
    The FK, Jacobian and OPW IK tests compare batch results with scalar calls and threaded
    chunks with serial batches using exact equality. [Contact queries](#contact-queries) have
    backend-specific tolerances. On macOS with tesseract#1430, Jacobians on one
    shared group scale with threads (see `test_ratio_threads_scale[jacobian]`). The upstream
    tests passed and ThreadSanitizer reported no race in that run. The change in throughput
    on Linux remains unmeasured.

For the native `threads=` path, `test_native_batch_threads` times one blocking call with
the default and limits of 1, 2, 4 and 8 workers. Its timings include dispatch and result
packing. The separate `test_native_kdl_threads` measures iterative IK on an iiwa,
including the solver copies. The Python-pool comparison above uses `test_batched_threads`.

Run both benchmarks with the following commands.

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
