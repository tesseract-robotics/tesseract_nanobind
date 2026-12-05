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
