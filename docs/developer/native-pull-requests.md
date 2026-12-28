# Native PR ledger

The wheel builds from `dependencies.rosinstall` in the checkout used for the build.
Compare it with the [main branch manifest](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/dependencies.rosinstall) when testing a candidate.
A branch can carry a fix before the upstream pull request merges. An upstream merge reaches
Python only when the selected native source includes it and the resulting wheel is installed.

Use this ledger when updating a native dependency. Each row describes the behavior to keep.
The PR links show live upstream status. The tests below check the installed package.

## Collision and optimization priorities

The priorities reflect the effect on the user. For the build, apply TrajOpt #654 before #663.
A new dependency branch must preserve the preceding changes and pass their tests.

| Dependency | Integration branch | Upstream |
|---|---|---|
| Coal library | [Accelerated GJK and plane overlap](https://github.com/jf---/coal/tree/integration/nanobind-gjk-plane-simplex) | [Coal PRs](https://github.com/coal-library/coal/pulls) |
| Tesseract Coal plugin | [Query guards and contact managers](https://github.com/jf---/tesseract_collision_coal/tree/fix/wheel-query-guards-484) | [Plugin PRs](https://github.com/tesseract-robotics/tesseract_collision_coal/pulls) |
| TrajOpt | [PIQP 0.8 and collision rows](https://github.com/jf---/trajopt/tree/integration/nanobind-contact-rows) | [TrajOpt PRs](https://github.com/tesseract-robotics/trajopt/pulls) |

The Coal library's plane correction still needs a separate upstream PR to satisfy the
[Coal release policy](https://github.com/tesseract-robotics/tesseract_nanobind/issues/418#issuecomment-8133157892).
Plugin #58 covers the plugin side. Track both in [Nanobind #484](https://github.com/tesseract-robotics/tesseract_nanobind/issues/484).

### Regression cases in priority order

| Order | Change | What this branch carries | Test for the next update |
|---|---|---|---|
| 1 | [Coal #938](https://github.com/coal-library/coal/pull/938) | Accelerated GJK recovers from a cancelled search direction. The cast manager also needs the custom shapes from [Coal #822](https://github.com/coal-library/coal/pull/822). | Two 100 mm cubes overlap by 50 mm before and after a quarter turn. Check the discrete and stationary cast cases in `test_aligned_shapes_backends.py`. |
| 2 | [TrajOpt #663](https://github.com/tesseract-robotics/trajopt/pull/663) | Rank discrete contacts by maximum error across both links. | Keep the worst rows in order for all four moving-link names, all 24 peg orders and caps 1–3. Run `test_contact_row_cap.py` with Coal present. |
| 3 | [Plugin #58](https://github.com/tesseract-robotics/tesseract_collision_coal/pull/58) and the Coal plane overlap correction | The plugin expands a plane for the broadphase. Coal must retain a box wholly inside the resulting slab. The library change is tracked under [Nanobind #484](https://github.com/tesseract-robotics/tesseract_nanobind/issues/484). | Raising another pair's margin from 10 to 100 mm must preserve an 8 mm gap at a 10 mm margin and exclude a 12 mm gap. See `test_plane_pair_margins.py`. |
| 4 | [TrajOpt #654](https://github.com/tesseract-robotics/trajopt/pull/654) | Perturb the second endpoint in its own argument. The upstream merge is newer than our PIQP base. | In `test_collision_endpoint_derivatives.py`, reverse the segment. Only the endpoint with deepest penetration contributes to the derivative. |
| 5 | [Coal #936](https://github.com/coal-library/coal/pull/936) | The repeated-vertex guard uses the exact equality variant. | Run Coal's native `repeated_support_point` test. Require finite witness points and a gap of about 0.516445 m. Also run `momentum_cancels_support_direction` from #938. |

The row cap cannot recover a contact the manager missed. Check the geometric query first,
then the optimizer's selected rows, then the path returned by the planner. A clear path needs
a fresh check with the same scene and margin. A sampled check can miss contact between samples.

### What each integration branch protects

| Source | Changes to retain | Where to check |
|---|---|---|
| [Coal library](https://github.com/coal-library/coal/pulls) | [Coal #822](https://github.com/coal-library/coal/pull/822), [Coal #938](https://github.com/coal-library/coal/pull/938), the plane correction and [Coal #936](https://github.com/coal-library/coal/pull/936). The base already contains [Coal #919](https://github.com/coal-library/coal/pull/919), [Coal #920](https://github.com/coal-library/coal/pull/920) and [Coal #921](https://github.com/coal-library/coal/pull/921). | Cast support shapes, distance queries, traversal statistics and the native tests above. |
| [Coal plugin](https://github.com/tesseract-robotics/tesseract_collision_coal/pulls) | [Plugin #51](https://github.com/tesseract-robotics/tesseract_collision_coal/pull/51) endpoint witnesses, [Plugin #52](https://github.com/tesseract-robotics/tesseract_collision_coal/pull/52) geometry support, [Plugin #53](https://github.com/tesseract-robotics/tesseract_collision_coal/pull/53) stationary meshes, [Plugin #54](https://github.com/tesseract-robotics/tesseract_collision_coal/pull/54) bounded queries and [Plugin #55](https://github.com/tesseract-robotics/tesseract_collision_coal/pull/55) relative turns. | Check local and world witness agreement, unsupported geometry rejection, meshes held at one pose and large relative turns. |
| Coal plugin, continued | [Plugin #56](https://github.com/tesseract-robotics/tesseract_collision_coal/pull/56) independent queries, [Plugin #57](https://github.com/tesseract-robotics/tesseract_collision_coal/pull/57) counters, [Plugin #58](https://github.com/tesseract-robotics/tesseract_collision_coal/pull/58) planes, [Plugin #59](https://github.com/tesseract-robotics/tesseract_collision_coal/pull/59) replacement, default activity from [Plugin #60](https://github.com/tesseract-robotics/tesseract_collision_coal/pull/60) and a port of [Plugin #47](https://github.com/tesseract-robotics/tesseract_collision_coal/pull/47) for distance fields. | #60 builds on #53 and #58. The wheel allows an explicitly active plane at a fixed pose. Preserve that behavior when reconciling #60, including refusal of attempted sweeps. |
| [TrajOpt](https://github.com/tesseract-robotics/trajopt/pulls) | [TrajOpt #632](https://github.com/tesseract-robotics/trajopt/pull/632) then [TrajOpt #638](https://github.com/tesseract-robotics/trajopt/pull/638) for PIQP, followed by [TrajOpt #654](https://github.com/tesseract-robotics/trajopt/pull/654) and [TrajOpt #663](https://github.com/tesseract-robotics/trajopt/pull/663). | Keep the PIQP 0.8 derivative and size APIs. The complete #663 branch alone lacks this PIQP upgrade. |
| [Tesseract core](https://github.com/tesseract-robotics/tesseract/pulls) | [Core #1456](https://github.com/tesseract-robotics/tesseract/pull/1456), [Core #1457](https://github.com/tesseract-robotics/tesseract/pull/1457), [Core #1458](https://github.com/tesseract-robotics/tesseract/pull/1458), [Core #1459](https://github.com/tesseract-robotics/tesseract/pull/1459), [Core #1467](https://github.com/tesseract-robotics/tesseract/pull/1467) and [Core #1468](https://github.com/tesseract-robotics/tesseract/pull/1468) plus the fork changes recorded in the manifest. | Check shape registration and active membership on replacement alongside plugin #59. Counters depend on core #1458. |
| [Planning](https://github.com/tesseract-robotics/tesseract_planning/pulls) | [Planning #849](https://github.com/tesseract-robotics/tesseract_planning/pull/849), [Planning #850](https://github.com/tesseract-robotics/tesseract_planning/pull/850), [Planning #851](https://github.com/tesseract-robotics/tesseract_planning/pull/851), [Planning #852](https://github.com/tesseract-robotics/tesseract_planning/pull/852), [Planning #862](https://github.com/tesseract-robotics/tesseract_planning/pull/862) for planners and execution. [Planning #830](https://github.com/tesseract-robotics/tesseract_planning/pull/830), [Planning #835](https://github.com/tesseract-robotics/tesseract_planning/pull/835), [Planning #844](https://github.com/tesseract-robotics/tesseract_planning/pull/844), [Planning #856](https://github.com/tesseract-robotics/tesseract_planning/pull/856), [Planning #859](https://github.com/tesseract-robotics/tesseract_planning/pull/859) and [Planning #863](https://github.com/tesseract-robotics/tesseract_planning/pull/863) for motion and timing. | Check planner output, nested waits and timing in the working frame. The bounded 5.8 rad wrist turn in [Planning #864](https://github.com/tesseract-robotics/tesseract_planning/issues/864) is exercised by `test_constant_tcp_limits.py`. |

### Pending decisions

1. **Separate geometry from filtering.** [Plugin #52](https://github.com/tesseract-robotics/tesseract_collision_coal/pull/52) supplies spherical octree support. Test
   whether the circumscribed sphere encloses every voxel corner. A face-diagonal radius
   leaves corners outside. [Plugin #60](https://github.com/tesseract-robotics/tesseract_collision_coal/pull/60) concerns active membership. Updating poses when an
   empty list selects all links is a separate core environment operation.
2. **Differentiate the quantity the solver uses.** Check one moving witness under
   [TrajOpt #588](https://github.com/tesseract-robotics/trajopt/pull/588) before combining contacts under [TrajOpt #656](https://github.com/tesseract-robotics/trajopt/pull/656). Verify that ranking, row
   values and derivatives use the same aggregation. If smoothing is used, specify its
   length scale in metres independently of joint-space sampling.
   The numerical check for #654 uses two free endpoints. For an interior contact with one
   endpoint fixed, the analytic Jacobian omits the fixed column's contribution and the
   numerical one retains it. Compare the free column separately against central differences.
3. **Keep the time fix once.** [Planning #786](https://github.com/tesseract-robotics/tesseract_planning/pull/786) and [Planning #812](https://github.com/tesseract-robotics/tesseract_planning/pull/812) share the last-pair check.
   Preserve both the last-pair and nonfinite tests when combining the [TOTG](https://github.com/tesseract-robotics/tesseract_planning/issues/820)
   and [Ruckig](https://github.com/tesseract-robotics/tesseract_planning/issues/821) series. [Planning #797](https://github.com/tesseract-robotics/tesseract_planning/pull/797) addresses acceleration separately.
4. **Test what reaches the consumer.** [Planning #841](https://github.com/tesseract-robotics/tesseract_planning/pull/841) concerns program contact reporting,
   [Planning #845](https://github.com/tesseract-robotics/tesseract_planning/pull/845) checks timed controller samples, and [TrajOpt #655](https://github.com/tesseract-robotics/trajopt/pull/655) checks solver sizes.
   Changing one boundary does not validate the others.

## Updating the ledger

1. Start with a failing consumer case and a nearby passing control. Look for an existing PR,
   a merged change missing from the wheel, and an equivalent fix already carried by a fork.
   Read the diff and the tests. A PR can change scope while its title stays the same.
2. Use the current integration branch as the base. Apply the smallest missing changes in
   dependency order. Keep the existing branch available for comparison. When changing
   sources, update the manifest, development submodules and corresponding source list in
   the same change. Record the PR, its prerequisites, the observable result and the test here.
3. Build and install the candidate wheel with its matching support package. From the
   repository root in the wheel test environment, run the focused consumer checks.
   Run all of these even when only native libraries changed. Python test selection alone
   can miss those changes.

    ```bash
    python -m pytest -n auto --testmon --testmon-noselect \
      tests/tesseract_collision/test_aligned_shapes_backends.py \
      tests/tesseract_collision/test_plane_pair_margins.py \
      tests/trajopt_ifopt/test_contact_row_cap.py \
      tests/trajopt_ifopt/test_collision_endpoint_derivatives.py \
      tests/trajopt_sqp/test_piqp_derivatives.py
    ```

    The [manager matrix](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/tests/contact_manager_backends.py)
    covers Coal and both Bullet implementations in discrete and cast mode. FCL provides
    discrete queries only. Use known geometry as the reference even when all implementations agree.

4. Record the wheel build, platform and observed results in the integration PR. When updating
   the base, retire a carried change only after the clean upstream version passes the same
   consumer tests. Track release migration in [Nanobind #418](https://github.com/tesseract-robotics/tesseract_nanobind/issues/418) and the two Coal repositories
   in [Nanobind #484](https://github.com/tesseract-robotics/tesseract_nanobind/issues/484).

See [building the native stack](native-stack.md) and [keeping dependencies current](dependencies.md).
