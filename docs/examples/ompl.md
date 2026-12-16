# OMPL examples

**A cost threshold ends OMPL's optimize loop early. On a sweep through six cubes it stopped OMPL
after 0.13 to 1.60 s in one run of 10 seeds. The default objective ran until its 10 s cap. The
fixed threshold is met at a measured rate, not always, so the example as shipped takes that case's
threshold from its first path: one double above the first cost the planner judges, which that path
meets on any draw.**

![Per-seed OMPL time, threshold cost and final clearance of the three cases](../assets/ompl/ompl-per-seed.png)

*Figure 1. One run of 10 seeds of the per-seed report, at the fixed `COST_THRESHOLD` = 3.482 rad
(the opt-in, `run(cost_threshold=COST_THRESHOLD)`); libc++, macOS arm64. Two planners, which race. Left: the
`threshold` case's OMPL stage ends long before the 10 s `planning_time`; the `default` case runs
past it. Middle: in this run all 10 thresholded paths cost less than 3.482 rad. That is one run,
not a bound: a rerun the same day missed on seed 5. Right: every final path stays 26.7 to 51.0 mm
from the cubes. Data: the [per-seed table](#per-seed); plotted by `scripts/ompl_docs_figures.py`.*

!!! info "Terms used on this page"
    - **Optimize loop**: with `optimize = True`, OMPL solves again and again until a check ends
      it.
    - **Solution**: one path a solve adds. RRTConnect's solve returns at its first path.
    - **Termination reason**: the criterion the returned solution meets, or `TIME_LIMIT` when
      it meets none. The OMPL node reports it as an `OMPLTerminationReason` token, with whether
      the solve reached `planning_time` beside it: `TIME_LIMIT deadline_reached=true`.
    - **Cost threshold**: a cost below which the loop may stop. The objective's own threshold
      reports `OBJECTIVE_SATISFIED`; `solver_config.cost_threshold` reports `COST_THRESHOLD`.
    - **Planner clearance**: the distance past the 10 mm collision margin, capped at
      D = 300 mm. The state validator reports it; the objective prices it.
    - **Raw cube distance**: the distance between robot and cube, no margin subtracted.
    - **Price**: a path's cost under the `threshold` objective, recomputed in Python
      (`scripts/ompl_path_cost.py`).
    - **k**: the number of solutions the loop has found.

## Run the examples

All examples install as console scripts:

```bash
tesseract_freespace_clearance_objective_example

# or as a module
pixi run python -m tesseract_robotics.examples.freespace_clearance_objective_example
```

The figures on this page are plotted from runs of the example, never drawn by hand. Regenerate
them with `pixi run ompl-docs-figures`. It plans 22 runs, one
process each, serially: about 15 min of child time. It waits while the 1-minute load is above 60. The OMPL tests, the figure script's own among them, carry
the `ompl` marker: `pixi run test-ompl`.

## Freespace OMPL

--8<-- "docs/demos/players/freespace_ompl_example.html"

Basic OMPL planning between joint configurations using the KUKA LBR iiwa 14 R820. The arm swings
joint_a1 from -0.4 to 0.4 rad around one obstacle, a 0.15 m sphere at (0.5, 0, 0.55) m, as in
tesseract_planning's C++ `freespace_ompl_example.cpp`. The six cubes are the scene of
[the cost-threshold example](#ending-the-optimize-loop-on-cost) below.

```bash
tesseract_freespace_ompl_example
```

See the source at
[`freespace_ompl_example.py`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/freespace_ompl_example.py).

## Hybrid planning (OMPL + TrajOpt)

--8<-- "docs/demos/players/freespace_hybrid_example.html"

OMPL finds a feasible path, TrajOpt smooths and optimizes it:

```bash
tesseract_freespace_hybrid_example
```

See the source at
[`freespace_hybrid_example.py`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/freespace_hybrid_example.py).

## Ending the optimize loop on cost

The example plans one sweep three times. Each time a different check ends OMPL's optimize loop,
and the OMPL node reports which. The viewer shows the `threshold` case: the TCP path and, for each
cube, a red line between the nearest points of robot and cube, labelled with the distance.

--8<-- "docs/demos/players/freespace_clearance_objective_example.html"

!!! note "The recording is the public example's, and awaits review"
    The player above was recorded from the public example. This branch's example differs: it
    plans three cases, its clearance term is live, and its threshold is a cost, not a length.
    It is not re-recorded from this tree. The recording awaits review and is not yet published.

### The scene: six cubes block the straight sweep

The KUKA IIWA sweeps joint_a1 from -1.2 to 1.2 rad. The tool moves along a 1.25 m arc. Six cubes
of different sizes and orientations sit along that arc. The straight joint-space sweep runs into
them.

![Top and front views of the cubes, the straight sweep and each case's tool path](../assets/ompl/ompl-scene.png)

*Figure 2. Read the black line first: the straight joint sweep. Where it is thick, the robot is
inside a cube, from 5 to 95 % of the way. The coloured lines are the three cases' final tool
paths. They lift over the cubes and nearly coincide; `convergence` returns the same path as
`threshold`. Dotted: the OMPL path before TrajOptIfopt smoothed it. Seed 1, one planner. Source:
`scripts/ompl_docs_figures.py`.*

!!! success "Confirmed by a scan of the straight sweep"
    The figure script scans the straight sweep in 0.005 rad steps. The robot is inside a cube
    from 5.0 to 94.6 % of the way, in one stretch. The scene probe that placed the cubes used 41
    samples, 2.5 % apart. Its last sample inside, at 92.5 %, agrees.

### Three cases, three reasons

The example plans the sweep with `FreespaceIfoptPipeline`: two RRTConnect planners, then
TrajOptIfopt. No solution count ends the loop. Each case ends it another way:

1. **`default`**: path length, `optimize = True`. Only the time cap ends the loop: `TIME_LIMIT`.
2. **`threshold`**: an `OMPLRealVectorMoveProfile` subclass builds a
   `MultiOptimizationObjective`. Its cost is path length x 1 + w x the sum over motions of each
   motion's minimum clearance. The weight is w = -0.0167 rad/m. The objective is a
   `FirstPathThreshold`: its Python `isSatisfied` sets the cost threshold one double above the
   first cost the planner judges. The profile sets `clearance_distance = 0.3`, so the state
   validator reports each state's clearance past the 10 mm collision margin. The loop ends at
   the first priced path, which costs less than its own threshold: `OBJECTIVE_SATISFIED`.
3. **`convergence`**: path length with `solver_config.cost_convergence = OMPLCostConvergence()`.
   Its defaults are window 10 and epsilon 0.1. They fire at the tenth priced solve, whatever the
   costs. So `COST_CONVERGED` here says the count was reached, not that the cost stalled.

A fixed threshold is not always met. `run(cost_threshold=COST_THRESHOLD)` opts into one, 3.482
rad. A run that prices no path below it by the 10 s cap ends on `TIME_LIMIT`, and `run()` raises
`TerminationReasonError`. How often depends on the clock, the load and the planners' race
([the miss rate](#the-threshold-is-one-sample-the-miss-rate-is-measured)). So `run()` as shipped
does not leave it to the clock: the threshold comes from the first path, inside the same solve.
No seed is involved, so the outcome does not depend on the standard library's random draws.

```mermaid
flowchart TD
    A[planning_time starts] --> B[RRTConnect solves: returns at a path, or at the deadline]
    B --> P[price the cheapest exact path found so far]
    P --> C{"objective.isSatisfied(cost)? cost < threshold"}
    C -->|yes| R1[OBJECTIVE_SATISFIED]
    C -->|no| V{"cost_convergence set and converged?"}
    V -->|yes| R2[COST_CONVERGED]
    V -->|no| E{time left?}
    E -->|yes| B
    E -->|no| R3[TIME_LIMIT]
    R1 --> D[OMPL returns the priced path]
    R2 --> D
    R3 --> D
    D --> F[TrajOptIfopt smooths it]
    classDef runtime fill:#ffaa00,stroke:#b37700,color:#000
    class P,C,V,E runtime
```

The highlighted steps run on every solve of the loop, the last one too. Two more criteria are
left out of the diagram. `solver_config.cost_threshold` comes after the objective's check.
`max_solutions` comes after `cost_convergence`. The example leaves the first unset and makes the
second unreachable.

The reason names the strongest criterion the returned exact solution meets, in the order
`OBJECTIVE_SATISFIED`, `COST_THRESHOLD`, `COST_CONVERGED`, `MAX_SOLUTIONS`. It does so whether or
not the solve ran to `planning_time`: a threshold met at the deadline is `COST_THRESHOLD
deadline_reached=true`. `TIME_LIMIT` means none holds. Only an exact solution meets a criterion.
`MAX_SOLUTIONS` is the exception: it is reported only when the loop stopped on the count between
solves, never at the deadline. RRTConnect's solves return at their first path, so here every
criterion is met before the deadline (`deadline_reached=false`). `deadline_reached=true` means
the budget had run out when the solve ended: the last solve ran to the deadline, or pricing its
path used up the rest. So `TIME_LIMIT` always carries `deadline_reached=true`, and the parser
refuses a `TIME_LIMIT deadline_reached=false` entry (`TimeLimitWithoutDeadlineError`). With the
default objective no positive length meets the threshold, so `isSatisfied` stays false.

!!! success "Confirmed on every seed of one run"
    10 of 10 seeds per case ended on the case's own check (the [per-seed table](#per-seed)).
    `test_freespace_clearance_objective_example_reports_reasons` checks the reasons on every
    test run.

### One solve, solution by solution

The loop prices one path per solution. Watching that price shows when and why each check fires.

![Cost of the path the loop holds against OMPL time, with where each run ended](../assets/ompl/ompl-cost-vs-time.png)

*Figure 3. Read the black line against the dashed threshold. It is the price of the path the loop
holds after k solutions. It first drops below 3.482 rad at k = 8, where the `threshold` case
stopped. The grey line is the same paths' length. The diamonds mark where five runs ended,
coloured by reason. Seed 1, one planner. Source: `scripts/ompl_docs_figures.py`.*

- The first path costs 3.5413 rad. It misses the threshold.
- The price stays there for 7 solutions. The eighth path costs 3.4487 rad.
- The `threshold` case stopped at k = 8, after 0.66 s: `OBJECTIVE_SATISFIED`.
- `solver_config.cost_threshold = 3.482` stopped at the same path: `COST_THRESHOLD`.
- `convergence` stopped after 0.05 s. Its window of 10 puts that at k = 10.
- `default` ran to the cap: `TIME_LIMIT` after 10.61 s.
- With the clearance term on, one solution took about 0.09 s. Without it, about 0.005 s.
  The clearance computation, not the threshold, sets the `threshold` case's OMPL time.

!!! note "No binding reports the cost after each solution"
    OMPL's intermediate-solution callback is not bound: the planner takes it to feed
    `cost_convergence`, and RRTConnect reports nothing through it. So the black line is a ladder
    of separate runs.
    Run k plans in a fresh process on seed 1 and stops after k solutions (`max_solutions = k`).
    It uses the `threshold` objective with no threshold, so it plans and prices as that case
    does. With one seeded RRTConnect planner, run k holds the path the uncapped loop holds after
    k solutions. The script checks this: each early-ending run's OMPL path must equal a rung's
    path, or it refuses to plot. All four did. A path can stay best over several rungs, so
    equality bounds where a run stopped but does not pin it. The `threshold` count is pinned by
    search instead: run with `max_solutions = 7` it ends `MAX_SOLUTIONS`, with 8 it ends
    `OBJECTIVE_SATISFIED`. The times are one run's, at a 1-minute load of 17 to 58.

### Clearance picks among the paths found, it does not steer the search

RRTConnect searches without the objective. Since 2.0.2 OMPL prices every path a planner files in the
problem definition and ranks the paths by that cost (1.7.0 ranked RRTConnect's by length). So the
loop judges and returns the cheapest path found so far: on seed 1 with one planner, the cost it judged
after each of 20 solves was the lowest filed up to then. The clearance term decides when the loop
stops and which of the paths found comes back, not where RRTConnect looks for them.

![Raw cube distance along each case's OMPL path, and each path's price](../assets/ompl/ompl-clearance.png)

*Figure 4. Left: the raw distance to the nearest cube along each case's OMPL path. Every path dips
to the 10 mm collision margin, the closest a valid state may come. Right: each path's length
(open circle) and price (filled); the arrow is the clearance discount. Read the right panel: the
`default` case, run to its cap, holds a cheaper path (3.3950 rad) than the `threshold` case
returned (3.4487 rad). The objective bought an early stop, not a better path. Seed 1, one
planner. Source: `scripts/ompl_docs_figures.py`.*

!!! warning "The clearance term is not a max-min"
    It is a sum of per-motion minima. Its weight is scaled by the planner range: the threshold
    holds for RRTConnect at range 0.01 rad only.

### The threshold is one sample, the miss rate is measured

!!! note "Measured with OMPL 1.7.0"
    `COST_THRESHOLD`, its miss rates, the per-seed table and the figures on this page were measured
    with OMPL 1.7.0. The wheels now build OMPL 2.0.3, whose RRTConnect extends its connect step
    from the state it just added instead of the nearest one, so a seed could return another path.
    It did not on the `threshold` case's first path: seeds 1 to 10 with one planner give the same
    length, state count and price, to the last digit, under both versions
    (`scripts/ompl_first_path_probe.py --mode first`). Nothing else has been measured again, and
    the costs the loop held at its cap were those of the shortest path, not of the cheapest.

This section and the per-seed table measure the fixed opt-in, `run(cost_threshold=COST_THRESHOLD)`,
on libc++ (macOS arm64). The shipped first-path threshold has no miss rate: its first path meets it
by construction. `COST_THRESHOLD` = 3.482 rad follows a rule fixed before acceptance:

- Take the highest cost the loop held at the 10 s cap: batch B2, two planners, seeds 1-30. It
  was 3.4815 rad, on seed 7.
- Take the smallest 3-decimal value above it: 3.482 rad.

That maximum is one sample, not a bound. The cost the loop holds at the cap depends on how many
solves fit in it. That depends on the clock and the load, and two planners race. What the data
supports is a rate, under its conditions (libc++, macOS arm64, each run in a fresh process):

- Two planners, held-out seeds 31-60 (batch V): 30 of 30 met it. The miss rate is below 9.5 % at
  95 % confidence, on that setup.
- One planner, seeds 1-30 (batch V1): 7 of 30 missed. Three of them (seeds 3, 13 and 14) report
  949 to 983 s of OMPL. The machine slept through those solves, so their deadline passed asleep.
- The per-seed report, rerun on 2026-11-11 (1-minute load 17 to 43, 5-minute 15 to 87): 1 of 10
  missed. Seed 5 ended `TIME_LIMIT` at 3.5347 rad after 10.38 s of OMPL. In the table below it met
  the threshold. Seeds 8 and 9 also returned other paths than below. That run was at another
  commit (`25cd1e70`), so whether the race or the code moved them is not established.
- Repeats on 2026-11-11 (`scripts/ompl_threshold_repeats.py`): seeds 1 to 10, 3 runs each, in
  three shapes, 90 runs at commit `100d4bdc`, a 1-minute load of 8 to 274. Every seed planned the
  same path in all 3 runs, in every shape: two planners as reproducible as one, at load 8 and at
  270. No two-planner run missed (60 of 60). With one planner seeds 2 and 3 missed in all 3
  runs, at a load under 16.
  So here a miss was the seed's, not the load's. Seed 3's miss repeats V1's to the digit
  (3.5085 rad), in 10.06 s of OMPL: V1's sleep did not decide it.

The repeats, summarised (`build/ompl_threshold_repeats/summary.md`). `page` plans `default`
before `threshold`, as the per-seed report does; `alone2` and `alone1` plan `threshold` alone
with two and one planners. Each `page` path's cost equals the per-seed table's below.

| mode | seed | runs | misses | paths | cost (rad), min to max | OMPL (s), max | 1-min load |
|---|---|---|---|---|---|---|---|
| page | 1 | 3 | 0 | 1 | 3.2384 to 3.2384 | 0.13 | 8.7 to 16.1 |
| page | 2 | 3 | 0 | 1 | 3.2973 to 3.2973 | 0.13 | 8.7 to 16.5 |
| page | 3 | 3 | 0 | 1 | 3.3790 to 3.3790 | 0.12 | 9.3 to 18.8 |
| page | 4 | 3 | 0 | 1 | 3.4622 to 3.4622 | 0.13 | 11.2 to 19.6 |
| page | 5 | 3 | 0 | 1 | 3.4794 to 3.4794 | 1.66 | 9.5 to 19.6 |
| page | 6 | 3 | 0 | 1 | 3.2701 to 3.2701 | 0.16 | 8.6 to 34.7 |
| page | 7 | 3 | 0 | 1 | 3.4471 to 3.4471 | 0.17 | 8.6 to 34.7 |
| page | 8 | 3 | 0 | 1 | 3.3618 to 3.3618 | 0.13 | 8.6 to 178.3 |
| page | 9 | 3 | 0 | 1 | 3.1945 to 3.1945 | 0.12 | 7.6 to 251.6 |
| page | 10 | 3 | 0 | 1 | 3.3226 to 3.3226 | 0.13 | 7.6 to 273.5 |
| alone2 | 1 | 3 | 0 | 1 | 3.1632 to 3.1632 | 0.14 | 35.8 to 273.5 |
| alone2 | 2 | 3 | 0 | 1 | 3.2157 to 3.2157 | 0.14 | 29.5 to 240.1 |
| alone2 | 3 | 3 | 0 | 1 | 3.3289 to 3.3289 | 0.12 | 26.6 to 224.4 |
| alone2 | 4 | 3 | 0 | 1 | 3.3868 to 3.3868 | 0.16 | 23.8 to 226.3 |
| alone2 | 5 | 3 | 0 | 1 | 3.3229 to 3.3229 | 0.12 | 22.5 to 226.3 |
| alone2 | 6 | 3 | 0 | 1 | 3.3868 to 3.3868 | 0.35 | 20.3 to 207.6 |
| alone2 | 7 | 3 | 0 | 1 | 3.4815 to 3.4815 | 0.40 | 18.9 to 194.5 |
| alone2 | 8 | 3 | 0 | 1 | 3.4165 to 3.4165 | 2.97 | 17.8 to 216.2 |
| alone2 | 9 | 3 | 0 | 1 | 3.4261 to 3.4261 | 0.12 | 16.8 to 216.2 |
| alone2 | 10 | 3 | 0 | 1 | 3.2485 to 3.2485 | 0.12 | 15.3 to 197.2 |
| alone1 | 1 | 3 | 0 | 1 | 3.4487 to 3.4487 | 0.66 | 8.9 to 15.3 |
| alone1 | 2 | 3 | 3 | 1 | 3.9545 to 3.9545 | 10.09 | 8.9 to 13.8 |
| alone1 | 3 | 3 | 3 | 1 | 3.5085 to 3.5085 | 10.06 | 8.9 to 12.0 |
| alone1 | 4 | 3 | 0 | 1 | 3.4623 to 3.4623 | 0.11 | 8.6 to 11.3 |
| alone1 | 5 | 3 | 0 | 1 | 3.4415 to 3.4415 | 0.21 | 8.4 to 11.3 |
| alone1 | 6 | 3 | 0 | 1 | 3.2425 to 3.2425 | 3.20 | 7.7 to 11.0 |
| alone1 | 7 | 3 | 0 | 1 | 3.4290 to 3.4290 | 0.13 | 7.7 to 10.4 |
| alone1 | 8 | 3 | 0 | 1 | 3.2923 to 3.2923 | 0.12 | 7.8 to 10.0 |
| alone1 | 9 | 3 | 0 | 1 | 3.2821 to 3.2821 | 0.11 | 7.6 to 14.1 |
| alone1 | 10 | 3 | 0 | 1 | 3.4455 to 3.4455 | 0.98 | 7.6 to 14.1 |

How often the first path already meets it:

- Two planners: 7 of 30 first paths (seeds 1-30) cost 3.482 rad or more. Most runs end at the
  first priced path.
- One planner: 16 of 30 do. Seeds 1, 5, 6, 10, 12, 17, 25, 26 and 27 then improved to a path
  below the threshold.
- Run to the 10 s cap with no threshold, the one-planner loop ended at or above 3.482 rad on 7
  of 30 seeds.
- In the per-seed run, seed 5's path cost 3.4794 rad. That is 0.003 under the threshold, after
  1.60 s of OMPL.

!!! note "Scope: one standard library, one planner configuration"
    `COST_THRESHOLD` was measured and validated with libc++ on macOS arm64. Another standard
    library re-runs the validation batch. The binding and the planner share one seed generator
    per process ([#103](https://github.com/tesseract-robotics/tesseract_nanobind/issues/103); on
    Windows through the wheel's shared `ompl_runtime.dll`). The threshold and the clearance
    weight hold for RRTConnect at range 0.01 rad only.

### The objective, from Python

```python
--8<-- "src/tesseract_robotics/examples/freespace_clearance_objective_example.py:objective_profile"
```

The planner calls `createOptimizationObjective` once per solve, with the problem's
`SpaceInformation`. A profile composes the bound objectives. `MultiOptimizationObjective` can be
subclassed in Python to override `isSatisfied(cost) -> bool`: the planner calls it with its own
price of the path, on its thread with the GIL taken. `FirstPathThreshold` does that. See [OMPL optimization objectives](../user-guide/planning.md#ompl-optimization-objectives)
for the bound API.

### The example checks itself

`run()` raises a named error when one of its claims fails.

`run()` as shipped does not leave the `threshold` case to chance. Its objective records every
cost the planner judges and the verdict returned. The first `isSatisfied` call has the cost of the
first path a planner files, sets the threshold one double above it, and holds. Two planners run, so
the second may file a path too; the loop then judges the cheapest, which meets the threshold
whichever it is. So the loop ends at the first solution however fast the machine is
(`deadline_reached=false`). Both planners call from their own thread, so a lock keeps the second
from setting the threshold again. After planning, `run()` checks that the threshold is the one the
first cost sets (`check_first_path_threshold`); otherwise it raises
`ThresholdNotFromFirstPathError`. It does not count the calls: how often OMPL asks changed between
1.7.0 and 2.0.2.

Two tests pin the strict test at the first path's own cost, with no seed. Each plans the
`threshold` case to its first solution in a fresh process.
`test_first_path_threshold_is_met_one_double_above_the_path` ends `OBJECTIVE_SATISFIED`;
`test_first_path_threshold_at_the_paths_own_cost_is_not_met`, whose threshold is the cost itself,
ends `MAX_SOLUTIONS`. It plans with one planner: a second could file a cheaper path, which meets
that threshold. `cost_threshold=COST_THRESHOLD` asks for the fixed-threshold race
explicitly, and the miss rates above then apply. The test
(`test_freespace_clearance_objective_example_reports_reasons`) runs `run()` with its defaults in a
fresh process. The checks:

```python
--8<-- "src/tesseract_robotics/examples/freespace_clearance_objective_example.py:checks"
```

Each case's reason is the OMPL node's own report, read from its status message
(`parse_termination_reasons`). So neither load nor the rest of the pipeline enters the verdict:

```python
--8<-- "src/tesseract_robotics/examples/freespace_clearance_objective_example.py:reason_checks"
```

| Error | Raised when |
|---|---|
| `PlanningFailedError` | a case did not plan |
| `ObjectiveNotUsedError` | the Python objective was not built exactly once |
| `ThresholdNotFromFirstPathError` | the `threshold` case's objective judged no cost, or its threshold is not the one its first cost sets |
| `FirstPathNotPricedError` | a `FirstPathThreshold` is asked for its first path's cost before the planner judged one |
| `NodeInfoMissingError` | a plan has not exactly one OMPL node info |
| `TerminationReasonError` | a case's OMPL solve ended for another reason than the one it is built to end on |
| `CubeContactError` | the `threshold` case's path touches a cube |
| `CubeOutOfReachError` | a cube never comes within 0.3 m (`CLEARANCE_REPORT_DISTANCE_M`) of the `threshold` case's path, so its closest approach is unmeasured |

The clearances come from a scan of the `threshold` case's path in 0.005 rad joint steps
(`closest_approaches`). They are raw cube distances, unlike the planner's clearance. The viewer
draws them with `draw_clearances`, which the demo recording calls too:

```python
--8<-- "src/tesseract_robotics/examples/freespace_clearance_objective_example.py:markers"
```

!!! success "Confirmed on every test run"
    The test fails loud on any of the errors above.

### Per seed

**In one run of 10 seeds every case ended on its own check. TrajOptIfopt brought all 30 final
paths to 26.7 to 51.0 mm from the cubes.** Figure 1 plots this table.

`pixi run ompl-seed-report` plans the three cases once per seed. Each seed
runs in its own process. It writes JSON and this table to `build/ompl_seed_report/`.

It plans with `FreespaceIfoptOMPLOutputPipeline` (`scripts/ompl_seed_report_task_composer.yaml`).
That is stock `FreespaceIfoptPipeline` except for one key. OMPL hands its program to TrajOptIfopt
under `ompl_output_data` instead of `output_data`, which TrajOptIfopt overwrote. So one run yields
both stages' paths.

A test parses both configs. In the two plugins the variant copies, only that key and the task
names differ. The header matches except `search_paths`. On a fixed seed with one planner its final
program is bit-identical to stock's (`test_ompl_output_variant_is_bit_identical_to_stock`).

```mermaid
flowchart LR
    M[MinLengthTask] -->|output_data| O[OMPLMotionPlannerTask]
    O -->|"ompl_output_data (stock: output_data)"| T[TrajOptIfoptMotionPlannerTask]
    T -->|output_data| C[DiscreteContactCheckTask]
    O -.->|"read after the run: termination, OMPL wall time, OMPL path"| R[ompl_seed_report.py]
    T -.->|"final path, SQP iterations"| R
    R -.->|"OMPL path"| P["path_cost (Python price)"]
    classDef runtime fill:#ffaa00,stroke:#b37700,color:#000
    class O,T runtime
```

Every case plans OMPL at `OMPL_CONTACT_MARGIN_M` (10 mm). The table reports two clearances of
different kinds:

- The **planner clearance** is what the objective prices: the distance past the 10 mm margin over
  every pair, capped at 300 mm. The table gives the minimum per motion, averaged over the path.
- The **cube clearances** are raw cube distances, from the example's 0.005 rad scan.

The OMPL cost is the path's price under the `threshold` objective, given only for that case. The
final length is joint-space: the sum of the per-step L2 norms. The table below is
`build/ompl_seed_report/table.md`, pasted verbatim. Timings are load-sensitive. They come from one
run on a shared machine (Apple M1 Max), at the load its header gives.

N = 10 seeds, commit `63b64464+dirty`, Darwin arm64, Python 3.12.16, load 99.59 / 225.25 / 305.28 -> 293.07 / 265.60 / 300.48 (1 / 5 / 15 min), pipeline `FreespaceIfoptOMPLOutputPipeline`, 2 planners: they race, so a seed does not pin a row. `ompl_cost` is nan where the clearance term does not price the case.

| seed | case | termination | OMPL (s) | OMPL cost (rad; nan: not priced by the clearance term) | OMPL planner clearance past margin, mean of motion minima, D = 300 mm (mm) | OMPL cube clearance, raw (mm) | TrajOptIfopt iterations | TrajOptIfopt status | final cube clearance, raw (mm) | final length (rad) | total (s) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | default | TIME_LIMIT | 11.19 | nan | 22.6 | 10.0 | 2 | Found valid solution | 51.0 | 2.81 | 13.49 |
| 1 | threshold | OBJECTIVE_SATISFIED | 0.13 | 3.2384 | 37.2 | 10.0 | 5 | Found valid solution | 33.0 | 2.75 | 1.88 |
| 1 | convergence | COST_CONVERGED | 0.22 | nan | 17.6 | 10.1 | 4 | Found valid solution | 42.6 | 2.78 | 4.16 |
| 2 | default | TIME_LIMIT | 10.61 | nan | 31.8 | 10.1 | 2 | Found valid solution | 39.9 | 2.88 | 12.80 |
| 2 | threshold | OBJECTIVE_SATISFIED | 0.14 | 3.2973 | 45.3 | 10.0 | 3 | Found valid solution | 51.0 | 2.89 | 1.91 |
| 2 | convergence | COST_CONVERGED | 0.07 | nan | 37.4 | 10.3 | 2 | Found valid solution | 45.0 | 2.91 | 1.73 |
| 3 | default | TIME_LIMIT | 11.19 | nan | 50.0 | 10.0 | 2 | Found valid solution | 26.7 | 2.79 | 13.15 |
| 3 | threshold | OBJECTIVE_SATISFIED | 0.13 | 3.3790 | 15.4 | 10.0 | 6 | Found valid solution | 33.6 | 2.76 | 1.93 |
| 3 | convergence | COST_CONVERGED | 0.06 | nan | 35.1 | 10.1 | 4 | Found valid solution | 39.1 | 2.83 | 1.90 |
| 4 | default | TIME_LIMIT | 10.66 | nan | 27.7 | 10.0 | 4 | Found valid solution | 29.8 | 2.76 | 12.57 |
| 4 | threshold | OBJECTIVE_SATISFIED | 0.13 | 3.4622 | 29.8 | 10.0 | 4 | Found valid solution | 43.3 | 2.85 | 1.90 |
| 4 | convergence | COST_CONVERGED | 0.05 | nan | 24.5 | 10.0 | 2 | Found valid solution | 39.5 | 2.81 | 1.52 |
| 5 | default | TIME_LIMIT | 11.23 | nan | 22.9 | 10.1 | 2 | Found valid solution | 51.0 | 2.84 | 13.14 |
| 5 | threshold | OBJECTIVE_SATISFIED | 1.60 | 3.4794 | 16.1 | 10.0 | 4 | Found valid solution | 50.7 | 2.87 | 3.76 |
| 5 | convergence | COST_CONVERGED | 0.14 | nan | 19.8 | 10.0 | 7 | Found valid solution | 34.1 | 2.83 | 3.00 |
| 6 | default | TIME_LIMIT | 11.05 | nan | 21.7 | 10.1 | 2 | Found valid solution | 44.4 | 2.86 | 13.54 |
| 6 | threshold | OBJECTIVE_SATISFIED | 0.13 | 3.2701 | 27.2 | 10.0 | 2 | Found valid solution | 51.0 | 2.81 | 1.87 |
| 6 | convergence | COST_CONVERGED | 0.07 | nan | 15.6 | 10.0 | 4 | Found valid solution | 50.8 | 2.88 | 2.05 |
| 7 | default | TIME_LIMIT | 11.09 | nan | 26.1 | 10.0 | 5 | Found valid solution | 39.6 | 2.91 | 13.26 |
| 7 | threshold | OBJECTIVE_SATISFIED | 0.13 | 3.4471 | 17.6 | 10.0 | 6 | Found valid solution | 40.2 | 2.79 | 2.05 |
| 7 | convergence | COST_CONVERGED | 0.06 | nan | 23.7 | 10.0 | 5 | Found valid solution | 30.7 | 2.81 | 1.79 |
| 8 | default | TIME_LIMIT | 13.12 | nan | 18.8 | 10.0 | 4 | Found valid solution | 43.1 | 2.79 | 18.53 |
| 8 | threshold | OBJECTIVE_SATISFIED | 0.33 | 3.3618 | 17.3 | 10.0 | 4 | Found valid solution | 45.0 | 2.81 | 4.02 |
| 8 | convergence | COST_CONVERGED | 0.07 | nan | 15.1 | 10.0 | 9 | Found valid solution | 30.5 | 2.72 | 2.17 |
| 9 | default | TIME_LIMIT | 10.92 | nan | 31.7 | 10.0 | 7 | Found valid solution | 37.1 | 2.83 | 12.97 |
| 9 | threshold | OBJECTIVE_SATISFIED | 0.30 | 3.1945 | 19.0 | 10.0 | 3 | Found valid solution | 31.0 | 2.72 | 6.33 |
| 9 | convergence | COST_CONVERGED | 0.15 | nan | 19.8 | 10.0 | 2 | Found valid solution | 47.7 | 3.02 | 2.17 |
| 10 | default | TIME_LIMIT | 11.17 | nan | 35.0 | 10.0 | 5 | Found valid solution | 32.2 | 2.75 | 14.07 |
| 10 | threshold | OBJECTIVE_SATISFIED | 0.13 | 3.3226 | 36.3 | 10.0 | 3 | Found valid solution | 51.0 | 2.85 | 1.81 |
| 10 | convergence | COST_CONVERGED | 0.08 | nan | 26.9 | 10.1 | 4 | Found valid solution | 40.6 | 2.83 | 1.65 |

!!! note "One run is not a bound"
    The ranges above are one run's. Load rose from 100 to 293 during it, and two planners race.
    Another run moves the times and can move a seed's path.

## Further reading

- [Optimal planning](https://ompl.kavrakilab.org/optimalPlanning.html): OMPL's overview of
  optimizing planners and termination conditions.
- [Optimization objectives tutorial](https://ompl.kavrakilab.org/optimizationObjectivesTutorial.html):
  defining objectives, combining them, and cost thresholds.
- [`OptimizationObjective`](https://ompl.kavrakilab.org/classompl_1_1base_1_1OptimizationObjective.html):
  `isSatisfied` and `setCostThreshold`.
- [`MultiOptimizationObjective`](https://ompl.kavrakilab.org/classompl_1_1base_1_1MultiOptimizationObjective.html):
  the weighted sum the example builds.
- [`PathLengthOptimizationObjective`](https://ompl.kavrakilab.org/classompl_1_1base_1_1PathLengthOptimizationObjective.html)
  and [`MaximizeMinClearanceObjective`](https://ompl.kavrakilab.org/classompl_1_1base_1_1MaximizeMinClearanceObjective.html):
  its two terms.

## Evidence

Every number on this page, traced to its source. "Figure run" is one run of
`scripts/ompl_docs_figures.py`: seed 1, one planner, commit `fad48f6a+dirty`, 1-minute load 17 to
58, its data in `build/ompl_docs_figures/runs.json`. "Per-seed run" is the
[per-seed table](#per-seed).

| Claim | Evidence | Source |
|---|---|---|
| The threshold ends OMPL early | `threshold` 0.13 to 1.60 s of OMPL against `default` 10.61 to 13.12 s; end to end 1.81 to 6.33 s against 12.57 to 18.53 s (one run, load 100 to 293) | per-seed run; Figure 1 |
| The default objective's OMPL stage runs to the time cap | `TIME_LIMIT`, 10.61 to 13.12 s at `planning_time = 10`, all 10 seeds | per-seed run |
| The threshold ends OMPL below the threshold | `OBJECTIVE_SATISFIED`, cost 3.1945 to 3.4794 rad against 3.482, 0.13 to 1.60 s; seed 5 at 3.4794 rad, 0.003 under, after 1.60 s | per-seed run; Figure 1 |
| Convergence fires inside the cap | `COST_CONVERGED`, 0.05 to 0.22 s: the default window fires at the tenth priced solve | per-seed run |
| Each case ends on its own check | 10 of 10 seeds per case: `default` `TIME_LIMIT`, `threshold` `OBJECTIVE_SATISFIED`, `convergence` `COST_CONVERGED` (one run); `run()` raises `TerminationReasonError` otherwise | per-seed run; `test_freespace_clearance_objective_example_reports_reasons` |
| Every final path clears every cube | smallest raw cube distance 26.7 to 51.0 mm over all 30 rows; `run()` raises `CubeContactError` if the thresholded path touches one | per-seed run; Figure 1 |
| Every OMPL path comes within 0.3 mm of the 10 mm collision margin | smallest raw cube distance per OMPL path 10.0 to 10.3 mm | per-seed run |
| TrajOptIfopt took 2 to 9 SQP iterations in this run | highest `overall_iteration` its callback saw | per-seed run |
| The sweep and its arc | joint_a1 from -1.2 to 1.2 rad; tool0 on a 0.52 m radius arc, 1.25 m long | `JOINT_START`, `JOINT_END` and their comment in the example |
| The straight sweep is blocked | inside a cube from 5.0 to 94.6 % of the way, one stretch, 0.005 rad scan (481 samples); the scene probe that placed the cubes found 5 % to 92 % with 41 samples, whose last inside sample is 92.5 % | figure run (`straight_trace`, `penetration_span`); Figure 2 |
| The objective's terms | weight w = -0.0167 rad/m (`CLEARANCE_WEIGHT` = -0.5 / 0.3 m x 0.01 rad); `clearance_distance` 0.3 m; collision margin 10 mm | `CLEARANCE_WEIGHT`, `CLEARANCE_DISTANCE_M` in the example; `OMPL_CONTACT_MARGIN_M` |
| `OMPLCostConvergence` defaults | window 10, epsilon 0.1 | `OMPLCostConvergence` stub |
| The threshold follows a rule, from one sample | 3.482 rad: the smallest 3-decimal value above the highest cost the loop held at the 10 s cap in batch B2, two planners, seeds 1-30 (3.4815, seed 7; 1-minute load 83 to 199). One batch's maximum of a clock- and race-dependent cost, not a bound | `COST_THRESHOLD`'s comment; `scripts/ompl_cost_distribution.py` |
| Two planners meet the threshold on seeds it was not picked on | 30 of 30 runs on held-out seeds 31-60 (batch V, the case alone in a fresh process, 1-minute load 9 at its start, 210 at its end): a miss rate below 9.5 % at 95 % confidence | `COST_THRESHOLD`'s comment; `scripts/ompl_cost_distribution.py` batch V |
| One planner misses it 7 times in 30 | batch V1, seeds 1-30: 7 runs ended `TIME_LIMIT`; 3 of them (seeds 3, 13, 14) report 949 to 983 s of OMPL, while `pmset` logged the machine asleep in spells of 491 to 986 s from 04:30 to 06:23 | `COST_THRESHOLD`'s comment; `scripts/ompl_cost_distribution.py` batch V1 |
| A per-seed rerun missed once in 10 | 2026-11-11, commit `25cd1e70+dirty`, two planners, 1-minute load 17 to 43 (5-minute 15 to 87): seed 5 ended `TIME_LIMIT` at 3.5347 rad after 10.38 s of OMPL; seeds 8 and 9 returned other paths than the per-seed table's (race or commit: not established) | `pixi run ompl-seed-report --out-dir build/ompl_seed_report_rerun` (`table.md`, `rows.json`) |
| Two planners plan the same path per seed at any load seen | seeds 1-10, 3 runs each, `page` and `alone2` shapes: 60 runs, one path digest per seed and shape, 0 misses, 1-minute load 8 to 274 | `scripts/ompl_threshold_repeats.py` (`build/ompl_threshold_repeats/page.jsonl`, `alone2.jsonl`, `summary.md`) |
| One-planner misses belong to the seed | `alone1`: seeds 2 and 3 missed 3 of 3 (3.9545 and 3.5085 rad, `TIME_LIMIT` after 10.06 to 10.09 s), the other 8 seeds 0 of 3, 1-minute load 8 to 16 | `scripts/ompl_threshold_repeats.py` (`build/ompl_threshold_repeats/alone1.jsonl`) |
| V1's slept runs | seed 3's V1 row (962.80 s of OMPL, 3.5085 rad) repeats awake at 10.06 s with the same cost; `ompl_s` is the task node's `steady_clock` time, which on macOS counts system sleep | `alone1.jsonl`; `pmset -g log`, 2026-11-11 04:30 to 06:24 |
| How often a first path meets the threshold | two planners: 7 of 30 first paths cost 3.482 rad or more; one planner: 16 of 30, of which seeds 1, 5, 6, 10, 12, 17, 25, 26, 27 improved below it; at the cap with no threshold 7 of 30 one-planner loops ended at or above it | `COST_THRESHOLD`'s comment; `scripts/ompl_cost_distribution.py` batches F2, F1, B1 |
| The Python price is the planner's cost | thresholds 0.1 % above and below a path's Python price flip which path ends the loop, on 5 seeds | `test_path_cost_matches_cpp`; `scripts/ompl_cost_distribution.py` |
| The loop improves on a first path that misses the threshold | one planner: the first `PROBE_SEEDS` seed whose `optimize = False` path costs at least 3.482 rad; the threshold case returns another path below it | `test_threshold_improves_on_a_first_path_that_misses_it` |
| `run()` as shipped ends the threshold case at the first solution | no seed, two planners: the objective's threshold is the next double above the first cost it judges, also when two planner threads judge at once; the planner's strict test fails at a path's own cost and holds one double above it; the default run ends `OBJECTIVE_SATISFIED deadline_reached=false` | `FirstPathThreshold`, `check_first_path_threshold`; `test_first_path_threshold_is_met_one_double_above_the_path`, `test_first_path_threshold_at_the_paths_own_cost_is_not_met`, `test_first_path_threshold_is_set_once_by_two_planner_threads`, `test_freespace_clearance_objective_example_reports_reasons` |
| Seed 1's first path misses the threshold | `FIRST_SOLUTION` after 0.043 s, price 3.5413 rad, length 3.7016 rad; ladder rungs 1 to 7 hold the same path | figure run; Figure 3 |
| The threshold case stops at the first path below the threshold | `OBJECTIVE_SATISFIED` after 0.655 s at 3.4487 rad; search probes with `max_solutions` 1, 2, 4, 6, 7 ended `MAX_SOLUTIONS`, 8 ended `OBJECTIVE_SATISFIED`, so k = 8; its path equals rungs 8, 10 and 20 | figure run (`first_true`, `check_ladder_consistency`); Figure 3 |
| The solver's threshold stops at the same path | `COST_THRESHOLD` after 0.761 s at 3.4487 rad; path equals rungs 8, 10 and 20 | figure run; Figure 3 |
| Convergence stops on the path held from k = 8 to 20 | `COST_CONVERGED` after 0.054 s; path equals rungs 8, 10 and 20; window 10 places it at k = 10 | figure run; `OMPLCostConvergence` stub; Figure 3 |
| The default case runs to the cap | `TIME_LIMIT` after 10.612 s; its OMPL path equals ladder rungs 50, 100 and 200 (price 3.3950 rad, length 3.5479 rad) | figure run; Figures 3 and 4 |
| The ladder's cap | rung 200 ended `TIME_LIMIT` after 10.071 s; rung 100 took 8.611 s | figure run; Figure 3 |
| The clearance term sets the threshold case's OMPL time | (8.611 - 0.120) s / 99 solutions = 0.086 s per solution with the clearance term (rungs 1 and 100) against 0.054 s / 10 = 0.005 s without (`convergence`) | figure run; Figure 3 |
| With RRTConnect the clearance term does not choose the path | `convergence` (length only) and `threshold` return the identical OMPL path on seed 1, one planner: price 3.4487 rad, length 3.6080 rad each | figure run (`same_path_as`); Figures 2 and 4 |
| The objective buys an early stop, not a better path | `default` holds a 3.3950 rad path after 10.61 s; `threshold` returned a 3.4487 rad path after 0.66 s | figure run; Figure 4 |
| Every seed-1 OMPL path reaches the collision margin | smallest raw cube distance per OMPL path 10.09 mm, all three cases | figure run; Figure 4 |
| Seed-1 final paths clear the cubes | smallest raw cube distance 37.4 mm (`default`), 39.8 mm (`threshold`, `convergence`) | figure run; Figure 2 |
| The report's config differs from stock only in the hand-off | in the two plugins it copies, parsed configs differ in OMPL's output key, TrajOptIfopt's input key and the task names; the header matches except `search_paths` | `tests/scripts/test_ompl_seed_report.py` |
| A run of the report's pipeline keeps the OMPL program | a run keeps an OMPL program under the key, one state per final state, and stock keeps none | `tests/scripts/test_ompl_seed_report.py` |
| The report's pipeline plans what stock plans | final program bit-identical to stock `FreespaceIfoptPipeline`'s on seed 1, one planner; stock reproduces itself on the seed | `tests/scripts/test_ompl_seed_report.py` |
| The figures match the page | the page references exactly the PNGs the figure script writes | `tests/scripts/test_ompl_docs_figures.py` |
