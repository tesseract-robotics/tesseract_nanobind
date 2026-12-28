# Developer guide

For contributors: building the package, changing a binding, releasing wheels. A user of the
package needs none of this; start at [Getting started](../getting-started/installation.md).
This page covers setup, the pixi tasks, tests and the repository layout; the pages below go deeper.

| Page | For | Covers |
| --- | --- | --- |
| [The native stack build](native-stack.md) | anyone building from source | the one script that builds the C++ stack, for CI and development |
| [Native PR ledger](native-pull-requests.md) | maintainers updating the wheel | which fixes each fork carries, their dependencies and how to verify them |
| [How the binaries are built](binaries.md) | release engineers | every binary from upstream source to the PyPI wheel |
| [Wheel build caching](wheel-caching.md) | CI maintainers | the cache layers of the wheel workflow |
| [Building against upstream main](upstream-main.md) | binding authors tracking upstream | the `upstream-main` branch and the API changes it absorbs |
| [Linux](linux-wheels.md), [macOS](macos-wheels.md), [Windows](windows-wheels.md) wheels | release engineers | platform traps met while shipping wheels |
| [Binding conventions](binding-conventions.md) | binding authors | names, errors, lifetimes and the GIL, rule by rule |
| [Binding API audit](binding-api-audit.md) | binding authors | generated diff of each binding against its C++ API |
| [Binding audit coverage](binding-audit-coverage.md) | binding authors | which modules the audit covers and who owns each open row |
| [Threading and the GIL](threading.md) | binding authors, users of threads | which calls release the GIL and when to [run ThreadSanitizer](threading.md#threadsanitizer-on-demand) |
| [TrajOpt-Ifopt constraints](trajopt_ifopt_missing_constraints.md) | binding authors | what the constraint bindings do beyond a one-to-one wrap |
| [TrajOpt collision memory](trajopt-collision-memory.md) | anyone planning long trajectories | the per-waypoint contact manager copies and their memory cost |
| [SWIG to nanobind](migration.md) | users of the SWIG `tesseract_python` | what changed from the SWIG bindings |

## Pixi Workspace

This project uses [pixi](https://pixi.sh) exclusively for package management. Pixi manages the Python packages, build tools and platform-specific dependencies through a single lockfile (`pixi.lock`); the C++ stack comes from `scripts/native_stack.py`. No pip, conda, poetry, or venv.

The tesseract C++ stack is built by `scripts/native_stack.py` (`pixi run native-build`), the script the wheel workflow runs, so a development build and a wheel compile the same sources. [The native stack](native-stack.md) describes it; [How the binaries are built](binaries.md) traces every binary from the upstream source to the PyPI wheel.

### First-Time Setup

Install pixi ([docs](https://pixi.sh/latest/#installation)), then clone and build:

```bash
curl -fsSL https://pixi.sh/install.sh | bash

git clone --recurse-submodules https://github.com/tesseract-robotics/tesseract_nanobind.git
cd tesseract_nanobind
pixi run build
```

`pixi run build` resolves the environment, builds the C++ stack into `.native/<triplet>/` (skipped when its inputs are unchanged), then compiles the nanobind extensions against it.

### Available Tasks

```bash
pixi task list
```

| Task | Description | What it does |
|------|-------------|--------------|
| `native-build` | Build the C++ stack | `scripts/native_stack.py all` into `.native/<triplet>/`; no-op when unchanged |
| `build` | Build bindings | alias for `install` |
| `install` | Install bindings | `native-build`, then editable `pip install -e . --no-build-isolation` against `.native/<triplet>/ws/install` |
| `test` | Run tests | pytest with xdist parallel, excluding benchmarks (depends on `install`) |
| `test-benchmark` | Run benchmarks | benchmark tests, serial |
| `typecheck` | Type check | ty on `src/tesseract_robotics/` |
| `lint` | Lint | ruff check |
| `fmt` | Format | ruff format |
| `stubs` | Regenerate stubs | the committed `.pyi` stubs; see [Stub Generation](#stub-generation) |
| `stubs-check` | Check stubs | fails if committed stubs differ from the built modules |
| `docs` (`-e docs`) | Live docs | `zensical serve` with auto-reload |
| `docs-build` (`-e docs`) | Build docs | Static site to `site/` (`zensical build --strict`) |
| `demo-record`, `demo-posters`, `demo-check` | Demo recordings | see [Demo Recordings](#demo-recordings) |
| `demo-players`, `demo-fetch`, `demo-check-site` (`-e docs`) | Demo files in the docs | see [Demo Recordings](#demo-recordings) |
| `docs-dotgraphs` | Pipeline graphs | regenerates the pipeline DOT graph SVGs (requires graphviz) |
| `check-changelog` | Check changelog | `CHANGELOG.md` release structure (the Docs workflow runs it too) |
| `audit-gil` (`-e audit`) | GIL audit | Every GIL release in the bindings against `scripts/nogil_entry_points.yaml`; see [Threading and the GIL](threading.md) |
| `audit-test` (`-e audit`) | Audit contract tests | `tests/audit`, which needs libclang |
| `gil-hotspots` | GIL hotspots | Records benchmarks and tests with `py-spy --gil`, ranks the bindings that hold the GIL ([Finding candidates](threading.md#finding-candidates)) |

### Running Tests

```bash
pixi run test                              # full suite, parallel
pixi shell && pytest tests -x --testmon    # incremental (only changed)
```

### Every example is a test

A full test session fails when it leaves an example unexecuted, and the failure names the file
([#445](https://github.com/tesseract-robotics/tesseract_nanobind/issues/445)). Examples are what
a new user runs first; an example no test runs can break unnoticed.

Nothing needs registering. The gate, `tests/examples/example_coverage.py`, finds every module
under `tesseract_robotics.examples` (subpackages included) at the end of the session and checks
which of their functions ran:

- A module that defines `main` is an example: its `main()` or `run()` must have run.
- Any other module (`online_planning_scene`, `lowlevel/example_support`) is a helper: at least one
  of its functions must have run. Importing a module does not count.

To add an example, put the file in `src/tesseract_robotics/examples/` and write a test in
`tests/examples/` that calls its `run()` and asserts on what it returns: a valid trajectory
(`tests/planning_validity.py`), contact distances, FK poses. Without the test, the next full run
ends with:

```text
=========================== example coverage (#445) ============================
1 example module(s) not executed by the test suite. ...
  .../src/tesseract_robotics/examples/my_new_example.py: main() / run() never ran
```

The gate judges only a session that collected every `test_*.py` under `tests/examples` and
deselected none of its tests. `pixi run test` and CI's `test-artifacts` job are judged; a single
file, a node id, `-k`, `-m`, `--lf` or `--testmon` is not, so targeted runs don't fail on examples
they did not ask for. To run the gate locally:

```bash
pixi run python -m pytest tests/examples -n auto
```

A passing judged run prints `example coverage: all N example modules executed`. Recording uses
`sys.monitoring` on a free tool id, so it runs alongside coverage tools and debuggers. Under xdist
each worker sends what it recorded to the controller, which judges. With
`TESSERACT_TESTS_WITHOUT_TWC=1` the TWC viewer test skips, so the gate names
`twc_workcell_positioner_viewer.py`; that is the opt-out's cost, shown on purpose.

### Documentation snippets

`tests/docs/test_getting_started_snippets.py` runs every `python` fence of the README, the docs
home and the getting-started, concepts, user-guide, API and examples pages, one page per
subprocess, the blocks of a page in order. A broken snippet fails CI.

- The getting-started and concepts pages, README and home run bare, as a reader pasting them
  would. The home page shows the README's Quick Start block; `test_readme_structure.py` keeps the
  two identical, and the README's copy is the one that runs.
- A reference page starts with `np` and the `locator`, `robot` and `env` of the IRB2400. Names a
  page shows in isolation (`program`, `problem`, `factory`) come from an invisible
  `<!-- snippet: ambient ... -->` comment at the top of the page; helpers that build them live in
  `tests/docs/doc_assets.py`, which also writes the small mesh, texture and VDB files the
  snippets read, into a scratch directory.
- A block that only includes a shipped example (`--8<--`) is the example's source, which the example
  tests run.
- `<!-- snippet: skip (reason) -->` on the line above a fence skips it; the reason is
  required. Use it for a browser viewer, a robot controller or a path only the reader has.

`tests/docs/test_examples_gallery.py` checks that the examples page lists every example console
script and shows a card for every published demo recording.

### Contact-manager tests run on every backend

A test that needs a contact manager takes it from a fixture and runs once per manager of every
backend ([#479](https://github.com/tesseract-robotics/tesseract_nanobind/issues/479)). No backend
class is bound: Bullet's, FCL's and Coal's managers are all `DiscreteContactManager` or
`ContinuousContactManager`, so a test of either class claims something about all of them.

| Fixture | The test runs on |
|---|---|
| `discrete_manager`, `make_discrete_manager` | `BulletDiscreteBVHManager`, `BulletDiscreteSimpleManager`, `FCLDiscreteBVHManager`, `CoalDiscreteBVHManager` |
| `continuous_manager`, `make_continuous_manager` | `BulletCastBVHManager`, `BulletCastSimpleManager`, `CoalCastBVHManager`; FCL has none |
| `contact_manager`, `make_manager` | all seven |

A `make_*` fixture returns a callable, for a test that needs more than one manager.
`discrete_manager_name`, `continuous_manager_name` and `manager_name` give the name alone, for a
script that runs in a child interpreter and builds its factory from `BACKENDS_YAML`. All of it is
in `tests/contact_manager_backends.py`.

To add a test, take the fixture as an argument. Nothing is registered and no manager is named;
pytest reports one case per manager, such as
`test_add_collision_object_takes_a_link_id[CoalCastBVHManager-str]`:

```python
@pytest.mark.parametrize("object_id", [LinkId("box"), "box"], ids=["LinkId", "str"])
def test_add_collision_object_takes_a_link_id(contact_manager, object_id):
    shapes, poses = _box()
    assert contact_manager.addCollisionObject(object_id, 0, shapes, poses)
    assert contact_manager.hasCollisionObject(LinkId("box"))
```

Where the backends differ, the test still runs on all of them and holds one expected value per
manager, in a table keyed by the matrix's constants:

```python
# Leaf tests one contact test of the cube against the triangle counts, per discrete manager.
LEAF_TESTS = {
    BULLET_DISCRETE_BVH: BOX_PRIMITIVES * MESH_TRIANGLES,
    BULLET_DISCRETE_SIMPLE: BOX_PRIMITIVES * MESH_TRIANGLES,
    COAL_DISCRETE_BVH: BOX_PRIMITIVES * MESH_TRIANGLES,
    FCL_DISCRETE_BVH: 0,
}


def test_box_against_one_triangle_counts_the_backends_leaf_tests(
    discrete_manager, discrete_manager_name
):
    _box_against_one_triangle(discrete_manager)
    tesseract_collision.resetNarrowphaseStats()
    _contact_test(discrete_manager)
    stats = tesseract_collision.narrowphaseStats()
    assert stats.leaf_tests == LEAF_TESTS[discrete_manager_name]
```

The difference is a row of the table, not a skipped test or a file per backend. The tables are
`SLOT_0_OBJECT` in `tests/tesseract_collision/test_contact_result_arrays.py` for the slot order,
`LEAF_TESTS` in `test_narrowphase_stats.py` for the counters FCL does not have, and
`REJECTED_CONFIG` in `test_contact_managers_plugin_factory.py` for the config each factory refuses.

Above the collision level a test takes its manager from an environment, which hands out the
active one ([#481](https://github.com/tesseract-robotics/tesseract_nanobind/issues/481)).
`activate_manager(env, name)` makes a manager of the matrix the active one and returns it, and
`evaluator_cases` pairs each collision evaluator with the managers it reads from the environment:
`DISCRETE` and `LVS_DISCRETE` with the four discrete managers, `CONTINUOUS` and `LVS_CONTINUOUS`
with the three continuous ones. A planner test then runs once per pair, as
`tests/tesseract_motion_planners/test_trajopt_backends.py` does:

```python
@pytest.mark.parametrize(("evaluator", "manager_name"), evaluator_cases(*EVALUATOR_MANAGERS))
def test_plan_clears_the_sphere(composer, evaluator, manager_name):
    robot = _robot()
    manager = activate_manager(robot.env, manager_name)

    result = composer.plan(robot, _program(robot), pipeline=PIPELINE, profiles=_profiles(evaluator))

    assert_trajectory_valid(robot, result, JointGoal(np.array(END_JOINTS_RAD)), group=GROUP)
```

That module also holds the control that makes the solves mean something: with TrajOpt's collision
terms off, the same plan puts `link_7` into the sphere, and every discrete manager reports it.

To add a backend, add its managers to `DISCRETE_MANAGERS` / `CONTINUOUS_MANAGERS` and its factory
library to `FACTORY_LIBRARIES`. Every shared test then runs on it, and `SLOT_0_OBJECT` and
`LEAF_TESTS`, which are indexed by discrete manager name, fail with a `KeyError` until they hold
its value.

A file that names a manager is listed with its reason in `BACKEND_SPECIFIC`
(`tests/test_contact_manager_backends.py`). That test fails, naming the file, when one names a
manager without being listed. A second test there fails unless the shipped
`contact_manager_plugins.yaml` names exactly the managers of the matrix: tesseract's own file
lists Bullet and FCL, and the support wheel's build adds Coal's
(`packaging/tesseract-robotics-nanobind-support/contact_manager_config.py`).

Coal warm-starts each pair from a cache, so a distance moves by about 4e-11 m from one query of a
manager to the next (measured on macOS arm64). Compare two managers only after the same queries.

What runs on the matrix, and where each backend difference is held:

| Area | Tests | Per-manager table |
|---|---|---|
| Contact managers | `tests/tesseract_collision` | `SLOT_0_OBJECT`, `LEAF_TESTS`, `REJECTED_CONFIG` |
| Geometry types ([#486](https://github.com/tesseract-robotics/tesseract_nanobind/issues/486)) | `test_geometry_types_backends.py`, `test_geometry_types_backends_units.py` | `SUPPORT`: one outcome per type and manager; the user guide's table is kept equal to it, and a new geometry type fails until it has a row |
| Casts ([#487](https://github.com/tesseract-robotics/tesseract_nanobind/issues/487)) | `test_cast_backends_agree.py` | `TILTED_CC_TIME`, `TILTED_LOCAL_POINT` |
| Environment | `tests/tesseract_environment` | none: every manager behaves alike |
| TrajOpt, OMPL, Descartes, TrajOptIfopt ([#485](https://github.com/tesseract-robotics/tesseract_nanobind/issues/485)) | `test_*_backends.py` in `tests/tesseract_motion_planners`, each with a control | `CAST_REPORTS_WRIST_CONTACT`, `DESCENT_PLANS_WITH_ONE_CAST` in `test_descartes_cast_backends.py` |
| Timings ([#488](https://github.com/tesseract-robotics/tesseract_nanobind/issues/488)) | `tests/benchmarks/test_collision_backend_benchmarks.py`, asserting only that every manager reports the same pairs | none; `pixi run python -m tests.benchmarks.collision_backend_report` regenerates [Collision backend benchmarks](collision-backend-benchmarks.md) |

A value in such a table is what that manager reports today. Where it is a defect, the row says
so, and fixing the backend fails the test until the row is corrected.

### Daily Workflow

```bash
# First time setup (builds the native C++ stack, compiles the bindings)
pixi run build

# Run tests
pixi run test

# Run a single test file
pixi run python -m pytest tests/trajopt_sqp/test_trajopt_sqp_bindings.py -v

# Run only tests affected by recent changes
pixi run python -m pytest --testmon

# Run an example
pixi run tesseract_freespace_ompl_example
# or
pixi run python -m tesseract_robotics.examples.freespace_ompl_example

# Interactive shell (all env vars set)
pixi shell
python -c "from tesseract_robotics.planning import Robot; print('ok')"
```

### Rebuild After C++ Changes

If you modify a C++ binding file (`src/bindings/<module>.cpp`):

```bash
# Reinstall bindings only (fast, ~30s)
pixi run install
```

To work against another upstream C++ commit, change `dependencies.rosinstall` and run
`pixi run build` ([The native stack build](native-stack.md)).

### Task Dependency Chain

Tasks use `depends-on` for ordered execution:

```mermaid
flowchart LR
    test --> install
    build --> install
```

Running `pixi run test` reinstalls the bindings first, since it depends on `install`.

### Environments

The default environment is for local development; `py312` runs the suite on the 3.12 floor
(CI builds the wheels without pixi, see [binaries](binaries.md#building-a-wheel)):

```bash
# Default environment (Python from pixi.lock)
pixi run test

# The Python 3.12 environment
pixi run -e py312 test
```

Environments defined in `pyproject.toml`:

| Environment | Python | Usage |
|-------------|--------|-------|
| `default` | from lockfile | Local development |
| `py312` | 3.12.x | Suite on the 3.12 floor |
| `py315` | 3.15.x | Suite on the newest Python |

[How the binaries are built](binaries.md#pixi-environments) lists where each environment gets its C++.

### Dependency Management

All dependencies live in `pyproject.toml` under `[tool.pixi.dependencies]` (conda packages) and `[tool.pixi.pypi-dependencies]` (PyPI packages).

```bash
# Add a conda dependency
pixi add some-package

# Add a PyPI dependency
pixi add --pypi some-package

# Update lockfile after editing pyproject.toml manually
pixi install

# See what's installed
pixi list
```

The C++ stack is not a pixi dependency: it is pinned by the commits in `dependencies.rosinstall` and the vcpkg revision and packages in `scripts/native_stack.toml`.

### Worktrees

Each git worktree needs its own `.native/<triplet>/` (a full native build) and its own pixi environment. Run builds through `pixi run`, which uses the worktree's environment; a raw `pip install` from a shell whose `CONDA_PREFIX` points at another checkout's environment builds against the wrong toolchain.

### Building Portable Wheels

Editable installs bake absolute paths, so they aren't portable. The PyPI wheels are
built without conda by `.github/workflows/wheels.yml`: the tesseract C++ stack is built
from source with `scripts/native_stack.py` (colcon against vcpkg dependencies), and auditwheel, delvewheel or
a batched Mach-O repair bundles it. See [binaries](binaries.md#building-a-wheel).

---

## Architecture

```mermaid
graph TD
    subgraph "C++ Libraries"
        A[tesseract_environment]
        B[tesseract_kinematics]
        C[tesseract_collision]
        D[tesseract_planning]
    end

    subgraph "src/bindings/ (nanobind sources)"
        E[environment.cpp]
        F[kinematics.cpp]
        G[collision.cpp]
        H[motion_planners.cpp]
    end

    subgraph "tesseract_robotics (Python modules)"
        E2[environment]
        F2[kinematics]
        G2[collision]
        H2[motion_planners]
    end

    subgraph "High-level API"
        I[tesseract_robotics.planning]
        J[Robot, MotionProgram, TaskComposer,<br/>plan_freespace / plan_ompl / plan_cartesian]
    end

    A --> E --> E2
    B --> F --> F2
    C --> G --> G2
    D --> H --> H2
    E2 --> I
    F2 --> I
    G2 --> I
    H2 --> I
    I --> J
```

The C++ libraries keep their upstream names (`tesseract_collision`); the Python modules drop the
`tesseract_` prefix (`tesseract_robotics.collision`, issue #42). The old names are gone; there are
no aliases ([module names](../breaking-changes.md#036-module-names)).

### Module Layout

Each `src/bindings/<module>.cpp` builds one nanobind extension. Two install shapes:

```mermaid
graph LR
    subgraph direct["Direct install (16 modules)"]
        D1["src/bindings/collision.cpp"] --> D2["tesseract_robotics/collision.abi3.so"]
        D3["src/tesseract_robotics/collision.pyi"] -.stub.-> D2
    end

    subgraph wrapped["Wrapped package (6 modules)"]
        W1["src/bindings/common.cpp"] --> W2["tesseract_robotics/common/_common.abi3.so"]
        W3["tesseract_robotics/common/__init__.py"] --> W2
    end
```

- **Direct install:** `collision`, `command_language`, `environment`, `geometry`, `kinematics`,
  `motion_planners_ompl`, `motion_planners_trajopt`, `serialization`, `srdf`, `state_solver`,
  `task_composer`, `task_composer_planning`, `time_parameterization`, `urdf`, `trajopt_ifopt`,
  `trajopt_sqp`. The extension is the module; `<module>.pyi` beside it is its stub. There is no
  `__init__.py` re-export wrapper.
- **Wrapped package:** a Python `__init__.py` around a compiled `_<module>`, because the module
  holds Python code. `common` (axis constants), `scene_graph` (lazy `SceneState` re-export) and
  `motion_planners`, `motion_planners_simple`, `motion_planners_descartes`,
  `motion_planners_trajopt_ifopt` (profile-override guards).
- Sources that belong to a module but are not its entry point sit beside it in `src/bindings/`,
  prefixed with the module name (`serialization_planner_cereal_registration.cpp`).

### Project Layout

```mermaid
graph LR
    root["tesseract_nanobind/"]
    root --> cfg["pyproject.toml, pixi.lock, CMakeLists.txt"]
    root --> src["src/"]
    root --> tests["tests/"]
    root --> scripts["scripts/ (stubs, GIL audit, native stack build)"]
    root --> up["upstream/ (tesseract, trajopt, tesseract_planning submodules)"]
    root --> pk["packaging/ (the support-data wheel)"]
    src --> pkg["tesseract_robotics/ (Python package, .pyi stubs, direct-install modules land here)"]
    src --> bind["bindings/ (one <module>.cpp per extension)"]
    src --> hdr["tesseract_nb.h (shared precompiled header)"]
    pkg --> pl["planning/, viewer/, emitters/ (pure Python)"]
    pkg --> wr["common/, scene_graph/, motion_planners*/ (wrapped packages)"]
```

---

## Cross-Module Type Resolution

nanobind maintains separate type registries per module. When a function returns a type from another module, that module must be imported first:

```cpp
NB_MODULE(_my_module, m) {
    // Import module that defines the type BEFORE using it
    nb::module_::import_("tesseract_robotics.collision");

    // Now can return DiscreteContactManager from functions
    .def("getContactManager", [...] { return self.getDiscreteContactManager(); })
}
```

See [Migration Notes](migration.md#cross-module-type-resolution) for details.

---

## Type Checking

```bash
pixi run typecheck
```

ty is the type checker of record: `pixi run typecheck` runs `ty check` on `src/tesseract_robotics`, the pre-push hook runs it, and CI runs it on Linux x86_64 against the built wheel. The whole package, examples and the generated `.pyi` stubs included, reports no diagnostics; a stub that ty rejects is fixed at the binding (`nb::sig`, named arguments, type registration), not ignored.

When adding new bindings, declare inheritance in nanobind to get correct stubs:

```cpp
// Good - generates: class Derived(Base)
nb::class_<Derived, Base>(m, "Derived")

// Bad - generates: class Derived (no inheritance)
nb::class_<Derived>(m, "Derived")
```

---

## Stub Generation

After modifying C++ bindings, regenerate the `.pyi` stubs:

```bash
pixi run stubs
```

This finds every nanobind extension module in the installed package and writes each
stub to `src/tesseract_robotics/<module>.pyi` (`<module>/_<module>.pyi` for the wrapped packages). Each module is rendered by
`nanobind.stubgen` in a fresh interpreter, because which cross-module types resolve
depends on what is already imported. Stubs are committed for IDE support and type
checking.

Stubs are generated, never hand-edited. Edits made by hand are lost at the next
regeneration. Put documentation in the binding's docstring instead.

**Drift gate (gh-159).** `pixi run stubs-check` exits 1 when a committed stub differs
from what the build renders. CI runs it in every build job, on all platforms. Stubgen output depends on the nanobind version, so nanobind is pinned
exactly in `pyproject.toml`. Bumping nanobind means regenerating the stubs in the same
commit.

**No `std::` in stubs.** stubgen writes a C++ type it can't map to Python as a quoted
C++ name. Such a type has no binding or converter, so it also fails at runtime. Spellings
of `std::` types differ by platform (libc++ `std::__1::`, libstdc++ `std::__cxx11::`),
so such a leak also makes the stub platform-dependent. `tests/scripts/test_generate_stubs.py`
rejects them. Quoted `tesseract::…` names are the same kind of gap but
platform-independent. Each one means the type isn't bound, or the module doesn't
`nb::module_::import_()` the module that binds it.

nanobind's `std::unordered_map` caster matches default-allocator maps only.
`src/tesseract_nb.h` adds a caster for Tesseract's `Eigen::aligned_allocator` maps
(`TransformMap` and friends).

---

## Pre-commit Hooks

```bash
pre-commit install
pre-commit install --hook-type pre-push
```

| Hook | Stage | What it does |
|------|-------|-------------|
| ruff check --fix | pre-commit | Auto-fix lint issues |
| ruff format | pre-commit | Format code |
| stage-formatted | pre-commit | Auto-stage ruff changes |
| typecheck (`pixi run typecheck`, ty) | pre-push | Type check |

Skip when needed: `git commit --no-verify` / `git push --no-verify`

---

## Demo Recordings

The Docs workflow checks the rendered gallery before publishing. To run the same
check locally, build the site and run `pixi run -e docs demo-check-site --require-all`.
It follows each published poster to its heading and checks the player, recording
and poster on that page. It also checks the player on the home page.
During local work, `demo-players` can still generate a partial preview.

Most examples animate link poses through `scripts/demos/scenes.py`.
For modules under `examples/lowlevel/`, set `lowlevel = true` in the manifest
and adapt the module's `run()` result in `scripts/demos/lowlevel_scenes.py`.
Both the browser recorder and the RViz runner use that adapter.
For a viewer that also animates the workpiece, register a recording function
in `CUSTOM_RECORDINGS` in `scripts/demos/record.py`. The pipe cutter calls
`CutViewer.seek()` at each frame and at the exact beam and material transitions.

The example pages serve static files. The car seat player also appears on the
home page. Run `pixi run demo-check` to test playback, scrubbing and orbiting in
Chrome, then run `pixi run demo-check --url https://tesseract-robotics.github.io/tesseract_nanobind/`
after deployment. This check covers desktop Chrome.

`scripts/demos/manifest.toml` holds one entry per viewer example, published or excluded with a reason. `published` means a person looked at the recording; a test fails when a viewer example has no entry.

```bash
pixi run demo-record --only MODULE    # docs/demos/{recordings,client}; updates the lock, drops that poster
pixi run demo-posters                 # a poster for each recording without one; --only MODULE re-captures
pixi run -e docs demo-players --preview
env PYTHONPATH=src pixi run -e docs zensical build --strict
pixi run demo-check --preview         # drive every player in Chrome
```

To add a demo: give it a camera in the manifest and a builder in `scripts/demos/scenes.py`, record it, capture its poster, and add `--8<-- "docs/demos/players/MODULE.html"` under its heading on its page. After review, set `status = "published"`, delete `reason`, set `anchor` to the URL fragment (slug) of the heading the gallery card should link to, and add `--8<-- "docs/demos/cards/MODULE.md"` to a grid on `docs/examples/index.md`.

**Gallery cards are generated.** `players.py` writes each published entry's card from the manifest (`title`, `blurb`, `page` and `anchor`) into `docs/demos/cards/`, which `mkdocs.yml` excludes as pages. A card links its poster only when the lock lists it and the file was fetched; otherwise it is the card's text and a `::warning::`. No page links a demo file itself (`tests/docs/test_examples_gallery.py`): a hand-written image link to a poster that was never uploaded fails `zensical build --strict` from zensical 0.1.6, which checks that every image exists.

**Hosting** uses the `demo-assets` release so that each new recording stays
out of Git history and older commits can still build. The tag has no digits
because the wheel workflow and `setuptools_scm` act only on numeric tags.

Run `pixi run -e docs demo-fetch --stage DIR` to prepare the files listed in
`scripts/demos/demos.lock.json`. Upload only new files to the release before
pushing. Leave earlier versions in place.

The fetch step warns about missing files for a partial local preview (#446).
A download that differs from the lock fails immediately. In CI, the final
`--require-all` check also blocks publication if a published recording,
poster or player is absent. Pages serves the files from the built site.

**Docs figures.** `pixi run docs-figures` renders the SVGs under `docs/assets/figures/` and records their inputs, the upstream SHAs and the output hashes in `figures.lock.json`. `--check` (and `tests/docs/test_figures_reproducible.py`) fails only on structure: the lock and the committed SVGs name the same figures, and every SVG, committed or freshly rendered, is well-formed and draws. Drift from the lock (an edited script or figure, an upstream bump, other bytes) is printed as stale and never fails CI (#446); re-run `pixi run docs-figures` when you want the record current.

Things that are not obvious:

- A re-record is a new recording, because the planners are randomized. It needs a new review.
- A floor's position and size are baked in at record time. A camera is only a query parameter, so tuning one needs a new poster and no re-record.
- The docs builder rewrites `<img src>` relative to the source `.md` and leaves `data-src` alone, which is why `players.py` keeps two prefixes. Neither is checked at build time; `demo-check-site` is the guard.
- `demo-check` serves from an in-process server with a large listen backlog. `http.server`'s default of 5 dropped 12 requests in 30 loads of `planning.md`, which asks for 10 posters at once.
- glTF draws a material opaque whatever its alpha, unless `alphaMode` says `BLEND`. The viewer sets it for any alpha below 1.
- Once a player is open, the scroll wheel zooms the scene and the page stays put. A reader scrolling past a closed player is unaffected.

---

## Changelog at Release Time

`CHANGELOG.md` follows [Keep a Changelog](https://keepachangelog.com/) and is
published on the docs site. `scripts/check_changelog.py` checks its release
structure; the Docs workflow runs it before building, so a mis-cut release fails
CI instead of publishing a wrong changelog (0.35.0.7 and 0.35.0.8 were both cut
by hand, and both broke it). To cut `<version>`:

1. Rename `## [Unreleased]` to `## [<version>] - <YYYY-MM-DD>` and add a new,
   empty `## [Unreleased]` above it.
2. Add `[<version>]: https://github.com/tesseract-robotics/tesseract_nanobind/compare/<previous>...<version>`
   above the previous release's link.
3. Point `[Unreleased]:` at `compare/<version>...HEAD`.
4. Run `pixi run check-changelog` before committing.

Anything merged after the tag goes under `## [Unreleased]`, not into the
release's section.

---

## Contributing

1. Fork the repository
2. Create a feature branch (or use a [git worktree](https://git-scm.com/docs/git-worktree))
3. `pixi run build` (first time)
4. Make changes
5. `pixi run test`
6. `pixi run typecheck`
7. Submit a pull request
