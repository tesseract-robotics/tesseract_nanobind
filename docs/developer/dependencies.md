# Keeping dependencies current

Every pin of the repository is checked against its newest upstream release by one command, and
moved by another:

```bash
pixi run deps-outdated            # one table; exit 1 if anything is behind
pixi run deps-upgrade             # move every pin, rebuild, regenerate stubs, run the full suite
pixi run deps-upgrade nanobind    # move only the pins named
pixi run deps-upgrade ty ruff     # upgrade selected Pixi packages
pixi run deps-upgrade pixi        # update the Pixi CLI that CI installs
```

`deps-upgrade` leaves the changes for you to review and commit.

The `deps` workflow runs on Mondays and on demand. It calls `deps-outdated --advisory`
and publishes the table in the job summary. When newer releases are available, GitHub
Actions shows a warning and the job succeeds. A failed lookup or solve still fails the job.

`deps-outdated` runs the Pixi preview on temporary copies of `pyproject.toml` and `pixi.lock`.
When Pixi proposes a pre-release, the checker excludes it in that environment and
platform and asks Pixi to solve the group again. Other groups can still require
that version. The report shows a stable upgrade from the final solve or `pre` if
only a pre-release is newer. Different upgrade pairs appear on separate rows with
their environment and platform. This check also works with Pixi 0.85.

PyPI versions follow PEP 440. For non-numeric Conda versions such as `1.1.1w`, the
checker compares versions with Pixi using cached metadata from the proposal's channel.
The stable probe preserves each environment's channel order. An RC post-release
such as `2.0rc1.post1` remains a pre-release. Bare Conda patch letters such as
`1.1.1a` denote stable releases. Failed lookups, solves and inconsistent previews exit 2.

The stable selection is advisory. `deps-upgrade` runs the ordinary Pixi upgrade,
which can choose a pre-release. Review its changes before committing.

## What is checked

| Pins | Single source | Compared with |
|---|---|---|
| conda and PyPI dependencies of every pixi env | `[tool.pixi.*]` tables of `pyproject.toml`, `pixi.lock` | `pixi upgrade --dry-run --json` followed by a stable-release solve when needed |
| build requirements (nanobind, scikit-build-core, setuptools-scm) | `[build-system].requires` | PyPI; a lower bound is behind only when it excludes the newest release |
| the native stack's sources | `dependencies.rosinstall` | the newest release tag spelled like the pin; a commit pin must contain its upstream's newest release (GitHub compare), and the table shows how far it is behind the upstream default branch |
| the vcpkg baseline | `scripts/native_stack.toml` `[vcpkg].revision` | the newest vcpkg release tag; taskflow, OMPL, FCL and Bullet are shown beside their own upstream releases (an overlay port replaces the baseline's version) |
| Pixi CLI used by CI | `pixi-version` in `.github/actions/setup-pixi/action.yml` | the newest `prefix-dev/pixi` release |
| GitHub Actions | `uses:` lines of `.github/` | the newest release; a major-only ref (`@v6`) is compared by major |

By default, `behind` sets exit code 1. The `--advisory` flag changes that to 0.
`pre` (only a newer pre-release exists) and `info` (for example, a branch ref such as
`release/v1`) are informational in both modes.

## One source per pin

The workflows install nanobind, ty and the build requirements with pip, outside pixi. They do not
spell the versions: `scripts/pins.py` reads them from `pyproject.toml` with the standard library
alone, so it runs on a runner's bare `python3`:

```bash
python scripts/pins.py build-system              # scikit-build-core>=0.11 nanobind==3.1.0 ...
python scripts/pins.py pixi nanobind             # nanobind==3.1.0
python scripts/pins.py pixi --feature typecheck ty
```

Consume the output as an unquoted shell variable (`$NB_BUILD_REQS`) or a command substitution.
Never interpolate it with `${{ }}` into a `run:` script: there `>=` is a shell redirection, which
is how the macOS and Windows wheel jobs installed scikit-build-core and setuptools-scm unpinned
until the pins moved here. `tests/scripts/test_pins.py` fails on a literal version of these pins
in any workflow.

nanobind is pinned twice in `pyproject.toml`, in `[build-system]` and in the pixi env that
generates the stubs. Both are exact, since the committed `.pyi` stubs are the stubgen output of
one version (gh-159); `pins.py check` and the test above fail if they differ, and
`deps-upgrade` moves them together (`pixi upgrade` alone would loosen the pixi one to a range).
The default and audit environments both use the `typecheck` feature. The wheel jobs read
the same ty requirement with `pins.py`.

The wheel, packaging, audit and weekly dependency jobs call the same local setup action.
It installs the requested environment from `pixi.lock`. The report lists the Pixi CLI and
`prefix-dev/setup-pixi` separately because they have independent releases.

## Commit pins

tesseract, tesseract_planning, trajopt, Coal and tesseract_collision_coal are pinned to commits
of integration branches on the jf--- forks. `deps-upgrade` reports them and leaves them in place.
Use the [native PR ledger](native-pull-requests.md) to identify changes the next build needs
to retain and the tests to run against the resulting wheel. See also
[Building against upstream main](upstream-main.md).

## Why numpy is a conda dependency

Conda packages in every dev env (matplotlib-base, trimesh) install conda's numpy. A PyPI pin of
numpy beside them made `pixi upgrade` ask PyPI's newest numpy (2.5.5) while the conda solve had
fixed conda-forge's (2.5.4): the upgrade was unsatisfiable in the py315 env, so neither command
could run. numpy is declared where it comes from, in `[tool.pixi.dependencies]`.
