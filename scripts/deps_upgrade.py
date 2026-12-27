"""Apply the bumps ``deps-outdated`` reports, rebuild what they touch and run the full suite.

``pixi run deps-upgrade [names...]`` (no names: everything). It never commits.

- pixi-managed dependencies: ``pixi upgrade`` (exact build pins excluded, see below);
- an exact [build-system] pin (nanobind): rewritten in [build-system].requires and in its pixi
  entry together, since ``pixi upgrade`` would loosen the pixi one to a range and the committed
  stubs are the output of exactly one version (gh-159);
- release tags in dependencies.rosinstall, the vcpkg baseline, the Pixi CLI and GitHub Action refs: rewritten
  on the line deps-outdated reports;
- commit pins (the fork integration branches) are listed, not moved: rebase the branch, then pin
  its new head.

Then, as needed: ``native-build`` (a native pin moved), ``install`` and ``stubs`` (nanobind moved),
and the full suite under the machine-wide xdist lock. The exit status is the suite's.
"""

from __future__ import annotations

import argparse
import re
import subprocess
import sys
from pathlib import Path

import deps_latest
import deps_sources
import pins
from deps_sources import Kind, Pin

XDIST_LOCK = Path.home() / ".cache" / "pytest-xdist.lock"  # one -n auto suite per machine


class RewriteError(Exception):
    """A pin is not spelled on its line as deps_sources read it."""


class StepError(Exception):
    """A rebuild step (lock, native build, install, stubs) failed."""


def _exact_build_pins() -> dict[str, Pin]:
    return {
        pins.normalize(p.name): p
        for p in deps_sources.build_requires()
        if p.specifier.startswith("==")
    }


def _newest(pin: Pin) -> str | None:
    """The value ``pin`` should be rewritten to, or None when it is current or not rewritable."""
    if pin.kind is Kind.BUILD_REQUIRE:
        stable = deps_latest.pypi(pin.name).stable
        return (
            stable if pin.specifier.startswith("==") and stable and stable != pin.current else None
        )
    if pin.kind in (Kind.SOURCE_TAG, Kind.VCPKG, Kind.ACTION, Kind.CI_TOOL):
        parsed = deps_latest.split_version(pin.current)
        if parsed is None:
            return None
        stable = deps_latest.release_tag(pin.repository, like=pin.current).stable
        newest = deps_latest.split_version(stable) if stable else None
        if newest is None:
            return None
        if len(parsed[1].release) == 1:  # a major-only action ref stays major-only
            return f"{parsed[0]}{newest[1].major}" if newest[1].major > parsed[1].major else None
        return stable if newest[1] > parsed[1] else None
    return None


def _rewrite_line(where: str, old: str, new: str) -> None:
    relative, number = where.rsplit(":", 1)
    path = pins.REPO / relative
    lines = path.read_text().splitlines(keepends=True)
    index = int(number) - 1
    if lines[index].count(old) != 1:
        raise RewriteError(f"{where}: expected one {old!r} in {lines[index].rstrip()!r}")
    lines[index] = lines[index].replace(old, new)
    path.write_text("".join(lines))


def _rewrite_pixi_entry(name: str, old_spec: str, new_spec: str) -> None:
    path = pins.PYPROJECT
    pattern = re.compile(rf'^({re.escape(name)}\s*=\s*"){re.escape(old_spec)}(")', re.MULTILINE)
    text, count = pattern.subn(rf"\g<1>{new_spec}\g<2>", path.read_text())
    if count != 1:
        raise RewriteError(f"{path}: expected one pixi entry {name} = {old_spec!r}, found {count}")
    path.write_text(text)


def _run(args: list[str]) -> None:
    print("+", " ".join(args), flush=True)
    # -e default: run from the deps env, a bare nested `pixi run` would resolve tasks there
    if subprocess.run(args, cwd=pins.REPO, check=False).returncode != 0:
        raise StepError(f"{' '.join(args)} failed")


def _lock_command() -> list[str]:
    if sys.platform == "darwin":
        return ["/usr/bin/lockf", str(XDIST_LOCK)]
    if sys.platform.startswith("linux"):
        return ["flock", str(XDIST_LOCK)]
    raise OSError(f"deps-upgrade: no machine-wide lock command for {sys.platform}")


def upgrade(names: list[str]) -> int:
    wanted = {pins.normalize(n) for n in names}
    exact = _exact_build_pins()
    pixi_names = {pins.normalize(p.name): p.name for p in pins.pixi_pins(pins.load())}

    # Pixi rejects explicit package names together with --exclude.
    pixi_targets = [pixi_names[n] for n in sorted((wanted & pixi_names.keys()) - exact.keys())]
    if pixi_targets:
        _run(["pixi", "upgrade", *pixi_targets])
    elif not wanted:
        excludes = [arg for name in exact for arg in ("--exclude", pixi_names.get(name, name))]
        _run(["pixi", "upgrade", *excludes])

    moved: set[Kind] = set()
    nanobind_moved = False
    for pin in deps_sources.collect():
        if wanted and pins.normalize(pin.name) not in wanted:
            continue
        if pin.kind is Kind.SOURCE_COMMIT:
            print(
                f"manual: {pin.name} {pin.current[:12]} ({pin.where}) is a commit pin; rebase its branch, then pin the head"
            )
            continue
        new = _newest(pin)
        if new is None:
            continue
        if pin.kind is Kind.BUILD_REQUIRE:
            _rewrite_line(pin.where, f"{pin.name} =={pin.current}", f"{pin.name} =={new}")
            if pins.normalize(pin.name) in pixi_names:
                _rewrite_pixi_entry(
                    pixi_names[pins.normalize(pin.name)], f"=={pin.current}", f"=={new}"
                )
            nanobind_moved |= pins.normalize(pin.name) == "nanobind"
        else:
            _rewrite_line(pin.where, pin.current, new)
        print(f"{pin.name}: {pin.current} -> {new} ({pin.where})")
        moved.add(pin.kind)

    errors = pins.check(pins.load())
    if errors:
        raise RewriteError("; ".join(errors))
    if moved or not wanted or pixi_targets:
        _run(["pixi", "lock"])
    if moved & {Kind.SOURCE_TAG, Kind.VCPKG}:
        _run(["pixi", "run", "-e", "default", "native-build"])
    _run(["pixi", "run", "-e", "default", "install"])
    if nanobind_moved:
        _run(["pixi", "run", "-e", "default", "stubs"])
    suite = subprocess.run(
        [*_lock_command(), "pixi", "run", "-e", "default", "pytest", "-n", "auto", "-q"],
        cwd=pins.REPO,
        check=False,
    )
    print(
        f"deps-upgrade: full suite exit {suite.returncode}; nothing committed (git status to review)"
    )
    return suite.returncode


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n", 1)[0])
    parser.add_argument("names", nargs="*", help="pins to move (default: every pin)")
    args = parser.parse_args(argv)
    try:
        return upgrade(args.names)
    except (
        RewriteError,
        StepError,
        deps_latest.UpstreamError,
        deps_sources.SourceError,
        pins.PinError,
    ) as error:
        print(f"deps-upgrade: {type(error).__name__}: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
