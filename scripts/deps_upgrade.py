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
import tomllib
from collections import Counter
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


def _replace_line(text: str, where: str, old: str, new: str) -> str:
    _, number = where.rsplit(":", 1)
    lines = text.splitlines(keepends=True)
    index = int(number) - 1
    if lines[index].count(old) != 1:
        raise RewriteError(f"{where}: expected one {old!r} in {lines[index].rstrip()!r}")
    lines[index] = lines[index].replace(old, new)
    return "".join(lines)


def _rewrite_line(where: str, old: str, new: str) -> None:
    relative, _ = where.rsplit(":", 1)
    path = pins.REPO / relative
    path.write_text(_replace_line(path.read_text(), where, old, new))


def _rewrite_build_pin(pin: Pin, new: str, pixi: list[pins.PixiPin]) -> None:
    path = pins.PYPROJECT
    old_spec, new_spec = f"=={pin.current}", f"=={new}"
    text = _replace_line(
        path.read_text(), pin.where, f"{pin.name} {old_spec}", f"{pin.name} {new_spec}"
    )
    # Keep comments and formatting. Account for all default, feature and target copies,
    # including differently spelled keys that normalize to the same package name.
    mirrors = Counter(
        (entry.name, entry.spec)
        for entry in pixi
        if pins.normalize(entry.name) == pins.normalize(pin.name)
    )
    for (name, spec), expected in mirrors.items():
        pattern = re.compile(
            rf"""^([ \t]*{re.escape(name)}[ \t]*=[ \t]*["']){re.escape(spec)}(["'])""",
            re.MULTILINE,
        )
        text, count = pattern.subn(rf"\g<1>{new_spec}\g<2>", text)
        if count != expected:
            raise RewriteError(
                f"{path}: expected {expected} pixi entries {name} = {spec!r}, found {count}"
            )
    _check_pins(tomllib.loads(text))
    path.write_text(text)


def _check_pins(pyproject: dict[str, object]) -> None:
    errors = pins.check(pyproject)
    if errors:
        raise RewriteError("; ".join(errors))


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
    pyproject = pins.load()
    _check_pins(pyproject)
    exact = _exact_build_pins()
    pixi = pins.pixi_pins(pyproject)
    pixi_names = {pins.normalize(p.name): p.name for p in pixi}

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
            _rewrite_build_pin(pin, new, pixi)
            nanobind_moved |= pins.normalize(pin.name) == "nanobind"
        else:
            _rewrite_line(pin.where, pin.current, new)
        print(f"{pin.name}: {pin.current} -> {new} ({pin.where})")
        moved.add(pin.kind)

    _check_pins(pins.load())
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
