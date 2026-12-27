"""Compare pinned dependencies with their newest upstream releases.

``pixi run deps-outdated``. One table, *pin -> current -> latest -> where it is pinned*, over:

- the pixi-managed dependencies (``pixi upgrade --dry-run --json``: locked version -> the version an
  upgrade would lock);
- [build-system].requires (PyPI);
- the native stack's sources in dependencies.rosinstall (newest release tag; a commit pin is
  compared with its upstream's newest release tag through GitHub, and must contain it);
- the vcpkg baseline (newest vcpkg release tag), with the version each vcpkg port of the stack
  has at the pinned baseline and at that release (information: they move with the baseline);
- the Pixi CLI and GitHub Actions used in CI (a major-only ref is compared by major).

Outdated pins exit 1 by default. In CI, ``--advisory`` emits a warning and exits 0.
Query failures remain errors in both modes.
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path
from shutil import copyfile
from tempfile import TemporaryDirectory

import deps_latest
import deps_sources
import pins
from deps_sources import Kind, Pin
from packaging.specifiers import SpecifierSet
from packaging.version import Version

BEHIND, PRE, OK, INFO = "behind", "pre", "ok", "info"


class PixiUpgradeError(Exception):
    """``pixi upgrade --dry-run`` failed (an unsatisfiable upgrade is a finding, not a skip)."""


@dataclass(frozen=True)
class Row:
    kind: str
    name: str
    current: str
    latest: str
    where: str
    status: str


def _conda_version(url: str) -> str:
    stem = url.rsplit("/", 1)[-1].removesuffix(".conda").removesuffix(".tar.bz2")
    return stem.rsplit("-", 2)[1]


def _package_version(locked: dict[str, object] | None) -> str:
    if locked is None:  # added by the upgrade (before) or dropped by it (after)
        return "-"
    if "conda" in locked:
        return _conda_version(str(locked["conda"]))
    return str(locked["version"])


def pixi_rows(repo: Path = pins.REPO) -> list[Row]:
    """Direct pixi dependencies whose lock an upgrade would move, from ``pixi upgrade --dry-run --json``."""
    # Even --dry-run rewrites the manifest during the solve. Keep the exact
    # pins visible to concurrent builds and safe if the solve is interrupted.
    with TemporaryDirectory() as directory:
        preview = Path(directory)
        manifest = copyfile(repo / "pyproject.toml", preview / "pyproject.toml")
        copyfile(repo / "pixi.lock", preview / "pixi.lock")
        result = subprocess.run(
            ["pixi", "upgrade", "--dry-run", "--json", "--manifest-path", str(manifest)],
            capture_output=True,
            text=True,
            check=False,
        )
    if result.returncode != 0:
        raise PixiUpgradeError(result.stderr.strip())
    changes: dict[str, set[tuple[str, str]]] = defaultdict(set)
    for platforms in json.loads(result.stdout).get("environment", {}).values():
        for entries in platforms.values():
            for entry in entries:
                if entry.get("explicit"):
                    changes[entry["name"]].add(
                        (_package_version(entry["before"]), _package_version(entry["after"]))
                    )
    tables: dict[str, list[str]] = defaultdict(list)
    for pin in pins.pixi_pins(pins.load(repo / "pyproject.toml")):
        tables[pins.normalize(pin.name)].append(pin.table)
    rows = []
    for name, moves in sorted(changes.items()):
        before = ", ".join(sorted({b for b, _ in moves}))
        after = ", ".join(sorted({a for _, a in moves}))
        found = tables.get(pins.normalize(name)) or ["a dependency of a pixi package"]
        where = f"pyproject.toml [{found[0]}]" + (
            f" (+{len(found) - 1} more)" if len(found) > 1 else ""
        )
        rows.append(Row("pixi", name, before, after, where, BEHIND))
    return rows


def _release_status(
    current: Version | None, release: deps_latest.Release, newest: Version | None
) -> str:
    if newest is not None and current is not None and newest > current:
        return BEHIND
    if release.prerelease is not None:
        return PRE
    return OK


def _latest_text(release: deps_latest.Release) -> str:
    text = release.stable or "-"
    return f"{text} (pre {release.prerelease})" if release.prerelease else text


def build_row(pin: Pin) -> Row:
    release = deps_latest.pypi(pin.name)
    newest = Version(release.stable) if release.stable else None
    # A lower bound or range is behind only when it excludes the newest release.
    if newest is not None and pin.specifier and not SpecifierSet(pin.specifier).contains(newest):
        status = BEHIND
    else:
        status = PRE if release.prerelease else OK
    return Row(
        pin.kind.value, pin.name, pin.specifier or "*", _latest_text(release), pin.where, status
    )


def tag_row(pin: Pin) -> Row:
    release = deps_latest.release_tag(pin.repository, like=pin.current)
    if release.stable is None and release.prerelease is None:
        # A fork's packaging tag (ruckig's cpack-v0.9.2) with no successor of its own spelling:
        # show what the repository it was forked from has released.
        upstream = deps_latest.parent(pin.repository)
        theirs = deps_latest.release_tag(upstream)
        latest = f"no newer {pin.current!r}-style tag; {upstream} {_latest_text(theirs)}"
        return Row(pin.kind.value, pin.name, pin.current, latest, pin.where, INFO)
    parsed = deps_latest.split_version(pin.current)
    newest = deps_latest.split_version(release.stable) if release.stable else None
    status = _release_status(parsed[1] if parsed else None, release, newest[1] if newest else None)
    return Row(pin.kind.value, pin.name, pin.current, _latest_text(release), pin.where, status)


def commit_row(pin: Pin) -> Row:
    upstream = deps_latest.parent(pin.repository)
    release = deps_latest.release_tag(upstream)
    branch = deps_latest.default_branch(upstream)
    on_branch = deps_latest.compare(pin.repository, branch, pin.current)
    if release.stable is None:
        status, latest = INFO, f"no release tag; {on_branch.behind_by} behind {upstream}@{branch}"
    else:
        on_release = deps_latest.compare(pin.repository, release.stable, pin.current)
        contains = on_release.status in ("ahead", "identical")
        status = OK if contains else BEHIND
        latest = (
            f"{upstream} {release.stable} ({'contained' if contains else 'NOT contained'}); "
            f"{on_branch.behind_by} behind {branch}"
        )
    return Row(pin.kind.value, pin.name, pin.current[:12], latest, pin.where, status)


def action_row(pin: Pin) -> Row:
    parsed = deps_latest.split_version(pin.current)
    if parsed is None:
        return Row(
            pin.kind.value, pin.name, pin.current, "branch ref, not a release", pin.where, INFO
        )
    prefix, current = parsed
    release = deps_latest.release_tag(pin.repository, like=pin.current)
    if release.stable is None and release.prerelease is None:  # release/v1: a branch, no such tags
        return Row(
            pin.kind.value, pin.name, pin.current, "branch ref, not a release", pin.where, INFO
        )
    newest_tag = deps_latest.split_version(release.stable) if release.stable else None
    newest = newest_tag[1] if newest_tag else None
    if newest is not None and len(current.release) == 1:
        newest = Version(str(newest.major))  # a major-only ref follows its major
    status = _release_status(current, release, newest)
    shown = (
        f"{prefix}{newest}"
        if newest is not None and len(current.release) == 1
        else _latest_text(release)
    )
    return Row(pin.kind.value, pin.name, pin.current, shown, pin.where, status)


def vcpkg_rows(pin: Pin) -> list[Row]:
    release = deps_latest.release_tag(pin.repository, like=pin.current)
    rows = [tag_row(pin)]
    pinned_ports = deps_latest.vcpkg_baseline(pin.current)
    overlays = deps_sources.vcpkg_overlays()
    for port, repository in deps_sources.PORT_UPSTREAM.items():
        theirs = deps_latest.release_tag(repository)
        latest = f"{repository} {_latest_text(theirs)}"
        if port in overlays:  # an overlay port replaces the baseline's
            version, where = overlays[port]
            rows.append(Row("vcpkg overlay", port, version, latest, where, INFO))
        else:
            rows.append(Row("vcpkg port", port, pinned_ports[port], latest, pin.where, INFO))
    if release.stable is None or release.stable == pin.current:
        return rows
    pinned, newest = (
        deps_latest.vcpkg_baseline(pin.current),
        deps_latest.vcpkg_baseline(release.stable),
    )
    for port in deps_sources.vcpkg_ports():
        if port not in pinned:
            raise deps_latest.UpstreamError(f"vcpkg {pin.current}: no port {port}")
        if pinned[port] != newest.get(port):
            rows.append(
                Row(
                    "vcpkg port",
                    port,
                    pinned[port],
                    f"{newest.get(port)} at {release.stable}",
                    pin.where,
                    INFO,
                )
            )
    return rows


def merge_repeats(rows: list[Row]) -> list[Row]:
    """One row per (kind, pin, current, latest): an action used on 20 lines is one row."""
    groups: dict[tuple[str, str, str, str, str], list[str]] = defaultdict(list)
    for row in rows:
        groups[(row.status, row.kind, row.name, row.current, row.latest)].append(row.where)
    merged = []
    for (status, kind, name, current, latest), wheres in groups.items():
        where = wheres[0] if len(wheres) == 1 else f"{wheres[0]} (+{len(wheres) - 1} more)"
        merged.append(Row(kind, name, current, latest, where, status))
    return merged


def collect(include_pixi: bool = True) -> list[Row]:
    rows = pixi_rows() if include_pixi else []
    for pin in deps_sources.collect():
        if pin.kind is Kind.BUILD_REQUIRE:
            rows.append(build_row(pin))
        elif pin.kind in (Kind.SOURCE_TAG, Kind.CI_TOOL):
            rows.append(tag_row(pin))
        elif pin.kind is Kind.SOURCE_COMMIT:
            rows.append(commit_row(pin))
        elif pin.kind is Kind.VCPKG:
            rows.extend(vcpkg_rows(pin))
        else:
            rows.append(action_row(pin))
    return merge_repeats(rows)


def render(rows: list[Row]) -> str:
    """A Markdown table, so the output pastes into a log or an issue as is."""
    header = ("status", "kind", "pin", "current", "latest", "where")
    body = [(r.status, r.kind, r.name, r.current, r.latest, r.where) for r in rows]
    lines = ["| " + " | ".join(header) + " |", "|" + "---|" * len(header)]
    lines += ["| " + " | ".join(cells) + " |" for cells in body]
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n", 1)[0])
    parser.add_argument("--no-pixi", action="store_true", help="skip the pixi section (no solve)")
    parser.add_argument(
        "--advisory",
        action="store_true",
        help="warn in GitHub Actions and exit 0 for outdated pins (lookup failures still fail)",
    )
    args = parser.parse_args(argv)
    try:
        rows = collect(include_pixi=not args.no_pixi)
    except (
        PixiUpgradeError,
        deps_latest.UpstreamError,
        deps_sources.SourceError,
        pins.PinError,
    ) as error:
        print(f"deps-outdated: {type(error).__name__}: {error}", file=sys.stderr)
        return 2
    print(render(rows))
    behind = [row for row in rows if row.status == BEHIND]
    print(
        f"\n{len(behind)} behind, {sum(r.status == PRE for r in rows)} with a newer pre-release only"
    )
    if behind and args.advisory:
        # Keep the annotation out of the Markdown report piped to the job summary.
        print(
            f"::warning title=Dependency updates available::{len(behind)} behind. "
            "See the job summary for versions and pin locations.",
            file=sys.stderr,
        )
        return 0
    return 1 if behind else 0


if __name__ == "__main__":
    sys.exit(main())
