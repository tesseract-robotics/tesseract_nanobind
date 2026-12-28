"""Compare pinned dependencies with their newest upstream releases.

``pixi run deps-outdated``. One table, *pin -> current -> latest -> where it is pinned*, over:

- Pixi-managed dependencies (locked version -> latest solvable stable upgrade);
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
import re
import subprocess
import sys
from collections import defaultdict
from dataclasses import dataclass
from functools import cache
from pathlib import Path
from shutil import copyfile
from tempfile import TemporaryDirectory

import deps_latest
import deps_sources
import pins
from deps_sources import Kind, Pin
from packaging.specifiers import SpecifierSet
from packaging.version import InvalidVersion, Version

BEHIND, PRE, OK, INFO = "behind", "pre", "ok", "info"


class PixiUpgradeError(Exception):
    """A Pixi preview or its stable-release solve failed."""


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


# Only the proposal's channel must still contain the package.
@dataclass(frozen=True)
class _PixiMove:
    before: str
    after: str
    channel: str | None


def _pixi_move(before: dict[str, object] | None, after: dict[str, object] | None) -> _PixiMove:
    channel = None
    if after is not None and "conda" in after:
        # Pixi reports <channel>/<subdir>/<archive> as a URL or a local path.
        channel, _, _ = str(after["conda"]).replace("\\", "/").rsplit("/", 2)
    return _PixiMove(_package_version(before), _package_version(after), channel)


# (environment, platform, package manager, name) -> proposed move
type _PixiKey = tuple[str, str, str, str]
type _PixiChanges = dict[_PixiKey, _PixiMove]


# Conda permits arbitrary letter suffixes. A bare patch letter is not an RC.
_NUMERIC_RELEASE = re.compile(r"[0-9]+(?:\.[0-9]+)*")
_CONDA_PRE = re.compile(
    r"(?:^|[0-9._-])(?:dev|alpha|beta|rc|pre(?:view)?|[abc](?=\d))[\d._-]*(?:\+.*)?$",
    re.IGNORECASE,
)


def _conda_prerelease(version: str) -> bool:
    public = version.partition("+")[0]
    if public[-1:].lower() in {"a", "b", "c"} and _NUMERIC_RELEASE.fullmatch(public[:-1]):
        return False  # Bare Conda patch letter, e.g. OpenSSL 1.1.1a.
    try:
        return Version(version).is_prerelease
    except InvalidVersion:
        # Conda's wider grammar also admits non-PEP 440 versions with a pre-release suffix.
        return bool(_CONDA_PRE.search(public))


@cache
def _conda_is_newer(
    manifest: Path, channel: str, platform: str, name: str, before: str, after: str
) -> bool:
    """Ask Pixi to compare against the proposal in the solve's cached channel metadata."""
    diagnostics = []
    for relation in (">", "<="):
        result = subprocess.run(
            [
                "pixi",
                "search",
                "--offline",
                "--manifest-path",
                str(manifest),
                "--channel",
                channel,
                "--platform",
                platform,
                f"{name}=={after},{relation}{before}",
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        if result.returncode == 0:
            return relation == ">"
        diagnostics.append(result.stderr.strip())
    # No-match and lookup failures both exit nonzero. Demand positive evidence
    # for either order instead of parsing version-specific command diagnostics.
    raise PixiUpgradeError(
        f"Cannot compare {name} {before} to {after} on {platform}: " + "\n".join(diagnostics)
    )


def _pixi_move_status(manifest: Path, key: _PixiKey, move: _PixiMove) -> str:
    before, after = move.before, move.after
    if before == after or "-" in (before, after):
        return INFO  # Build changes, additions and removals are not upgrades.
    _, platform, kind, name = key
    # Dotted numeric releases have the same ordering under both schemes.
    if kind == "conda" and not all(_NUMERIC_RELEASE.fullmatch(v) for v in (before, after)):
        if not move.channel:
            raise PixiUpgradeError(f"Missing channel for proposed {name} {after}")
        if not _conda_is_newer(manifest, move.channel, platform, name, before, after):
            return INFO
        return PRE if _conda_prerelease(after) else BEHIND
    try:
        current, latest = Version(before), Version(after)
    except InvalidVersion as error:
        raise PixiUpgradeError(
            f"Cannot compare {name} versions {before} and {after}: {error}"
        ) from error
    if latest <= current:
        return INFO
    return PRE if latest.is_prerelease else BEHIND


def _pixi_command(manifest: Path, *args: str) -> str:
    result = subprocess.run(
        ["pixi", *args, "--manifest-path", str(manifest)],
        capture_output=True,
        text=True,
        check=False,
    )
    if result.returncode != 0:
        raise PixiUpgradeError(result.stderr.strip())
    return result.stdout


def _pixi_changes(manifest: Path, *args: str) -> _PixiChanges:
    report = _pixi_command(manifest, *args, "--json")
    try:
        return {
            (environment, platform, entry["type"], entry["name"]): _pixi_move(
                entry["before"], entry["after"]
            )
            for environment, platforms in json.loads(report)["environment"].items()
            for platform, entries in platforms.items()
            for entry in entries
            if entry.get("explicit")
        }
    except (ValueError, KeyError, IndexError, TypeError, AttributeError) as error:
        raise PixiUpgradeError(f"Invalid pixi {args[0]} report: {error}") from error


def _environment_channels(manifest: Path) -> dict[str, list[str]]:
    report = _pixi_command(manifest, "info", "--json")
    try:
        return {env["name"]: env["channels"] for env in json.loads(report)["environments_info"]}
    except (json.JSONDecodeError, KeyError, TypeError) as error:
        raise PixiUpgradeError(f"Invalid pixi info report: {error}") from error


def _preserve_channels(manifest: Path, original: dict[str, list[str]]) -> None:
    # An environment's first inline dependency can prepend the workspace
    # channels, shadowing its own packages. Restore the original order before solving.
    current = _environment_channels(manifest)
    if current == original:
        return
    for name, channels in original.items():
        if current.get(name) != channels:
            _pixi_command(
                manifest,
                "workspace",
                "channel",
                "add",
                "--environment",
                name,
                "--frozen",
                "--no-install",
                *channels,
            )
    if _environment_channels(manifest) != original:
        raise PixiUpgradeError("Pixi changed the channel order during the stable probe")


def _exclude_prereleases(manifest: Path, key: _PixiKey, versions: set[str]) -> None:
    """Constrain only this environment and platform, keeping the seed lock intact."""
    environment, platform, kind, name = key
    result = subprocess.run(
        [
            "pixi",
            "add",
            "--manifest-path",
            str(manifest),
            "--environment",
            environment,
            "--platform",
            platform,
            "--frozen",
            "--no-install",
            *(["--pypi"] if kind == "pypi" else []),
            name + ",".join(f"!={version}" for version in sorted(versions)),
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    if result.returncode:
        raise PixiUpgradeError(
            f"Cannot exclude {name} prereleases in {environment}/{platform}: {result.stderr.strip()}"
        )


def _pixi_upgrades(manifest: Path) -> _PixiChanges:
    preview = _pixi_changes(manifest, "upgrade", "--dry-run")
    if not any(_pixi_move_status(manifest, key, move) == PRE for key, move in preview.items()):
        return preview

    # Pixi only re-solves a lock that violates a one-off constraint. Seed the
    # disposable lock with the RC, without raising the manifest's lower bound.
    # --no-install can differ from --dry-run. Never announce its extra moves.
    seeded = _pixi_changes(manifest, "upgrade", "--pinning-strategy", "no-pin", "--no-install")
    for key, move in preview.items():
        if move.before != move.after and seeded.get(key) != move:
            raise PixiUpgradeError(
                f"Pixi changed the proposed upgrade of {key[-1]} during the stable probe"
            )
    selected = preview
    rejected: dict[_PixiKey, set[str]] = defaultdict(set)
    channels = _environment_channels(manifest)
    while True:
        candidates = {
            key: move.after
            for key, move in selected.items()
            if _pixi_move_status(manifest, key, move) == PRE
        }
        if not candidates:
            break
        for key, version in candidates.items():
            if version in rejected[key]:
                raise PixiUpgradeError(f"Pixi selected excluded prerelease {key[-1]} {version}")
            rejected[key].add(version)
            _exclude_prereleases(manifest, key, rejected[key])
        _preserve_channels(manifest, channels)
        # Every dry run is relative to the same seed. A new constraint can
        # invalidate a stable candidate from a previous round, even for another pin.
        alternatives = _pixi_changes(manifest, "lock", "--dry-run")
        selected = preview.copy()
        for key in preview.keys() & alternatives.keys():
            candidate = alternatives[key]
            expected = preview[key].after
            if candidate.before != expected:
                raise PixiUpgradeError(
                    f"Expected {key[-1]} {expected} in preview lock, got {candidate.before}"
                )
            selected[key] = _PixiMove(preview[key].before, candidate.after, candidate.channel)

    # Keep the original prerelease visible if no newer stable version was solvable.
    for key, move in preview.items():
        if (
            _pixi_move_status(manifest, key, move) == PRE
            and _pixi_move_status(manifest, key, selected[key]) == INFO
        ):
            selected[key] = move
    return selected


def pixi_rows(repo: Path = pins.REPO) -> list[Row]:
    """Report each direct dependency's solvable upgrade in its environment."""
    with TemporaryDirectory() as directory:
        preview = Path(directory)
        manifest = preview / "pyproject.toml"
        copyfile(repo / "pyproject.toml", manifest)
        copyfile(repo / "pixi.lock", preview / "pixi.lock")
        moves = {
            key: (move.before, move.after, _pixi_move_status(manifest, key, move))
            for key, move in _pixi_upgrades(manifest).items()
        }

    tables: dict[tuple[str, str], list[str]] = defaultdict(list)
    tool = pins.load(repo / "pyproject.toml").get("tool")
    pixi = tool.get("pixi") if isinstance(tool, dict) else None
    # Table-valued dependencies also have a source location, even without a string pin.
    for table, entries in pins._dependency_tables(pixi, "tool.pixi"):
        kind = "pypi" if table.endswith("pypi-dependencies") else "conda"
        for name in entries:
            tables[kind, pins.normalize(name)].append(table)
    rows = []
    for (environment, platform, kind, name), (before, after, status) in sorted(moves.items()):
        found = tables[kind, pins.normalize(name)]
        location = f" [{found[0]}]" if len(found) == 1 else ""
        where = f"pyproject.toml{location} ({environment}/{platform}, {kind})"
        rows.append(Row("pixi", name, before, after, where, status))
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
