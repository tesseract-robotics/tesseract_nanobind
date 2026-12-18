"""What upstream has released: PyPI, git release tags, GitHub comparisons, vcpkg's baseline.

GitHub API calls go through ``gh api`` (authenticated by ``gh auth`` locally, ``GH_TOKEN`` in CI);
tags through ``git ls-remote``; PyPI through its JSON API.
"""

from __future__ import annotations

import json
import re
import subprocess
import urllib.request
from dataclasses import dataclass
from functools import cache

from packaging.version import InvalidVersion, Version

USER_AGENT = "deps-outdated (tesseract_nanobind maintenance script)"
TIMEOUT_S = 60  # per HTTP request [s]; PyPI and raw.githubusercontent answer in well under 1 s
PURE_VERSION = re.compile(r"^\d+(?:\.\d+)*(?:(?:a|b|rc)\d+)?$")  # 1.2.3, 1.2.3rc1; not 0.8.6-1
VERSION_TAIL = re.compile(r"^(.*?)(\d+(?:\.\d+)*(?:[._-]?(?:a|b|rc|alpha|beta|dev|post)\d*)?)$")


class UpstreamError(Exception):
    """An upstream index or repository did not answer as expected."""


@dataclass(frozen=True)
class Release:
    """The newest stable release and, when newer, the newest pre-release (both as spelled upstream)."""

    stable: str | None
    prerelease: str | None


@dataclass(frozen=True)
class Comparison:
    """GitHub's comparison of ``base`` with a pinned commit."""

    base: str
    status: str  # ahead | behind | identical | diverged (of the pin, relative to base)
    behind_by: int  # commits in base that the pin lacks


def _get_json(url: str) -> object:
    request = urllib.request.Request(
        url, headers={"User-Agent": USER_AGENT, "Accept": "application/json"}
    )
    with urllib.request.urlopen(request, timeout=TIMEOUT_S) as response:
        return json.load(response)


def _gh_api(path: str) -> object:
    result = subprocess.run(["gh", "api", path], capture_output=True, text=True, check=False)
    if result.returncode != 0:
        raise UpstreamError(f"gh api {path}: {result.stderr.strip()}")
    return json.loads(result.stdout)


def _version(text: str) -> Version | None:
    try:
        return Version(text)
    except InvalidVersion:
        return None


@cache
def pypi(name: str) -> Release:
    """Newest non-yanked PyPI release of ``name``."""
    data = _get_json(f"https://pypi.org/pypi/{name}/json")
    if not isinstance(data, dict) or not isinstance(data.get("releases"), dict):
        raise UpstreamError(f"PyPI {name}: unexpected JSON")
    versions = []
    for text, files in data["releases"].items():
        version = _version(text)
        if version is not None and files and not all(f.get("yanked", False) for f in files):
            versions.append(version)
    return _newest({str(v): v for v in versions})


@cache
def tags(repository: str) -> tuple[str, ...]:
    """Tag names of a GitHub repository (``owner/repo``)."""
    url = f"https://github.com/{repository}.git"
    result = subprocess.run(
        ["git", "ls-remote", "--tags", "--refs", url], capture_output=True, text=True, check=False
    )
    if result.returncode != 0:
        raise UpstreamError(f"git ls-remote {url}: {result.stderr.strip()}")
    return tuple(
        line.split("refs/tags/", 1)[1]
        for line in result.stdout.splitlines()
        if "refs/tags/" in line
    )


def split_version(ref: str) -> tuple[str, Version] | None:
    """A tag's prefix and version (``cpack-v0.9.2`` -> ``("cpack-v", 0.9.2)``), or None."""
    match = VERSION_TAIL.match(ref)
    if match is None:
        return None
    version = _version(match.group(2))
    return None if version is None else (match.group(1), version)


def _newest(candidates: dict[str, Version]) -> Release:
    stable = [(v, t) for t, v in candidates.items() if not v.is_prerelease]
    pre = [(v, t) for t, v in candidates.items() if v.is_prerelease]
    newest_stable = max(stable)[1] if stable else None
    newest_pre = max(pre) if pre else None
    if newest_pre is not None and stable and newest_pre[0] <= max(stable)[0]:
        newest_pre = None
    return Release(newest_stable, newest_pre[1] if newest_pre else None)


RELEASE_PREFIXES = ("", "v")  # how a release tag is spelled when no current pin shows the style


def release_tag(repository: str, like: str = "") -> Release:
    """Newest release tag of ``repository``: a version with the prefix of ``like`` (``v``,
    ``cpack-v``) or, without ``like``, a bare or ``v``-prefixed version (no ``ubuntu-14.04``)."""
    parsed_like = split_version(like) if like else None
    prefixes = (parsed_like[0],) if parsed_like else RELEASE_PREFIXES
    candidates = {}
    for tag in tags(repository):
        parsed = split_version(tag)
        if (
            parsed is not None
            and parsed[0] in prefixes
            and PURE_VERSION.match(tag[len(parsed[0]) :])
        ):
            candidates[tag] = parsed[1]
    return _newest(candidates)


@cache
def parent(repository: str) -> str:
    """The repository a GitHub fork was forked from, or the repository itself."""
    data = _gh_api(f"repos/{repository}")
    if not isinstance(data, dict):
        raise UpstreamError(f"gh api repos/{repository}: unexpected JSON")
    upstream = data.get("parent")
    return upstream["full_name"] if isinstance(upstream, dict) else repository


@cache
def default_branch(repository: str) -> str:
    data = _gh_api(f"repos/{repository}")
    if not isinstance(data, dict):
        raise UpstreamError(f"gh api repos/{repository}: unexpected JSON")
    return str(data["default_branch"])


def compare(repository: str, base: str, commit: str) -> Comparison:
    """Compare ``base`` (a ref of ``repository``'s upstream) with ``commit`` of ``repository``."""
    upstream = parent(repository)
    head = commit if upstream == repository else f"{repository.split('/')[0]}:{commit}"
    data = _gh_api(f"repos/{upstream}/compare/{base}...{head}")
    if not isinstance(data, dict) or "status" not in data:
        raise UpstreamError(f"gh api compare {upstream} {base}...{head}: unexpected JSON")
    return Comparison(base, str(data["status"]), int(data["behind_by"]))


@cache
def vcpkg_baseline(revision: str) -> dict[str, str]:
    """Port name -> ``version#port-version`` in vcpkg's versions/baseline.json at ``revision``."""
    data = _get_json(
        f"https://raw.githubusercontent.com/microsoft/vcpkg/{revision}/versions/baseline.json"
    )
    if not isinstance(data, dict) or not isinstance(data.get("default"), dict):
        raise UpstreamError(f"vcpkg {revision}: unexpected baseline.json")
    return {
        port: f"{entry['baseline']}#{entry['port-version']}"
        if entry.get("port-version")
        else str(entry["baseline"])
        for port, entry in data["default"].items()
    }
