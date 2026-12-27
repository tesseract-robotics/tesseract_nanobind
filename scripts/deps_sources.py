"""The pins pixi does not manage, each read from its single source of truth.

- [build-system].requires in pyproject.toml (PyPI);
- the native stack's git sources, dependencies.rosinstall (a release tag or a commit each);
- the vcpkg baseline, scripts/native_stack.toml [vcpkg].revision (a vcpkg release tag);
- the GitHub Actions the workflows and composite actions use (``owner/repo@ref``) and the
  Pixi CLI they install.
"""

from __future__ import annotations

import json
import re
import tomllib
from dataclasses import dataclass
from enum import Enum
from pathlib import Path

import pins
import yaml

REPO = pins.REPO
ROSINSTALL = REPO / "dependencies.rosinstall"
NATIVE_TOML = REPO / "scripts" / "native_stack.toml"
WORKFLOW_DIR = REPO / ".github"

COMMIT = re.compile(r"^[0-9a-f]{40}$")
USES = re.compile(
    r"^\s*-?\s*uses:\s*([A-Za-z0-9_.-]+/[A-Za-z0-9_.-]+)(/[A-Za-z0-9_./-]+)?@([A-Za-z0-9_./-]+)\s*(#.*)?$"
)
GITHUB_URL = re.compile(r"^https://github\.com/([^/]+)/([^/]+?)(?:\.git)?$")


# vcpkg ports whose own upstream release deps-outdated shows beside the baseline's version (the
# libraries the bindings' behaviour depends on). Information only: they move with the baseline.
PORT_UPSTREAM = {
    "taskflow": "taskflow/taskflow",
    "ompl": "ompl/ompl",
    "fcl": "flexible-collision-library/fcl",
    "bullet3": "bulletphysics/bullet3",
}


class SourceError(Exception):
    """A pin file cannot be read."""


class Kind(Enum):
    BUILD_REQUIRE = "build-system"
    SOURCE_TAG = "source tag"
    SOURCE_COMMIT = "source commit"
    VCPKG = "vcpkg baseline"
    ACTION = "action"
    CI_TOOL = "CI tool"


@dataclass(frozen=True)
class Pin:
    """One pin: what it names, its current value, and the line it is written on."""

    kind: Kind
    name: str
    current: str
    where: str  # repository-relative path:line
    repository: str = ""  # owner/repo on GitHub for git and action pins
    specifier: str = ""  # the PEP 440 specifier of a build requirement


def _where(path: Path, needle: str) -> str:
    for number, line in enumerate(path.read_text().splitlines(), start=1):
        if needle in line:
            return f"{path.relative_to(REPO)}:{number}"
    raise SourceError(f"{path}: {needle!r} not found")


def github_repository(url: str) -> str:
    """``owner/repo`` of a GitHub clone URL."""
    match = GITHUB_URL.match(url)
    if match is None:
        raise SourceError(f"{url}: not a GitHub repository URL")
    return f"{match.group(1)}/{match.group(2)}"


def build_requires() -> list[Pin]:
    result = []
    for requirement in pins.build_requirements(pins.load()):
        match = pins.REQUIREMENT.match(requirement)
        if match is None:
            raise SourceError(f"{pins.PYPROJECT}: cannot parse {requirement!r}")
        name, specifier = match.groups()
        version = re.sub(r"^(===|==|~=|>=)", "", specifier.split(",")[0]) if specifier else ""
        result.append(
            Pin(
                Kind.BUILD_REQUIRE,
                name,
                version,
                _where(pins.PYPROJECT, f'"{name} '),
                specifier=specifier,
            )
        )
    return result


def rosinstall() -> list[Pin]:
    entries = yaml.safe_load(ROSINSTALL.read_text())
    if not isinstance(entries, list):
        raise SourceError(f"{ROSINSTALL}: not a list of repositories")
    result = []
    for entry in entries:
        git = entry.get("git") if isinstance(entry, dict) else None
        if not isinstance(git, dict) or not {"local-name", "uri", "version"} <= git.keys():
            raise SourceError(f"{ROSINSTALL}: entry without local-name, uri and version: {entry!r}")
        version = str(git["version"])
        kind = Kind.SOURCE_COMMIT if COMMIT.match(version) else Kind.SOURCE_TAG
        result.append(
            Pin(
                kind,
                git["local-name"],
                version,
                _where(ROSINSTALL, f"version: {version}"),
                github_repository(git["uri"]),
            )
        )
    return result


def vcpkg() -> Pin:
    declarations = tomllib.loads(NATIVE_TOML.read_text())
    revision = declarations["vcpkg"]["revision"]
    repository = github_repository(declarations["vcpkg"]["repository"])
    return Pin(
        Kind.VCPKG, "vcpkg", revision, _where(NATIVE_TOML, f'revision = "{revision}"'), repository
    )


def vcpkg_ports() -> list[str]:
    """vcpkg port names of the native stack, features stripped."""
    packages = tomllib.loads(NATIVE_TOML.read_text())["vcpkg"]["packages"]
    return [re.sub(r"\[.*\]$", "", package) for package in packages]


OVERLAY_DIRS = (
    WORKFLOW_DIR / "workflows" / "vcpkg_overlays_common",
    WORKFLOW_DIR / "workflows" / "vcpkg_overlays",
)
VERSION_KEYS = ("version", "version-semver", "version-date", "version-string")


def vcpkg_overlays() -> dict[str, tuple[str, str]]:
    """Port -> (``version#port-version``, path) of the overlay ports that replace the baseline's."""
    result: dict[str, tuple[str, str]] = {}
    for directory in OVERLAY_DIRS:
        for manifest in sorted(directory.glob("*/vcpkg.json")):
            data = json.loads(manifest.read_text())
            version = next((str(data[key]) for key in VERSION_KEYS if key in data), None)
            if version is None:
                raise SourceError(f"{manifest}: no version field")
            if data.get("port-version"):
                version = f"{version}#{data['port-version']}"
            result.setdefault(manifest.parent.name, (version, str(manifest.relative_to(REPO))))
    return result


def actions() -> list[Pin]:
    """Every ``uses: owner/repo@ref`` line (local ``./`` actions excluded), one pin per line."""
    result = []
    for path in sorted(WORKFLOW_DIR.rglob("*.yml")):
        for number, line in enumerate(path.read_text().splitlines(), start=1):
            match = USES.match(line)
            if match is not None:
                repository, _, ref, _ = match.groups()
                where = f"{path.relative_to(REPO)}:{number}"
                result.append(Pin(Kind.ACTION, repository, ref, where, repository))
    return result


def pixi_cli() -> Pin:
    """The Pixi release installed by setup-pixi, independent of the action's own version."""
    path = WORKFLOW_DIR / "actions" / "setup-pixi" / "action.yml"
    for step in yaml.safe_load(path.read_text())["runs"]["steps"]:
        if step.get("uses", "").startswith("prefix-dev/setup-pixi@"):
            version = step.get("with", {}).get("pixi-version", "")
            if isinstance(version, str) and re.fullmatch(r"v\d+\.\d+\.\d+", version):
                where = _where(path, f"pixi-version: {version}")
                return Pin(Kind.CI_TOOL, "pixi", version, where, "prefix-dev/pixi")
    raise SourceError(f"{path}: expected a Pixi release in pixi-version")


def collect() -> list[Pin]:
    """Every pin pixi does not manage."""
    return [*build_requires(), *rosinstall(), vcpkg(), pixi_cli(), *actions()]
