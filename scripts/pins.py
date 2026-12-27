"""Python package pins, read from their single source of truth, pyproject.toml.

The workflows install nanobind, ty and the build requirements outside pixi (pip in a venv, the
cibuildwheel-free wheel jobs). They do not repeat the versions: they ask this script, which needs
only the standard library, so it runs on a runner's bare ``python3`` before any setup step.

    python scripts/pins.py build-system     # [build-system].requires, one PEP 508 string each
    python scripts/pins.py pixi nanobind     # a name's pixi spec as a PEP 508 requirement
    python scripts/pins.py pixi --feature typecheck ty  # ... from one feature's tables
    python scripts/pins.py pixi --feature default pytest  # ... from the top-level tables
    python scripts/pins.py check            # fail if a package's two pins in pyproject.toml differ

Output is space-separated and has no shell metacharacters other than ``<``/``>``: consume it as an
unquoted shell variable or a command substitution, never by ``${{ }}`` text interpolation into a
``run:`` script, where ``>=`` would parse as a redirection.
"""

from __future__ import annotations

import argparse
import re
import sys
import tomllib
from collections.abc import Iterator, Mapping
from dataclasses import dataclass
from io import TextIOWrapper
from pathlib import Path
from typing import cast

REPO = Path(__file__).resolve().parent.parent
PYPROJECT = REPO / "pyproject.toml"

# A PEP 440 version specifier set as pixi writes it for PyPI-compatible packages: one or more
# comma-separated clauses, each an operator and a version (``*`` alone means "any").
SPECIFIER_SET = re.compile(
    r"^\s*(?:(?:===|==|!=|~=|>=|<=|>|<)\s*[0-9A-Za-z.*+!-]+\s*)(?:,\s*(?:===|==|!=|~=|>=|<=|>|<)\s*[0-9A-Za-z.*+!-]+\s*)*$"
)
DEFAULT_FEATURE = "default"  # pixi's name for the top-level [tool.pixi.*dependencies] tables
REQUIREMENT = re.compile(r"^\s*([A-Za-z0-9][A-Za-z0-9._-]*)\s*(.*?)\s*$")


class PinError(Exception):
    """A pin cannot be read from pyproject.toml."""


class MissingPinError(PinError):
    """A requested package has no pin in pyproject.toml."""


class ConflictingPinError(PinError):
    """One package is pinned twice in pyproject.toml with different specifiers."""


class UnsupportedSpecError(PinError):
    """A pixi spec is not a PEP 440 specifier set (a conda build string, a table, ...)."""


@dataclass(frozen=True)
class PixiPin:
    """One ``name = spec`` entry of a pixi dependency table."""

    name: str
    spec: str
    table: str  # dotted TOML path of the table, e.g. tool.pixi.feature.py315.dependencies


def normalize(name: str) -> str:
    """PEP 503 normalized name."""
    return re.sub(r"[-_.]+", "-", name).lower()


def load(path: Path = PYPROJECT) -> dict[str, object]:
    """Parsed pyproject.toml."""
    return tomllib.loads(path.read_text())


def build_requirements(pyproject: Mapping[str, object]) -> list[str]:
    """[build-system].requires, whitespace removed from each requirement."""
    build_system = pyproject.get("build-system")
    if not isinstance(build_system, dict) or not isinstance(build_system.get("requires"), list):
        raise PinError(f"{PYPROJECT}: no [build-system].requires list")
    return [re.sub(r"\s+", "", str(requirement)) for requirement in build_system["requires"]]


def _dependency_tables(node: object, path: str) -> Iterator[tuple[str, dict[str, object]]]:
    if not isinstance(node, dict):
        return
    for key, value in node.items():
        child = f"{path}.{key}"
        if key in ("dependencies", "pypi-dependencies") and isinstance(value, dict):
            yield child, value
        elif isinstance(value, dict):
            yield from _dependency_tables(value, child)


def pixi_pins(pyproject: Mapping[str, object]) -> list[PixiPin]:
    """Every string-valued entry of every pixi dependency table (features and targets included)."""
    tool = pyproject.get("tool")
    pixi = tool.get("pixi") if isinstance(tool, dict) else None
    pins = []
    for table, entries in _dependency_tables(pixi, "tool.pixi"):
        for name, spec in entries.items():
            if isinstance(spec, str):
                pins.append(PixiPin(name, spec, table))
    return pins


def _in_feature(table: str, feature: str | None) -> bool:
    """Whether a table belongs to ``feature``; "default" is pixi's default feature (no
    ``.feature.`` in the path)."""
    if feature is None:
        return True
    if feature == DEFAULT_FEATURE:
        return ".feature." not in table
    return f".feature.{feature}." in table


def pixi_requirement(pyproject: Mapping[str, object], name: str, feature: str | None = None) -> str:
    """``name``'s pixi spec as a PEP 508 requirement; its specifier must be the same in every table
    (of ``feature`` only, when given)."""
    found = [
        pin
        for pin in pixi_pins(pyproject)
        if normalize(pin.name) == normalize(name) and _in_feature(pin.table, feature)
    ]
    if not found:
        raise MissingPinError(f"{PYPROJECT}: {name} has no pixi dependency entry")
    specs = {pin.spec.replace(" ", "") for pin in found}
    if len(specs) != 1:
        tables = ", ".join(f"{pin.table} = {pin.spec!r}" for pin in found)
        raise ConflictingPinError(f"{PYPROJECT}: {name} is pinned differently: {tables}")
    spec = specs.pop()
    if spec == "*":
        return found[0].name
    if not SPECIFIER_SET.match(spec):
        raise UnsupportedSpecError(f"{PYPROJECT}: {name} = {spec!r} is not a PEP 440 specifier set")
    return f"{found[0].name}{spec}"


def check(pyproject: Mapping[str, object]) -> list[str]:
    """Packages pinned in [build-system].requires and in a pixi table with different specifiers."""
    pixi = {normalize(pin.name): pin for pin in pixi_pins(pyproject)}
    errors = []
    for requirement in build_requirements(pyproject):
        match = REQUIREMENT.match(requirement)
        if match is None:
            raise PinError(f"{PYPROJECT}: cannot parse build requirement {requirement!r}")
        name, specifier = match.groups()
        pin = pixi.get(normalize(name))
        if pin is None or not specifier:
            continue
        # A pixi range may be narrower than the build requirement (an upper cap for the dev env);
        # an exact pin must agree exactly, since the committed stubs depend on it.
        if specifier.startswith("==") and pin.spec.replace(" ", "") != specifier:
            errors.append(f"{name}: [build-system] {specifier} but {pin.table} {pin.spec!r}")
    return errors


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n", 1)[0])
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("build-system", help="print [build-system].requires")
    pixi = sub.add_parser("pixi", help="print each name's pixi spec as a PEP 508 requirement")
    pixi.add_argument(
        "--feature", help="only the tables of this pixi feature (default: the top-level tables)"
    )
    pixi.add_argument("names", nargs="+")
    sub.add_parser("check", help="fail if a package's build-system and pixi pins disagree")
    args = parser.parse_args(argv)
    pyproject = load()
    if args.command == "build-system":
        print(" ".join(build_requirements(pyproject)))
    elif args.command == "pixi":
        print(" ".join(pixi_requirement(pyproject, name, args.feature) for name in args.names))
    else:
        errors = check(pyproject)
        for error in errors:
            print(f"pins: {error}", file=sys.stderr)
        return 1 if errors else 0
    return 0


if __name__ == "__main__":
    # The wheel jobs capture stdout in Bash on every OS, including Windows.
    cast(TextIOWrapper, sys.stdout).reconfigure(newline="\n")
    try:
        sys.exit(main())
    except PinError as error:
        print(f"pins: {type(error).__name__}: {error}", file=sys.stderr)
        sys.exit(2)
