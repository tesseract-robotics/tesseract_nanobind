"""The local full-suite environments need the tools installed by test_python_ver."""

import tomllib
from pathlib import Path

import pytest


@pytest.mark.parametrize("env", ["default", "py312", "py315"])
def test_full_suite_dependencies(env: str) -> None:
    manifest = Path(__file__).resolve().parents[2] / "pyproject.toml"
    pixi = tomllib.loads(manifest.read_text(encoding="utf-8"))["tool"]["pixi"]
    features = pixi["environments"][env]["features"]
    packages = set(pixi["dependencies"])
    for feature in features:
        packages.update(pixi["feature"][feature].get("dependencies", {}))
    assert {"pytest", "pytest-xdist", "pytest-timeout", "matplotlib-base", "ty"} <= packages
