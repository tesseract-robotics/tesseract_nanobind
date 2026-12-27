"""Exercise the actual updater against an independent manifest."""

from __future__ import annotations

import subprocess
import sys
from functools import partial
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))

import deps_latest  # noqa: E402
import deps_sources  # noqa: E402
import deps_upgrade  # noqa: E402
import pins  # noqa: E402


@pytest.mark.parametrize(
    ("pixi_version", "stable", "matching_feature"),
    [
        pytest.param("3.0.1", "3.1.0", False, id="stable-before-rc"),
        pytest.param("3.0.1", "3.1.0", True, id="matching-feature"),
        pytest.param("3.0.0", "3.1.0", False, id="divergent"),
        pytest.param("3.0.0", "3.1.0", True, id="divergence-hidden-by-feature"),
        pytest.param("3.0.1", "3.0.1", False, id="rc-only"),
    ],
)
def test_nanobind_upgrade(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    pixi_version: str,
    stable: str,
    matching_feature: bool,
) -> None:
    manifest = tmp_path / "pyproject.toml"
    original = (
        '[build-system]\nrequires = [\n    "nanobind ==3.0.1",\n]\n'
        "[tool.pixi.dependencies]\n"
        f'nanobind = "=={pixi_version}"\nruff = ">=0.8.0"\n'
    )
    if matching_feature:
        original += '[tool.pixi.feature.extra.dependencies]\nnanobind = "==3.0.1"\n'
    manifest.write_text(original)
    pixi_lock = tmp_path / "pixi.lock"
    original_lock = b"original lock\n"
    pixi_lock.write_bytes(original_lock)
    monkeypatch.setattr(pins, "REPO", tmp_path)
    monkeypatch.setattr(pins, "PYPROJECT", manifest)
    monkeypatch.setattr(pins, "load", partial(pins.load, manifest))
    monkeypatch.setattr(deps_sources, "REPO", tmp_path)
    monkeypatch.setattr(deps_sources, "collect", deps_sources.build_requires)
    monkeypatch.setattr(deps_upgrade, "_lock_command", lambda: ["test-lock"])

    def releases(name: str) -> deps_latest.Release:
        assert pixi_version == "3.0.1", "A malformed manifest must fail before registry access"
        assert name == "nanobind"
        return deps_latest.Release(stable, "3.2.0rc1")

    commands: list[list[str]] = []
    writes: list[str] = []
    write_text = Path.write_text

    def record_write(path: Path, data: str) -> int:
        assert path == manifest
        writes.append(data)
        return write_text(path, data)

    def record(args: list[str], *, cwd: Path, check: bool) -> subprocess.CompletedProcess[str]:
        assert cwd == tmp_path
        assert not check
        commands.append(args)
        if args[:2] == ["pixi", "upgrade"]:
            pixi_lock.write_bytes(b"updated lock\n")
        if args == ["pixi", "lock"]:
            assert manifest.read_text() == original.replace("==3.0.1", f"=={stable}")
        return subprocess.CompletedProcess(args, 0)

    monkeypatch.setattr(deps_latest, "pypi", releases)
    monkeypatch.setattr(Path, "write_text", record_write)
    monkeypatch.setattr(subprocess, "run", record)
    names = ["nanobind", "ruff"] if stable == "3.1.0" else ["nanobind"]

    if pixi_version != "3.0.1":
        assert deps_upgrade.main(names) == 2
        assert (manifest.read_text(), commands) == (original, [])
        assert pixi_lock.read_bytes() == original_lock
        assert writes == []
        return

    assert deps_upgrade.main(names) == 0
    run = ["pixi", "run", "-e", "default"]
    suite = ["test-lock", *run, "pytest", "-n", "auto", "-q"]
    if stable == "3.0.1":
        assert manifest.read_text() == original
        assert writes == []
        assert commands == [[*run, "install"], suite]
    else:
        assert writes == [original.replace("==3.0.1", "==3.1.0")]
        assert commands == [
            ["pixi", "upgrade", "ruff"],
            ["pixi", "lock"],
            [*run, "install"],
            [*run, "stubs"],
            suite,
        ]


def test_every_exact_requirement_checks_every_mirror() -> None:
    manifest = {
        "build-system": {"requires": ["helper ==1.0", "nanobind ==3.0.1"]},
        "tool": {
            "pixi": {
                "dependencies": {"helper": "==1.0", "nanobind": "==3.0.0"},
                "feature": {"extra": {"dependencies": {"nanobind": "==3.0.1"}}},
            }
        },
    }
    assert pins.check(manifest) == [
        "nanobind: [build-system] ==3.0.1 but tool.pixi.dependencies '==3.0.0'"
    ]
