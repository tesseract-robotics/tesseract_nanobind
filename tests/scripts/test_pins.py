"""One source per pin: pyproject.toml is read by the workflows, and the deps tooling reads every pin.

No network: upstream answers are monkeypatched.
"""

from __future__ import annotations

import re
import subprocess
import sys
from dataclasses import replace
from pathlib import Path

import pytest

SCRIPTS = Path(__file__).resolve().parents[2] / "scripts"
sys.path.insert(0, str(SCRIPTS))

import deps_latest  # noqa: E402
import deps_outdated  # noqa: E402
import deps_sources  # noqa: E402
import deps_upgrade  # noqa: E402
import pins  # noqa: E402

REPO = SCRIPTS.parent


def test_the_two_nanobind_pins_of_pyproject_agree() -> None:
    assert pins.check(pins.load()) == []


@pytest.mark.parametrize(
    ("names", "arguments"),
    [
        (["ty"], ["ty"]),
        (["pytest_testmon", "nanobind"], ["pytest-testmon"]),
        ([], ["--exclude", "nanobind"]),
    ],
)
def test_pixi_upgrade_takes_names_or_exclusions(
    names: list[str], arguments: list[str], monkeypatch: pytest.MonkeyPatch
) -> None:
    # Fail the first command so the real CLI stops before rewriting pins or rebuilding.
    def fail_upgrade(args: list[str], **_kwargs: object) -> subprocess.CompletedProcess[str]:
        assert args == ["pixi", "upgrade", *arguments]
        return subprocess.CompletedProcess(args, 1)

    monkeypatch.setattr(subprocess, "run", fail_upgrade)
    assert deps_upgrade.main(names) == 2


def test_ci_pixi_version_is_reported_and_upgradable(monkeypatch: pytest.MonkeyPatch) -> None:
    collected = deps_sources.collect()
    (setup,) = [p for p in collected if p.name == "prefix-dev/setup-pixi"]
    (cli,) = [p for p in collected if p.name == "pixi"]
    assert cli.where.rsplit(":", 1)[0] == setup.where.rsplit(":", 1)[0]
    assert cli.repository == "prefix-dev/pixi"
    previous = replace(cli, current="v0.70.1")
    monkeypatch.setattr(deps_latest, "tags", lambda repository: (cli.current,))
    assert deps_outdated.tag_row(previous).status == deps_outdated.BEHIND
    assert deps_upgrade._newest(previous) == cli.current


def test_advisory_warns_without_changing_the_report(
    monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    row = deps_outdated.Row("pixi", "ty", "1.4", "1.5", "pyproject.toml", deps_outdated.BEHIND)
    monkeypatch.setattr(deps_outdated, "collect", lambda **kwargs: [row])
    assert deps_outdated.main([]) == 1
    local = capsys.readouterr()
    assert deps_outdated.main(["--advisory"]) == 0
    ci = capsys.readouterr()
    assert ci.out == local.out
    assert "1 behind" in ci.out
    assert "::warning" in ci.err


def test_current_dependencies_produce_no_warning(
    monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    monkeypatch.setattr(deps_outdated, "collect", lambda **kwargs: [])
    assert deps_outdated.main(["--advisory"]) == 0
    assert capsys.readouterr().err == ""


def test_advisory_still_reports_lookup_failures(
    monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    def offline(*, include_pixi: bool) -> None:
        raise deps_latest.UpstreamError("registry unavailable")

    monkeypatch.setattr(deps_outdated, "collect", offline)
    assert deps_outdated.main(["--advisory"]) == 2
    assert "registry unavailable" in capsys.readouterr().err


def test_build_requirements_survive_bash_command_substitution() -> None:
    # Bash removes trailing LF only. A CR would end up inside NB_BUILD_REQS on Windows.
    output = subprocess.check_output([sys.executable, SCRIPTS / "pins.py", "build-system"])
    assert output.rstrip(b"\n").decode() == " ".join(pins.build_requirements(pins.load()))


def test_readers_see_the_exact_pin_during_an_upgrade_preview(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    manifest = tmp_path / "pyproject.toml"
    original = '[tool.pixi.dependencies]\nnanobind = "==3.1.0"\n'
    manifest.write_text(original)
    (tmp_path / "pixi.lock").write_text("locked")

    def preview(args: list[str], **_kwargs: object) -> subprocess.CompletedProcess[str]:
        target = Path(args[args.index("--manifest-path") + 1])
        assert target.with_name("pixi.lock").read_text() == "locked"
        # Pixi temporarily loosens the manifest even with --dry-run.
        target.write_text(target.read_text().replace("==3.1.0", "*"))
        assert manifest.read_text() == original
        return subprocess.CompletedProcess(args, 0, '{"environment": {}}')

    monkeypatch.setattr(subprocess, "run", preview)
    assert deps_outdated.pixi_rows(tmp_path) == []


def test_the_workflows_write_no_version_of_a_pyproject_pin() -> None:
    # nanobind, ty and the build requirements come from scripts/pins.py; a literal version in a
    # workflow is a second source that drifts (five copies of nanobind==2.12.0 before).
    literal = re.compile(r"\b(nanobind|ty|scikit-build-core|setuptools-scm)\s*(==|>=)\s*\d")
    hits = [
        f"{path.relative_to(REPO)}:{number}: {line.strip()}"
        for path in sorted((REPO / ".github").rglob("*.yml"))
        for number, line in enumerate(path.read_text().splitlines(), start=1)
        if literal.search(line) and not line.lstrip().startswith("#")
    ]
    assert hits == []


def test_no_build_requirement_is_interpolated_into_a_run_script() -> None:
    # ${{ env.NB_BUILD_REQS }} in a run: script puts `>=0.11` in front of the shell, which reads it
    # as a redirection; only $NB_BUILD_REQS (or an action input) is safe.
    text = (REPO / ".github" / "workflows" / "wheels.yml").read_text()
    runs = [line for line in text.splitlines() if "${{ env.NB_BUILD_REQS }}" in line]
    assert all("pip-extra:" in line for line in runs), runs


def test_pixi_requirement_spells_pep_508() -> None:
    feature_a = {"ty": ">=0.0.101,<0.0.102"}
    pyproject = {
        "tool": {
            "pixi": {
                "dependencies": {"nanobind": "==3.1.0", "pip": "*"},
                "feature": {
                    "a": {"dependencies": feature_a},
                    "b": {"dependencies": {"ty": ">=0.0.89,<0.0.90"}},
                    "c": {"target": {"osx-arm64": {"dependencies": {"python": "3.12.*"}}}},
                },
            }
        }
    }
    assert pins.pixi_requirement(pyproject, "nanobind") == "nanobind==3.1.0"
    assert pins.pixi_requirement(pyproject, "pip") == "pip"
    assert pins.pixi_requirement(pyproject, "ty", feature="a") == "ty>=0.0.101,<0.0.102"
    with pytest.raises(pins.ConflictingPinError):
        pins.pixi_requirement(pyproject, "ty")
    feature_a["pip"] = ">=26"
    assert pins.pixi_requirement(pyproject, "pip", feature="default") == "pip"
    with pytest.raises(pins.MissingPinError):
        pins.pixi_requirement(pyproject, "numpy")
    with pytest.raises(pins.UnsupportedSpecError):
        pins.pixi_requirement(pyproject, "python")  # a conda match spec, not PEP 440


def test_an_exact_build_pin_and_its_pixi_pin_must_agree() -> None:
    pyproject = {
        "build-system": {"requires": ["nanobind ==3.1.0", "scikit-build-core >=0.11"]},
        "tool": {
            "pixi": {"dependencies": {"nanobind": "==3.0.1", "scikit-build-core": ">=0.11,<1"}}
        },
    }
    assert len(pins.check(pyproject)) == 1  # the range of scikit-build-core may be narrower


def test_every_pin_of_the_repository_is_read() -> None:
    collected = deps_sources.collect()
    kinds = {pin.kind for pin in collected}
    assert kinds == set(deps_sources.Kind)
    rosinstall = [
        pin
        for pin in collected
        if pin.kind in (deps_sources.Kind.SOURCE_TAG, deps_sources.Kind.SOURCE_COMMIT)
    ]
    assert {"tesseract", "coal", "trajopt", "descartes_light"} <= {pin.name for pin in rosinstall}
    for pin in collected:
        path, number = pin.where.rsplit(":", 1)
        assert (
            pin.current in (REPO / path).read_text().splitlines()[int(number) - 1] or pin.specifier
        )


@pytest.mark.parametrize(
    ("tags", "like", "stable", "prerelease"),
    [
        (("ubuntu-14.04", "v3.0.4", "v3.0.3", "v3.1.0rc1"), "", "v3.0.4", "v3.1.0rc1"),
        (("0.8.6-1", "0.35.0", "0.34.2"), "", "0.35.0", None),
        (("cpack-v0.9.2", "v0.19.4"), "cpack-v0.9.2", "cpack-v0.9.2", None),
        (("2026.10.16", "2026.09.17"), "2026.09.17", "2026.10.16", None),
    ],
)
def test_a_release_tag_is_a_version_spelled_like_the_pin(
    monkeypatch: pytest.MonkeyPatch,
    tags: tuple[str, ...],
    like: str,
    stable: str,
    prerelease: str | None,
) -> None:
    monkeypatch.setattr(deps_latest, "tags", lambda repository: tags)
    assert deps_latest.release_tag("o/r", like=like) == deps_latest.Release(stable, prerelease)


@pytest.mark.parametrize(
    ("current", "newest", "expected"),
    [
        ("v5", "v6.1.0", "v6"),
        ("v6", "v6.4.0", None),
        ("v0.8.0", "v0.11.4", "v0.11.4"),
        ("release/v1", "v1.13.0", None),
    ],
)
def test_an_action_ref_keeps_its_spelling(
    monkeypatch: pytest.MonkeyPatch, current: str, newest: str, expected: str | None
) -> None:
    monkeypatch.setattr(deps_latest, "tags", lambda repository: (newest,))
    pin = deps_sources.Pin(deps_sources.Kind.ACTION, "o/r", current, "x.yml:1", "o/r")
    assert deps_upgrade._newest(pin) == expected


def test_a_lower_bound_that_admits_the_newest_release_is_not_behind(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(deps_latest, "pypi", lambda name: deps_latest.Release("1.2.0", None))
    pin = deps_sources.Pin(
        deps_sources.Kind.BUILD_REQUIRE,
        "scikit-build-core",
        "0.11",
        "pyproject.toml:3",
        specifier=">=0.11",
    )
    assert deps_outdated.build_row(pin).status == deps_outdated.OK
    exact = deps_sources.Pin(
        deps_sources.Kind.BUILD_REQUIRE,
        "nanobind",
        "3.0.1",
        "pyproject.toml:4",
        specifier="==3.0.1",
    )
    assert deps_outdated.build_row(exact).status == deps_outdated.BEHIND
