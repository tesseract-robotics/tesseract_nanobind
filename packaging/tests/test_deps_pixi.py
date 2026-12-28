"""Exercise the dependency report with a real Pixi solve and a local conda channel."""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path
from zipfile import ZipFile

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
import deps_outdated  # noqa: E402
import deps_sources  # noqa: E402


def _write_index(
    channel: Path,
    *versions: str,
    additional: tuple[tuple[str, str, tuple[str, ...]], ...] = (),
) -> None:
    packages = {}
    examples = (("example-package", version, ()) for version in versions)
    for name, version, depends in [("python", "3.12.16", ()), *examples, *additional]:
        packages[f"{name}-{version}-0.tar.bz2"] = {
            "name": name,
            "version": version,
            "build": "0",
            "build_number": 0,
            "subdir": "linux-64",
            "depends": depends,
        }
    for subdir in ("linux-64", "noarch"):
        directory = channel / subdir
        directory.mkdir(parents=True, exist_ok=True)
        (directory / "repodata.json").write_text(
            json.dumps(
                {
                    "info": {"subdir": subdir},
                    "packages": packages if subdir == "linux-64" else {},
                    "packages.conda": {},
                }
            )
        )


@pytest.fixture
def workspace(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    channel = tmp_path / "channel"
    _write_index(channel, "1.0.0")
    manifest = tmp_path / "pyproject.toml"
    manifest.write_text(
        '[tool.pixi.workspace]\nname = "deps-test"\n'
        f'channels = ["{channel.as_uri()}"]\nplatforms = ["linux-64"]\n'
        '[tool.pixi.dependencies]\nexample-package = "*"\n'
    )
    subprocess.run(["pixi", "lock", "--manifest-path", str(manifest)], check=True)
    pixi_rows = deps_outdated.pixi_rows
    monkeypatch.setattr(deps_outdated, "pixi_rows", lambda: pixi_rows(tmp_path))
    monkeypatch.setattr(deps_sources, "collect", lambda: [])
    return tmp_path


@pytest.mark.parametrize(
    ("versions", "status", "latest", "local_exit"),
    [
        ((), "current", "", 0),
        (("1.1.0",), "behind", "1.1.0", 1),
        (("1.2.0rc1",), "pre", "1.2.0rc1", 0),
        (("1.1.0", "1.2.0rc1"), "behind", "1.1.0", 1),
        (("1.1.0", "1.2.0rc1", "1.2.0rc2"), "behind", "1.1.0", 1),
    ],
)
def test_available_releases(
    workspace: Path,
    capsys: pytest.CaptureFixture[str],
    versions: tuple[str, ...],
    status: str,
    latest: str,
    local_exit: int,
) -> None:
    _write_index(workspace / "channel", "1.0.0", *versions)
    original = (workspace / "pyproject.toml").read_bytes()
    locked = (workspace / "pixi.lock").read_bytes()
    assert deps_outdated.main([]) == local_exit
    local = capsys.readouterr()
    assert deps_outdated.main(["--advisory"]) == 0
    advisory = capsys.readouterr()
    if status == "current":
        assert "| pixi |" not in advisory.out
    else:
        assert f"| {status} | pixi | example-package | 1.0.0 | {latest}" in advisory.out
    assert advisory.out == local.out
    assert advisory.err.count("::warning") == local_exit
    assert (workspace / "pyproject.toml").read_bytes() == original
    assert (workspace / "pixi.lock").read_bytes() == locked


def test_stable_release_must_satisfy_the_solver(
    workspace: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    _write_index(
        workspace / "channel",
        "1.0.0",
        "1.1.0",
        "1.2.0rc1",
        additional=(("example-package", "1.1.1", ("unavailable-package",)),),
    )
    assert deps_outdated.main([]) == 1
    assert "| behind | pixi | example-package | 1.0.0 | 1.1.0 |" in capsys.readouterr().out


def test_stable_probe_solve_failure_is_visible(
    workspace: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    # The channel dropped the locked version and has only the excluded RC.
    _write_index(workspace / "channel", "1.2.0rc1")
    assert deps_outdated.main(["--advisory"]) == 2
    result = capsys.readouterr()
    assert "PixiUpgradeError" in result.err
    assert "1.2.0rc1" in result.err
    assert "::warning" not in result.err


@pytest.mark.parametrize("lookup_failure", [False, True])
def test_solve_or_lookup_error(
    workspace: Path,
    capsys: pytest.CaptureFixture[str],
    lookup_failure: bool,
) -> None:
    _write_index(workspace / "channel")
    if lookup_failure:
        (workspace / "channel" / "linux-64" / "repodata.json").write_text("invalid JSON")
    for args in ([], ["--advisory"]):
        assert deps_outdated.main(args) == 2
        output = capsys.readouterr()
        assert "PixiUpgradeError" in output.err
        assert "::warning" not in output.err
        assert output.out == ""


def test_conda_upgrade_accepts_lettered_versions(
    workspace: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    _write_index(workspace / "channel", "1.0.0", "1.1.1w")
    assert deps_outdated.main(["--advisory"]) == 0
    result = capsys.readouterr()
    assert "| behind | pixi | example-package | 1.0.0 | 1.1.1w |" in result.out
    assert result.err.count("::warning") == 1


@pytest.mark.parametrize(
    ("before", "after", "status"),
    [("1.1.1v", "1.1.1w", "behind"), ("1.1.1w", "1.1.1v", "info"), ("1.1.1", "1.1.1v", "info")],
)
def test_conda_suffix_order(
    workspace: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
    before: str,
    after: str,
    status: str,
) -> None:
    # The locked build need no longer be on the channel. The proposal must be.
    _write_index(workspace / "channel", after)
    move = deps_outdated._PixiMove(before, after, (workspace / "channel").as_uri())
    report = {("default", "linux-64", "conda", "example-package"): move}
    monkeypatch.setattr(deps_outdated, "_pixi_changes", lambda *_args: report)
    assert deps_outdated.main(["--advisory"]) == 0
    result = capsys.readouterr()
    assert f"| {status} | pixi | example-package | {before} | {after} |" in result.out
    assert result.err.count("::warning") == (status == "behind")


def test_inconsistent_conda_metadata_is_an_explicit_failure(
    workspace: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    move = deps_outdated._PixiMove("1.0.0", "1.1.1w", (workspace / "channel").as_uri())
    report = {("default", "linux-64", "conda", "example-package"): move}
    monkeypatch.setattr(deps_outdated, "_pixi_changes", lambda *_args: report)
    assert deps_outdated.main(["--advisory"]) == 2
    result = capsys.readouterr()
    assert not result.out and "::warning" not in result.err
    assert "example-package" in result.err and "1.1.1w" in result.err


def test_non_pep440_pypi_version_is_an_explicit_failure(
    workspace: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    move = deps_outdated._PixiMove("1.0.0", "1.1.1w", None)
    report = {("default", "linux-64", "pypi", "example-package"): move}
    monkeypatch.setattr(deps_outdated, "_pixi_changes", lambda *_args: report)
    assert deps_outdated.main(["--advisory"]) == 2
    error = capsys.readouterr()
    assert not error.out and "::warning" not in error.err
    assert "example-package" in error.err and "1.1.1w" in error.err


def _extend_manifest(workspace: Path, addition: str) -> None:
    manifest = workspace / "pyproject.toml"
    manifest.write_text(manifest.read_text() + addition)
    subprocess.run(["pixi", "lock", "--manifest-path", str(manifest)], check=True)


def test_conda_comparisons_follow_the_proposal_channel(
    workspace: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    # Neither the initial RC nor its stable alternative exists on the default channel.
    other = workspace / "other"
    _write_index(other, "1.0.0")
    _extend_manifest(
        workspace,
        f'[tool.pixi.feature.next]\nchannels = ["{other.as_uri()}"]\n'
        '[tool.pixi.feature.next.dependencies]\nexample-package = "*"\n'
        '[tool.pixi.environments]\nnext = {features = ["next"], no-default-feature = true}\n',
    )
    _write_index(other, "1.0.0", "1.1.1w", "1.2rc1")
    assert deps_outdated.main([]) == 1
    result = capsys.readouterr()
    assert "| behind | pixi | example-package | 1.0.0 | 1.1.1w |" in result.out
    assert "next/linux-64" in result.out and "default/linux-64" not in result.out


@pytest.mark.parametrize(
    ("versions", "status", "latest"),
    [
        (("2.0rc1.post1",), "pre", "2.0rc1.post1"),
        (("1.1.0", "2.0rc1.post1"), "behind", "1.1.0"),
        (("2.0.post1",), "behind", "2.0.post1"),
        (("1.1.1a",), "behind", "1.1.1a"),
    ],
)
def test_conda_prerelease_posts_and_patch_letters(
    workspace: Path,
    capsys: pytest.CaptureFixture[str],
    versions: tuple[str, ...],
    status: str,
    latest: str,
) -> None:
    _write_index(workspace / "channel", "1.0.0", *versions)
    assert deps_outdated.main([]) == int(status == "behind")
    local = capsys.readouterr()
    assert f"| {status} | pixi | example-package | 1.0.0 | {latest} |" in local.out
    assert deps_outdated.main(["--advisory"]) == 0
    result = capsys.readouterr()
    assert result.out == local.out
    assert result.err.count("::warning") == (status == "behind")


def test_table_dependency_identifies_its_location(
    workspace: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    manifest = workspace / "pyproject.toml"
    manifest.write_text(manifest.read_text().replace('= "*"', '= { version = "*" }'))
    _write_index(workspace / "channel", "1.0.0", "1.1.0")
    assert deps_outdated.main([]) == 1
    result = capsys.readouterr()
    assert "pyproject.toml [tool.pixi.dependencies] (default/linux-64, conda)" in result.out


@pytest.mark.parametrize("other", ["environment", "platform"])
def test_stable_probe_preserves_an_independent_required_prerelease(
    workspace: Path, capsys: pytest.CaptureFixture[str], other: str
) -> None:
    channel = workspace / "channel"
    manifest = workspace / "pyproject.toml"
    required = (("needs-rc", "1", ("example-package ==2.0rc1",)),)
    if other == "environment":
        _write_index(channel, "1.0.0", "2.0rc1", additional=required)
        addition = (
            '[tool.pixi.feature.next.dependencies]\nneeds-rc = "*"\n'
            '[tool.pixi.environments]\nnext = {features = ["next"], no-default-feature = true}\n'
        )
    else:
        _write_index(channel, "2.0rc1", additional=required)
        sibling = channel / "linux-aarch64"
        sibling.mkdir()
        index = (channel / "linux-64" / "repodata.json").read_text()
        (sibling / "repodata.json").write_text(index.replace("linux-64", "linux-aarch64"))
        _write_index(channel, "1.0.0")
        platforms = manifest.read_text().replace('["linux-64"]', '["linux-64", "linux-aarch64"]')
        manifest.write_text(platforms)
        addition = '[tool.pixi.target.linux-aarch64.dependencies]\nneeds-rc = "*"\n'
    _extend_manifest(workspace, addition)
    _write_index(channel, "1.0.0", "1.1.0", "2.0rc1", additional=required)
    locked = (workspace / "pixi.lock").read_bytes()
    original = manifest.read_bytes()
    assert deps_outdated.main(["--advisory"]) == 0
    result = capsys.readouterr()
    assert "| behind | pixi | example-package | 1.0.0 | 1.1.0 |" in result.out
    assert "default/linux-64" in result.out
    assert "1 behind, 0 with a newer pre-release only" in result.out
    assert result.err.count("::warning") == 1
    assert manifest.read_bytes() == original
    assert (workspace / "pixi.lock").read_bytes() == locked


def test_two_environments_keep_their_own_version_pair_and_status(
    workspace: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    channel = workspace / "channel"
    limits = (
        ("old-line", "1", ("example-package <2",)),
        ("new-line", "1", ("example-package >=2",)),
    )
    _write_index(channel, "1.0.0", "2.0.0", additional=limits)
    _extend_manifest(
        workspace,
        'old-line = "*"\n'
        '[tool.pixi.feature.next.dependencies]\nexample-package = "*"\nnew-line = "*"\n'
        '[tool.pixi.environments]\nnext = {features = ["next"], no-default-feature = true}\n',
    )
    _write_index(channel, "1.0.0", "2.0.0", "1.1.0", "2.1.0rc1", additional=limits)
    assert deps_outdated.main(["--advisory"]) == 0
    result = capsys.readouterr()
    assert result.err.count("::warning") == 1
    assert "| behind | pixi | example-package | 1.0.0 | 1.1.0 |" in result.out
    assert "| pre | pixi | example-package | 2.0.0 | 2.1.0rc1 |" in result.out
    assert "default/linux-64" in result.out and "next/linux-64" in result.out
    assert "1 behind, 1 with a newer pre-release only" in result.out


def test_only_the_final_joint_solve_can_supply_stable_versions(
    workspace: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    channel = workspace / "channel"
    _write_index(channel, "1.0.0", additional=(("helper", "1.0.0", ()),))
    _extend_manifest(workspace, 'helper = "*"\n')
    # The first stable candidate still needs a helper RC. Excluding that RC
    # invalidates the apparent stable upgrade on the next solve.
    _write_index(
        channel,
        "1.0.0",
        "1.2.0rc1",
        additional=(
            ("example-package", "1.1.0", ("helper >=1.2.0rc1",)),
            ("helper", "1.0.0", ()),
            ("helper", "1.1.0", ()),
            ("helper", "1.2.0rc1", ()),
            ("helper", "1.2.0rc2", ()),
        ),
    )
    assert deps_outdated.main(["--advisory"]) == 0
    result = capsys.readouterr()
    assert "| pre | pixi | example-package | 1.0.0 | 1.2.0rc1 |" in result.out
    assert "| behind | pixi | helper | 1.0.0 | 1.1.0 |" in result.out
    assert "1 behind, 1 with a newer pre-release only" in result.out


def test_pypi_candidate_uses_the_configured_wheel_directory(tmp_path: Path) -> None:
    channel = tmp_path / "channel"
    _write_index(channel)
    wheels = tmp_path / "wheels"
    wheels.mkdir()

    def publish(version: str) -> None:
        stem = f"widget_demo-{version}"
        with ZipFile(wheels / f"{stem}-py3-none-any.whl", "w") as archive:
            archive.writestr(
                f"{stem}.dist-info/METADATA",
                f"Metadata-Version: 2.1\nName: widget-demo\nVersion: {version}\n",
            )
            archive.writestr(
                f"{stem}.dist-info/WHEEL",
                "Wheel-Version: 1.0\nRoot-Is-Purelib: true\nTag: py3-none-any\n",
            )
            archive.writestr(f"{stem}.dist-info/RECORD", "")

    publish("1.0.0")
    manifest = tmp_path / "pyproject.toml"
    manifest.write_text(
        '[tool.pixi.workspace]\nname = "local-wheels"\n'
        f'channels = ["{channel.as_uri()}"]\nplatforms = ["linux-64"]\n'
        '[tool.pixi.pypi-options]\nprerelease-mode = "allow"\n'
        f'index-url = "{wheels.as_uri()}"\nfind-links = [{{ path = "{wheels.as_posix()}" }}]\n'
        '[tool.pixi.dependencies]\npython = "3.12.*"\n'
        '[tool.pixi.pypi-dependencies]\nwidget-demo = "*"\n'
    )
    subprocess.run(["pixi", "lock", "--manifest-path", str(manifest)], check=True)
    publish("1.1.0")
    publish("1.2.0rc1")
    (row,) = deps_outdated.pixi_rows(tmp_path)
    assert (row.current, row.latest, row.status) == ("1.0.0", "1.1.0", "behind")
    assert "tool.pixi.pypi-dependencies" in row.where


@pytest.mark.parametrize("release", ["1.0", "1.1rc1"])
def test_stable_probe_cannot_introduce_a_different_upgrade(
    workspace: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
    release: str,
) -> None:
    # Pixi 0.87 can report different moves under --no-install and --dry-run.
    # An RC that changed between the two cannot support a stable comparison.
    def report(args: list[str], **_kwargs: object) -> subprocess.CompletedProcess[str]:
        version = release if "--dry-run" in args else "2.0"
        entry = {
            "type": "pypi",
            "name": "example-package",
            "explicit": True,
            "before": {"version": "1.0"},
            "after": {"version": version},
        }
        entries = [] if version == "1.0" else [entry]
        payload = {"environment": {"default": {"linux-64": entries}}}
        return subprocess.CompletedProcess(args, 0, json.dumps(payload))

    monkeypatch.setattr(subprocess, "run", report)
    assert deps_outdated.main(["--advisory"]) == (0 if release == "1.0" else 2)
    output = capsys.readouterr()
    assert "::warning" not in output.err
    assert "2.0" not in output.out
