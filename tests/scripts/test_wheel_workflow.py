"""A slow native build must only delay consumers of its artifacts."""

from pathlib import Path

import yaml

WORKFLOW = Path(__file__).resolve().parents[2] / ".github/workflows/wheels.yml"
JOBS = yaml.safe_load(WORKFLOW.read_text(encoding="utf-8"))["jobs"]


def test_clean_wheel_suites_need_only_their_artifact_producers() -> None:
    # Linux x64 supplies the single support wheel used on all four runners.
    expected = {
        "linux-x64": {"build-ubuntu"},
        "linux-arm64": {"build-ubuntu", "build-ubuntu-arm64"},
        "win-x64": {"build-ubuntu", "build-win"},
        "macos-arm64": {"build-ubuntu", "build-macos"},
    }
    suites = {name: job for name, job in JOBS.items() if name.startswith("test-artifacts")}
    assert len(suites) == len(expected)
    for name, job in suites.items():
        platform = job["env"]["WHEEL_PLATFORM"]
        assert set(job["needs"]) == expected.pop(platform)
        assert name in JOBS["publish"]["needs"]
        assert any(
            step.get("uses", "").endswith("/test_python_ver")
            and step["with"]["python_version"] == "3.12"
            for step in job["steps"]
        )
    assert not expected
