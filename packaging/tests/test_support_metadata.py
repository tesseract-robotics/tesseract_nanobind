"""Exercise the build backend's metadata resolver without compiling C++."""

from email.parser import BytesParser
from pathlib import Path

import pytest
from scikit_build_core.build import prepare_metadata_for_build_wheel

ROOT = Path(__file__).resolve().parents[2]


@pytest.mark.parametrize("version", ["0.36.0.7", "0.36.0.8.dev12"])
def test_support_extra_matches_resolved_binding_version(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path, version: str
) -> None:
    monkeypatch.chdir(ROOT)
    monkeypatch.setenv("SETUPTOOLS_SCM_PRETEND_VERSION_FOR_TESSERACT_ROBOTICS_NANOBIND", version)
    dist_info = tmp_path / prepare_metadata_for_build_wheel(str(tmp_path))
    metadata = BytesParser().parsebytes((dist_info / "METADATA").read_bytes())
    assert metadata["Version"] == version
    assert f"tesseract-robotics-nanobind-support=={version}" in metadata.get_all(
        "Requires-Dist", []
    )
    assert "support" not in metadata.get_all("Provides-Extra", [])
