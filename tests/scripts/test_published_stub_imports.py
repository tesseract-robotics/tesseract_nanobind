"""A generated public import can also arrive via a re-exported private module."""

from pathlib import Path


def test_collision_has_one_public_common_import() -> None:
    package = Path(__file__).resolve().parents[2] / "src" / "tesseract_robotics"
    lines = (package / "collision.pyi").read_text().splitlines()
    assert lines.count("import tesseract_robotics.common") == 1
