"""The browser and RViz must show the same low-level program."""

import sys
from pathlib import Path
from unittest.mock import Mock

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "scripts/demos"))

import manifest  # noqa: E402
import players  # noqa: E402
import record  # noqa: E402
from lock import read_lock  # noqa: E402
from lowlevel_scenes import load_low_level  # noqa: E402


def test_low_level_cards_run_the_real_modules_and_link_to_their_sources() -> None:
    entries = [e for e in manifest.load_manifest() if e.lowlevel]
    assert entries
    cards = players.cards(entries, read_lock(), {})
    for entry in entries:
        card = cards[entry.module + ".md"]
        assert f"python -m tesseract_robotics.examples.lowlevel.{entry.module}" in card
        assert f"/lowlevel/{entry.module}.py)" in card
        assert f"(low-level.md#{entry.anchor})" in card
        assert record.select(entries, [entry.module]) == [entry]
        assert (
            record.input_sources(entry.module)[0].relative_to(record.EXAMPLES_DIR)
            == entry.source_path
        )


def test_descartes_draws_the_trajectory_it_plays() -> None:
    scene = load_low_level("descartes_raster_c_api")
    viewer = Mock()
    for decorate in scene.decorations:
        decorate(viewer)

    viewer.plot_trajectory.assert_called_once()
    path, group = viewer.plot_trajectory.call_args.args
    assert path is scene.phases[0].trajectory
    assert group.tcp_frame == "tool0"
