"""Verify the scene messages a browser consumes, including the cutting events."""

import sys
from pathlib import Path

import pytest

from tests.viewer.test_recording import TIME_ATOL_S, _decode

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "scripts/demos"))

import manifest  # noqa: E402
import record  # noqa: E402
from pipe_cut import FramesPerSecond  # noqa: E402

from tesseract_robotics.examples.pipe_cut_example import build_cell, plan  # noqa: E402

MODULE = "pipe_cut_example"
# Deliberately coarser than the 0.30 s pulse. Events must survive between frames.
SAMPLE_HZ = FramesPerSecond(2.0)


def test_recording_uses_a_single_clock_for_beam_chuck_and_removal() -> None:
    (entry,) = record.select(manifest.load_manifest(), [MODULE])
    assert entry.page == "examples/tcp-path.md"
    env = build_cell()
    path, cuts = plan(env)
    data = record.CUSTOM_RECORDINGS[MODULE](SAMPLE_HZ)
    movie = _decode(data)
    assert movie["durationSeconds"] == pytest.approx(path.duration_s, abs=TIME_ATOL_S)
    events = movie["messages"]
    visibility = [
        (at, msg["name"], msg["visible"])
        for at, msg in events
        if msg["type"] == "SetSceneNodeVisibilityMessage"
    ]
    for i, cut in enumerate(cuts):
        for index, on in ((cut.pierce, True), (cut.off, False), (cut.lead, True), (cut.end, False)):
            when = pytest.approx(path.times_s[index], abs=TIME_ATOL_S)
            assert (when, "/links/focus/beam", on) in visibility
        when = pytest.approx(path.times_s[cut.end], abs=TIME_ATOL_S)
        assert (when, f"/links/pipe/slug{i}", False) in visibility
    assert any(msg.get("name") == "/links/pipe/trace" and at > 0 for at, msg in events)
    rotations = {
        tuple(msg["wxyz"])
        for _, msg in events
        if msg["type"] == "SetOrientationMessage" and msg["name"] == "/links/pipe"
    }
    assert len(rotations) > 1
