"""Record the live pipe cutter, including the beam, moving workpiece and disappearing slugs."""

from typing import NewType

import numpy as np

from tesseract_robotics.examples.pipe_cut_example import build_cell, plan
from tesseract_robotics.examples.pipe_cut_viewer import CutViewer
from tesseract_robotics.viewer.errors import RecordingFpsError

FramesPerSecond = NewType("FramesPerSecond", float)


def record_pipe_cut(fps: FramesPerSecond) -> bytes:
    """Replay the example clock into the same scene stream as the standard viewer."""
    if not np.isfinite(fps) or fps <= 0:
        raise RecordingFpsError(f"Expected a finite positive frame rate, got {fps}")
    env = build_cell()
    path, cuts = plan(env)
    # A pulse, a dark dwell or a slug release can occur between video frames.
    # Include the exact transition times so even a coarse recording preserves them.
    events = [path.times_s[i] for cut in cuts for i in cut]
    samples = np.arange(0.0, path.duration_s, 1 / fps)
    times = np.union1d(samples, [*events, path.duration_s])
    viewer = CutViewer(port=0)
    with viewer:
        viewer.load(env, path, cuts, initial_view="Cell")
        stream = viewer.server.get_scene_serializer()
        try:
            previous = 0.0
            for t in times:
                now = float(t)
                stream.insert_sleep(now - previous)
                viewer.seek(now)
                previous = now
        finally:
            # Serializing also unregisters the recorder if a frame failed.
            data = stream.serialize()
        return data
