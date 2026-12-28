"""Exercise the runnable catalogue and both kinds of low-level trajectory."""

from pathlib import Path

import numpy as np
from scenes import SCENES

from gallery.playback import Seconds, Timeline
from gallery.scene import EXAMPLES, load_scene
from gallery.view import config


def test_catalog_covers_every_gallery_and_low_level_view(tmp_path: Path) -> None:
    assert {view.module for view in EXAMPLES.values()} >= set(SCENES)
    assert "pick_and_place_c_api" in EXAMPLES
    assert "tesseract_planning_lowlevel_trajopt_ifopt" in EXAMPLES
    for view in EXAMPLES.values():
        assert config(view, tmp_path).is_file()


def test_low_level_pick_reconstructs_the_original_attachment() -> None:
    demo = Timeline.build(load_scene("pick_and_place_c_api"))
    grasp = demo.phases[1].start

    def box(at: Seconds) -> np.ndarray:
        return demo.state_at(at).link_transforms["box"].matrix

    np.testing.assert_array_equal(box(Seconds(0)), box(Seconds(grasp / 2)))
    assert not np.allclose(box(Seconds(0)), box(demo.duration))


def test_descartes_has_an_explicit_display_clock() -> None:
    demo = Timeline.build(load_scene("descartes_raster_c_api"))
    assert demo.duration > 0
    assert not np.array_equal(demo.phases[0].path.positions[0], demo.phases[0].path.positions[1])
