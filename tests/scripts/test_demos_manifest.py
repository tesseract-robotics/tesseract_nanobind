"""The demo manifest covers every viewer example, and its entries obey their rules."""

import re
import sys
import unicodedata
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
EXAMPLES_DIR = REPO / "src/tesseract_robotics/examples"
sys.path.insert(0, str(REPO / "scripts/demos"))

import manifest  # noqa: E402

# The 22 standard viewers, the pipe cutter's CutViewer and 12 low-level programs.
# A new viewer must land in the manifest and raise this count deliberately.
VIEWER_EXAMPLE_COUNT = 35


HERO_QUERY = (
    "playbackPath=../recordings/car_seat_example.viser&darkMode&hideViserLogo"
    "&initialCameraPosition=-3.16,6.85,4.77&initialCameraLookAt=0.81,-0.04,0.55"
    "&initialCameraUp=0,0,1&initialCameraFov=0.6109"
)
CAMERA = {"position": [1.0, 2.0, 3.0], "look_at": [0.0, 0.0, 0.0], "fov_rad": 0.6}
PUBLISHED = {
    "module": "m",
    "page": "examples/planning.md",
    "title": "T",
    "blurb": "B",
    "status": "published",
    "camera": CAMERA,
    "anchor": "a",
}
EXCLUDED = {
    "module": "m",
    "page": "p.md",
    "title": "T",
    "blurb": "B",
    "status": "excluded",
    "reason": "R",
}


def test_every_viewer_example_has_exactly_one_entry():
    examples = manifest.viewer_examples(EXAMPLES_DIR)
    assert len(examples) == VIEWER_EXAMPLE_COUNT
    assert {entry.module for entry in manifest.load_manifest()} == examples


def test_each_low_level_viewer_has_its_own_recording_and_source():
    entries = [e for e in manifest.load_manifest() if e.lowlevel]
    assert len(entries) == 12
    assert {e.module for e in entries} == manifest.viewer_examples(EXAMPLES_DIR / "lowlevel")
    for entry in entries:
        assert entry.status is manifest.Status.PUBLISHED
        assert entry.page == "examples/low-level.md"
        assert (EXAMPLES_DIR / entry.source_path).is_file()


def test_every_entry_names_a_docs_page_that_exists():
    for entry in manifest.load_manifest():
        assert (REPO / "docs" / entry.page).is_file(), entry.module


_FENCE = re.compile(r"^\s*(```|~~~)")
_HEADING = re.compile(r"^\s{0,4}#{1,6}\s+(?P<text>.+?)\s*#*\s*$")
_LINK = re.compile(r"\[([^\]]*)\]\([^)]*\)")


def _slugify(text: str) -> str:
    """`markdown.extensions.toc.slugify`, the rule `mkdocs.yml`'s `toc` uses (no `slugify` set).

    Copied: `markdown` is a docs-env dependency, not a test one. The heading's inline markup is
    stripped first, as toc does after rendering: code-span backticks and link targets.
    """
    text = _LINK.sub(r"\1", text).replace("`", "")
    text = unicodedata.normalize("NFKD", text).encode("ascii", "ignore").decode("ascii")
    text = re.sub(r"[^\w\s-]", "", text).strip().lower()
    return re.sub(r"[-\s]+", "-", text)


def _heading_slugs(page_text: str) -> set[str]:
    slugs, in_fence = set(), False
    for line in page_text.splitlines():
        if _FENCE.match(line):
            in_fence = not in_fence
        elif not in_fence and (heading := _HEADING.match(line)):
            slugs.add(_slugify(heading["text"]))
    return slugs


@pytest.mark.parametrize(
    ("heading", "slug"),
    [
        ("Descartes + TrajOpt chaining", "descartes-trajopt-chaining"),
        ("Point cloud → octree example", "point-cloud-octree-example"),
        ("9-DOF with external axis (puzzle piece)", "9-dof-with-external-axis-puzzle-piece"),
    ],
)
def test_the_slug_rule_matches_toc(heading, slug):
    assert _slugify(heading) == slug


def test_every_published_anchor_is_a_heading_on_its_page():
    wrong = [
        f"{entry.module}: #{entry.anchor} on {entry.page}"
        for entry in manifest.load_manifest()
        if entry.status is manifest.Status.PUBLISHED
        and entry.anchor not in _heading_slugs((REPO / "docs" / entry.page).read_text("utf-8"))
    ]
    assert wrong == []


def test_a_new_viewer_example_is_noticed(tmp_path):
    (tmp_path / "new_viewer.py").write_text("with TesseractViewer() as viewer:\n    pass\n")
    (tmp_path / "not_a_viewer.py").write_text("print('no')\n")
    assert manifest.viewer_examples(tmp_path) == {"new_viewer"}


def test_custom_viewers_are_discovered_at_the_call_site(tmp_path):
    (tmp_path / "laser.py").write_text("viewer = cell.CutViewer(port=0)\n")
    (tmp_path / "new.py").write_text("viewer = AnotherViewer()\n")
    (tmp_path / "helper.py").write_text(
        '"""Use TesseractViewer() to draw this."""\nclass CutViewer(TesseractViewer): ...\n'
    )
    assert manifest.viewer_examples(tmp_path) == {"laser", "new"}


def test_the_hero_keeps_its_chosen_camera():
    entries = {entry.module: entry for entry in manifest.load_manifest()}
    hero = entries["car_seat_example"]
    assert manifest.player_query(hero.module, hero.camera) == HERO_QUERY


def test_a_published_entry_needs_a_camera():
    raw = {key: value for key, value in PUBLISHED.items() if key != "camera"}
    with pytest.raises(manifest.ManifestEntryError, match="camera"):
        manifest.Entry.build(raw)


def test_a_published_entry_needs_the_anchor_its_gallery_card_links_to():
    raw = {key: value for key, value in PUBLISHED.items() if key != "anchor"}
    with pytest.raises(manifest.ManifestEntryError, match="anchor"):
        manifest.Entry.build(raw)


def test_a_published_entry_cannot_keep_a_reason_to_leave_it_out():
    with pytest.raises(manifest.ManifestEntryError, match="reason"):
        manifest.Entry.build({**PUBLISHED, "reason": "looks wrong"})


def test_an_excluded_entry_needs_a_reason():
    raw = {key: value for key, value in EXCLUDED.items() if key != "reason"}
    with pytest.raises(manifest.ManifestEntryError, match="reason"):
        manifest.Entry.build(raw)


def test_a_field_of_view_in_degrees_is_rejected():
    camera = {**CAMERA, "fov_rad": 35.0}
    with pytest.raises(manifest.ManifestEntryError, match="radians"):
        manifest.Entry.build({**PUBLISHED, "camera": camera})


def test_an_unknown_status_is_rejected():
    with pytest.raises(manifest.ManifestEntryError):
        manifest.Entry.build({**EXCLUDED, "status": "maybe"})


def test_repeated_entries_are_rejected(tmp_path):
    table = '[[example]]\nmodule="m"\npage="p.md"\ntitle="T"\nblurb="B"\nstatus="excluded"\nreason="R"\n'
    path = tmp_path / "manifest.toml"
    path.write_text(table + table)
    with pytest.raises(manifest.ManifestEntryError, match="repeat"):
        manifest.load_manifest(path)


def _raw_entry(**extra):
    return {
        "module": "m",
        "page": "p.md",
        "title": "T",
        "blurb": "B",
        "status": "excluded",
        "reason": "in review",
        **extra,
    }


def test_an_entry_is_animated_unless_it_says_static():
    assert manifest.Entry.build(_raw_entry()).static is False
    assert manifest.Entry.build(_raw_entry(static=True)).static is True
