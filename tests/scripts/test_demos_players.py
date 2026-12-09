"""Player snippets: players only for what a person reviewed, and each on its example's page."""

import dataclasses
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "scripts/demos"))

import lock  # noqa: E402
import manifest  # noqa: E402
import players  # noqa: E402

CAMERA = manifest.Camera((1.0, 2.0, 3.0), (0.0, 0.0, 0.0), 0.6)
SHOWN = manifest.Entry(
    "shown",
    "examples/p.md",
    "Shown",
    "It plays.",
    manifest.Status.PUBLISHED,
    None,
    CAMERA,
    None,
    anchor="it-plays",
)
IN_REVIEW = manifest.Entry(
    "in_review", "examples/p.md", "In review", "B.", manifest.Status.EXCLUDED, "Wait.", CAMERA, None
)
LEFT_OUT = manifest.Entry(
    "left_out", "examples/p.md", "Left out", "B.", manifest.Status.EXCLUDED, "Wrong.", None, None
)
HERO = manifest.Entry(
    players.HERO_MODULE,
    "examples/p.md",
    "Hero",
    "B.",
    manifest.Status.PUBLISHED,
    None,
    CAMERA,
    None,
)
ENTRIES = [SHOWN, IN_REVIEW, LEFT_OUT, HERO]
RECORDED = (SHOWN.module, IN_REVIEW.module, HERO.module)
LOCK = lock.DemoLock.build(
    "1.1.1",
    "client",
    {
        module: lock.RecordingLock(lock.BuildIdentity("0.35", "1.1.1", "abc"), "d", 2_000_000)
        for module in RECORDED
    },
    dict.fromkeys(RECORDED, "p"),
)


def test_a_published_entry_gets_a_click_to_load_player_with_its_identity():
    text = players.snippets(ENTRIES, LOCK)["shown.html"]
    assert 'data-src="../../demos/client/index.html?playbackPath=../recordings/shown.viser' in text
    assert "0.35" in text
    # A dependency: the lock states its version, readers need not.
    assert "viser 1.1.1" not in text
    assert "<iframe" not in text


def test_a_player_shows_its_poster_image_until_clicked():
    text = players.snippets(ENTRIES, LOCK)["shown.html"]
    # Source-relative: the docs builder rewrites an <img src> for the page's URL, unlike data-src.
    assert '<img src="../demos/posters/shown.png"' in text
    assert 'loading="lazy"' in text


def test_the_hero_resolves_from_the_site_root():
    text = players.snippets(ENTRIES, LOCK)[players.HERO_SNIPPET]
    assert 'data-src="demos/client/index.html?' in text
    assert f'<img src="demos/posters/{players.HERO_MODULE}.png"' in text


def test_an_excluded_entry_has_an_empty_snippet():
    snippets = players.snippets(ENTRIES, LOCK)
    assert snippets["in_review.html"] == ""
    assert snippets["left_out.html"] == ""


def test_an_unpublished_hero_has_an_empty_snippet():
    hero = manifest.Entry(
        players.HERO_MODULE, "p.md", "H", "B.", manifest.Status.EXCLUDED, "Wait.", CAMERA, None
    )
    assert players.snippets([hero], LOCK)[players.HERO_SNIPPET] == ""


def test_a_preview_gives_a_player_to_what_is_recorded_and_awaiting_review():
    snippets = players.snippets(ENTRIES, LOCK, preview=True)
    assert "recordings/in_review.viser" in snippets["in_review.html"]
    assert snippets["left_out.html"] == ""


def test_a_published_entry_without_a_recording_gets_no_player_and_a_warning(capsys):
    empty = lock.DemoLock.build("1.1.1", "client", {}, {})
    assert players.snippets(ENTRIES, empty)["shown.html"] == ""
    assert "::warning::" in capsys.readouterr().out


def test_a_recording_that_was_not_fetched_gets_no_player(capsys):
    snippets = players.snippets(
        ENTRIES, LOCK, present=lambda path: path != "recordings/shown.viser"
    )
    assert snippets["shown.html"] == ""
    assert "recordings/shown.viser" in capsys.readouterr().out


def test_a_published_entry_without_a_poster_plays_without_one(capsys):
    no_poster = lock.DemoLock.build("1.1.1", "client", LOCK.recordings, {})
    text = players.snippets(ENTRIES, no_poster)["shown.html"]
    assert "data-src=" in text
    assert "<img" not in text
    assert "::warning::" in capsys.readouterr().out


def test_a_poster_that_was_not_fetched_is_left_out():
    text = players.snippets(ENTRIES, LOCK, present=lambda path: not path.startswith("posters/"))[
        "shown.html"
    ]
    assert "data-src=" in text
    assert "<img" not in text


SCRIPTS = {"shown": "tesseract_shown", "in_review": "tesseract_in_review"}
SHOWN_CARD = (
    "-   [![Shown demo, opening frame](../demos/posters/shown.png)](p.md#it-plays)\n"
    "\n"
    "    **[Shown](p.md#it-plays)** · [source](https://github.com/tesseract-robotics/"
    "tesseract_nanobind/blob/main/src/tesseract_robotics/examples/shown.py)\n"
    "\n"
    "    It plays.\n"
    "\n"
    "    `tesseract_shown`\n"
)


def test_a_gallery_card_shows_its_poster_linked_to_its_section():
    assert players.cards([SHOWN], LOCK, SCRIPTS)["shown.md"] == SHOWN_CARD


def test_a_card_links_a_page_outside_the_gallery_from_the_gallery():
    elsewhere = dataclasses.replace(SHOWN, page="user-guide/v.md", anchor="x")
    assert "](../user-guide/v.md#x)" in players.cards([elsewhere], LOCK, SCRIPTS)["shown.md"]


def test_a_card_whose_poster_is_not_locked_references_no_poster(capsys):
    no_poster = lock.DemoLock.build("1.1.1", "client", LOCK.recordings, {})
    text = players.cards([SHOWN], no_poster, SCRIPTS)["shown.md"]
    assert "posters/" not in text
    assert text == SHOWN_CARD.split("\n", 2)[2].replace("    **[Shown]", "-   **[Shown]", 1)
    assert "posters/shown.png" in capsys.readouterr().out


def test_a_card_whose_poster_was_not_fetched_references_no_poster():
    text = players.cards(
        [SHOWN], LOCK, SCRIPTS, present=lambda path: not path.startswith("posters/")
    )["shown.md"]
    assert "posters/" not in text
    assert text.startswith("-   **[Shown](p.md#it-plays)**")


def test_a_card_does_not_need_the_recording():
    text = players.cards([SHOWN], LOCK, SCRIPTS, present=lambda path: path.startswith("posters/"))
    assert text["shown.md"] == SHOWN_CARD


def test_an_unpublished_entry_has_an_empty_card():
    assert players.cards([IN_REVIEW], LOCK, SCRIPTS)["in_review.md"] == ""


def test_a_published_entry_without_a_console_script_fails():
    with pytest.raises(players.MissingConsoleScriptError, match="shown"):
        players.cards([SHOWN], LOCK, {})


def test_every_example_module_has_its_console_script():
    scripts = players.console_scripts()
    assert scripts["car_seat_example"] == "tesseract_car_seat_example"
    assert scripts["tesseract_material_mesh_viewer"] == "tesseract_material_mesh_viewer"


def _page_text(page: str) -> str:
    return (REPO / "docs" / page).read_text("utf-8")


def test_a_published_entry_is_included_once_on_its_page():
    for entry in manifest.load_manifest():
        if entry.status is manifest.Status.PUBLISHED:
            assert players.included_modules(_page_text(entry.page)).count(entry.module) == 1


def test_a_page_only_includes_players_the_manifest_places_there():
    entries = {entry.module: entry for entry in manifest.load_manifest()}
    for path in (REPO / "docs").rglob("*.md"):
        if path == REPO / "docs/index.md":
            continue
        page = path.relative_to(REPO / "docs").as_posix()
        for module in players.included_modules(path.read_text("utf-8")):
            assert entries[module].page == page


def test_the_first_content_on_the_docs_home_is_the_hero():
    lines = [line for line in _page_text("index.md").splitlines() if line.strip()]
    assert lines[0].startswith("# ")
    assert lines[1] == f'--8<-- "docs/demos/players/{players.HERO_SNIPPET}"'


def test_a_static_player_offers_to_open_not_to_play():
    still = manifest.Entry(
        SHOWN.module, SHOWN.page, "Still", "B.", SHOWN.status, None, CAMERA, None, static=True
    )
    text = players.snippets([still], LOCK)["shown.html"]
    assert ">Open Still (" in text
    assert "Play" not in text


@pytest.mark.parametrize(
    ("size_bytes", "text"),
    [(2_000_000, "2.0 MB"), (100_000, "0.1 MB"), (22_000, "under 0.1 MB")],
)
def test_the_download_size_never_reads_zero(size_bytes, text):
    assert players.size_text(size_bytes) == text
