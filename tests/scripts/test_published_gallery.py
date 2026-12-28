"""Published demos must be reachable through the built gallery, including their posters."""

import sys
from pathlib import Path

import pytest

DEMOS = Path(__file__).resolve().parents[2] / "scripts/demos"
sys.path.insert(0, str(DEMOS))

import check_site  # noqa: E402
from manifest import Entry  # noqa: E402

LASER = Entry.build(
    {
        "module": "laser",
        "page": "examples/cutting.md",
        "anchor": "five-holes",
        "title": "Laser",
        "blurb": "Cut five holes.",
        "status": "published",
        "camera": {"position": [1, 0, 0], "look_at": [0, 0, 0], "fov_rad": 0.8},
    }
)
CARD = '<a href="cutting/#five-holes"><img src="../demos/posters/laser.png"></a>'
TITLE = '<h2 id="five-holes">Five holes</h2>'
PLAYER = (
    '<button class="demo-player" data-src="../../demos/client/index.html?'
    'playbackPath=../recordings/laser.viser">'
    '<img src="../../demos/posters/laser.png"></button>'
)


@pytest.fixture
def gallery(tmp_path: Path) -> Path:
    for path in (
        "demos/client/index.html",
        "demos/recordings/laser.viser",
        "demos/posters/laser.png",
    ):
        target = tmp_path / path
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(b"fixture")
    (tmp_path / "examples/cutting").mkdir(parents=True)
    (tmp_path / "examples/index.html").write_text(CARD, encoding="utf-8")
    (tmp_path / "examples/cutting/index.html").write_text(TITLE + PLAYER, encoding="utf-8")
    return tmp_path


def test_complete_gallery_passes(gallery: Path) -> None:
    assert check_site.missing_files(gallery, [LASER], require_all=True) == []


def test_unfetched_recording_and_silently_omitted_player_block_publication(gallery: Path) -> None:
    (gallery / "demos/recordings/laser.viser").unlink()
    (gallery / "examples/cutting/index.html").write_text(TITLE, encoding="utf-8")
    problems = check_site.missing_files(gallery, [LASER], require_all=True)
    assert any("laser" in reason and "player" in reason for reason in problems)


@pytest.mark.parametrize(
    ("page", "body", "reason"),
    [
        ("examples", CARD.replace("cutting/", "other/"), "card"),
        ("examples", CARD.replace("laser.png", "other.png"), "card"),
        ("examples/cutting", PLAYER, "five-holes"),
        (
            "examples/cutting",
            TITLE + PLAYER.replace('<img src="../../demos/posters/laser.png">', ""),
            "poster",
        ),
    ],
)
def test_reader_can_find_the_right_demo(gallery: Path, page: str, body: str, reason: str) -> None:
    (gallery / page / "index.html").write_text(body, encoding="utf-8")
    problems = check_site.missing_files(gallery, [LASER], require_all=True)
    assert any(reason in problem for problem in problems)
