"""Check every demo file the built site references exists. `docs.yml` runs it after the build.

The docs builder checks neither `data-src` nor a recording named in a query string, so a broken
one would otherwise deploy and fail only when a reader clicks. Standard library only.
"""

from __future__ import annotations

import argparse
import sys
from html.parser import HTMLParser
from pathlib import Path
from urllib.parse import parse_qs, urljoin, urlsplit

from manifest import Entry, Status, load_manifest
from players import HERO_MODULE

REPO = Path(__file__).resolve().parents[2]
SITE_DIR = REPO / "site"
# Links are resolved as deployed, under the Pages project path: a link that climbs out of it
# works from a local server's root and 404s on Pages.
SITE_ROOT_URL = "https://pages.invalid/tesseract_nanobind/"


class MissingSiteFileError(RuntimeError):
    """The site lacks a demo file it references, or a published entry's player."""


class _Players(HTMLParser):
    """Collect players, heading anchors and linked images as a reader sees them."""

    def __init__(self) -> None:
        super().__init__()
        self.links: list[str] = []
        self.cards: set[tuple[str, str]] = set()
        self.posters: set[tuple[str, str]] = set()
        self.headings: set[str] = set()
        self._player: str | None = None
        self._href: str | None = None

    def handle_starttag(self, tag: str, attrs: list[tuple[str, str | None]]) -> None:
        attributes = dict(attrs)
        if tag == "button" and "demo-player" in (attributes.get("class") or "").split():
            self._player = attributes.get("data-src") or ""
            self.links.append(self._player)
        elif tag == "a":
            self._href = attributes.get("href")
        elif tag in {"h1", "h2", "h3", "h4", "h5", "h6"}:
            self.headings.add(attributes.get("id") or "")
        elif tag == "img":
            src = attributes.get("src") or ""
            if self._player is not None:
                self.links.append(src)
                self.posters.add((self._player, src))
            if self._href is not None:
                self.cards.add((self._href, src))

    def handle_endtag(self, tag: str) -> None:
        if tag == "button":
            self._player = None
        elif tag == "a":
            self._href = None


def _targets(link: str, page_url: str) -> list[str]:
    """A link's absolute URL, and the recording's too when its query names one."""
    url = urljoin(page_url, link)
    recording = parse_qs(urlsplit(url).query).get("playbackPath", [])
    return [urlsplit(target).path for target in [url, *(urljoin(url, r) for r in recording)]]


def _gallery_problems(pages: dict[str, _Players], published: list[Entry]) -> list[str]:
    """Require a linked gallery image, its page heading and a matching player and poster."""
    problems = []
    gallery = "examples/"
    gallery_url = SITE_ROOT_URL + gallery
    cards = (
        {
            (urljoin(gallery_url, href), urljoin(gallery_url, src))
            for href, src in pages[gallery].cards
        }
        if gallery in pages
        else set()
    )
    for entry in published:
        page = entry.page.removesuffix(".md") + "/"
        poster = f"{SITE_ROOT_URL}demos/posters/{entry.module}.png"
        destination = f"{SITE_ROOT_URL}{page}#{entry.anchor}"
        if (destination, poster) not in cards:
            problems.append(f"examples/: no linked poster card for {entry.module}")
        if page not in pages or entry.anchor not in pages[page].headings:
            problems.append(f"{page}: missing heading #{entry.anchor} for {entry.module}")
        for target in [page, ""] if entry.module == HERO_MODULE else [page]:
            url = SITE_ROOT_URL + target
            recording = f"{SITE_ROOT_URL}demos/recordings/{entry.module}.viser"
            if target not in pages or not any(
                urljoin(url, image) == poster
                and urljoin(url, link).split("?")[0] == SITE_ROOT_URL + "demos/client/index.html"
                and urlsplit(recording).path in _targets(link, url)
                for link, image in pages[target].posters
            ):
                problems.append(
                    f"{target or '/'}: no matching player and poster for {entry.module}"
                )
    return problems


def missing_files(site: Path, entries: list[Entry], *, require_all: bool = False) -> list[str]:
    """Every problem found, each naming the page and the file."""
    root_path = urlsplit(SITE_ROOT_URL).path
    problems = []
    referenced: dict[str, set[str]] = {}
    pages: dict[str, _Players] = {}
    for page in sorted(site.rglob("index.html")):
        relative = page.parent.relative_to(site).as_posix()
        page_path = "" if relative == "." else f"{relative}/"
        parser = _Players()
        parser.feed(page.read_text("utf-8"))
        pages[page_path] = parser
        referenced[page_path] = set()
        for link in parser.links:
            for path in _targets(link, SITE_ROOT_URL + page_path):
                referenced[page_path].add(path)
                if not path.startswith(root_path):
                    problems.append(f"{page_path or '/'}: {link} leaves the site's path")
                elif not (site / path.removeprefix(root_path)).is_file():
                    problems.append(
                        f"{page_path or '/'}: {path.removeprefix(root_path)} is missing"
                    )
    published = [e for e in entries if e.status is Status.PUBLISHED]
    if require_all:
        problems.extend(_gallery_problems(pages, published))
    expected = [(e.page.removesuffix(".md") + "/", e.module) for e in published]
    expected += [("", e.module) for e in published if e.module == HERO_MODULE]
    for page_path, module in expected:
        recording = f"{root_path}demos/recordings/{module}.viser"
        if not (site / recording.removeprefix(root_path)).is_file():
            continue  # not fetched: players.py left the page without a player, and warned
        if recording not in referenced.get(page_path, set()):
            problems.append(f"{page_path or '/'}: no player for published {module}")
    return problems


def main(argv: list[str] | None = None) -> int:
    """Check `site/`.

    Raises:
        MissingSiteFileError: anything is missing.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--site", type=Path, default=SITE_DIR)
    parser.add_argument(
        "--require-all",
        action="store_true",
        help="require every published gallery card, player and poster",
    )
    args = parser.parse_args(argv)
    problems = missing_files(args.site, load_manifest(), require_all=args.require_all)
    if problems:
        raise MissingSiteFileError("\n".join(problems))
    return 0


if __name__ == "__main__":
    sys.exit(main())
