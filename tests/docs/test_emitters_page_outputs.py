"""Compare the programs shown on the emitters page with what the emitters write.

Every `emit_*` entry point of `tesseract_robotics.emitters` has an example on
`docs/user-guide/emitters.md`: a ```python block that binds `result`, then one blank line, then a
fence holding `result.text`. The page elides the values that change with the release and the
platform (the package version as `<version>`, the two digests as `sha256:...`); every other
character is compared.
"""

import contextlib
import difflib
import re
from typing import NamedTuple

import pytest

from tesseract_robotics import emitters
from tests.docs.test_getting_started_snippets import AMBIENT_ROBOT, DOCS, extract_blocks

PAGE = DOCS / "user-guide" / "emitters.md"
# A ```python block, one blank line, then the fence that shows the program the block emitted.
# Neither body holds a fence line, so a block without a shown program never pairs with a later one.
EXAMPLE = re.compile(
    r"^```python\n(?P<code>(?:(?!```).*\n)*)```\n\n"
    r"```(?!python)(?P<language>\w+)\n(?P<shown>(?:(?!```).*\n)*)```$",
    re.MULTILINE,
)


class Example(NamedTuple):
    """One example of the page: its ```python block and the program shown under it."""

    line: int  # 1-based line of the ```python fence, as `Block.line`
    code: str
    language: str
    shown: str


def _examples() -> list[Example]:
    text = PAGE.read_text(encoding="utf-8")
    return [
        Example(text.count("\n", 0, m.start()) + 1, m["code"], m["language"], m["shown"])
        for m in EXAMPLE.finditer(text)
    ]


EXAMPLES = _examples()


def _elided(result: emitters.EmittedProgram) -> str:
    identity = result.identity
    return (
        result.text.replace(identity.package_version, "<version>")
        .replace(identity.ir_digest, "sha256:...")
        .replace(identity.profiles_digest, "sha256:...")
    )


@pytest.fixture(scope="module")
def emitted(tmp_path_factory: pytest.TempPathFactory) -> dict[int, str]:
    """Run the page top to bottom; map the line of each block that binds a `result` to its text."""
    namespace: dict[str, object] = {"__name__": "__main__"}
    exec(AMBIENT_ROBOT, namespace)
    texts: dict[int, str] = {}
    # The page writes program files (`result.write_to("out")`) relative to the working directory.
    with contextlib.chdir(tmp_path_factory.mktemp("emitters-page")):
        for block in extract_blocks(PAGE):
            if block.skipped:
                continue
            before = namespace.get("result")
            exec(compile(block.code, f"{PAGE.name} line {block.line}", "exec"), namespace)
            result = namespace.get("result")
            if isinstance(result, emitters.EmittedProgram) and result is not before:
                texts[block.line] = _elided(result)
    return texts


def test_every_dialect_has_an_example_showing_its_program() -> None:
    entry_points = sorted(name for name in vars(emitters) if name.startswith("emit_"))
    assert entry_points, "tesseract_robotics.emitters exports no emit_* entry point"
    missing = [name for name in entry_points if not any(f"{name}(" in e.code for e in EXAMPLES)]
    assert not missing, f"{PAGE.name} has no example showing the program of: {missing}"


@pytest.mark.parametrize("example", EXAMPLES, ids=lambda e: e.language)
def test_the_shown_program_is_the_emitted_one(example: Example, emitted: dict[int, str]) -> None:
    assert example.line in emitted, f"{PAGE.name} line {example.line}: the block binds no `result`"
    shown = example.shown.strip("\n")
    actual = emitted[example.line].strip("\n")
    diff = "\n".join(
        difflib.unified_diff(
            shown.splitlines(), actual.splitlines(), "page", "emitted", lineterm=""
        )
    )
    assert actual == shown, f"{PAGE.name} line {example.line} shows another program:\n{diff}"
