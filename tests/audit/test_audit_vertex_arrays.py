"""A mutable vertex buffer supplies input rows, including in the centroid overload."""

import ast
from pathlib import Path

import pytest

from tests.audit._load import audit

FIXTURES = Path(__file__).parent / "fixtures"
SOURCE = FIXTURES / "vertices"
STUB = SOURCE / "_vertices.pyi"
SYMBOL = "scaleVertices"


@pytest.fixture(scope="module")
def cpp():
    includes = (FIXTURES / "include",)
    tu = audit.parse_tu(SOURCE / "vertices_bindings.cpp", includes)
    headers = audit.audited_headers(
        tu, "vertices", {"vertices": ("tesseract/vertices/",)}, (*includes, *audit.INCLUDE_DIRS)
    )
    return audit.cpp_api(tu, headers)


def _report(cpp, tree: ast.Module):
    py = audit.py_api(tree, STUB.name)
    return audit.match("vertices", cpp, frozenset({SYMBOL}), py, STUB.name, (SOURCE,))


def _assert_both_forms(report) -> None:
    assert not [g for g in report.gaps if g.symbol == SYMBOL]
    assert not [d for d in report.deviations if d.name == SYMBOL]
    assert [a.rule for a in report.accepted if a.symbol == SYMBOL] == ["vertex-array"] * 2


def test_vertex_rows_are_input_and_result() -> None:
    report = audit.audit_tu(
        "vertices",
        SOURCE / "vertices_bindings.cpp",
        STUB,
        SOURCE / "vertices_init.py",
        ("tesseract/vertices/",),
        (FIXTURES / "include",),
        stub_roots=(SOURCE,),
    )
    _assert_both_forms(report)


def test_real_scale_vertices_forms() -> None:
    _assert_both_forms(audit.audit_module("collision"))


def test_axis_shape_can_be_the_only_metadata(cpp) -> None:
    text = STUB.read_text().replace("shape=(3), writable=False", "shape=(3)")
    _assert_both_forms(_report(cpp, ast.parse(text)))


@pytest.mark.parametrize("result", ["optional", "column-major"])
def test_result_must_always_be_a_c_order_array(cpp, result: str) -> None:
    text = STUB.read_text()
    if result == "optional":
        text = text.replace(": ...", " | None: ...", 1)
    else:
        text = text.replace('order="C"', 'order="F"', 1)
    report = _report(cpp, ast.parse(text))
    assert [(g.symbol, g.arity) for g in report.gaps] == [(SYMBOL, "2")]
    assert [(d.name, d.arity) for d in report.deviations] == [(SYMBOL, "2")]


@pytest.mark.parametrize("removed", [2, 3])
def test_one_overload_cannot_cover_its_sibling(cpp, removed: int) -> None:
    tree = ast.parse(STUB.read_text())
    tree.body = [
        node
        for node in tree.body
        if not (isinstance(node, ast.FunctionDef) and len(node.args.args) == removed)
    ]
    report = _report(cpp, tree)
    assert [(g.symbol, g.arity) for g in report.gaps] == [(SYMBOL, str(removed))]
    assert not report.deviations


@pytest.mark.parametrize("position", ["input", "return"])
def test_wrong_row_shape_does_not_match(cpp, position: str) -> None:
    text = STUB.read_text()
    before, arrow, after = text.partition(" -> ")
    part = before if position == "input" else after
    wrong = part.replace("(None, 3)", "(None, 4)", 1)
    modified = (wrong + arrow + after) if position == "input" else (before + arrow + wrong)
    report = _report(cpp, ast.parse(modified))
    assert [(g.symbol, g.arity) for g in report.gaps] == [(SYMBOL, "2")]
    assert [(d.name, d.arity) for d in report.deviations] == [(SYMBOL, "2")]
