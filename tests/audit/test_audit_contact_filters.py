"""The pair and the two-name forms are separate native overloads."""

import ast

import pytest

from tests.audit._load import audit

PAIR = ("class", "LinkIdPair")


@pytest.mark.parametrize("member", ["LinkId", "LinkId | str"])
def test_widened_pair_has_one_native_type(member: str) -> None:
    node = ast.parse(f"LinkIdPair | tuple[{member}, {member}]", mode="eval").body
    assert audit.py_key(node) == PAIR


@pytest.mark.parametrize("pair", ["tuple[JointId, JointId]", "tuple[LinkId, int]", "tuple[LinkId]"])
def test_unrelated_pair_remains_a_distinct_type(pair: str) -> None:
    node = ast.parse(f"LinkIdPair | {pair}", mode="eval").body
    assert audit.py_key(node)[0] == "union"


def test_both_contact_allowed_overloads_match() -> None:
    report = audit.audit_module("collision")
    assert not [g for g in report.gaps if g.symbol == "isContactAllowed"]
    assert not [d for d in report.deviations if d.name == "isContactAllowed"]
