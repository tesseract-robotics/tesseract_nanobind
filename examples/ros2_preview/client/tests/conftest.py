"""Path to the planner-free client built in its own workspace."""

import pytest


def pytest_addoption(parser: pytest.Parser) -> None:
    parser.addoption("--capture-client", required=True, help="Path to the isolated capture binary")
