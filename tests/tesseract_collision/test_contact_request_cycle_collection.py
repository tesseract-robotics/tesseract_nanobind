"""A `ContactRequest` holding a Python validator is collectable, and exits clean (#530).

`ContactRequest.is_valid` is a `shared_ptr`. One made from a Python object owns a reference the
cyclic GC could not see, so a validator that reaches the request (through an attribute, or through
its class's module globals) closed a cycle that was never collected, and nanobind reported it as
leaked at exit. `tests/trajopt_sqp/test_python_set_cycle_collection.py` checks the SQP types.
"""

from __future__ import annotations

import gc
import subprocess
import sys
import weakref
from typing import override

from tesseract_robotics.collision import (
    CollisionCheckConfig,
    ContactRequest,
    ContactResult,
    ContactResultMap,
    ContactResultValidator,
    ContactTestType,
)

from .test_contact_manager_config import _two_overlapping_boxes

# seconds: a child imports one module and exits in about a second. A hang must fail the test, not
# the session, and 60 s leaves room for a loaded runner.
CHILD_TIMEOUT_S = 60.0

_CHILD = """\
from tesseract_robotics.collision import ContactRequest, ContactResultValidator

class Accept(ContactResultValidator):
    def __call__(self, result):
        return True

request = ContactRequest()
request.is_valid = Accept()
"""


class _Accept(ContactResultValidator):
    request: ContactRequest | None = None
    tag = ""

    @override
    def __call__(self, result: ContactResult) -> bool:
        return True


class _Collecting(ContactResultValidator):
    def __init__(self) -> None:
        super().__init__()
        self.calls = 0

    @override
    def __call__(self, result: ContactResult) -> bool:
        gc.collect()
        self.calls += 1
        return True


def test_alive_at_exit_prints_nothing() -> None:
    proc = subprocess.run(
        [sys.executable, "-c", _CHILD],
        capture_output=True,
        text=True,
        check=False,
        timeout=CHILD_TIMEOUT_S,
    )
    assert proc.returncode == 0, proc.stderr
    assert proc.stderr == "", proc.stderr


def test_unreachable_cycle_is_collected() -> None:
    request = ContactRequest()
    validator = _Accept()
    validator.request = request
    request.is_valid = validator
    alive = weakref.ref(validator)
    del validator, request
    gc.collect()
    assert alive() is None, "the request/validator cycle survived gc.collect()"


def test_validator_shared_with_a_config_is_not_cleared() -> None:
    """A request must not report a validator whose control block a live config shares.

    The config holds it through C++ only: reported, the GC would judge it unreachable with the
    request and clear its `__dict__` while the config still calls it.
    """
    request = ContactRequest()
    validator = _Accept()
    validator.tag = "kept"
    validator.request = request
    request.is_valid = validator
    config = CollisionCheckConfig(request)  # copies the request: both share one validator
    del validator, request
    gc.collect()

    held = config.contact_request.is_valid
    assert isinstance(held, _Accept)
    assert held.tag == "kept"


def test_gc_collect_inside_the_validator(discrete_manager) -> None:
    """A collection while contactTest runs leaves the request and its validator usable."""
    _two_overlapping_boxes(discrete_manager)
    request = ContactRequest(ContactTestType.ALL)
    request.is_valid = _Collecting()  # the request holds the only reference
    result = ContactResultMap()
    discrete_manager.contactTest(result, request)
    assert result.count() == 1
    held = request.is_valid
    assert isinstance(held, _Collecting)
    assert held.calls == 1
