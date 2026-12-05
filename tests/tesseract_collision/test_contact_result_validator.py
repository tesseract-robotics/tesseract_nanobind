"""ContactResultValidator and ContactRequest.is_valid: Python approves or rejects contacts (gh-171).

contactTest releases the GIL; the trampoline takes it again before calling __call__. Each backend
calls the validator from its own narrowphase callback, so every manager-backed test runs once per
discrete manager (tests/contact_manager_backends.py).
"""

import gc
import subprocess
import sys
import threading
from typing import override

import tesseract_robotics.collision as tc
from tesseract_robotics.collision import (
    ContactRequest,
    ContactResult,
    ContactResultMap,
    ContactTestType,
)

from ..contact_manager_backends import BACKENDS_YAML
from .test_contact_manager_config import _box, _two_overlapping_boxes

# Seconds a contactTest in a worker thread may take before the GIL hand-off counts as hung.
THREAD_JOIN_TIMEOUT_S = 30.0


def _validator_class():
    """Subclass lazily, so a missing binding fails per test instead of at collection."""

    class Recording(tc.ContactResultValidator):
        def __init__(self, accept):
            super().__init__()
            self.accept = accept
            self.seen = []

        @override
        def __call__(self, result):
            # 0.36 link_ids order is by id hash, not by name: record the pair in name order
            self.seen.append(tuple(sorted(lid.name() for lid in result.link_ids)))
            return self.accept(result)

    return Recording


def _contacts(checker, request):
    result = ContactResultMap()
    checker.contactTest(result, request)
    return result


def test_reject_all_leaves_no_contacts(discrete_manager):
    _two_overlapping_boxes(discrete_manager)
    assert _contacts(discrete_manager, ContactRequest(ContactTestType.ALL)).count() == 1

    validator = _validator_class()(lambda r: False)
    request = ContactRequest(ContactTestType.ALL)
    request.is_valid = validator
    assert _contacts(discrete_manager, request).count() == 0
    assert validator.seen == [("box_a", "box_b")]


def test_reject_by_link_names_keeps_allowed_pairs(discrete_manager):
    _two_overlapping_boxes(discrete_manager)
    shapes_c, poses_c = _box()
    discrete_manager.addCollisionObject("box_c", 0, shapes_c, poses_c)
    discrete_manager.setActiveCollisionObjects(["box_a", "box_b", "box_c"])
    assert _contacts(discrete_manager, ContactRequest(ContactTestType.ALL)).count() == 3

    validator = _validator_class()(lambda r: "box_c" not in r.link_ids)
    request = ContactRequest(ContactTestType.ALL)
    request.is_valid = validator
    result = _contacts(discrete_manager, request)
    kept = [key.orderedNameView() for key, v in result.getContainer().items() if len(v)]
    assert kept == [("box_a", "box_b")]
    assert sorted(validator.seen) == [("box_a", "box_b"), ("box_a", "box_c"), ("box_b", "box_c")]


def test_is_valid_defaults_to_none_and_none_clears():
    request = ContactRequest()
    assert request.is_valid is None
    request.is_valid = _validator_class()(lambda r: True)
    assert request.is_valid is not None
    request.is_valid = None
    assert request.is_valid is None


def test_validator_is_directly_callable():
    validator = _validator_class()(lambda r: r.distance < 0.0)
    r = ContactResult()
    r.distance = -0.1
    assert validator(r) is True
    r.distance = 0.1
    assert validator(r) is False


def test_validator_survives_caller_reference(discrete_manager):
    _two_overlapping_boxes(discrete_manager)
    calls = []
    request = ContactRequest(ContactTestType.ALL)
    request.is_valid = _validator_class()(lambda r: calls.append(r) or False)
    gc.collect()
    assert _contacts(discrete_manager, request).count() == 0
    assert len(calls) == 1


def test_contact_test_in_thread_takes_gil_for_validator(discrete_manager):
    _two_overlapping_boxes(discrete_manager)
    validator = _validator_class()(lambda r: True)
    request = ContactRequest(ContactTestType.ALL)
    request.is_valid = validator
    counts = []

    worker = threading.Thread(
        target=lambda: counts.append(_contacts(discrete_manager, request).count())
    )
    worker.start()
    worker.join(THREAD_JOIN_TIMEOUT_S)
    assert not worker.is_alive()
    assert counts == [1]
    assert validator.seen == [("box_a", "box_b")]


_RAISING_VALIDATOR_SCRIPT = """\
import numpy as np

from tesseract_robotics.collision import (
    ContactManagersPluginFactory, ContactRequest, ContactResultMap, ContactResultValidator,
    ContactTestType,
)
from tesseract_robotics.common import (
    CollisionMarginData, GeneralResourceLocator, Isometry3d,
)
from tesseract_robotics.geometry import Box, GeometriesConst


class Raising(ContactResultValidator):
    def __call__(self, result):
        raise ValueError("validator rejected loudly")


factory = ContactManagersPluginFactory({config!r}, GeneralResourceLocator())
checker = factory.createDiscreteContactManager({manager!r})
for name in ("box_a", "box_b"):
    shapes = GeometriesConst()
    shapes.append(Box(1.0, 1.0, 1.0))
    poses = []
    poses.append(Isometry3d(np.eye(4)))
    checker.addCollisionObject(name, 0, shapes, poses)
checker.setActiveCollisionObjects(["box_a", "box_b"])
checker.setCollisionMarginData(CollisionMarginData(0.1))

request = ContactRequest(ContactTestType.ALL)
request.is_valid = Raising()
try:
    checker.contactTest(ContactResultMap(), request)
except ValueError as exc:
    print(f"RAISED: {{exc}}")
"""


def test_raising_validator_propagates_value_error(discrete_manager_name):
    """Run in a subprocess: an exception crossing a noexcept backend frame would abort."""
    script = _RAISING_VALIDATOR_SCRIPT.format(config=BACKENDS_YAML, manager=discrete_manager_name)
    proc = subprocess.run(
        [sys.executable, "-c", script],
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode == 0, f"rc={proc.returncode}: {proc.stderr[-800:]}"
    assert "RAISED: validator rejected loudly" in proc.stdout
