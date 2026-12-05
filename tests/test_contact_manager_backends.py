"""The contact-manager test matrix (tests/contact_manager_backends.py) stays whole (#479).

It names every manager the package ships, each is created as the base class it is bound as, and
a test file names a backend only when it is listed here with what it states about that backend.
"""

import re
from pathlib import Path

import yaml

from tesseract_robotics import get_tesseract_support_path
from tesseract_robotics.collision import ContinuousContactManager, DiscreteContactManager

from .contact_manager_backends import CONTINUOUS_MANAGERS, DISCRETE_MANAGERS

TESTS = Path(__file__).parent
# A manager's plugin name, or its constant in contact_manager_backends.
NAMES_A_BACKEND = re.compile(
    r"\b(?:Bullet|FCL|Coal)(?:Discrete|Cast)(?:BVH|Simple)Manager"
    r"|\b(?:BULLET|FCL|COAL)_(?:DISCRETE|CAST)_(?:BVH|SIMPLE)\b"
)
# Every file under tests/ that names a backend, and what it states about that backend alone.
# Any other test takes its managers from the fixtures, so it runs on all of them.
BACKEND_SPECIFIC = {
    "contact_manager_backends.py": "the matrix itself",
    "examples/test_examples.py": "the plugins the examples read from the shipped config",
    "tesseract_collision/test_bullet_pool_config.py": "Bullet's pool allocator config (#140)",
    "tesseract_collision/test_contact_manager_config.py": "the shipped config's defaults",
    "tesseract_collision/test_contact_managers_plugin_factory.py": (
        "the config each backend's factories reject"
    ),
    "tesseract_collision/test_contact_result_arrays.py": (
        "the object each discrete manager reports in slot 0"
    ),
    "tesseract_collision/test_narrowphase_stats.py": "the backends that count narrowphase tests",
    "tesseract_environment/test_tesseract_environment.py": (
        "the shipped config's plugin names and defaults"
    ),
}


def test_matrix_names_every_plugin_of_the_shipped_config():
    """A manager the shipped config gains joins the matrix, or no shared test runs on it."""
    path = get_tesseract_support_path() / "urdf" / "contact_manager_plugins.yaml"
    shipped = yaml.safe_load(path.read_text())["contact_manager_plugins"]
    assert set(shipped["discrete_plugins"]["plugins"]) <= set(DISCRETE_MANAGERS)
    assert set(shipped["continuous_plugins"]["plugins"]) <= set(CONTINUOUS_MANAGERS)


def test_every_manager_is_created_as_its_base_class(contact_manager, manager_name):
    """No backend class is bound: the object is exactly the discrete or continuous base."""
    base = DiscreteContactManager if manager_name in DISCRETE_MANAGERS else ContinuousContactManager
    assert type(contact_manager) is base
    assert contact_manager.getName() == manager_name


def test_only_the_listed_files_name_a_backend():
    """A new test that names one manager fails here until it uses the fixtures or is listed."""
    naming = {
        path.relative_to(TESTS).as_posix()
        for path in TESTS.rglob("*.py")
        if path != Path(__file__) and NAMES_A_BACKEND.search(path.read_text(encoding="utf-8"))
    }
    assert naming == set(BACKEND_SPECIFIC)
