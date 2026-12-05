"""The support wheel's build adds Coal's managers to tesseract's plugin config (#481).

`with_coal_managers` runs in the support package's setup.py. These tests give it tesseract's
config as text, so they need no build; tests/test_contact_manager_backends.py checks the file
the installed support wheel holds.
"""

import importlib.util
from pathlib import Path

import pytest
import yaml

REPO_ROOT = Path(__file__).resolve().parent.parent.parent
MODULE_PATH = (
    REPO_ROOT / "packaging" / "tesseract-robotics-nanobind-support" / "contact_manager_config.py"
)
# tesseract's support/urdf/contact_manager_plugins.yaml at the c2c50332 pin.
UPSTREAM_CONFIG = """\
contact_manager_plugins:
  search_paths:
    - /usr/local/lib
  search_libraries:
    - tesseract_collision_bullet_factories
    - tesseract_collision_fcl_factories
  discrete_plugins:
    default: BulletDiscreteBVHManager
    plugins:
      BulletDiscreteBVHManager:
        class: BulletDiscreteBVHManagerFactory
      BulletDiscreteSimpleManager:
        class: BulletDiscreteSimpleManagerFactory
      FCLDiscreteBVHManager:
        class: FCLDiscreteBVHManagerFactory
  continuous_plugins:
    default: BulletCastBVHManager
    plugins:
      BulletCastBVHManager:
        class: BulletCastBVHManagerFactory
      BulletCastSimpleManager:
        class: BulletCastSimpleManagerFactory
"""


@pytest.fixture(scope="module")
def contact_manager_config():
    spec = importlib.util.spec_from_file_location("contact_manager_config", MODULE_PATH)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _plugins(config_yaml: str) -> dict:
    return yaml.safe_load(config_yaml)["contact_manager_plugins"]


def test_coal_managers_and_library_are_added(contact_manager_config):
    result = _plugins(contact_manager_config.with_coal_managers(UPSTREAM_CONFIG))
    assert result["search_libraries"] == [
        "tesseract_collision_bullet_factories",
        "tesseract_collision_fcl_factories",
        "tesseract_collision_coal_coal_factories",
    ]
    assert result["discrete_plugins"]["plugins"]["CoalDiscreteBVHManager"] == {
        "class": "CoalDiscreteBVHManagerFactory"
    }
    assert result["continuous_plugins"]["plugins"]["CoalCastBVHManager"] == {
        "class": "CoalCastBVHManagerFactory"
    }


def test_everything_upstream_names_is_kept(contact_manager_config):
    """The defaults, the search paths and every upstream plugin are as upstream wrote them."""
    upstream = _plugins(UPSTREAM_CONFIG)
    result = _plugins(contact_manager_config.with_coal_managers(UPSTREAM_CONFIG))
    assert result["search_paths"] == upstream["search_paths"]
    for section in ("discrete_plugins", "continuous_plugins"):
        assert result[section]["default"] == upstream[section]["default"]
        for name, plugin in upstream[section]["plugins"].items():
            assert result[section]["plugins"][name] == plugin
        added = set(result[section]["plugins"]) - set(upstream[section]["plugins"])
        assert added == set(contact_manager_config.COAL_MANAGERS[section])


def test_config_that_already_names_coal_is_refused(contact_manager_config):
    """Upstream naming Coal itself makes the step stale: the build fails instead of merging."""
    with_coal = contact_manager_config.with_coal_managers(UPSTREAM_CONFIG)
    with pytest.raises(
        contact_manager_config.CoalAlreadyRegisteredError,
        match="tesseract_collision_coal_coal_factories",
    ):
        contact_manager_config.with_coal_managers(with_coal)
