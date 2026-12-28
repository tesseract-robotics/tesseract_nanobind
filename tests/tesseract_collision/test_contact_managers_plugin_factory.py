"""ContactManagersPluginFactory: the full plugin API, and managers tied to the factory (gh-170).

Managers created by the factory run code from plugin libraries the factory's PluginLoader
loaded, so each manager keeps its factory alive (the gh-72 keep_alive<0, 1> rule).
"""

import gc
import subprocess
import sys

import pytest
import yaml

from tesseract_robotics.collision import (
    ContactManagerCreationError,
    ContactManagersPluginFactory,
    ContactRequest,
    ContactResultMap,
    ContactTestType,
)
from tesseract_robotics.common import GeneralResourceLocator, Isometry3d, PluginInfo

from ..contact_manager_backends import (
    BACKENDS_YAML,
    BULLET_CAST_BVH,
    BULLET_CAST_SIMPLE,
    BULLET_DISCRETE_BVH,
    BULLET_DISCRETE_SIMPLE,
    COAL_CAST_BVH,
    COAL_DISCRETE_BVH,
    DISCRETE_MANAGERS,
    factory_class,
)
from .test_contact_manager_config import _get_discrete_factory, _two_overlapping_boxes

DISCRETE = "Discrete"
CONTINUOUS = "Continuous"
KINDS = [DISCRETE, CONTINUOUS]


@pytest.fixture
def factory():
    """The factory of the shipped config: the plugin API tests read and edit its registry."""
    factory, locator = _get_discrete_factory()
    yield factory
    del factory
    del locator
    gc.collect()


def _method(factory, template, kind):
    return getattr(factory, template.format(kind=kind))


def _kind(manager_name):
    return DISCRETE if manager_name in DISCRETE_MANAGERS else CONTINUOUS


@pytest.mark.parametrize("kind", KINDS)
def test_get_plugins_contains_default(factory, kind):
    plugins = _method(factory, "get{kind}ContactManagerPlugins", kind)()
    assert isinstance(plugins, dict)
    assert _method(factory, "getDefault{kind}ContactManagerPlugin", kind)() in plugins


@pytest.mark.parametrize("kind", KINDS)
def test_add_set_default_remove_plugin(factory, kind):
    plugins = _method(factory, "get{kind}ContactManagerPlugins", kind)()
    default = _method(factory, "getDefault{kind}ContactManagerPlugin", kind)()

    _method(factory, "add{kind}ContactManagerPlugin", kind)("Copied", plugins[default])
    added = _method(factory, "get{kind}ContactManagerPlugins", kind)()
    assert added["Copied"].class_name == plugins[default].class_name

    _method(factory, "setDefault{kind}ContactManagerPlugin", kind)("Copied")
    assert _method(factory, "getDefault{kind}ContactManagerPlugin", kind)() == "Copied"

    _method(factory, "remove{kind}ContactManagerPlugin", kind)("Copied")
    assert "Copied" not in _method(factory, "get{kind}ContactManagerPlugins", kind)()


@pytest.mark.parametrize("kind", KINDS)
@pytest.mark.parametrize(
    "template", ["remove{kind}ContactManagerPlugin", "setDefault{kind}ContactManagerPlugin"]
)
def test_unknown_plugin_name_raises_key_error(factory, kind, template):
    with pytest.raises(KeyError, match="NoSuchPlugin"):
        _method(factory, template, kind)("NoSuchPlugin")


def test_create_discrete_from_plugin_info(contact_manager_factory, discrete_manager_name):
    info = contact_manager_factory.getDiscreteContactManagerPlugins()[discrete_manager_name]
    checker = contact_manager_factory.createDiscreteContactManager("from_info", info)
    _two_overlapping_boxes(checker)
    result = ContactResultMap()
    checker.contactTest(result, ContactRequest(ContactTestType.ALL))
    assert result.count() == 1


def test_create_continuous_from_plugin_info(contact_manager_factory, continuous_manager_name):
    info = contact_manager_factory.getContinuousContactManagerPlugins()[continuous_manager_name]
    checker = contact_manager_factory.createContinuousContactManager("from_info", info)
    _two_overlapping_boxes(checker)
    for name in ("box_a", "box_b"):
        checker.setCollisionObjectsTransform(name, Isometry3d())
    result = ContactResultMap()
    checker.contactTest(result, ContactRequest(ContactTestType.ALL))
    assert result.count() == 1


def test_clear_search_paths_and_libraries(factory):
    assert factory.getSearchLibraries()
    factory.clearSearchPaths()
    factory.clearSearchLibraries()
    assert factory.getSearchPaths() == []
    assert factory.getSearchLibraries() == []


def test_get_config_is_yaml_with_both_plugin_sections(factory):
    config = yaml.safe_load(factory.getConfig())
    section = config["contact_manager_plugins"]
    assert set(section["discrete_plugins"]["plugins"]) == set(
        factory.getDiscreteContactManagerPlugins()
    )
    assert set(section["continuous_plugins"]["plugins"]) == set(
        factory.getContinuousContactManagerPlugins()
    )
    assert section["discrete_plugins"]["plugins"] and section["continuous_plugins"]["plugins"]


def test_save_config_round_trips(factory, tmp_path):
    path = tmp_path / "cm.yaml"
    factory.saveConfig(path)
    _, locator = _get_discrete_factory()
    reloaded = ContactManagersPluginFactory(path, locator)
    assert set(reloaded.getDiscreteContactManagerPlugins()) == set(
        factory.getDiscreteContactManagerPlugins()
    )
    assert set(reloaded.getContinuousContactManagerPlugins()) == set(
        factory.getContinuousContactManagerPlugins()
    )


def test_save_config_missing_directory_raises(factory, tmp_path):
    with pytest.raises(FileNotFoundError):
        factory.saveConfig(tmp_path / "missing" / "cm.yaml")


_MANAGER_OUTLIVES_FACTORY_SCRIPT = """\
import gc

import numpy as np

from tesseract_robotics.collision import (
    ContactManagersPluginFactory, ContactRequest, ContactResultMap, ContactTestType,
)
from tesseract_robotics.common import (
    CollisionMarginData, GeneralResourceLocator, Isometry3d,
)
from tesseract_robotics.geometry import Box, GeometriesConst

factory = ContactManagersPluginFactory({config!r}, GeneralResourceLocator())
checker = {create}
del factory
gc.collect()

for name in ("box_a", "box_b"):
    shapes = GeometriesConst()
    shapes.append(Box(1.0, 1.0, 1.0))
    poses = []
    poses.append(Isometry3d(np.eye(4)))
    checker.addCollisionObject(name, 0, shapes, poses)
    checker.setCollisionObjectsTransform(name, Isometry3d(np.eye(4)))
checker.setActiveCollisionObjects(["box_a", "box_b"])
checker.setCollisionMarginData(CollisionMarginData(0.1))
result = ContactResultMap()
checker.contactTest(result, ContactRequest(ContactTestType.ALL))
print(f"OK: {{result.count()}}")
"""

# How the script creates its manager: by the name the config registers, or from that plugin's info.
_CREATE = {
    "by_name": "factory.create{kind}ContactManager({name!r})",
    "by_plugin_info": (
        "factory.create{kind}ContactManager(\n"
        '    "from_info", factory.get{kind}ContactManagerPlugins()[{name!r}]\n'
        ")"
    ),
}


@pytest.mark.parametrize("how", _CREATE)
def test_manager_outlives_factory(manager_name, how):
    """gh-72 rule: `del factory` must not dlclose the plugin the manager runs from.

    Every backend's factory library is its own dlopen, so each manager is checked.
    Before keep_alive<0, 1> was added, the by_name case already passed on macOS
    (2026-10-06, `.scratch/phaseB-a-170-lifetime-red.log`): this process did not crash
    after the factory was dropped. The tie is kept anyway, as the gh-72 rule requires,
    since unmapping on dlclose is platform-dependent.
    """
    create = _CREATE[how].format(kind=_kind(manager_name), name=manager_name)
    script = _MANAGER_OUTLIVES_FACTORY_SCRIPT.format(config=BACKENDS_YAML, create=create)
    proc = subprocess.run(
        [sys.executable, "-c", script], capture_output=True, text=True, check=False
    )
    assert proc.returncode == 0, f"rc={proc.returncode} (SIGSEGV is -11): {proc.stderr[-800:]}"
    assert "OK: 1" in proc.stdout


# A config each backend's factories reject, as (config, the key the error names): the factory
# exists but refuses its config, so creation raises instead of returning None.
# Bullet: above the schema maximum for the pool (4096).
BULLET_REJECTED = ("max_persistent_manifold_pool_size: 99999", "max_persistent_manifold_pool_size")
# Coal: a value outside the enum of the CLOSEST query option.
COAL_REJECTED = ("closest_query: no_such_query", "closest_query")
# FCL's factory has an empty schema and reads no config, so it has nothing to reject.
REJECTED_CONFIG = {
    BULLET_DISCRETE_BVH: BULLET_REJECTED,
    BULLET_DISCRETE_SIMPLE: BULLET_REJECTED,
    BULLET_CAST_BVH: BULLET_REJECTED,
    BULLET_CAST_SIMPLE: BULLET_REJECTED,
    COAL_DISCRETE_BVH: COAL_REJECTED,
    COAL_CAST_BVH: COAL_REJECTED,
}


def _rejected_info(manager_name):
    info = PluginInfo()
    info.class_name = factory_class(manager_name)
    info.config = REJECTED_CONFIG[manager_name][0]
    return info


@pytest.mark.parametrize("rejecting", REJECTED_CONFIG)
def test_factory_rejecting_its_config_raises_creation_error(contact_manager_factory, rejecting):
    """The message names the manager, the factory class and the rejected key; it is a RuntimeError."""
    create = _method(contact_manager_factory, "create{kind}ContactManager", _kind(rejecting))
    _config, key = REJECTED_CONFIG[rejecting]
    # Twice: the first call loads the factory, the second takes the cached one.
    for _ in range(2):
        with pytest.raises(ContactManagerCreationError) as raised:
            create("Rejected", _rejected_info(rejecting))
        message = str(raised.value)
        for needle in ("Rejected", factory_class(rejecting), key):
            assert needle in message
    assert issubclass(ContactManagerCreationError, RuntimeError)


@pytest.mark.parametrize("rejecting", REJECTED_CONFIG)
def test_registered_plugin_rejecting_its_config_raises_creation_error(
    contact_manager_factory, rejecting
):
    kind = _kind(rejecting)
    _method(contact_manager_factory, "add{kind}ContactManagerPlugin", kind)(
        "Rejected", _rejected_info(rejecting)
    )
    with pytest.raises(ContactManagerCreationError, match=factory_class(rejecting)):
        _method(contact_manager_factory, "create{kind}ContactManager", kind)("Rejected")


def _create_coal_manager(
    factory: ContactManagersPluginFactory, name: str, via: str, config: str
) -> None:
    discrete = name == COAL_DISCRETE_BVH
    info = PluginInfo()
    info.class_name = factory_class(name)
    info.config = config
    if via != "direct":
        register = (
            factory.addDiscreteContactManagerPlugin
            if discrete
            else factory.addContinuousContactManagerPlugin
        )
        register("Configured", info)
        if via == "yaml":
            factory = ContactManagersPluginFactory(factory.getConfig(), GeneralResourceLocator())
    create = (
        factory.createDiscreteContactManager if discrete else factory.createContinuousContactManager
    )
    manager = create("Configured", info) if via == "direct" else create("Configured")
    assert manager.getName() == "Configured"


@pytest.mark.parametrize("name", [COAL_DISCRETE_BVH, COAL_CAST_BVH])
@pytest.mark.parametrize("via", ["direct", "registered", "yaml"])
@pytest.mark.parametrize("query", ["collide", "distance"])
def test_coal_factory_accepts_closest_query(
    contact_manager_factory: ContactManagersPluginFactory, name: str, via: str, query: str
) -> None:
    _create_coal_manager(contact_manager_factory, name, via, f"closest_query: {query}")


@pytest.mark.parametrize("name", [COAL_DISCRETE_BVH, COAL_CAST_BVH])
@pytest.mark.parametrize("via", ["direct", "registered", "yaml"])
@pytest.mark.parametrize("retired", ["leaf_box", "as_built", "null"])
def test_coal_factory_rejects_retired_traversal(
    contact_manager_factory: ContactManagersPluginFactory, name: str, via: str, retired: str
) -> None:
    """A retired option must fail by name even alongside a valid query (#484)."""
    # The old plugin accepted both options with collide. With distance it already rejected leaf_box.
    config = f"closest_query: collide\ncollision_traversal: {retired}"
    # Loading a YAML registry can reject the key before a manager is created.
    error = RuntimeError if via == "yaml" else ContactManagerCreationError
    with pytest.raises(error, match="collision_traversal"):
        _create_coal_manager(contact_manager_factory, name, via, config)
