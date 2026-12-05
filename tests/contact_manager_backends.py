"""The contact-manager backends as one test matrix (#479).

No backend class is bound: Bullet's, FCL's and Coal's managers all reach Python as
`DiscreteContactManager` / `ContinuousContactManager`, created by name from a
`ContactManagersPluginFactory`. A test of either class therefore holds for every manager, and the
fixtures here run it once per manager. A test that names one manager states something about that
backend alone; tests/test_contact_manager_backends.py lists the files that do.

Above the collision level a test takes its manager from an environment, which hands out the
active one. `activate_manager` makes a manager of the matrix the active one, and
`evaluator_cases` pairs each collision evaluator with the managers it can run on (#481).

FCL has no continuous manager.
"""

import gc
from collections.abc import Callable, Iterator

import pytest
import yaml

from tesseract_robotics.collision import (
    CollisionEvaluatorType,
    ContactManagersPluginFactory,
    ContinuousContactManager,
    DiscreteContactManager,
)
from tesseract_robotics.common import GeneralResourceLocator
from tesseract_robotics.environment import Environment

type ContactManager = DiscreteContactManager | ContinuousContactManager

BULLET_DISCRETE_BVH = "BulletDiscreteBVHManager"
BULLET_DISCRETE_SIMPLE = "BulletDiscreteSimpleManager"
FCL_DISCRETE_BVH = "FCLDiscreteBVHManager"
COAL_DISCRETE_BVH = "CoalDiscreteBVHManager"
BULLET_CAST_BVH = "BulletCastBVHManager"
BULLET_CAST_SIMPLE = "BulletCastSimpleManager"
COAL_CAST_BVH = "CoalCastBVHManager"

DISCRETE_MANAGERS = (
    BULLET_DISCRETE_BVH,
    BULLET_DISCRETE_SIMPLE,
    FCL_DISCRETE_BVH,
    COAL_DISCRETE_BVH,
)
CONTINUOUS_MANAGERS = (BULLET_CAST_BVH, BULLET_CAST_SIMPLE, COAL_CAST_BVH)
MANAGERS = (*DISCRETE_MANAGERS, *CONTINUOUS_MANAGERS)

# One factory library per backend; the bindings' anchors supply their paths.
FACTORY_LIBRARIES = (
    "tesseract_collision_bullet_factories",
    "tesseract_collision_fcl_factories",
    "tesseract_collision_coal_coal_factories",
)


def factory_class(manager_name: str) -> str:
    """The plugin class that creates `manager_name`: every backend names it `<manager>Factory`."""
    return f"{manager_name}Factory"


def _plugins(names: tuple[str, ...]) -> dict[str, object]:
    return {
        "default": names[0],
        "plugins": {name: {"class": factory_class(name)} for name in names},
    }


# Plugin config naming every manager above. Scripts run in a child interpreter embed it, so they
# need nothing from this package.
BACKENDS_YAML = yaml.safe_dump(
    {
        "contact_manager_plugins": {
            "search_libraries": list(FACTORY_LIBRARIES),
            "discrete_plugins": _plugins(DISCRETE_MANAGERS),
            "continuous_plugins": _plugins(CONTINUOUS_MANAGERS),
        }
    }
)

_CREATE = {
    **dict.fromkeys(DISCRETE_MANAGERS, "createDiscreteContactManager"),
    **dict.fromkeys(CONTINUOUS_MANAGERS, "createContinuousContactManager"),
}


def create_manager(factory: ContactManagersPluginFactory, name: str) -> ContactManager:
    """Create the manager `name`, discrete or continuous as its name says.

    Args:
        factory: A plugin factory whose config names `name`.
        name: One of `MANAGERS`.

    Returns:
        A fresh manager; it keeps `factory` alive (gh-72).

    Raises:
        KeyError: `name` is not in `MANAGERS`.
    """
    manager = getattr(factory, _CREATE[name])(name)
    assert manager is not None, f"{name}: its factory did not load"
    return manager


# The managers a collision evaluator runs on: it takes the environment's active discrete manager
# or its active continuous one.
EVALUATOR_MANAGERS = {
    CollisionEvaluatorType.DISCRETE: DISCRETE_MANAGERS,
    CollisionEvaluatorType.LVS_DISCRETE: DISCRETE_MANAGERS,
    CollisionEvaluatorType.CONTINUOUS: CONTINUOUS_MANAGERS,
    CollisionEvaluatorType.LVS_CONTINUOUS: CONTINUOUS_MANAGERS,
}


def evaluator_cases(*evaluators: CollisionEvaluatorType) -> list[object]:
    """One test case per evaluator and manager it can run on.

    Args:
        *evaluators: The evaluators to pair with their managers.

    Returns:
        `pytest.param(evaluator, manager_name)` values for
        `@pytest.mark.parametrize(("evaluator", "manager_name"), ...)`.
    """
    return [
        pytest.param(evaluator, name, id=f"{evaluator.name}-{name}")
        for evaluator in evaluators
        for name in EVALUATOR_MANAGERS[evaluator]
    ]


_ACTIVATE = {
    **dict.fromkeys(
        DISCRETE_MANAGERS, ("setActiveDiscreteContactManager", "getDiscreteContactManager")
    ),
    **dict.fromkeys(
        CONTINUOUS_MANAGERS, ("setActiveContinuousContactManager", "getContinuousContactManager")
    ),
}


def environment_getter(name: str) -> str:
    """The `Environment` method that returns a manager of `name`'s kind.

    Called with `name` it returns that manager, called bare the active one. A script run in a
    child interpreter takes the method by this name.

    Raises:
        KeyError: `name` is not in `MANAGERS`.
    """
    return _ACTIVATE[name][1]


def activate_manager(env: Environment, name: str) -> ContactManager:
    """Make `name` the environment's active manager of its kind.

    Planners and `checkTrajectory` callers take the environment's active manager, so this is how
    a test above the collision level runs on one backend.

    Args:
        env: An environment whose plugin config names `name`; the shipped robots' do.
        name: One of `MANAGERS`.

    Returns:
        The manager the environment hands out after the switch.

    Raises:
        KeyError: `name` is not in `MANAGERS`.
    """
    activate, get = _ACTIVATE[name]
    assert getattr(env, activate)(name), f"{name}: the environment's plugin config lacks it"
    manager = getattr(env, get)()
    assert manager.getName() == name
    return manager


@pytest.fixture
def contact_manager_factory() -> Iterator[ContactManagersPluginFactory]:
    """A plugin factory whose config names every manager in `MANAGERS`."""
    factory = ContactManagersPluginFactory(BACKENDS_YAML, GeneralResourceLocator())
    yield factory
    del factory
    gc.collect()


@pytest.fixture(params=DISCRETE_MANAGERS)
def discrete_manager_name(request: pytest.FixtureRequest) -> str:
    """Each discrete manager's name in turn."""
    return request.param


@pytest.fixture(params=CONTINUOUS_MANAGERS)
def continuous_manager_name(request: pytest.FixtureRequest) -> str:
    """Each continuous manager's name in turn."""
    return request.param


@pytest.fixture(params=MANAGERS)
def manager_name(request: pytest.FixtureRequest) -> str:
    """Each manager's name in turn, discrete and continuous."""
    return request.param


def _makes(
    factory: ContactManagersPluginFactory, name: str
) -> Iterator[Callable[[], ContactManager]]:
    managers = []

    def make() -> ContactManager:
        manager = create_manager(factory, name)
        managers.append(manager)
        return manager

    yield make
    # Each manager keeps its plugin factory alive (gh-72); drop them before the next test.
    managers.clear()
    gc.collect()


@pytest.fixture
def make_discrete_manager(
    contact_manager_factory: ContactManagersPluginFactory, discrete_manager_name: str
) -> Iterator[Callable[[], ContactManager]]:
    """A callable returning fresh discrete managers of one backend; the test runs once per backend."""
    yield from _makes(contact_manager_factory, discrete_manager_name)


@pytest.fixture
def make_continuous_manager(
    contact_manager_factory: ContactManagersPluginFactory, continuous_manager_name: str
) -> Iterator[Callable[[], ContactManager]]:
    """A callable returning fresh continuous managers of one backend; once per backend."""
    yield from _makes(contact_manager_factory, continuous_manager_name)


@pytest.fixture
def make_manager(
    contact_manager_factory: ContactManagersPluginFactory, manager_name: str
) -> Iterator[Callable[[], ContactManager]]:
    """A callable returning fresh managers of one name; once per manager, both kinds."""
    yield from _makes(contact_manager_factory, manager_name)


@pytest.fixture
def discrete_manager(make_discrete_manager: Callable[[], ContactManager]) -> ContactManager:
    """One empty discrete manager; the test runs once per backend."""
    return make_discrete_manager()


@pytest.fixture
def continuous_manager(make_continuous_manager: Callable[[], ContactManager]) -> ContactManager:
    """One empty continuous manager; the test runs once per backend."""
    return make_continuous_manager()


@pytest.fixture
def contact_manager(make_manager: Callable[[], ContactManager]) -> ContactManager:
    """One empty manager; the test runs once per manager, both kinds."""
    return make_manager()
