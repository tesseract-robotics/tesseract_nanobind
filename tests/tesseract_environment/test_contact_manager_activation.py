"""Every manager the wheel ships can be an environment's active manager (#481).

The shipped robots name one plugin config, which lists every manager of the test matrix
(tests/contact_manager_backends.py). A planner and a `checkTrajectory` caller take the
environment's active manager, so activating one is how a backend is chosen.
"""

from tesseract_robotics.environment import (
    Environment,
    SetActiveContinuousContactManagerCommand,
    SetActiveDiscreteContactManagerCommand,
)

from ..contact_manager_backends import DISCRETE_MANAGERS, activate_manager, environment_getter
from .test_tesseract_environment import _fresh_env

UNKNOWN_MANAGER = "NoSuchContactManager"


def _active_names(env):
    return (env.getDiscreteContactManager().getName(), env.getContinuousContactManager().getName())


def _activation_command(manager_name):
    if manager_name in DISCRETE_MANAGERS:
        return SetActiveDiscreteContactManagerCommand(manager_name)
    return SetActiveContinuousContactManagerCommand(manager_name)


def test_method_activates_the_manager_of_its_kind_only(manager_name):
    env = _fresh_env()
    discrete_before, continuous_before = _active_names(env)

    activate_manager(env, manager_name)

    if manager_name in DISCRETE_MANAGERS:
        assert _active_names(env) == (manager_name, continuous_before)
    else:
        assert _active_names(env) == (discrete_before, manager_name)


def test_command_activates_the_manager(manager_name):
    env = _fresh_env()
    assert env.applyCommand(_activation_command(manager_name))
    assert getattr(env, environment_getter(manager_name))().getName() == manager_name


def test_command_survives_a_replay_of_the_history(manager_name):
    """`init(history)` replays the command, so the rebuilt environment has the manager active."""
    env = _fresh_env()
    assert env.applyCommand(_activation_command(manager_name))

    rebuilt = Environment()
    assert rebuilt.init(env.getCommandHistory())

    assert getattr(rebuilt, environment_getter(manager_name))().getName() == manager_name


def test_clone_keeps_the_active_manager(manager_name):
    env = _fresh_env()
    activate_manager(env, manager_name)
    assert getattr(env.clone(), environment_getter(manager_name))().getName() == manager_name


def test_unknown_manager_is_refused_and_the_active_ones_stay():
    env = _fresh_env()
    before = _active_names(env)
    assert not env.setActiveDiscreteContactManager(UNKNOWN_MANAGER)
    assert not env.setActiveContinuousContactManager(UNKNOWN_MANAGER)
    assert _active_names(env) == before
