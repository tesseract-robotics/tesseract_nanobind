"""Coal's contact managers in the shipped contact-manager plugin config (#481).

tesseract's `support/urdf/contact_manager_plugins.yaml` names the managers the tesseract
repository builds: Bullet's and FCL's. Coal's come from a separate project,
tesseract_collision_coal, which ships no plugin config, while the bindings wheel ships its
factories. `with_coal_managers` adds them to the config, so an environment of a shipped robot can
activate every manager the wheel ships. Everything upstream wrote stays, the defaults included.
"""

from __future__ import annotations

import yaml

CONFIG_KEY = "contact_manager_plugins"
COAL_FACTORY_LIBRARY = "tesseract_collision_coal_coal_factories"
# Section of the config -> the Coal managers it gains. A manager's factory class is
# `<manager>Factory`, as for Bullet and FCL.
COAL_MANAGERS = {
    "discrete_plugins": ("CoalDiscreteBVHManager",),
    "continuous_plugins": ("CoalCastBVHManager",),
}


class CoalAlreadyRegisteredError(ValueError):
    """The config already names Coal's library or one of its managers."""


def with_coal_managers(config_yaml: str) -> str:
    """Add Coal's factory library and managers to a contact-manager plugin config.

    Args:
        config_yaml: tesseract's `contact_manager_plugins.yaml` as text.

    Returns:
        The config as YAML text, with Coal's library appended to `search_libraries` and its
        managers added to the discrete and continuous plugins.

    Raises:
        CoalAlreadyRegisteredError: the config names Coal already. Upstream then ships the
            registration itself, and this step should be removed instead of merging over it.
    """
    config = yaml.safe_load(config_yaml)
    plugins = config[CONFIG_KEY]
    if COAL_FACTORY_LIBRARY in plugins["search_libraries"]:
        raise CoalAlreadyRegisteredError(
            f"search_libraries already names {COAL_FACTORY_LIBRARY}: remove the Coal step from "
            "the support package's build"
        )
    plugins["search_libraries"].append(COAL_FACTORY_LIBRARY)
    for section, managers in COAL_MANAGERS.items():
        registered = plugins[section]["plugins"]
        for manager in managers:
            if manager in registered:
                raise CoalAlreadyRegisteredError(
                    f"{section} already names {manager}: remove the Coal step from the support "
                    "package's build"
                )
            registered[manager] = {"class": f"{manager}Factory"}
    return yaml.safe_dump(config, sort_keys=False)
