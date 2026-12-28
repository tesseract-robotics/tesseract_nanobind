"""A RemapTask can publish another planner's program under the pipeline output key."""

from __future__ import annotations

import pytest
import yaml

from tesseract_robotics.planning import GoalConfigurationError, Robot, TaskComposer

from .test_hybrid_goal_profiles import PIPELINE, _check_translation, _composer
from .test_hybrid_goal_profiles import robot as robot


@pytest.mark.parametrize("first_is_optimizer", [True, False], ids=["free-first", "fixed-first"])
@pytest.mark.parametrize(
    "copy,first_output,destination,returned",
    [
        pytest.param(True, "response", "response", "Second", id="copy-overwrites"),
        pytest.param(False, "response", "response", "First", id="move-keeps-occupied"),
        pytest.param(False, "archive", "response", "Second", id="move-to-fresh"),
        pytest.param(True, "response", "archive", "First", id="unrelated-copy"),
    ],
)
def test_remapped_program_selects_hard_axes(
    robot: Robot,
    first_is_optimizer: bool,
    copy: bool,
    first_output: str,
    destination: str,
    returned: str,
) -> None:
    composer = _remap(first_is_optimizer, copy, first_output, ["scratch"], [destination])
    # Native copy assigns the destination. Moving a node inserts it only if the key was free.
    optimizer_returned = first_is_optimizer if returned == "First" else not first_is_optimizer
    result = _check_translation(robot, composer, optimizer_returned)
    assert {node.name for node in result.task_infos if node.status_code == 1} >= {
        "First",
        "Second",
        "Publish",
    }


def _remap(
    first_is_optimizer: bool, copy: bool, first_output: str, inputs: list[str], outputs: list[str]
) -> TaskComposer:
    composer = _composer(first_is_optimizer, side_output=True)
    plugin = composer.factory.getTaskComposerNodePlugins()[PIPELINE]
    config = yaml.safe_load(plugin.config)
    config["nodes"]["First"]["config"]["outputs"]["program"] = first_output
    config["nodes"]["Publish"] = {
        "class": "RemapTaskFactory",
        "config": {
            "conditional": False,
            "copy": copy,
            "inputs": {"storage_keys": inputs},
            "outputs": {"storage_keys": outputs},
        },
    }
    config["edges"].append({"source": "Second", "destinations": ["Publish"]})
    config["terminals"] = ["Publish"]
    plugin.config = yaml.safe_dump(config)
    composer.factory.addTaskComposerNodePlugin(PIPELINE, plugin)
    return composer


def test_remap_pairs_keys_by_position(robot: Robot) -> None:
    composer = _remap(True, True, "first", ["first", "scratch"], ["archive", "response"])
    _check_translation(robot, composer, optimizer_returned=False)


def test_overlapping_remap_requires_an_explicit_destination(robot: Robot) -> None:
    composer = _remap(True, True, "response", ["response", "scratch"], ["scratch", "response"])
    with pytest.raises(GoalConfigurationError, match="Ambiguous program remapping.*response"):
        _check_translation(robot, composer, optimizer_returned=False)
