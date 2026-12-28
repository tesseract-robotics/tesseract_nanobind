"""A nested planner's local output can overwrite the returned program or an unrelated key."""

from __future__ import annotations

import pytest
import yaml

from tesseract_robotics.common import PluginInfo
from tesseract_robotics.planning import Robot, TaskComposer

from .test_hybrid_goal_profiles import PIPELINE, _check_translation, _composer
from .test_hybrid_goal_profiles import robot as robot


def _nested(first_is_optimizer: bool, destination: str, port: str) -> TaskComposer:
    composer = _composer(first_is_optimizer, side_output=True)
    outer = composer.factory.getTaskComposerNodePlugins()[PIPELINE]
    graph = yaml.safe_load(outer.config)
    second = graph["nodes"]["Second"]
    second["config"]["outputs"]["program"] = "result"
    inner = PluginInfo()
    inner.class_name = "PipelineTaskFactory"
    inner.config = yaml.safe_dump(
        {
            "conditional": False,
            "inputs": graph["inputs"],
            "outputs": {port: "result"},
            "nodes": {"NestedWriter": second},
            "edges": [],
            "terminals": ["NestedWriter"],
        }
    )
    composer.factory.addTaskComposerNodePlugin("InnerPipeline", inner)
    graph["nodes"]["Second"] = {
        "task": "InnerPipeline",
        "config": {"override": {"outputs": {port: destination}}},
    }
    outer.config = yaml.safe_dump(graph)
    composer.factory.addTaskComposerNodePlugin(PIPELINE, outer)
    return composer


@pytest.mark.parametrize("first_is_optimizer", [True, False])
@pytest.mark.parametrize("destination", ["response", "scratch"])
@pytest.mark.parametrize("port", ["program", "planned_motion"])
def test_nested_output_selects_hard_axes(
    robot: Robot, first_is_optimizer: bool, destination: str, port: str
) -> None:
    # First writes response. The second planner only replaces it via the nested output override.
    composer = _nested(first_is_optimizer, destination, port)
    optimizer_returned = first_is_optimizer if destination == "scratch" else not first_is_optimizer
    result = _check_translation(robot, composer, optimizer_returned)
    assert {node.name for node in result.task_infos if node.status_code == 1} >= {
        "First",
        "Second",
        "NestedWriter",
    }
