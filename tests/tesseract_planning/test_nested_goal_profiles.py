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


@pytest.mark.parametrize("first_is_optimizer", [True, False])
@pytest.mark.parametrize("override", [True, False])
def test_nested_copy_uses_the_input_that_supplied_the_motion(
    robot: Robot, first_is_optimizer: bool, override: bool
) -> None:
    # No planner runs inside this graph. Its "program" input is unrelated to the
    # motion copied into "result". Only "candidate" carries the second planner's output.
    composer = _composer(first_is_optimizer, side_output=True)
    outer = composer.factory.getTaskComposerNodePlugins()[PIPELINE]
    graph = yaml.safe_load(outer.config)
    local = "incoming" if override else "scratch"
    inner = PluginInfo()
    inner.class_name = "PipelineTaskFactory"
    inner.config = yaml.safe_dump(
        {
            "conditional": False,
            "inputs": {"program": "response", "candidate": local},
            "outputs": {"program": "result"},
            "nodes": {
                "Copy": {
                    "class": "RemapTaskFactory",
                    "config": {
                        "conditional": False,
                        "copy": True,
                        "inputs": {"storage_keys": [local]},
                        "outputs": {"storage_keys": ["result"]},
                    },
                }
            },
            "edges": [],
            "terminals": ["Copy"],
        }
    )
    composer.factory.addTaskComposerNodePlugin("Forward", inner)
    graph["nodes"]["Publish"] = {
        "task": "Forward",
        "config": {
            "override": {
                "inputs": {"candidate": "scratch"} if override else {},
                "outputs": {"program": "response"},
            }
        },
    }
    graph["edges"].append({"source": "Second", "destinations": ["Publish"]})
    graph["terminals"] = ["Publish"]
    outer.config = yaml.safe_dump(graph)
    composer.factory.addTaskComposerNodePlugin(PIPELINE, outer)
    result = _check_translation(robot, composer, optimizer_returned=not first_is_optimizer)
    assert {node.name for node in result.task_infos if node.status_code == 1} >= {
        "First",
        "Second",
        "Publish",
        "Copy",
    }
