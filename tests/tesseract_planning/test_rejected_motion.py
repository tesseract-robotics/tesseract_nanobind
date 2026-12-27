"""Only accepted motions may be exposed through a planning result (#594)."""

from typing import Any

import pytest

from tesseract_robotics.planning import Robot, TaskComposer
from tesseract_robotics.planning.errors import InvalidProgramSequenceError
from tesseract_robotics.task_composer import (
    AnyPoly_as_CompositeInstruction,
    TaskComposerNodeInfo,
)

from .test_batch_goal_success import UNREACHABLE_RAD, _round_trip
from .test_plan_each_motion import WAIST
from .test_plan_each_motion import composer as composer
from .test_plan_each_motion import robot as robot


@pytest.mark.parametrize("accepted", [False, True])
def test_node_diagnostics_respect_goal_rejection(
    robot: Robot, composer: TaskComposer, accepted: bool
) -> None:
    program = _round_trip(robot, WAIST if accepted else UNREACHABLE_RAD)
    pipeline = "TrajOptPipeline"
    pending = composer._start_plan(robot, program, pipeline, None, True)
    pending.future.wait()
    context = pending.future.context
    assert context.isSuccessful()
    output = context.data_storage.getData(pending.output_key)
    moves = AnyPoly_as_CompositeInstruction(output).flatten()
    assert len(moves) >= 3

    # A custom node can retain a copy independently of the pipeline output.
    info = TaskComposerNodeInfo(composer.factory.createTaskComposerNode(pipeline))
    info.name = "CandidateInspector"
    info.status_message = "Inspected a candidate"
    info.data_storage.setData("candidate", output)
    context.task_infos.addInfo(info)

    result = composer._finish_plan(robot, pending)
    assert result.successful is accepted
    diagnostic = next(node for node in result.task_infos if node.uuid == info.uuid)
    assert diagnostic.name == info.name
    assert diagnostic.status_message == info.status_message
    assert diagnostic.data_storage.hasKey("candidate") is accepted
    # Reading a failed result cannot change the producer's own storage.
    assert info.data_storage.hasKey("candidate")
    if accepted:
        kept = AnyPoly_as_CompositeInstruction(diagnostic.data_storage.getData("candidate"))
        assert len(kept.flatten()) == len(result.trajectory)
    else:
        assert not result.trajectory and result.raw_results is None and result.data_storage is None
        assert "move 2" in result.message


def test_invalid_program_has_the_same_scalar_and_indexed_error(
    robot: Robot, composer: TaskComposer
) -> None:
    invalid: Any = None
    with pytest.raises(InvalidProgramSequenceError, match="NoneType"):
        composer.plan(robot, invalid)
    with pytest.raises(InvalidProgramSequenceError, match=r"programs\[1\]"):
        composer.plan_each(robot, [_round_trip(robot, WAIST), invalid])
