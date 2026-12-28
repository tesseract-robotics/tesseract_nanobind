"""A successful planner can produce a seed, the returned program or an unrelated result."""

from __future__ import annotations

import pytest
import yaml

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.common import GeneralResourceLocator, PluginInfo
from tesseract_robotics.motion_planners_descartes import DescartesMoveProfileF
from tesseract_robotics.motion_planners_trajopt import TrajOptDefaultMoveProfile, TrajOptMoveProfile
from tesseract_robotics.planning import (
    CartesianTarget,
    MotionProgram,
    PlanningResult,
    Pose,
    Robot,
    TaskComposer,
    errors,
)
from tesseract_robotics.planning._goal_profiles import goal_planner
from tesseract_robotics.planning.profile_types import planner_layout
from tesseract_robotics.planning.profiles import (
    DESCARTES_DEFAULT_NAMESPACE,
    TRAJOPT_DEFAULT_NAMESPACE,
    create_cartesian_pipeline_profiles,
)

# Reuse a shipped name deliberately. Graph wiring, not the name, selects the hard constraints.
PIPELINE = "CartesianPipeline"
TRAJOPT = (TRAJOPT_DEFAULT_NAMESPACE, "TrajOptMotionPlannerTaskFactory")
DESCARTES = (DESCARTES_DEFAULT_NAMESPACE, "DescartesFMotionPlannerTaskFactory")


def _planner(
    family: tuple[str, str], source: str, destination: str, *, seed: bool
) -> dict[str, object]:
    namespace, factory = family
    return {
        "class": factory,
        "config": {
            "namespace": namespace,
            "conditional": False,
            "inputs": {"program": source, "environment": "environment", "profiles": "profiles"},
            "outputs": {"program": destination},
            "format_result_as_input": seed,
        },
    }


def _composer(first_is_optimizer: bool, side_output: bool) -> TaskComposer:
    first, second = (TRAJOPT, DESCARTES) if first_is_optimizer else (DESCARTES, TRAJOPT)
    plugin = PluginInfo()
    plugin.class_name = "PipelineTaskFactory"
    plugin.config = yaml.safe_dump(
        {
            "conditional": False,
            "inputs": {"program": "request", "environment": "environment", "profiles": "profiles"},
            "outputs": {"program": "response"},
            "nodes": {
                "First": _planner(first, "request", "response", seed=not side_output),
                "Second": _planner(
                    second,
                    "request" if side_output else "response",
                    "scratch" if side_output else "response",
                    seed=False,
                ),
            },
            "edges": [{"source": "First", "destinations": ["Second"]}],
            "terminals": ["Second"],
        }
    )
    composer = TaskComposer.from_config(num_threads=2)
    composer.factory.addTaskComposerNodePlugin(PIPELINE, plugin)
    return composer


@pytest.fixture(scope="module")
def robot() -> Robot:
    locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    return Robot.from_tesseract_support("abb_irb2400", locator)


def _line(robot: Robot) -> MotionProgram:
    program = MotionProgram("manipulator", "tool0", "base_link")
    program.set_joint_names(robot.get_joint_names("manipulator"))
    # Five samples for the TrajOpt jerk term. Identical orientation at both ends.
    for y_m in (-0.2, -0.1, 0.0, 0.1, 0.2):
        pose = Pose.from_xyz_quat([0.8, y_m, 0.8], [0.0, -1.0, 0.0, 0.0])
        program.linear_to(CartesianTarget(pose))
    return program


@pytest.mark.parametrize("first_is_optimizer", [True, False])
@pytest.mark.parametrize("side_output", [True, False])
def test_returned_program_selects_hard_axes(
    robot: Robot, first_is_optimizer: bool, side_output: bool
) -> None:
    composer = _composer(first_is_optimizer, side_output)
    optimizer_returned = first_is_optimizer if side_output else not first_is_optimizer
    result = _check_translation(robot, composer, optimizer_returned)
    assert {node.name for node in result.task_infos if node.status_code == 1} >= {"First", "Second"}


def _check_translation(
    robot: Robot, composer: TaskComposer, optimizer_returned: bool
) -> PlanningResult:
    """Distinguish a free translation from a 400 mm miss in both result views."""
    program = _line(robot)
    profiles = create_cartesian_pipeline_profiles(num_threads=1)
    profile = profiles.getProfile(
        TrajOptMoveProfile.createKey(), TRAJOPT_DEFAULT_NAMESPACE, "DEFAULT"
    )
    assert isinstance(profile, TrajOptDefaultMoveProfile)
    profile.cartesian_constraint_config.coeff = [0, 0, 0, 5, 5, 5]
    result = composer.plan(robot, program, pipeline=PIPELINE, profiles=profiles)
    assert result.successful and result.raw_results is not None, result.message
    robot.check_goals(program, result)

    # Move the first sample to the last. Descartes fixes XYZ (400 mm miss).
    # TrajOpt was explicitly allowed to move freely in translation.
    q = result[-1].positions.copy()
    first = result.raw_results.flatten()[0].asMoveInstruction()
    first.getWaypoint().asStateWaypoint().setPosition(q)
    result[0].positions = q
    if optimizer_returned:
        robot.check_goals(program, result)
    else:
        with pytest.raises(errors.GoalValidationError, match=r"move 1 .*translation"):
            robot.check_goals(program, result)
    return result


def test_inactive_branch_can_reuse_a_planner_name(robot: Robot) -> None:
    composer = _composer(first_is_optimizer=True, side_output=False)
    profiles = create_cartesian_pipeline_profiles(num_threads=1)
    result = composer.plan(robot, _line(robot), pipeline=PIPELINE, profiles=profiles)
    assert result.successful, result.message
    node = composer.factory.createTaskComposerNode(PIPELINE)
    layout = planner_layout(composer.factory, PIPELINE, node)
    # Planner discovery includes configured branches absent from the execution trace.
    layout.planners.append(
        (
            f"{PIPELINE}/Unused/Second",
            DESCARTES_DEFAULT_NAMESPACE,
            "DescartesDMotionPlannerTaskFactory",
        )
    )
    _, key, _ = goal_planner(layout, result.task_infos)
    assert key == DescartesMoveProfileF.createKey()


def test_unordered_writers_remain_ambiguous(robot: Robot) -> None:
    composer = _composer(first_is_optimizer=True, side_output=False)
    profiles = create_cartesian_pipeline_profiles(num_threads=1)
    result = composer.plan(robot, _line(robot), pipeline=PIPELINE, profiles=profiles)
    assert result.successful, result.message
    node = composer.factory.createTaskComposerNode(PIPELINE)
    layout = planner_layout(composer.factory, PIPELINE, node)
    # Remove the dependency from the recorded trace instead of racing native writes.
    for info in result.task_infos:
        info.inbound_edges = []
        info.outbound_edges = []
    with pytest.raises(errors.GoalConfigurationError, match="final motion planner"):
        goal_planner(layout, result.task_infos)
