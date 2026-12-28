"""An OMPL search thread can block the Taskflow worker that started it."""

import math
import sys
from typing import Any

import pytest

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.command_language import ProfileDictionary
from tesseract_robotics.common import GeneralResourceLocator
from tesseract_robotics.motion_planners import assignCurrentStateAsSeed
from tesseract_robotics.motion_planners_ompl import (
    Cost,
    EITstarConfigurator,
    OMPLPlannerConfigurator,
    OMPLRealVectorMoveProfile,
    RRTstarConfigurator,
    SpaceInformation,
    StateCostIntegralObjective,
    isObjectiveCallbackFor,
)
from tesseract_robotics.planning import JointTarget, MotionProgram, Robot, StateTarget, TaskComposer
from tesseract_robotics.planning.errors import PlanEachFromWorkerError
from tesseract_robotics.planning.profiles.names import OMPL_DEFAULT_NAMESPACE
from tesseract_robotics.task_composer import (
    AnyPoly_wrap_CompositeInstruction,
    AnyPoly_wrap_EnvironmentConst,
    AnyPoly_wrap_ProfileDictionary,
    TaskComposerContext,
    TaskComposerDataStorage,
    TaskComposerGraph,
    TaskflowTaskComposerExecutor,
)

# Allow a cold plugin load on CI. Terminate after the search budget even on failure.
SEARCH_BUDGET_S = 5
pytestmark = [pytest.mark.ompl, pytest.mark.timeout(6 * SEARCH_BUDGET_S, method="thread")]


class _NestedSubmission(RuntimeError):
    """Stop the test before the only worker is left waiting on itself."""


def _run_graph(
    composer: TaskComposer, robot: Robot, program: MotionProgram, profiles: ProfileDictionary
) -> None:
    pipeline = composer.factory.createTaskComposerNode("OMPLPipeline")
    graph = TaskComposerGraph("direct")
    graph.setTerminals([graph.addNode(pipeline)])
    inputs = pipeline.getInputPortMappings()
    graph.setPortMappings(inputs, pipeline.getOutputPortMappings())
    composite = program.to_composite_instruction(robot.get_joint_names(program.group_name))
    assignCurrentStateAsSeed(composite, robot.env)
    data = TaskComposerDataStorage()
    data.setData(inputs.single("program"), AnyPoly_wrap_CompositeInstruction(composite))
    data.setData("environment", AnyPoly_wrap_EnvironmentConst(robot.env))
    data.setData("profiles", AnyPoly_wrap_ProfileDictionary(profiles))
    context = TaskComposerContext("direct", data)
    graph.run(context, composer.executor)
    assert context.isSuccessful()


@pytest.mark.parametrize("direct_graph", [False, True], ids=["plan_each", "graph.run"])
@pytest.mark.parametrize("planner", [RRTstarConfigurator, EITstarConfigurator])
def test_ompl_search_cannot_submit_to_its_waiting_pool(
    planner: type[OMPLPlannerConfigurator],
    direct_graph: bool,
) -> None:
    robot = Robot.from_tesseract_support(
        "abb_irb2400", GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    )
    program = (
        MotionProgram("manipulator", "tool0", "base_link")
        .move_to(StateTarget([0.0] * 6))
        .move_to(JointTarget([0.3, 0, 0, 0, 0, 0]))
    )

    # graph.run submits its child in C++, bypassing Python's executor.run.
    # Any Python submission on that path is already the dangerous nested call.
    expected_submissions = 0 if direct_graph else 1

    class BoundedExecutor(TaskflowTaskComposerExecutor):
        submissions = 0

        def run(self, *args: Any, **kwargs: Any) -> Any:
            self.submissions += 1
            if self.submissions > expected_submissions:
                raise _NestedSubmission
            return super().run(*args, **kwargs)

    executor = BoundedExecutor("outer", 1)
    outer = TaskComposer.from_config(executor=executor)
    sibling = TaskComposer.from_config(executor=executor)
    independent = TaskComposer.from_config(num_threads=1)
    observations: list[str] = []
    unguarded = 0

    class Objective(StateCostIntegralObjective):
        def stateCost(self, values: Any) -> float:
            nonlocal unguarded
            if executor.isWorkerThread():
                return 1.0
            # EIT* can price a motion and estimate another on the same thread.
            # A guarded first callback alone does not cover both routes.
            if not isObjectiveCallbackFor(executor):
                unguarded += 1
            if not observations:
                observations.append("planner thread")
                try:
                    sibling.plan_each(robot, [program])
                except PlanEachFromWorkerError:
                    observations.append("rejected")
                except _NestedSubmission:
                    observations.append("queued")
                if independent.plan_each(robot, [program])[0].successful:
                    observations.append("independent")
            return 1.0

    class Profile(OMPLRealVectorMoveProfile):
        def createOptimizationObjective(
            self, si: SpaceInformation, env: Any, manip: Any
        ) -> StateCostIntegralObjective:
            objective = Objective(si)
            objective.setCostThreshold(Cost(math.inf))
            return objective

    profile = Profile()
    profile.solver_config.planners = [planner()]
    profile.solver_config.optimize = True
    profile.solver_config.planning_time = SEARCH_BUDGET_S
    profiles = ProfileDictionary()
    profiles.addProfile(OMPL_DEFAULT_NAMESPACE, "DEFAULT", profile)
    if direct_graph:
        references = sys.getrefcount(executor)
        _run_graph(outer, robot, program, profiles)
        assert sys.getrefcount(executor) == references
    else:
        (plan,) = outer.plan_each(robot, [program], pipeline="OMPLPipeline", profiles=profiles)
        assert plan.successful, plan.message
    assert unguarded == 0
    assert observations == ["planner thread", "rejected", "independent"]
    assert executor.submissions == expected_submissions
