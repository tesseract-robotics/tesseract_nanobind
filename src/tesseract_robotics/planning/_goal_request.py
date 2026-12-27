"""Inputs a trajectory alone cannot recover, retained only for an explicit goal check."""

from __future__ import annotations

from dataclasses import dataclass

from tesseract_robotics.command_language import CompositeInstruction, ProfileDictionary, moveFilter
from tesseract_robotics.environment import Environment
from tesseract_robotics.motion_planners_trajopt import TrajOptDefaultMoveProfile, TrajOptMoveProfile
from tesseract_robotics.planning.errors import GoalConfigurationError
from tesseract_robotics.planning.profiles.names import TRAJOPT_DEFAULT_NAMESPACE
from tesseract_robotics.scene_graph import SceneGraph
from tesseract_robotics.task_composer import TaskComposerNodeInfo


@dataclass(frozen=True)
class GoalRequest:
    original: CompositeInstruction
    scene: SceneGraph
    revision: int
    namespace: str
    profiles: dict[str, TrajOptDefaultMoveProfile]

    @classmethod
    def capture(
        cls,
        original: CompositeInstruction,
        env: Environment,
        profiles: ProfileDictionary,
        infos: list[TaskComposerNodeInfo],
    ) -> GoalRequest | None:
        # The shipped graphs name the task TrajOptMotionPlannerTask. The actual
        # namespace (including a configured override) is on the executed node.
        planners = [info for info in infos if info.name == TRAJOPT_DEFAULT_NAMESPACE]
        if len(planners) != 1 or planners[0].status_code != 1:
            return None
        ns = planners[0].ns
        entries = (
            profiles.getAllProfileEntries().get(ns, {}).get(TrajOptMoveProfile.createKey(), {})
        )
        names = {i.asMoveInstruction().getProfile(ns) for i in original.flatten(moveFilter)}
        saved = {}
        for name in names:
            profile = entries.get(name)
            if isinstance(profile, TrajOptDefaultMoveProfile):
                # Dictionary entries are shared. Native config assignment copies by value.
                snapshot = TrajOptDefaultMoveProfile()
                snapshot.joint_constraint_config = profile.joint_constraint_config
                snapshot.cartesian_constraint_config = profile.cartesian_constraint_config
                snapshot.joint_cost_config = profile.joint_cost_config
                snapshot.cartesian_cost_config = profile.cartesian_cost_config
                saved[name] = snapshot
        return cls(original, env.getSceneGraph(), env.getRevision(), ns, saved)

    def profile(self, name: str, explicit: ProfileDictionary | None) -> TrajOptDefaultMoveProfile:
        profile = self.profiles.get(name)
        if profile is None:
            raise GoalConfigurationError(f"Unknown TrajOpt move profile {self.namespace}/{name}")
        if explicit is not None:
            key = TrajOptMoveProfile.createKey()
            if not explicit.hasProfile(key, self.namespace, name) or (
                explicit.getProfile(key, self.namespace, name) != profile
            ):
                raise GoalConfigurationError(
                    f"Profile {self.namespace}/{name} differs from the run"
                )
        return profile
