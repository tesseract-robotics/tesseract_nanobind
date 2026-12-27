"""Inputs a trajectory alone cannot recover, retained only for an explicit goal check."""

from __future__ import annotations

from dataclasses import dataclass

from tesseract_robotics.command_language import CompositeInstruction, ProfileDictionary, moveFilter
from tesseract_robotics.environment import Environment
from tesseract_robotics.motion_planners_trajopt import (
    TrajOptCompositeProfile,
    TrajOptDefaultMoveProfile,
    TrajOptMoveProfile,
)
from tesseract_robotics.planning._goal_profiles import (
    GoalProfile,
    capture_profile,
    goal_planner,
    same_goal_profile,
)
from tesseract_robotics.planning.errors import GoalConfigurationError
from tesseract_robotics.planning.profiles.names import STANDARD_PROFILE_NAMES
from tesseract_robotics.scene_graph import SceneGraph
from tesseract_robotics.task_composer import TaskComposerNodeInfo


def _settings(
    profiles: ProfileDictionary, ns: str, key: int, name: str, descartes: tuple[int, str] | None
) -> GoalProfile:
    if profiles.hasProfile(key, ns, name):
        return capture_profile(profiles.getProfile(key, ns, name))
    # A composite-only dictionary or a Descartes-only CartesianPipeline leaves
    # the whole SCO move family at its native TrajOptMotionPlanner::createProblem
    # settings. A missing name within a configured family is ambiguous.
    entries = profiles.getAllProfileEntries()
    if (
        key == TrajOptMoveProfile.createKey()
        and name in STANDARD_PROFILE_NAMES
        and (
            profiles.hasProfileEntry(TrajOptCompositeProfile.createKey(), ns)
            or (descartes is not None and profiles.hasProfile(*descartes, name))
        )
        and not any(key in family for family in entries.values())
    ):
        return TrajOptDefaultMoveProfile()
    raise GoalConfigurationError(f"Unknown move profile {ns}/{name}")


@dataclass(frozen=True)
class GoalRequest:
    original: CompositeInstruction
    scene: SceneGraph
    revision: int
    namespace: str
    profiles: dict[str, GoalProfile]
    descartes: tuple[int, str] | None

    @classmethod
    def capture(
        cls,
        original: CompositeInstruction,
        env: Environment,
        profiles: ProfileDictionary,
        infos: list[TaskComposerNodeInfo],
        planners: list[tuple[str, str, str]],
    ) -> GoalRequest:
        ns, key, descartes = goal_planner(planners, infos)
        saved = {}
        for index, item in enumerate(original.flatten(moveFilter), 1):
            name = item.asMoveInstruction().getProfile(ns)
            if name not in saved:
                try:
                    saved[name] = _settings(profiles, ns, key, name, descartes)
                except GoalConfigurationError as error:
                    raise GoalConfigurationError(f"move {index}: {error}") from error
        return cls(original, env.getSceneGraph(), env.getRevision(), ns, saved, descartes)

    def profile(self, name: str, explicit: ProfileDictionary | None) -> GoalProfile:
        profile = self.profiles.get(name)
        if profile is None:
            raise GoalConfigurationError(f"Unknown move profile {self.namespace}/{name}")
        if explicit is not None:
            key = profile.getKey()
            current = _settings(explicit, self.namespace, key, name, self.descartes)
            if not same_goal_profile(profile, current):
                raise GoalConfigurationError(
                    f"Profile {self.namespace}/{name} differs from the run"
                )
        return profile
